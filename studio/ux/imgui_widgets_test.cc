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

#include "studio/ux/imgui_widgets.h"

#include <algorithm>
#include <cfloat>
#include <cstddef>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "testing/base/public/gunit.h"
#include <imgui.h>
#include <imgui_internal.h>
#include "studio/ux/gui.h"
#include "studio/ux/status_bar.h"

namespace mujoco::studio {
namespace {

int FindDrawListIndexByOwnerPrefix(const ImDrawData* draw_data, const char* prefix) {
  if (!draw_data) {
    return -1;
  }
  const size_t len = std::strlen(prefix);
  for (int i = 0; i < draw_data->CmdLists.Size; ++i) {
    const ImDrawList* list = draw_data->CmdLists[i];
    if (list->_OwnerName && std::strncmp(list->_OwnerName, prefix, len) == 0) {
      return i;
    }
  }
  return -1;
}

struct VertexBounds {
  float min_x = std::numeric_limits<float>::infinity();
  float min_y = std::numeric_limits<float>::infinity();
  float max_x = -std::numeric_limits<float>::infinity();
  float max_y = -std::numeric_limits<float>::infinity();
};

VertexBounds ComputeVertexBounds(const ImDrawList* list) {
  VertexBounds bounds;
  for (int i = 0; i < list->VtxBuffer.Size; ++i) {
    const ImVec2& p = list->VtxBuffer[i].pos;
    bounds.min_x = std::min(bounds.min_x, p.x);
    bounds.min_y = std::min(bounds.min_y, p.y);
    bounds.max_x = std::max(bounds.max_x, p.x);
    bounds.max_y = std::max(bounds.max_y, p.y);
  }
  return bounds;
}

void InitTestImGuiContext(bool enable_docking = false) {
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.IniFilename = nullptr;
  io.DeltaTime = 1.0f / 60.0f;
  if (enable_docking) {
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  }
  unsigned char* pixels = nullptr;
  int width = 0;
  int height = 0;
  io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
}

TEST(DrawTextAtTest, CoversFullDisplayAcrossPortraitAndLandscapeResizes) {
  InitTestImGuiContext();
  ImGuiIO& io = ImGui::GetIO();

  const auto run_frame = [&io](float w, float h) {
    io.DisplaySize = ImVec2(w, h);
    ImGui::NewFrame();
    DrawTextAt("top_left", -0.85f, 0.85f, 0.0f);
    DrawTextAt("center", 0.0f, 0.0f, 0.0f);
    DrawTextAt("bottom_right", 0.85f, -0.85f, 0.0f);
    ImGui::Render();

    const ImDrawData* draw_data = ImGui::GetDrawData();
    const int labels_idx = FindDrawListIndexByOwnerPrefix(draw_data, "labels");
    ASSERT_GE(labels_idx, 0);
    const ImDrawList* labels = draw_data->CmdLists[labels_idx];
    ASSERT_EQ(labels->CmdBuffer.Size, 1);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.x, 0.0f);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.y, 0.0f);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.z, w);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.w, h);

    ASSERT_GT(labels->VtxBuffer.Size, 0);
    const VertexBounds bounds = ComputeVertexBounds(labels);
    EXPECT_LT(bounds.min_x, 0.2f * w);
    EXPECT_LT(bounds.min_y, 0.2f * h);
    EXPECT_GT(bounds.max_x, 0.85f * w);
    EXPECT_GT(bounds.max_y, 0.85f * h);
  };

  // Run >2 portrait frames so ImGui's initial 2-frame auto-fit window expires,
  // then resize to landscape (200x600 -> 900x600), then wide -> tall portrait
  // (800x250 -> 400x800). Frame 1 must also be visible immediately.
  for (int i = 0; i < 3; ++i) {
    run_frame(200.0f, 600.0f);
  }
  for (int i = 0; i < 2; ++i) {
    run_frame(900.0f, 600.0f);
  }
  for (int i = 0; i < 3; ++i) {
    run_frame(800.0f, 250.0f);
  }
  for (int i = 0; i < 2; ++i) {
    run_frame(400.0f, 800.0f);
  }

  ImGui::DestroyContext();
}

TEST(DrawTextAtTest, HandlesNonZeroRectOffsetsMultipleRectsAndInvalidInputs) {
  InitTestImGuiContext();
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(1000.0f, 800.0f);

  const auto run_rect_frame = [](const ImVec4& rect) {
    ImGui::NewFrame();
    DrawTextAtInRect("tl", -0.8f, 0.8f, 0.0f, rect);
    DrawTextAtInRect("br", 0.8f, -0.8f, 0.0f, rect);
    ImGui::Render();

    const ImDrawData* draw_data = ImGui::GetDrawData();
    const int labels_idx = FindDrawListIndexByOwnerPrefix(draw_data, "labels");
    ASSERT_GE(labels_idx, 0);
    const ImDrawList* labels = draw_data->CmdLists[labels_idx];
    ASSERT_EQ(labels->CmdBuffer.Size, 1);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.x, rect.x);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.y, rect.y);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.z, rect.x + rect.z);
    EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.w, rect.y + rect.w);

    const VertexBounds bounds = ComputeVertexBounds(labels);
    EXPECT_GE(bounds.min_x, rect.x);
    EXPECT_GE(bounds.min_y, rect.y);
    EXPECT_GT(bounds.max_x, rect.x + 0.85f * rect.z);
    EXPECT_GT(bounds.max_y, rect.y + 0.85f * rect.w);
    EXPECT_LE(bounds.max_x, rect.x + rect.z);
    EXPECT_LE(bounds.max_y, rect.y + rect.w);
  };

  for (int i = 0; i < 3; ++i) {
    run_rect_frame(ImVec4(50.0f, 30.0f, 600.0f, 400.0f));
  }
  run_rect_frame(ImVec4(20.0f, 40.0f, 850.0f, 700.0f));

  // Two distinct sub-rects in the same frame each keep their own exact clip rect.
  ImGui::NewFrame();
  DrawTextAtInRect("left_pane", 0.0f, 0.0f, 0.0f, ImVec4(20.0f, 30.0f, 300.0f, 500.0f));
  DrawTextAtInRect("right_pane", 0.0f, 0.0f, 0.0f, ImVec4(500.0f, 60.0f, 400.0f, 600.0f));
  ImGui::Render();
  const ImDrawData* dual_data = ImGui::GetDrawData();
  const int dual_idx = FindDrawListIndexByOwnerPrefix(dual_data, "labels");
  ASSERT_GE(dual_idx, 0);
  const ImDrawList* dual = dual_data->CmdLists[dual_idx];
  ASSERT_EQ(dual->CmdBuffer.Size, 2);
  EXPECT_FLOAT_EQ(dual->CmdBuffer[0].ClipRect.x, 20.0f);
  EXPECT_FLOAT_EQ(dual->CmdBuffer[0].ClipRect.z, 320.0f);
  EXPECT_FLOAT_EQ(dual->CmdBuffer[1].ClipRect.x, 500.0f);
  EXPECT_FLOAT_EQ(dual->CmdBuffer[1].ClipRect.z, 900.0f);

  // Invalid inputs (null/empty text, out-of-frustum, NaN, non-positive rect) emit nothing.
  ImGui::NewFrame();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  DrawTextAtInRect(nullptr, 0.0f, 0.0f, 0.0f, ImVec4(0.0f, 0.0f, 500.0f, 500.0f));
  DrawTextAtInRect("", 0.0f, 0.0f, 0.0f, ImVec4(0.0f, 0.0f, 500.0f, 500.0f));
  DrawTextAtInRect("oob_x", 1.2f, 0.0f, 0.0f, ImVec4(0.0f, 0.0f, 500.0f, 500.0f));
  DrawTextAtInRect("oob_z", 0.0f, 0.0f, -1.1f, ImVec4(0.0f, 0.0f, 500.0f, 500.0f));
  DrawTextAtInRect("nan_xy", nan, 0.0f, 0.0f, ImVec4(0.0f, 0.0f, 500.0f, 500.0f));
  DrawTextAtInRect("zero_rect", 0.0f, 0.0f, 0.0f, ImVec4(0.0f, 0.0f, 0.0f, 500.0f));
  ImGui::Render();
  EXPECT_EQ(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "labels"), -1);

  ImGui::DestroyContext();
}

TEST(DrawTextAtTest, IgnoresPreExistingIniEntryAndNeverPersistsLabelsWindow) {
  // 1. Pre-load a stale small [Window][labels] entry (simulating a poisoned ~/.mujoco_studio.ini).
  InitTestImGuiContext();
  static constexpr char kStaleIni[] =
      "[Window][labels]\n"
      "Pos=60,60\n"
      "Size=120,240\n"
      "Collapsed=0\n\n";
  ImGui::LoadIniSettingsFromMemory(kStaleIni, sizeof(kStaleIni) - 1);

  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(900.0f, 600.0f);
  ImGui::NewFrame();
  DrawTextAt("top_left", -0.85f, 0.85f, 0.0f);
  DrawTextAt("far_right", 0.85f, -0.85f, 0.0f);
  ImGui::Render();

  const ImDrawData* draw_data = ImGui::GetDrawData();
  const int labels_idx = FindDrawListIndexByOwnerPrefix(draw_data, "labels");
  ASSERT_GE(labels_idx, 0);
  const ImDrawList* labels = draw_data->CmdLists[labels_idx];
  ASSERT_EQ(labels->CmdBuffer.Size, 1);
  EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.x, 0.0f);
  EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.y, 0.0f);
  EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.z, 900.0f);
  EXPECT_FLOAT_EQ(labels->CmdBuffer[0].ClipRect.w, 600.0f);
  const VertexBounds bounds = ComputeVertexBounds(labels);
  EXPECT_LT(bounds.min_x, 80.0f);
  EXPECT_GT(bounds.max_x, 750.0f);
  EXPECT_GT(bounds.max_y, 500.0f);
  ImGui::DestroyContext();

  // 2. Fresh context: SaveIniSettingsToMemory must never serialize [Window][labels].
  InitTestImGuiContext();
  ImGui::GetIO().DisplaySize = ImVec2(400.0f, 700.0f);
  ImGui::NewFrame();
  DrawTextAt("body_label", 0.0f, 0.0f, 0.0f);
  ImGui::Render();

  size_t ini_size = 0;
  const char* saved_ini = ImGui::SaveIniSettingsToMemory(&ini_size);
  ASSERT_NE(saved_ini, nullptr);
  EXPECT_EQ(std::string(saved_ini, ini_size).find("[Window][labels]"), std::string::npos);
  ImGui::DestroyContext();
}

TEST(DrawTextAtTest, RendersBehindDockedPanelsMenuAndStatusBars) {
  InitTestImGuiContext(/*enable_docking=*/true);
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(900.0f, 600.0f);

  for (int frame = 0; frame < 3; ++frame) {
    ImGui::NewFrame();
    if (ImGui::BeginMainMenuBar()) {
      ImGui::TextUnformatted("File");
      ImGui::EndMainMenuBar();
    }
    ConfigureDockingLayout(/*show_toolbar=*/true, StatusBarHeight());
    if (ImGui::Begin("ToolBar")) {
      ImGui::TextUnformatted("Toolbar");
    }
    ImGui::End();
    if (ImGui::Begin("Options")) {
      ImGui::TextUnformatted("Options Panel");
    }
    ImGui::End();
    if (ImGui::Begin("Inspector")) {
      ImGui::TextUnformatted("Inspector Panel");
    }
    ImGui::End();
    if (BeginStatusBarWindow()) {
      ImGui::TextUnformatted("Running");
      EndStatusBarWindow();
    }

    // Match App::Render() order: 3D labels are emitted after BuildGui().
    DrawTextAt("scene_geom_label", 0.0f, 0.0f, 0.0f);
    ImGui::Render();

    const ImDrawData* draw_data = ImGui::GetDrawData();
    const int labels_idx = FindDrawListIndexByOwnerPrefix(draw_data, "labels");
    const int options_idx = FindDrawListIndexByOwnerPrefix(draw_data, "Options");
    const int inspector_idx = FindDrawListIndexByOwnerPrefix(draw_data, "Inspector");
    const int toolbar_idx = FindDrawListIndexByOwnerPrefix(draw_data, "ToolBar");
    const int status_idx = FindDrawListIndexByOwnerPrefix(draw_data, "StatusBar");
    const int menu_idx = FindDrawListIndexByOwnerPrefix(draw_data, "##MainMenuBar");

    ASSERT_EQ(labels_idx, 0);
    ASSERT_GT(toolbar_idx, labels_idx);
    ASSERT_GT(status_idx, labels_idx);
    ASSERT_GT(menu_idx, labels_idx);
    // Docked panels without explicit SetNextWindowSize hide on frame 0 while
    // ImGui measures their initial size, then render on all subsequent frames.
    if (frame >= 1) {
      ASSERT_GT(options_idx, labels_idx);
      ASSERT_GT(inspector_idx, labels_idx);
    }
  }

  ImGui::DestroyContext();
}

class ImGuiTouchWidgetsTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ctx_ = ImGui::CreateContext();
    ImGui::SetCurrentContext(ctx_);
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.DisplaySize = ImVec2(390.0f, 844.0f);
    unsigned char* pixels = nullptr;
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    io.Fonts->SetTexID(static_cast<ImTextureID>(1));
  }

  void TearDown() override {
    ImGui::DestroyContext(ctx_);
    ctx_ = nullptr;
  }

  ImGuiContext* ctx_ = nullptr;
};

TEST_F(ImGuiTouchWidgetsTest, StripUnconsumedTouchMousePressPreventsTrickledClickAndDoubleClick) {
  ImGuiIO& io = ImGui::GetIO();
  ASSERT_TRUE(io.ConfigInputTrickleEventQueue);

  // Establish a widget window at [20..220, 20..120].
  ImGui::NewFrame();
  ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(200.0f, 100.0f), ImGuiCond_Always);
  ImGui::Begin("Panel", nullptr, ImGuiWindowFlags_NoTitleBar);
  ImGui::Button("Action", ImVec2(120.0f, 40.0f));
  ImGui::End();
  ImGui::Render();

  // Simulate a completed quick tap first so LastClickedTime is populated: an
  // unstripped press on the ensuing 1->2 pinch would trigger DoubleClicked!
  io.AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  io.AddMousePosEvent(300.0f, 500.0f);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  ImGui::NewFrame();
  ImGui::EndFrame();  // Trickled move.
  ImGui::NewFrame();
  EXPECT_TRUE(ImGui::IsMouseClicked(ImGuiMouseButton_Left));
  ImGui::EndFrame();  // Trickled press.
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  ImGui::NewFrame();
  ImGui::EndFrame();  // Release.

  // Frame N (0 -> 1): Finger 1 touches down at (60, 50) over the "Action"
  // button. Because TouchScreen moved from (300, 500) -> (60, 50), ImGui's
  // trickle queue processes MousePos and leaves MouseButton(0, true) queued.
  io.AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  io.AddMousePosEvent(60.0f, 50.0f);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  ImGui::NewFrame();
  EXPECT_FALSE(io.MouseDown[ImGuiMouseButton_Left]);
  EXPECT_FALSE(ImGui::IsMouseClicked(ImGuiMouseButton_Left));
  ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(200.0f, 100.0f), ImGuiCond_Always);
  ImGui::Begin("Panel", nullptr, ImGuiWindowFlags_NoTitleBar);
  EXPECT_FALSE(ImGui::Button("Action", ImVec2(120.0f, 40.0f)));
  ImGui::End();
  ImGui::Render();

  // Frame N+1 (1 -> 2): Second finger lands immediately at (340, 550), so
  // midpoint origin is (200, 300). Stripping the unconsumed press prevents any
  // click or double-click and places MousePos at origin on this same frame.
  StripUnconsumedTouchMousePress();
  io.AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  io.AddMousePosEvent(200.0f, 300.0f);
  ImGui::NewFrame();
  EXPECT_FALSE(io.MouseDown[ImGuiMouseButton_Left]);
  EXPECT_FALSE(ImGui::IsMouseClicked(ImGuiMouseButton_Left));
  EXPECT_FALSE(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left));
  EXPECT_FLOAT_EQ(io.MousePos.x, 200.0f);
  EXPECT_FLOAT_EQ(io.MousePos.y, 300.0f);
  ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(200.0f, 100.0f), ImGuiCond_Always);
  ImGui::Begin("Panel", nullptr, ImGuiWindowFlags_NoTitleBar);
  EXPECT_FALSE(ImGui::Button("Action", ImVec2(120.0f, 40.0f)));
  ImGui::End();
  ImGui::Render();
}

TEST_F(ImGuiTouchWidgetsTest, AtomicOffscreenCancelAndHitTestImGuiWindowsRespectPanelsAndDockHole) {
  ImGuiIO& io = ImGui::GetIO();

  auto draw_ui = [](bool* button_clicked, bool open_popup = false) {
    // Full-screen passthrough dockspace (like Studio's main workspace).
    ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos);
    ImGui::SetNextWindowSize(vp->Size);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("Dockspace", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoBringToFrontOnFocus);
    ImGui::PopStyleVar();
    const ImGuiID dock_id = ImGui::GetID("RootDock");
    ImGui::DockSpace(dock_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_PassthruCentralNode);
    ImGui::End();

    // Floating local panel at [20..220, 20..120].
    ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(200.0f, 100.0f), ImGuiCond_Always);
    ImGui::Begin("DisconnectLikePanel", nullptr, ImGuiWindowFlags_NoTitleBar);
    *button_clicked = ImGui::Button("Steal", ImVec2(100.0f, 40.0f));
    if (open_popup) {
      ImGui::OpenPopup("TestPopup");
    }
    if (ImGui::BeginPopup("TestPopup")) {
      ImGui::TextUnformatted("Popup content");
      ImGui::EndPopup();
    }
    ImGui::End();
  };

  bool clicked = false;
  // Warm up layout.
  ImGui::NewFrame();
  draw_ui(&clicked);
  ImGui::Render();

  // Finger 1 presses and holds on "Steal" at (50, 45) across two frames so
  // io.MouseDown[0] is true and "Steal" is ActiveId.
  io.AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  io.AddMousePosEvent(50.0f, 45.0f);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  ImGui::NewFrame();
  draw_ui(&clicked);
  ImGui::Render();
  ImGui::NewFrame();
  ASSERT_TRUE(io.MouseDown[ImGuiMouseButton_Left]);
  draw_ui(&clicked);
  ImGui::Render();
  EXPECT_FALSE(clicked);

  // Frame N+2 (1 -> 2 over the panel): park cursor at (-FLT_MAX, -FLT_MAX) and
  // release left button with trickling disabled for this frame (matching
  // Window::NewFrame).
  io.AddMouseSourceEvent(ImGuiMouseSource_Mouse);
  io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  const bool prev_trickle = io.ConfigInputTrickleEventQueue;
  io.ConfigInputTrickleEventQueue = false;
  ImGui::NewFrame();
  io.ConfigInputTrickleEventQueue = prev_trickle;

  // Even though io.WantCaptureMouse is now false (cursor is off-screen),
  // HitTestImGuiWindows accurately identifies the panel vs passthrough hole,
  // and ignores ImGui's unused "Debug##Default" fallback window at [60..460,
  // 60..460] that NewFrame() transiently activates before EndFrame() hides it!
  EXPECT_FALSE(io.MouseDown[ImGuiMouseButton_Left]);
  EXPECT_FALSE(io.WantCaptureMouse);
  EXPECT_TRUE(HitTestImGuiWindows(ImVec2(80.0f, 60.0f)));  // Inside panel.
  EXPECT_FALSE(
      HitTestImGuiWindows(ImVec2(250.0f, 250.0f)));  // Inside Debug##Default rect, outside panels.
  EXPECT_FALSE(HitTestImGuiWindows(ImVec2(250.0f, 500.0f)));  // Dockspace hole.
  EXPECT_FALSE(HitTestImGuiWindows(ImVec2(std::numeric_limits<float>::quiet_NaN(), 50.0f)));

  draw_ui(&clicked);
  ImGui::Render();
  // Button release happened off-screen, so the click was cancelled cleanly!
  EXPECT_FALSE(clicked);

  // When a popup is open, HitTestImGuiWindows captures everywhere.
  ImGui::NewFrame();
  draw_ui(&clicked, /*open_popup=*/true);
  ImGui::Render();
  ImGui::NewFrame();
  EXPECT_TRUE(HitTestImGuiWindows(ImVec2(250.0f, 500.0f)));
  draw_ui(&clicked);
  ImGui::Render();
}

TEST(ImGuiWidgetsTest, IsChordJustPressedRespectsFocusedShortcutOwnership) {
  InitTestImGuiContext();
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(640.0f, 480.0f);

  bool shortcut_fired = false;
  auto draw_focused_window = [&]() {
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(200.0f, 120.0f), ImGuiCond_Always);
    if (ImGui::Begin("FocusedPanel")) {
      if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_C,
                          ImGuiInputFlags_RouteFocused | ImGuiInputFlags_RouteFromRootWindow)) {
        shortcut_fired = true;
      }
    }
    ImGui::End();
  };

  // Focus the window and register the Ctrl+C shortcut route on frame 1.
  ImGui::NewFrame();
  draw_focused_window();
  ImGui::Render();

  // Unclaimed Space chord is visible to global chord checks.
  io.AddKeyEvent(ImGuiKey_Space, true);
  ImGui::NewFrame();
  EXPECT_TRUE(ImGui_IsChordJustPressed(ImGuiKey_Space));
  draw_focused_window();
  ImGui::Render();
  io.AddKeyEvent(ImGuiKey_Space, false);
  ImGui::NewFrame();
  draw_focused_window();
  ImGui::Render();

  // Claimed Ctrl+C chord is suppressed in ImGui_IsChordJustPressed and fires the Shortcut.
  io.AddKeyEvent(ImGuiMod_Ctrl, true);
  ImGui::NewFrame();
  draw_focused_window();
  ImGui::Render();
  io.AddKeyEvent(ImGuiKey_C, true);
  ImGui::NewFrame();
  EXPECT_FALSE(ImGui_IsChordJustPressed(ImGuiMod_Ctrl | ImGuiKey_C));
  draw_focused_window();
  ImGui::Render();
  EXPECT_TRUE(shortcut_fired);

  ImGui::DestroyContext();
}

ImRect LastItemRect() { return ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax()); }

// ImGui processes movement, press and release on separate frames.
template <typename Draw>
void ClickAt(ImVec2 pos, const Draw& draw) {
  ImGuiIO& io = ImGui::GetIO();
  io.AddMousePosEvent(pos.x, pos.y);
  draw();
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  draw();
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  draw();
}

TEST(ImGuiWidgetsTest, TextDisabledTooltipAndShortcutButton) {
  InitTestImGuiContext();
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(640.0f, 480.0f);

  ImVec2 btn_center;
  ImVec2 disabled_center;
  bool clicked = false;
  auto draw = [&](bool immediate_tooltip) {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(260.0f, 200.0f), ImGuiCond_Always);
    if (ImGui::Begin("HelperPanel")) {
      ImGui_TextDisabled("plain");
      ImGui_TextDisabled("wrapped %s text", /*wrapped=*/true);

      clicked = ImGui_ShortcutButton("Capture", "Capture Scene", "F8", ICON_FA_PHOTO_CAMERA);
      const ImRect button = LastItemRect();
      btn_center = button.GetCenter();
      EXPECT_FLOAT_EQ(button.GetHeight(), ImGui::GetFrameHeight());

      // Empty icon/shortcut and narrow width should also render cleanly.
      ImGui_ShortcutButton("Plain", "Plain");

      ImGui::BeginDisabled(true);
      ImGui::Button("Disabled");
      disabled_center = LastItemRect().GetCenter();
      ImGui::EndDisabled();
      ImGui_SetItemTooltip("Disabled hint", immediate_tooltip);
    }
    ImGui::End();
    ImGui::Render();
  };

  // Frame 1 populates button rectangles.
  draw(/*immediate_tooltip=*/false);
  EXPECT_FALSE(clicked);

  // Clicking the shortcut button reports true on release.
  ClickAt(btn_center, [&] { draw(/*immediate_tooltip=*/false); });
  EXPECT_TRUE(clicked);

  // Within three frames (less than ImGui's tooltip hover delay) the disabled item shows a
  // tooltip only when immediate is true.
  // Run multiple frames so ImGui finishes the initial AlwaysAutoResize measure frame.
  io.AddMousePosEvent(disabled_center.x, disabled_center.y);
  for (int i = 0; i < 3; ++i) {
    draw(/*immediate_tooltip=*/false);
  }
  EXPECT_EQ(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "##Tooltip"), -1);
  for (int i = 0; i < 3; ++i) {
    draw(/*immediate_tooltip=*/true);
  }
  EXPECT_GE(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "##Tooltip"), 0);

  // Advancing past the hover delay shows the delayed tooltip on the disabled item even
  // without AllowWhenDisabled in the style's mouse-tooltip flags.
  ImGui::GetStyle().HoverFlagsForTooltipMouse &= ~ImGuiHoveredFlags_AllowWhenDisabled;
  io.AddMousePosEvent(0.0f, 0.0f);
  draw(/*immediate_tooltip=*/false);
  io.AddMousePosEvent(disabled_center.x, disabled_center.y);
  io.DeltaTime = 0.2f;
  for (int i = 0; i < 4; ++i) {
    draw(/*immediate_tooltip=*/false);
  }
  EXPECT_GE(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "##Tooltip"), 0);

  ImGui::DestroyContext();
}

TEST(ImGuiWidgetsTest, SegmentedRadiosSelectOnClickAndSkipDisabledSegments) {
  InitTestImGuiContext();
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(640.0f, 480.0f);

  const std::vector<RadioSegment> text_segments = {
      {.label = "Android", .tooltip = "Use Android"},
      {.label = "Web"},
      {.label = "iOS", .disabled_tooltip = "No iOS build", .enabled = false},
  };
  const std::vector<RadioSegment> icon_segments(3);
  const ImVec2 icon_size(28.0f, 24.0f);
  int text_selected = 1;
  int icon_selected = 2;
  bool text_changed = false;
  bool icon_changed = false;
  float frame_height = 0.0f;
  ImRect text_rect;
  ImRect icon_row;
  std::vector<ImRect> icon_rects(icon_segments.size());
  auto draw = [&]() {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(400.0f, 200.0f), ImGuiCond_Always);
    if (ImGui::Begin("RadioPanel")) {
      frame_height = ImGui::GetFrameHeight();
      text_changed = ImGui_SegmentedRadio("##os", text_segments, &text_selected);
      text_rect = LastItemRect();
      icon_changed = ImGui_SegmentedIconRadio(
          "##tool", icon_segments, &icon_selected, icon_size,
          [&](int index, const ImRect& rect, ImU32, ImU32) { icon_rects[index] = rect; });
      icon_row = LastItemRect();
    }
    ImGui::End();
    ImGui::Render();
  };

  // Each radio is one layout item. Icon segments have the requested size and
  // join edge to edge, so the row is exactly count * width wide.
  draw();
  EXPECT_FLOAT_EQ(text_rect.GetHeight(), frame_height);
  EXPECT_FLOAT_EQ(icon_row.GetWidth(), 3.0f * icon_size.x);
  EXPECT_FLOAT_EQ(icon_row.GetHeight(), icon_size.y);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(icon_rects[i].Min.x, icon_row.Min.x + i * icon_size.x);
    EXPECT_FLOAT_EQ(icon_rects[i].GetWidth(), icon_size.x);
    EXPECT_FLOAT_EQ(icon_rects[i].GetHeight(), icon_size.y);
  }

  // Clicking an enabled segment selects it and reports the change once.
  ClickAt(icon_rects[0].GetCenter(), draw);
  EXPECT_TRUE(icon_changed);
  EXPECT_EQ(icon_selected, 0);
  EXPECT_FALSE(text_changed);
  draw();
  EXPECT_FALSE(icon_changed);

  const float text_y = text_rect.GetCenter().y;
  ClickAt(ImVec2(text_rect.Min.x + 4.0f, text_y), draw);
  EXPECT_TRUE(text_changed);
  EXPECT_EQ(text_selected, 0);

  // Clicking the disabled last segment changes nothing, and its tooltip shows
  // within a few frames, sooner than ImGui's hover delay.
  ClickAt(ImVec2(text_rect.Max.x - 4.0f, text_y), draw);
  EXPECT_FALSE(text_changed);
  EXPECT_EQ(text_selected, 0);
  for (int i = 0; i < 3; ++i) {
    draw();
  }
  EXPECT_GE(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "##Tooltip"), 0);

  ImGui::DestroyContext();
}

TEST(ImGuiWidgetsTest, TitleBarIconButtonClicksInFloatingAndDockedWindows) {
  InitTestImGuiContext(/*enable_docking=*/true);
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(640.0f, 480.0f);
  ImGui::GetStyle().WindowMenuButtonPosition = ImGuiDir_None;
  ImGui::GetStyle().DockingNodeHasCloseButton = false;

  // Floating window with a close button: icon button sits left of the 'x'.
  bool open = true;
  bool clicked = false;
  ImVec2 float_btn;
  auto draw_floating = [&]() {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(40.0f, 40.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(240.0f, 120.0f), ImGuiCond_Always);
    if (ImGui::Begin("FloatWin", &open)) {
      clicked = ImGui_TitleBarIconButton("###Help", ICON_FA_QUESTION_CIRCLE, false, "Help");
      const ImGuiStyle& s = ImGui::GetStyle();
      const float fsz = ImGui::GetFontSize();
      const float rx =
          40.0f + 240.0f - s.WindowBorderSize - s.FramePadding.x - (fsz + s.ItemInnerSpacing.x);
      float_btn = ImVec2(rx - fsz * 0.5f, 40.0f + s.FramePadding.y + fsz * 0.5f);
    }
    ImGui::End();
    ImGui::Render();
  };
  draw_floating();
  ClickAt(float_btn, draw_floating);
  EXPECT_TRUE(clicked);
  EXPECT_TRUE(open);

  // A floating window too narrow for its collapse button, title, and icon hides the button.
  // A long hidden ID suffix after ### does not count toward the visible title width.
  ImGui::NewFrame();
  ImGui::SetNextWindowPos(ImVec2(40.0f, 200.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(120.0f, 80.0f), ImGuiCond_Always);
  if (ImGui::Begin("Very Long Floating Title###Narrow", &open)) {
    const int vtx_before = ImGui::GetWindowDrawList()->VtxBuffer.Size;
    EXPECT_FALSE(ImGui_TitleBarIconButton("###Help", ICON_FA_QUESTION_CIRCLE));
    EXPECT_EQ(ImGui::GetWindowDrawList()->VtxBuffer.Size, vtx_before);
  }
  ImGui::End();
  ImGui::SetNextWindowPos(ImVec2(200.0f, 200.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(200.0f, 80.0f), ImGuiCond_Always);
  if (ImGui::Begin("Hi###VeryLongHiddenIdentifierThatShouldNotCount", &open)) {
    const int vtx_before = ImGui::GetWindowDrawList()->VtxBuffer.Size;
    ImGui_TitleBarIconButton("###Help", ICON_FA_QUESTION_CIRCLE);
    EXPECT_GT(ImGui::GetWindowDrawList()->VtxBuffer.Size, vtx_before);
  }
  ImGui::End();
  ImGui::Render();

  // Docked window with a visible tab bar: icon button sits at the tab bar's right edge.
  clicked = false;
  ImVec2 dock_btn;
  auto draw_docked = [&]() {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(400.0f, 200.0f), ImGuiCond_Always);
    ImGui::Begin("Host", nullptr, ImGuiWindowFlags_NoTitleBar);
    const ImGuiID dock_id = ImGui::GetID("TestDock");
    ImGui::DockSpace(dock_id, ImVec2(0.0f, 0.0f));
    ImGui::End();

    ImGui::SetNextWindowDockID(dock_id, ImGuiCond_Always);
    if (ImGui::Begin("DockedWin", &open)) {
      clicked = ImGui_TitleBarIconButton("###Help", ICON_FA_QUESTION_CIRCLE, true, "Help");
      const ImGuiStyle& s = ImGui::GetStyle();
      const float fsz = ImGui::GetFontSize();
      const ImVec2 wp = ImGui::GetWindowPos();
      const ImVec2 ws = ImGui::GetWindowSize();
      dock_btn = ImVec2(wp.x + ws.x - s.WindowBorderSize - s.FramePadding.x - fsz * 0.5f,
                        wp.y + s.FramePadding.y + fsz * 0.5f);
    }
    ImGui::End();
    ImGui::Render();
  };
  draw_docked();
  draw_docked();
  ClickAt(dock_btn, draw_docked);
  EXPECT_TRUE(clicked);
  EXPECT_TRUE(open);

  // Hovering past the tooltip delay on a docked title-bar button opens its
  // tooltip without unbalancing the host window's clip-rect stack.
  io.DeltaTime = 0.2f;
  io.AddMousePosEvent(dock_btn.x, dock_btn.y);
  for (int i = 0; i < 4; ++i) {
    draw_docked();
  }
  EXPECT_GE(FindDrawListIndexByOwnerPrefix(ImGui::GetDrawData(), "##Tooltip"), 0);

  // With the window menu button on the right, the docked icon button shifts left.
  const ImGuiStyle& s = ImGui::GetStyle();
  const float step = ImGui::GetFontSize() + s.ItemInnerSpacing.x;
  ImGui::GetStyle().WindowMenuButtonPosition = ImGuiDir_Right;
  draw_docked();
  draw_docked();
  ClickAt(ImVec2(dock_btn.x - step, dock_btn.y), draw_docked);
  EXPECT_TRUE(clicked);

  // ShortcutButton and SegmentedRadio return early without drawing when SkipItems is set.
  ImGui::NewFrame();
  if (ImGui::Begin("SkipWin")) {
    ImGuiWindow* win = ImGui::GetCurrentWindow();
    const int vtx_before = win->DrawList->VtxBuffer.Size;
    win->SkipItems = true;
    int selected = 0;
    const std::vector<RadioSegment> segs = {{.label = "A"}, {.label = "B"}};
    EXPECT_FALSE(ImGui_ShortcutButton("SkipBtn", "Skip", "F8"));
    EXPECT_FALSE(ImGui_SegmentedRadio("##skip", segs, &selected));
    EXPECT_EQ(win->DrawList->VtxBuffer.Size, vtx_before);
    win->SkipItems = false;
  }
  ImGui::End();
  ImGui::Render();

  ImGui::DestroyContext();
}

}  // namespace
}  // namespace mujoco::studio
