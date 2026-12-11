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

#include "testing/base/public/gunit.h"
#include <imgui.h>
#include <imgui_internal.h>

namespace mujoco::studio {
namespace {

class StatusBarTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ctx_ = ImGui::CreateContext();
    ImGui::SetCurrentContext(ctx_);
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1280.0f, 720.0f);
    io.IniFilename = nullptr;
    unsigned char* pixels = nullptr;
    int w = 0;
    int h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    io.Fonts->SetTexID(static_cast<ImTextureID>(1));
  }

  void TearDown() override {
    ImGui::DestroyContext(ctx_);
    ctx_ = nullptr;
  }

  ImGuiContext* ctx_ = nullptr;
};

TEST_F(StatusBarTest, NativeStatusBarDrawsTextAndClicksButton) {
  auto draw_bar = [](const char* console_label, ImRect* out_button_rect) {
    ImGui::NewFrame();
    EXPECT_TRUE(BeginStatusBarWindow());
    ImGui::TextUnformatted("Ready");
    StatusBarSeparator();
    ImGui::TextUnformatted("Warn");
    EndStatusBarWindow();

    bool clicked = false;
    EXPECT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kRight));
    clicked = ImGui::Button(console_label);
    if (out_button_rect != nullptr) {
      *out_button_rect = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    }
    EndStatusBarWindow();
    ImGui::Render();
    return clicked;
  };

  // Frame 1 measures the right section width; Frame 2 settles button_rect.
  ImRect button_rect;
  EXPECT_FALSE(draw_bar("Logs: 0###ConsoleStatus", nullptr));
  EXPECT_FALSE(draw_bar("Logs: 0###ConsoleStatus", &button_rect));

  ImGuiWindow* win = ImGui::FindWindowByName("StatusBar");
  ASSERT_NE(win, nullptr);
  EXPECT_FLOAT_EQ(win->Size.x, 1280.0f);
  EXPECT_FLOAT_EQ(win->Size.y, StatusBarHeight());
  EXPECT_FLOAT_EQ(StatusBarHeight(), kStatusBarHeight);
  EXPECT_GT(button_rect.Min.x, 1000.0f);
  EXPECT_LE(button_rect.Max.x, 1280.0f);

  // Frame 3: press mouse inside button_rect.
  ImGuiIO& io = ImGui::GetIO();
  const ImVec2 center = button_rect.GetCenter();
  io.AddMousePosEvent(center.x, center.y);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  EXPECT_FALSE(draw_bar("Logs: 1###ConsoleStatus", nullptr));

  // Frame 4: release mouse on the live-updated label (same ### ID).
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  EXPECT_TRUE(draw_bar("Logs: 2###ConsoleStatus", nullptr));
}

TEST_F(StatusBarTest, EmbeddedWindowPositionsTransparentBorderlessWindow) {
  const ImVec4 status_bar_window(360.0f, 688.0f, 740.0f, 32.0f);
  ImGui::NewFrame();
  ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kLeft, &status_bar_window));
  ImGui::TextUnformatted("Ready");
  EndStatusBarWindow();
  ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kRight, &status_bar_window));
  ImGui::Button("Console");
  EndStatusBarWindow();
  ImGui::Render();

  ImGuiWindow* win = ImGui::FindWindowByName("StatusBar");
  ASSERT_NE(win, nullptr);
  EXPECT_FLOAT_EQ(win->Pos.x, 360.0f);
  EXPECT_FLOAT_EQ(win->Pos.y, 689.0f);  // Inset by 1px top border.
  EXPECT_FLOAT_EQ(win->Size.x, 740.0f);
  EXPECT_FLOAT_EQ(win->Size.y, 30.0f);  // Inset by 1px top + 1px bottom border.
  EXPECT_NE(win->Flags & ImGuiWindowFlags_NoBackground, 0);
}

TEST_F(StatusBarTest, CollapsedEmbeddedRectReturnsFalseWithoutOpeningWindow) {
  const ImVec4 zero_width(360.0f, 688.0f, 0.0f, 32.0f);
  const ImVec4 zero_height(360.0f, 688.0f, 740.0f, 0.0f);
  ImGui::NewFrame();
  EXPECT_FALSE(BeginStatusBarWindow(StatusBarAlignment::kLeft, &zero_width));
  EXPECT_FALSE(BeginStatusBarWindow(StatusBarAlignment::kRight, &zero_height));
  ImGui::Render();

  EXPECT_EQ(ImGui::FindWindowByName("StatusBar"), nullptr);
}

TEST_F(StatusBarTest, MultipleSectionsAppendHorizontallyAndClipLeft) {
  ImRect left1, left2, right1, right2;
  float left_clip_max_x = 0.0f;

  auto draw_frame = [&]() {
    ImGui::NewFrame();
    ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kLeft));
    ImGui::TextUnformatted("Left A");
    left1 = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    left_clip_max_x = ImGui::GetWindowDrawList()->GetClipRectMax().x;
    EndStatusBarWindow();

    ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kRight));
    ImGui::Button("Right A");
    right1 = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    EndStatusBarWindow();

    // Interleaved second left and second right sections continue on the same
    // row after their respective earlier sections.
    ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kLeft));
    ImGui::TextUnformatted("Left B");
    left2 = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    EndStatusBarWindow();

    ASSERT_TRUE(BeginStatusBarWindow(StatusBarAlignment::kRight));
    ImGui::Button("Right B");
    right2 = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    EndStatusBarWindow();
    ImGui::Render();
  };

  draw_frame();
  draw_frame();

  EXPECT_GT(left2.Min.x, left1.Max.x);
  EXPECT_FLOAT_EQ(left2.Min.y, left1.Min.y);
  EXPECT_GT(right2.Min.x, right1.Max.x);
  EXPECT_FLOAT_EQ(right2.Min.y, right1.Min.y);
  EXPECT_GT(right1.Min.x, left2.Max.x);
  EXPECT_NEAR(right2.Max.x, 1280.0f - 8.0f, 1.0f);
  EXPECT_LE(left_clip_max_x, right1.Min.x);
}

}  // namespace
}  // namespace mujoco::studio
