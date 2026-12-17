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

#include "web_client_local_ui.h"

#include <string>
#include <string_view>

#include <gtest/gtest.h>
#include <imgui.h>
#include <imgui_internal.h>
#include "studio/ux/fonts.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/theme.h"
#include "role_transitions.h"
#include "web_client_session.h"

namespace mujoco::studio {
namespace {

class NoopActions : public SessionActions {
 public:
  void RequestControl() override {}
  void LeaveQueue() override {}
  void ReleaseControl() override {}
  void StealControl() override {}
  void SetCameraMode(int mode) override {}
  void SetFpsCap(int fps_cap) override {}
};

class LocalUiLayoutTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ctx_ = ImGui::CreateContext();
    ImGui::SetCurrentContext(ctx_);
    AddStudioFonts([](std::string_view file) {
      return LoadFontAsset("third_party/mujoco/studio/data", file);
    });
    ImGuiIO& io = ImGui::GetIO();
    unsigned char* pixels = nullptr;
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    io.Fonts->SetTexID(static_cast<ImTextureID>(1));
  }

  void TearDown() override {
    ImGui::DestroyContext(ctx_);
    ctx_ = nullptr;
  }

  void ExpectRoleBarFitsOnFirstFrame(float viewport_w,
                                     const SessionView& view) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(viewport_w, 780.0f);
    ImGui::NewFrame();

    RoleWindow role_window;  // Cold instance: tests Frame 1 analytic placement.
    NoopActions actions;
    GuiTheme theme = GuiTheme::kDark;
    role_window.Draw(view, actions, &theme);

    const ImVec4 status_bar_window = role_window.StatusBarWindow();
    const bool split_controller_bar = status_bar_window.z > 0.0f;
    if (view.role != SessionRole::kControlling || view.is_downloading ||
        viewport_w < 560.0f) {
      EXPECT_FALSE(split_controller_bar);
    }
    if (view.role == SessionRole::kControlling && !view.is_downloading &&
        viewport_w >= 1000.0f) {
      EXPECT_TRUE(split_controller_bar);
      EXPECT_GT(status_bar_window.z, 200.0f);
    }

    if (split_controller_bar) {
      ImGuiWindow* bg = ImGui::FindWindowByName("##RoleBarBg");
      ImGuiWindow* left = ImGui::FindWindowByName("##RoleBarLeft");
      ImGuiWindow* right = ImGui::FindWindowByName("##RoleBarRight");
      ASSERT_NE(bg, nullptr);
      ASSERT_NE(left, nullptr);
      ASSERT_NE(right, nullptr);
      EXPECT_TRUE(bg->Active);
      EXPECT_TRUE(left->Active);
      EXPECT_TRUE(right->Active);
      EXPECT_FLOAT_EQ(bg->Size.x, viewport_w);
      EXPECT_NE(bg->Flags & ImGuiWindowFlags_NoInputs, 0);
      EXPECT_LE(left->DC.IdealMaxPos.x, left->Pos.x + left->Size.x + 0.5f)
          << "Left cluster overflow at viewport_w=" << viewport_w;
      EXPECT_LE(right->DC.IdealMaxPos.x, right->Pos.x + right->Size.x + 0.5f)
          << "Right cluster overflow at viewport_w=" << viewport_w;
      EXPECT_LE(left->Pos.x + left->Size.x, right->Pos.x + 0.5f);
      EXPECT_FLOAT_EQ(status_bar_window.w, role_window.BarHeight());
      EXPECT_GE(status_bar_window.x, left->Pos.x + left->Size.x - 0.5f);
      EXPECT_LE(status_bar_window.x + status_bar_window.z, right->Pos.x + 0.5f);
    } else {
      ImGuiWindow* bar = ImGui::FindWindowByName("##RoleBar");
      ASSERT_NE(bar, nullptr);
      EXPECT_TRUE(bar->Active);
      EXPECT_FLOAT_EQ(bar->Size.x, viewport_w);
      const float max_allowed_x =
          bar->Pos.x + bar->Size.x - bar->WindowPadding.x + 0.5f;
      EXPECT_LE(bar->DC.IdealMaxPos.x, max_allowed_x)
          << "Overflow at viewport_w=" << viewport_w
          << " role=" << static_cast<int>(view.role)
          << " downloading=" << view.is_downloading
          << " retry=" << view.retry_count;
      EXPECT_FLOAT_EQ(status_bar_window.z, 0.0f);
    }
    ImGui::Render();
  }

  ImGuiContext* ctx_ = nullptr;
};

TEST_F(LocalUiLayoutTest,
       RoleBarFitsNarrowPortraitPhonesOnFirstFrameWithoutClipping) {
  for (float width : {350.0f, 360.0f, 375.0f, 390.0f, 1280.0f}) {
    // Claiming (connecting).
    SessionView claiming{};
    claiming.is_downloading = false;
    claiming.role = SessionRole::kClaiming;
    ExpectRoleBarFitsOnFirstFrame(width, claiming);

    // Spectating across built-in and model camera modes (unqueued & queued,
    // fresh & stalled), including long model camera names on narrow phones.
    const std::string model_cameras[] = {
        "wrist_cam_left", "bimanual_vx300s/very_long_wrist_camera"};
    const int cam_modes[] = {kSpecCamTumble, kSpecCamWasd, kSpecCamFollow,
                             kSpecCamModelBase, kSpecCamModelBase + 1};
    for (int cam_mode : cam_modes) {
      for (int queue_pos : {0, 2}) {
        for (double staleness : {0.02, 5.0}) {
          SessionView spectating{};
          spectating.is_downloading = false;
          spectating.role = SessionRole::kSpectating;
          spectating.camera_mode = cam_mode;
          spectating.model_cameras = model_cameras;
          spectating.queue_pos = queue_pos;
          spectating.queue_len = queue_pos > 0 ? 3 : 0;
          spectating.seconds_since_last_payload = staleness;
          ExpectRoleBarFitsOnFirstFrame(width, spectating);
        }
      }
    }

    // Out-of-range camera_mode clamps safely when no model cameras exist.
    {
      SessionView spectating{};
      spectating.is_downloading = false;
      spectating.role = SessionRole::kSpectating;
      spectating.camera_mode = kSpecCamModelBase + 5;
      ExpectRoleBarFitsOnFirstFrame(width, spectating);
    }

    // Controlling (idle queue & active queue, fresh & stalled, 0 & 16 limit).
    for (int max_spectators : {0, 16}) {
      for (int queue_len : {0, 5}) {
        for (double staleness : {0.02, 5.0}) {
          SessionView controlling{};
          controlling.is_downloading = false;
          controlling.role = SessionRole::kControlling;
          controlling.viewers = max_spectators > 0 ? 4 : 1;
          controlling.max_spectators = max_spectators;
          controlling.queue_len = queue_len;
          controlling.seconds_since_last_payload = staleness;
          ExpectRoleBarFitsOnFirstFrame(width, controlling);
        }
      }
    }

    // Downloading (normal & chunk retry).
    for (int retry : {0, 3}) {
      SessionView downloading{};
      downloading.is_downloading = true;
      downloading.bytes_downloaded = 5 * 1024 * 1024;
      downloading.total_bytes = 12 * 1024 * 1024;
      downloading.retry_count = retry;
      ExpectRoleBarFitsOnFirstFrame(width, downloading);
    }
  }
}

TEST_F(LocalUiLayoutTest, ControllerBarFallsBackWithoutOverlapAtMediumWidths) {
  for (float width : {560.0f, 580.0f, 600.0f, 640.0f, 680.0f, 720.0f, 800.0f}) {
    for (int queue_len : {0, 5}) {
      for (double staleness : {0.02, 5.0}) {
        SessionView controlling{};
        controlling.is_downloading = false;
        controlling.role = SessionRole::kControlling;
        controlling.viewers = 4;
        controlling.max_spectators = 16;
        controlling.queue_len = queue_len;
        controlling.seconds_since_last_payload = staleness;
        ExpectRoleBarFitsOnFirstFrame(width, controlling);
      }
    }
  }
}

TEST_F(LocalUiLayoutTest,
       DisconnectNoticeWrapsWithinNarrowPhoneViewportAndHitTestsCleanly) {
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(360.0f, 780.0f);

  // 1. Server silence notice on Frame 1.
  {
    ImGui::NewFrame();
    DisconnectNotice notice;
    notice.Draw(/*server_close_code=*/0, /*server_close_reason=*/"",
                /*seconds_since_last_payload=*/5.0, /*is_downloading=*/false,
                /*bottom_inset=*/32.0f);
    ImGuiWindow* win = ImGui::FindWindowByName("##disconnected");
    ASSERT_NE(win, nullptr);
    EXPECT_LE(win->Size.x, 360.0f - 24.0f + 0.5f);
    EXPECT_GE(win->Pos.x, 11.5f);
    EXPECT_LE(win->Pos.x + win->Size.x, 360.0f - 11.5f);
    ImGui::Render();
    ImGui::NewFrame();
    EXPECT_TRUE(HitTestImGuiWindows(ImVec2(180.0f, 374.0f)));
    ImGui::EndFrame();
  }

  // 2. Viewer error notice with an overlong unbroken traceback token.
  {
    const std::string long_reason(120, 'X');
    ImGui::NewFrame();
    DisconnectNotice notice;
    notice.Draw(kWsCloseViewerError, long_reason.c_str(),
                /*seconds_since_last_payload=*/0.1, /*is_downloading=*/false,
                /*bottom_inset=*/32.0f);
    ImGuiWindow* win = ImGui::FindWindowByName("##disconnected_by_server");
    ASSERT_NE(win, nullptr);
    EXPECT_LE(win->Size.x, 360.0f - 24.0f + 0.5f);
    ImGui::Render();
  }
}

TEST_F(LocalUiLayoutTest,
       ControllerMiddleOpeningLeavesMouseUncapturedForRemoteStatusBar) {
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(1280.0f, 720.0f);
  RoleWindow role_window;
  NoopActions actions;
  GuiTheme theme = GuiTheme::kDark;
  SessionView view{};
  view.is_downloading = false;
  view.role = SessionRole::kControlling;
  view.viewers = 2;
  view.max_spectators = 8;

  // Frame 1 establishes the left/right cluster windows and status_bar_window.
  ImGui::NewFrame();
  role_window.Draw(view, actions, &theme);
  ImGui::Render();

  const ImVec4 status_bar_window = role_window.StatusBarWindow();
  ASSERT_GT(status_bar_window.z, 200.0f);

  // Hovering inside status_bar_window leaves WantCaptureMouse false so /ui
  // forwards mouse input straight to headless Dear ImGui's StatusBar window.
  io.AddMousePosEvent(status_bar_window.x + status_bar_window.z * 0.5f,
                      status_bar_window.y + status_bar_window.w * 0.5f);
  ImGui::NewFrame();
  EXPECT_FALSE(io.WantCaptureMouse);
  role_window.Draw(view, actions, &theme);
  ImGui::Render();

  // Hovering the left or right local cluster captures the mouse locally.
  io.AddMousePosEvent(20.0f, status_bar_window.y + status_bar_window.w * 0.5f);
  ImGui::NewFrame();
  EXPECT_TRUE(io.WantCaptureMouse);
  role_window.Draw(view, actions, &theme);
  ImGui::Render();

  io.AddMousePosEvent(1260.0f,
                      status_bar_window.y + status_bar_window.w * 0.5f);
  ImGui::NewFrame();
  EXPECT_TRUE(io.WantCaptureMouse);
  role_window.Draw(view, actions, &theme);
  ImGui::Render();
}

}  // namespace
}  // namespace mujoco::studio
