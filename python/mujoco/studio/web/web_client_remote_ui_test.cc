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

#include "web_client_remote_ui.h"

#include <cfloat>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "absl/log/check.h"
#include <imgui.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/ux/gui.h"
#include "state_payload.h"
#include "ui_codec.h"
#include "web_client_websocket.h"

namespace mujoco::studio {
namespace {

using ReadyState = WebSocket::ReadyState;
using TextureId = RemoteUi::TextureId;

class FakeWebSocket : public WebSocket {
 public:
  ReadyState GetReadyState() const override { return state; }
  int CloseCode() const override { return close_code; }
  bool SendBinary(BytesView data) override {
    if (state != ReadyState::kOpen) return false;
    sent.emplace_back(data.begin(), data.end());
    return true;
  }
  bool SendText(const char* text) override {
    if (state != ReadyState::kOpen) return false;
    sent_text.emplace_back(text);
    return true;
  }
  std::vector<Frame> TakeFrames() override {
    std::vector<Frame> frames;
    frames.swap(received_frames);
    return frames;
  }

  void PushBinary(Bytes data) {
    Frame frame;
    frame.binary = std::move(data);
    received_frames.push_back(std::move(frame));
  }

  void PushText(std::string text) {
    Frame frame;
    frame.is_text = true;
    frame.text = std::move(text);
    received_frames.push_back(std::move(frame));
  }

  std::vector<Bytes> sent;             // Binary messages, oldest first.
  std::vector<std::string> sent_text;  // Text messages, oldest first.
  std::vector<Frame> received_frames;  // Taken by TakeFrames, arrival order.
  ReadyState state = ReadyState::kOpen;
  int close_code = 0;
};

template <typename T>
T CommandIn(netui::BytesView message) {
  T command;
  CHECK_EQ(message.size(), sizeof(command));
  std::memcpy(&command, message.data(), sizeof(command));
  return command;
}

class FakeCallbacks : public RemoteUi::Callbacks {
 public:
  struct UploadedTexture {
    std::vector<uint8_t> rgba;
    uint32_t width = 0;
    uint32_t height = 0;
    bool destroyed = false;
  };

  uintptr_t UploadTexture(uintptr_t current, const std::byte* rgba,
                          uint32_t width, uint32_t height) override {
    upload_calls++;
    if (rgba == nullptr) {
      if (current != 0) {
        textures[current].destroyed = true;
        textures[current].rgba.clear();
      }
      return 0;
    }
    uintptr_t handle = current != 0 ? current : next_handle++;
    UploadedTexture& tex = textures[handle];
    tex.width = width;
    tex.height = height;
    tex.destroyed = false;
    const auto* bytes = reinterpret_cast<const uint8_t*>(rgba);
    tex.rgba.assign(bytes, bytes + static_cast<size_t>(width) * height * 4);
    return handle;
  }

  bool GpuReady() override { return gpu_ready; }
  void OnTheme(std::string_view server_theme) override {
    received_themes.emplace_back(server_theme);
  }
  void OnScreenshotRequest(uint32_t request_id, bool include_ui) override {
    screenshot_requests.emplace_back(request_id, include_ui);
  }

  std::unordered_map<uintptr_t, UploadedTexture> textures;
  std::vector<std::string> received_themes;
  std::vector<std::pair<uint32_t, bool>> screenshot_requests;
  uintptr_t next_handle = 100;
  int upload_calls = 0;
  bool gpu_ready = true;
};

class RemoteUiTest : public ::testing::Test {
 protected:
  RemoteUiTest() : context_(ImGui::CreateContext()), remote_ui_(callbacks_) {
    ImGui::SetCurrentContext(context_);
    ImGuiIO& io = ImGui::GetIO();
    unsigned char* font_pixels = nullptr;
    int font_w = 0, font_h = 0;
    io.Fonts->GetTexDataAsAlpha8(&font_pixels, &font_w, &font_h);
    io.Fonts->SetTexID(static_cast<ImTextureID>(1));
    remote_ui_.SetScreenArea(1920.0f, 1080.0f);
  }

  ~RemoteUiTest() override {
    remote_ui_.Shutdown();
    ImGui::DestroyContext(context_);
  }

  FakeWebSocket* ConnectFakeSocket() {
    auto socket = std::make_unique<FakeWebSocket>();
    FakeWebSocket* fake = socket.get();
    remote_ui_.Connect(std::move(socket));
    return fake;
  }

  static netui::Bytes MakeTextureMsg(TextureId tex_id,
                                     netui::Texture::Action action,
                                     netui::Texture::Format format,
                                     uint16_t width, uint16_t height,
                                     const std::vector<uint8_t>& pixels,
                                     uint16_t offset_x = 0,
                                     uint16_t offset_y = 0) {
    netui::Bytes msg(sizeof(netui::Texture) + pixels.size());
    netui::Texture hdr;
    hdr.header.size = static_cast<uint32_t>(msg.size());
    hdr.tex_id = tex_id;
    hdr.action = action;
    hdr.format = format;
    hdr.x = offset_x;
    hdr.y = offset_y;
    hdr.width = width;
    hdr.height = height;
    std::memcpy(msg.data(), &hdr, sizeof(hdr));
    if (!pixels.empty()) {
      std::memcpy(msg.data() + sizeof(hdr), pixels.data(), pixels.size());
    }
    return msg;
  }

  static netui::SerializedFrame RenderSerializedFrame(
      const char* text, TextureId tex_id = 1, bool second_window = false) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(640, 480);
    unsigned char* font_pixels = nullptr;
    int font_w = 0, font_h = 0;
    io.Fonts->GetTexDataAsAlpha8(&font_pixels, &font_w, &font_h);
    io.Fonts->SetTexID(static_cast<ImTextureID>(tex_id));

    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(10, 10));
    ImGui::SetNextWindowSize(ImVec2(250, 150));
    ImGui::Begin("Window1");
    ImGui::TextUnformatted(text);
    ImGui::Button("Action");
    ImGui::End();

    if (second_window) {
      ImGui::SetNextWindowPos(ImVec2(300, 10));
      ImGui::SetNextWindowSize(ImVec2(250, 150));
      ImGui::Begin("Window2");
      ImGui::TextUnformatted("Second window");
      ImGui::End();
    }

    ImGui::Render();
    netui::SerializedFrame serialized;
    netui::SerializeDrawData(ImGui::GetDrawData(), ImGuiMouseCursor_Arrow,
                             &serialized);
    CHECK(!serialized.lists.empty());
    return serialized;
  }

  void RegisterDummyTexture(TextureId tex_id) {
    std::vector<uint8_t> pixels(4 * 4 * 4, 255);
    remote_ui_.ProcessTextureMessage(
        MakeTextureMsg(tex_id, netui::Texture::Action::kCreate,
                       netui::Texture::Format::kRgba8, 4, 4, pixels));
  }

  ImGuiContext* context_ = nullptr;
  FakeCallbacks callbacks_;
  RemoteUi remote_ui_;
};

TEST_F(RemoteUiTest, CreatesUpdatesAndDestroysRgba8Texture) {
  std::vector<uint8_t> initial_pixels(4 * 4 * 4);
  for (size_t i = 0; i < 16; ++i) {
    initial_pixels[i * 4 + 0] = 10;
    initial_pixels[i * 4 + 1] = 20;
    initial_pixels[i * 4 + 2] = 30;
    initial_pixels[i * 4 + 3] = 255;
  }
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(42, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 4, 4, initial_pixels));

  ASSERT_EQ(callbacks_.upload_calls, 1);
  ASSERT_TRUE(callbacks_.textures.count(100));
  EXPECT_EQ(callbacks_.textures[100].width, 4u);
  EXPECT_EQ(callbacks_.textures[100].height, 4u);
  EXPECT_EQ(callbacks_.textures[100].rgba, initial_pixels);

  // Patch a 2x2 sub-region at offset (1, 2).
  std::vector<uint8_t> patch_pixels(2 * 2 * 4);
  for (size_t i = 0; i < 4; ++i) {
    patch_pixels[i * 4 + 0] = 200;
    patch_pixels[i * 4 + 1] = 100;
    patch_pixels[i * 4 + 2] = 50;
    patch_pixels[i * 4 + 3] = 128;
  }
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(42, netui::Texture::Action::kUpdate,
                     netui::Texture::Format::kRgba8, 2, 2, patch_pixels,
                     /*offset_x=*/1, /*offset_y=*/2));

  ASSERT_EQ(callbacks_.upload_calls, 2);
  const auto& updated = callbacks_.textures[100].rgba;
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      const size_t idx = (y * 4 + x) * 4;
      const bool in_patch = (x >= 1 && x < 3 && y >= 2 && y < 4);
      EXPECT_EQ(updated[idx + 0], in_patch ? 200 : 10);
      EXPECT_EQ(updated[idx + 1], in_patch ? 100 : 20);
      EXPECT_EQ(updated[idx + 2], in_patch ? 50 : 30);
      EXPECT_EQ(updated[idx + 3], in_patch ? 128 : 255);
    }
  }

  // Destroy the texture.
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(42, netui::Texture::Action::kDestroy,
                     netui::Texture::Format::kRgba8, 0, 0, /*pixels=*/{}));

  EXPECT_EQ(callbacks_.upload_calls, 3);
  EXPECT_TRUE(callbacks_.textures[100].destroyed);
}

TEST_F(RemoteUiTest, ExpandsA8FontTextureToRgba8) {
  std::vector<uint8_t> a8_pixels = {0, 64, 128, 255};
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(7, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kAlpha8, 2, 2, a8_pixels));

  ASSERT_EQ(callbacks_.upload_calls, 1);
  const auto& rgba = callbacks_.textures[100].rgba;
  ASSERT_EQ(rgba.size(), 16u);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(rgba[i * 4 + 0], 255);
    EXPECT_EQ(rgba[i * 4 + 1], 255);
    EXPECT_EQ(rgba[i * 4 + 2], 255);
    EXPECT_EQ(rgba[i * 4 + 3], a8_pixels[i]);
  }
}

TEST_F(RemoteUiTest, DefersTextureUploadUntilGpuReady) {
  callbacks_.gpu_ready = false;
  std::vector<uint8_t> pixels(2 * 2 * 4, 99);
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(11, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 2, 2, pixels));

  EXPECT_EQ(callbacks_.upload_calls, 0);

  // A draw frame arriving before GpuReady() omits draws whose textures are not
  // uploaded yet (never leaving ElemCount=0 / TexID=0 commands in CmdBuffer).
  const netui::SerializedFrame frame =
      RenderSerializedFrame("DeferredFrame", /*tex_id=*/11);
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/1));
  ImDrawData* draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  ASSERT_EQ(draw_data->CmdLists.Size, 1);
  EXPECT_EQ(draw_data->CmdLists[0]->CmdBuffer.Size, 0);

  // Once the GPU becomes ready and UpdateTextures() uploads the deferred
  // texture, the cached draw frame's draw commands are rebuilt with the newly
  // uploaded GPU texture handle without waiting for another network frame.
  callbacks_.gpu_ready = true;
  remote_ui_.UpdateTextures();
  EXPECT_EQ(callbacks_.upload_calls, 1);
  EXPECT_EQ(callbacks_.textures[100].rgba, pixels);
  draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  ASSERT_EQ(draw_data->CmdLists.Size, 1);
  ASSERT_GT(draw_data->CmdLists[0]->CmdBuffer.Size, 0);
  EXPECT_GT(draw_data->CmdLists[0]->CmdBuffer[0].ElemCount, 0u);
  EXPECT_EQ(draw_data->CmdLists[0]->CmdBuffer[0].TexRef._TexID,
            static_cast<ImTextureID>(100));

  // Calling UpdateTextures() again does not re-upload already-uploaded entries.
  remote_ui_.UpdateTextures();
  EXPECT_EQ(callbacks_.upload_calls, 1);
}

TEST_F(RemoteUiTest, RejectsTruncatedPixelsAndOutOfBoundsTexturePatch) {
  std::vector<uint8_t> valid_pixels(4 * 4 * 4, 42);
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(9, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 4, 4, valid_pixels));
  ASSERT_EQ(callbacks_.upload_calls, 1);

  // Truncated pixel buffer: declares 4x4 RGBA8 (64 bytes) but only carries 8.
  std::vector<uint8_t> short_pixels(8, 1);
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(10, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 4, 4, short_pixels));
  EXPECT_EQ(callbacks_.upload_calls, 1);

  // A pixel format this viewer does not know.
  remote_ui_.ProcessTextureMessage(MakeTextureMsg(
      11, netui::Texture::Action::kCreate,
      static_cast<netui::Texture::Format>(99), 4, 4, valid_pixels));
  EXPECT_EQ(callbacks_.upload_calls, 1);

  // Out-of-bounds patch rectangle: 2x2 at offset (3, 3) exceeds 4x4 mirror.
  std::vector<uint8_t> patch_pixels(2 * 2 * 4, 99);
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(9, netui::Texture::Action::kUpdate,
                     netui::Texture::Format::kRgba8, 2, 2, patch_pixels,
                     /*offset_x=*/3, /*offset_y=*/3));
  EXPECT_EQ(callbacks_.upload_calls, 1);
  EXPECT_EQ(callbacks_.textures[100].rgba, valid_pixels);
}

TEST_F(RemoteUiTest, ProcessesUncompressedAndDeltaCompressedDrawFrames) {
  RegisterDummyTexture(/*tex_id=*/1);

  const netui::SerializedFrame frame1 = RenderSerializedFrame("Hello Frame 1");
  const netui::SerializedFrame frame2 = RenderSerializedFrame("Hello Frame 2");
  const netui::Bytes msg1 = netui::EncodeDrawFrame(frame1, /*frame_index=*/1);
  const netui::Bytes msg2 =
      netui::EncodeDrawFrame(frame2, /*frame_index=*/2, &frame1);

  netui::SerializedFrame tmp_prev;
  uint64_t tmp_idx = 0;
  netui::DecodedFrame decoded2;
  bool req = false;
  ASSERT_TRUE(netui::DecodeDrawFrame(netui::EncodeDrawFrame(frame2, 1),
                                     &tmp_prev, &tmp_idx, &decoded2, &req));
  const size_t expected_vtx_count = decoded2.lists[0].verts.size();
  const size_t expected_idx_count = decoded2.lists[0].indices.size();

  remote_ui_.ProcessDrawFrameMessage(msg1);

  ImDrawData* draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  EXPECT_TRUE(draw_data->Valid);
  EXPECT_GT(draw_data->TotalVtxCount, 0);
  ASSERT_EQ(draw_data->CmdLists.Size, 1);
  EXPECT_GT(draw_data->CmdLists[0]->CmdBuffer.Size, 0);
  EXPECT_EQ(draw_data->CmdLists[0]->CmdBuffer[0].TexRef._TexID,
            static_cast<ImTextureID>(100));

  // Delta-compressed frame 2 decompresses against frame 1.
  remote_ui_.ProcessDrawFrameMessage(msg2);
  draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  EXPECT_EQ(static_cast<size_t>(draw_data->TotalVtxCount), expected_vtx_count);
  EXPECT_EQ(static_cast<size_t>(draw_data->TotalIdxCount), expected_idx_count);
}

TEST_F(RemoteUiTest, ProcessesADrawFrameWithoutDraws) {
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(640, 480);
  unsigned char* font_pixels = nullptr;
  int font_w = 0, font_h = 0;
  io.Fonts->GetTexDataAsAlpha8(&font_pixels, &font_w, &font_h);
  io.Fonts->SetTexID(static_cast<ImTextureID>(1));
  ImGui::NewFrame();  // Draws nothing.
  ImGui::Render();

  netui::SerializedFrame empty;
  netui::SerializeDrawData(ImGui::GetDrawData(), ImGuiMouseCursor_Arrow,
                           &empty);
  ASSERT_TRUE(empty.lists.empty());

  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(empty, /*frame_index=*/1));
  ImDrawData* draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  EXPECT_EQ(draw_data->CmdLists.Size, 0);
}

TEST_F(RemoteUiTest,
       BuildsOneDrawListPerWindowClampsClipRectAndSkipsUnmappedTextures) {
  RegisterDummyTexture(/*tex_id=*/1);
  remote_ui_.SetScreenArea(120.0f, 80.0f);

  const netui::SerializedFrame frame =
      RenderSerializedFrame("First", /*tex_id=*/1, /*second_window=*/true);
  ASSERT_GE(frame.lists.size(), 2u);
  const netui::Bytes wire = netui::EncodeDrawFrame(frame, /*frame_index=*/1);

  netui::SerializedFrame tmp_prev;
  uint64_t tmp_idx = 0;
  netui::DecodedFrame expected;
  bool req = false;
  ASSERT_TRUE(
      netui::DecodeDrawFrame(wire, &tmp_prev, &tmp_idx, &expected, &req));

  remote_ui_.ProcessDrawFrameMessage(wire);

  ImDrawData* draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  ASSERT_EQ(static_cast<size_t>(draw_data->CmdLists.Size),
            expected.lists.size());
  ImDrawList* list0 = draw_data->CmdLists[0];
  ImDrawList* list1 = draw_data->CmdLists[1];
  EXPECT_EQ(static_cast<size_t>(list0->VtxBuffer.Size),
            expected.lists[0].verts.size());
  EXPECT_EQ(static_cast<size_t>(list1->VtxBuffer.Size),
            expected.lists[1].verts.size());
  EXPECT_EQ(static_cast<size_t>(list1->IdxBuffer.Size),
            expected.lists[1].indices.size());
  EXPECT_EQ(list1->IdxBuffer[0],
            static_cast<ImDrawIdx>(expected.lists[1].indices[0]));
  for (int i = 0; i < draw_data->CmdLists.Size; ++i) {
    for (const ImDrawCmd& cmd : draw_data->CmdLists[i]->CmdBuffer) {
      EXPECT_EQ(cmd.VtxOffset, 0u);
      EXPECT_LE(cmd.ClipRect.z, 120.0f);
      EXPECT_LE(cmd.ClipRect.w, 80.0f);
    }
  }

  // A draw frame referencing an unmapped texture ID omits the draw command from
  // CmdBuffer (rather than leaving an ImDrawCmd with ElemCount=0 and _TexID=0,
  // which Filament's Renderable::SetMesh treats as "draw the entire index
  // buffer" with ObjectManager::kDecor), and reuses the existing ImDrawList.
  const netui::SerializedFrame unmapped =
      RenderSerializedFrame("Unmapped", /*tex_id=*/999);
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(unmapped, /*frame_index=*/2));
  draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  ASSERT_EQ(draw_data->CmdLists.Size, 1);
  EXPECT_EQ(draw_data->CmdLists[0], list0);
  EXPECT_EQ(draw_data->CmdLists[0]->CmdBuffer.Size, 0);
}

TEST_F(RemoteUiTest,
       HitTestsVisibleWindowGeometryAndMissesPassthroughViewport) {
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(100.0f, 80.0f)));

  RegisterDummyTexture(/*tex_id=*/1);
  remote_ui_.SetScreenArea(640.0f, 480.0f);

  // Window1 occupies [10..260, 10..160]; the rest of [0..640, 0..480] is open
  // 3D viewport with no background geometry.
  const netui::SerializedFrame frame = RenderSerializedFrame("Panel content");
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/1));

  EXPECT_TRUE(remote_ui_.HitTest(ImVec2(100.0f, 80.0f)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(450.0f, 300.0f)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(2.0f, 2.0f)));

  // Clamping screen_area_ shrinks each command's ClipRect on rebuild, so
  // geometry past the clamped area is no longer hit.
  remote_ui_.SetScreenArea(120.0f, 80.0f);
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/2));
  EXPECT_TRUE(remote_ui_.HitTest(ImVec2(60.0f, 50.0f)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(200.0f, 120.0f)));

  // Non-finite coordinates must never false-positive.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(nan, 50.0f)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(60.0f, nan)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(inf, 50.0f)));
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(60.0f, -inf)));

  // NoMouseInputs overlays are excluded from hit regions, while open popups
  // capture anywhere within screen_area_.
  {
    remote_ui_.SetScreenArea(640.0f, 480.0f);
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(640.0f, 480.0f);
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(200.0f, 100.0f), ImGuiCond_Always);
    ImGui::Begin("PassiveOverlay", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoInputs);
    ImGui::TextUnformatted("HUD");
    ImGui::End();
    ImGui::Render();
    netui::SerializedFrame passive_frame;
    netui::SerializeDrawData(ImGui::GetDrawData(), ImGuiMouseCursor_Arrow,
                             &passive_frame);
    remote_ui_.ProcessDrawFrameMessage(
        netui::EncodeDrawFrame(passive_frame, /*frame_index=*/3));
    EXPECT_FALSE(remote_ui_.HitTest(ImVec2(60.0f, 50.0f)));

    passive_frame.has_open_popup = true;
    remote_ui_.ProcessDrawFrameMessage(
        netui::EncodeDrawFrame(passive_frame, /*frame_index=*/4));
    EXPECT_TRUE(remote_ui_.HitTest(ImVec2(450.0f, 300.0f)));
    EXPECT_FALSE(remote_ui_.HitTest(ImVec2(450.0f, 500.0f)));
  }

  remote_ui_.Shutdown();
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(60.0f, 50.0f)));
}

TEST_F(RemoteUiTest, HitTestsUnhoveredViewGizmoDiscBetweenAxisBubbles) {
  RegisterDummyTexture(/*tex_id=*/1);
  remote_ui_.SetScreenArea(390.0f, 812.0f);

  char err[256] = "";
  mjSpec* spec = mj_parseXMLString("<mujoco/>", nullptr, err, sizeof(err));
  ASSERT_NE(spec, nullptr) << err;
  mjModel* model = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  ASSERT_NE(model, nullptr);
  mjData* data = mj_makeData(model);
  ASSERT_NE(data, nullptr);
  mj_forward(model, data);

  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(390.0f, 812.0f);
  io.MousePos = ImVec2(-FLT_MAX, -FLT_MAX);  // Unhovered (touch pre-tap state).
  ImGui::NewFrame();

  mjvCamera cam{};
  mjv_defaultCamera(&cam);
  int cam_idx = -1;
  ViewGizmoAnimation anim{};
  const ImVec4 workspace(0.0f, 0.0f, 390.0f, 812.0f);
  ViewGizmoGui(model, data, cam, cam_idx, anim, workspace);

  ImGui::Render();
  netui::SerializedFrame frame;
  netui::SerializeDrawData(ImGui::GetDrawData(), ImGuiMouseCursor_Arrow,
                           &frame);
  ASSERT_FALSE(frame.lists.empty());
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/1));

  // ViewGizmo sits in the top-right corner of workspace (margin=8,
  // half_extent=49): center = (390 - 8 - 49, 8 + 49) = (333, 57), radius = 49.
  // Point (302, 26) is inside the disc (dist = 43.8 < 49) in the empty
  // quadrant between axis bubbles.
  EXPECT_TRUE(remote_ui_.HitTest(ImVec2(302.0f, 26.0f)));
  // Outside the disc (top-left of screen) must miss.
  EXPECT_FALSE(remote_ui_.HitTest(ImVec2(100.0f, 100.0f)));

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(RemoteUiTest, SocketHandshakeReceiveAndInputRoundTrip) {
  FakeWebSocket* socket = ConnectFakeSocket();
  ASSERT_TRUE(remote_ui_.HasSocket());

  // Nothing is sent before the socket opens.
  socket->state = ReadyState::kConnecting;
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  remote_ui_.CaptureAndSendInput();
  EXPECT_TRUE(socket->sent.empty());

  // Then RemoteUi sends its Hello handshake, as one message.
  socket->state = ReadyState::kOpen;
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  ASSERT_EQ(socket->sent.size(), 1u);
  const netui::Hello handshake = CommandIn<netui::Hello>(socket->sent[0]);
  EXPECT_EQ(handshake.header.kind, netui::MessageKind::kHello);

  // A texture and a draw frame arrive, one command per message.
  std::vector<uint8_t> pixels(4 * 4 * 4, 200);
  const netui::Bytes tex_msg =
      MakeTextureMsg(1, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 4, 4, pixels);
  const netui::Bytes draw_msg = netui::EncodeDrawFrame(
      RenderSerializedFrame("Streamed over socket", 1), 1);
  const uint64_t expected_bytes = tex_msg.size() + draw_msg.size();
  socket->PushBinary(tex_msg);
  socket->PushBinary(draw_msg);

  remote_ui_.ReceiveAndProcessCommands(/*frame=*/3);
  ASSERT_NE(remote_ui_.RemoteDrawData(), nullptr);
  EXPECT_EQ(callbacks_.upload_calls, 1);
  EXPECT_EQ(remote_ui_.ConsumeByteCount(), expected_bytes);
  EXPECT_EQ(remote_ui_.ConsumeByteCount(), 0u);

  // CaptureAndSendInput sends an Input message back. The screen size it
  // reports is the screen area (the canvas minus the local role bar), not the
  // display size.
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(1280, 720);
  remote_ui_.SetScreenArea(1280.0f, 688.0f);
  io.MousePos = ImVec2(100.5f, 200.25f);
  io.WantCaptureMouse = false;
  io.WantCaptureKeyboard = false;
  io.InputQueueCharacters.push_back('a');

  remote_ui_.CaptureAndSendInput();
  ASSERT_EQ(socket->sent.size(), 2u);
  const netui::Input input_cmd = CommandIn<netui::Input>(socket->sent[1]);
  EXPECT_EQ(input_cmd.header.kind, netui::MessageKind::kInput);
  EXPECT_EQ(input_cmd.screen_size[0], 1280u);
  EXPECT_EQ(input_cmd.screen_size[1], 688u);
  EXPECT_EQ(input_cmd.mouse_pos[0], 100.5f);
  EXPECT_EQ(input_cmd.mouse_pos[1], 200.25f);
  EXPECT_NE(input_cmd.header.flags & netui::Input::kRequestKeyframe, 0u);
  EXPECT_EQ(input_cmd.char_count, 1u);
  EXPECT_EQ(input_cmd.chars[0], static_cast<uint32_t>('a'));

  // Once the keyframe request has been sent, subsequent inputs clear
  // Input::kRequestKeyframe unless a delta frame is missing its reference.
  io.InputQueueCharacters.resize(0);
  remote_ui_.CaptureAndSendInput();
  ASSERT_EQ(socket->sent.size(), 3u);
  EXPECT_EQ(CommandIn<netui::Input>(socket->sent[2]).header.flags &
                netui::Input::kRequestKeyframe,
            0u);

  // Receiving a delta frame with a missing reference frame re-arms
  // Input::kRequestKeyframe on the next Input.
  const netui::SerializedFrame prev_ref = RenderSerializedFrame("Prev", 1);
  const netui::SerializedFrame gap_frame = RenderSerializedFrame("Gap", 1);
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(gap_frame, /*frame_index=*/99, &prev_ref));
  remote_ui_.CaptureAndSendInput();
  ASSERT_EQ(socket->sent.size(), 4u);
  EXPECT_NE(CommandIn<netui::Input>(socket->sent[3]).header.flags &
                netui::Input::kRequestKeyframe,
            0u);
}

TEST_F(RemoteUiTest, DropsMessagesThatAreNotOneCommand) {
  FakeWebSocket* socket = ConnectFakeSocket();
  std::vector<uint8_t> pixels(2 * 2 * 4, 7);
  const netui::Bytes message =
      MakeTextureMsg(5, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kRgba8, 2, 2, pixels);

  socket->PushBinary(netui::Bytes(
      message.begin(), message.begin() + 4));  // Shorter than a header.
  socket->PushBinary(netui::Bytes(message.begin(), message.end() - 1));
  netui::Bytes doubled = message;
  doubled.insert(doubled.end(), message.begin(), message.end());
  socket->PushBinary(std::move(doubled));  // Two commands.
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  EXPECT_EQ(callbacks_.upload_calls, 0);

  socket->PushBinary(message);
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  EXPECT_EQ(callbacks_.upload_calls, 1);
}

TEST_F(RemoteUiTest, StartsOverOnEachConnection) {
  FakeWebSocket* first = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  remote_ui_.CaptureAndSendInput();
  remote_ui_.CaptureAndSendInput();
  ASSERT_EQ(first->sent.size(), 3u);
  EXPECT_EQ(CommandIn<netui::Input>(first->sent[2]).header.flags &
                netui::Input::kRequestKeyframe,
            0u);

  // The server closes the connection, e.g. as another page took control.
  first->state = ReadyState::kClosed;
  first->close_code = 4001;
  EXPECT_EQ(remote_ui_.ConnectionState(), ReadyState::kClosed);
  EXPECT_EQ(remote_ui_.CloseCode(), 4001);

  // A new connection sends the handshake again, then asks for a full frame.
  FakeWebSocket* second = ConnectFakeSocket();
  EXPECT_EQ(remote_ui_.ConnectionState(), ReadyState::kOpen);
  EXPECT_EQ(remote_ui_.CloseCode(), 0);
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  remote_ui_.CaptureAndSendInput();
  ASSERT_EQ(second->sent.size(), 2u);
  EXPECT_EQ(CommandIn<netui::Hello>(second->sent[0]).header.kind,
            netui::MessageKind::kHello);
  EXPECT_NE(CommandIn<netui::Input>(second->sent[1]).header.flags &
                netui::Input::kRequestKeyframe,
            0u);

  remote_ui_.Shutdown();
  EXPECT_FALSE(remote_ui_.HasSocket());
  EXPECT_EQ(remote_ui_.ConnectionState(), ReadyState::kDisconnected);
}

TEST_F(RemoteUiTest, AcksEachBatchOfMessagesHoldingADrawFrame) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  EXPECT_TRUE(socket->sent_text.empty());

  // Textures alone are not acked: the server waits for the frame's ack.
  std::vector<uint8_t> pixels(4 * 4 * 4, 200);
  socket->PushBinary(MakeTextureMsg(1, netui::Texture::Action::kCreate,
                                    netui::Texture::Format::kRgba8, 4, 4,
                                    pixels));
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  EXPECT_TRUE(socket->sent_text.empty());

  const netui::SerializedFrame serialized = RenderSerializedFrame("Acked", 1);
  socket->PushBinary(netui::EncodeDrawFrame(serialized, /*frame_index=*/1));
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/3);
  EXPECT_EQ(socket->sent_text, std::vector<std::string>{"ui_ack=1"});

  // Nothing new, nothing to ack.
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/4);
  EXPECT_EQ(socket->sent_text.size(), 1u);

  // Frames received together get one ack, for the newest: the server only
  // waits for that one.
  for (uint64_t frame_index : {2, 3}) {
    socket->PushBinary(netui::EncodeDrawFrame(serialized, frame_index));
  }
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/5);
  EXPECT_EQ(socket->sent_text,
            (std::vector<std::string>{"ui_ack=1", "ui_ack=3"}));
}

TEST_F(RemoteUiTest, SendsThemeOnlyWhenPickedWhileConnected) {
  FakeWebSocket* first = ConnectFakeSocket();
  first->state = ReadyState::kConnecting;
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  remote_ui_.SendTheme("dark");
  EXPECT_TRUE(first->sent.empty());
  EXPECT_TRUE(first->sent_text.empty());

  // Connecting sends Hello and waits for Studio to push its theme rather than
  // sending an unsolicited browser theme.
  first->state = ReadyState::kOpen;
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  ASSERT_EQ(first->sent.size(), 1u);
  EXPECT_EQ(CommandIn<netui::Hello>(first->sent[0]).header.kind,
            netui::MessageKind::kHello);
  EXPECT_TRUE(first->sent_text.empty());

  // Picking a theme while connected sends immediately on /ui.
  remote_ui_.SendTheme("light");
  EXPECT_EQ(first->sent_text, std::vector<std::string>{"theme=light"});

  // Changing theme while disconnected does not send, and reconnecting sends no
  // unsolicited theme either.
  remote_ui_.Shutdown();
  remote_ui_.SendTheme("classic");
  FakeWebSocket* second = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/3);
  EXPECT_TRUE(second->sent_text.empty());
}

TEST_F(RemoteUiTest, ReceivesServerThemeWithoutEchoing) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  EXPECT_TRUE(socket->sent_text.empty());

  // Server-pushed theme invokes OnTheme without echoing back over /ui.
  socket->PushText("theme=light");
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  EXPECT_EQ(callbacks_.received_themes, std::vector<std::string>{"light"});
  EXPECT_TRUE(socket->sent_text.empty());
}

TEST_F(RemoteUiTest, ClampsScreenSizeAndPreservesFloatMousePosition) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);

  // Out-of-range values (such as Dear ImGui's "no mouse" position, -FLT_MAX),
  // which do not fit the wire's integers.
  remote_ui_.SetScreenArea(-1.0f, 1e9f);
  ImGuiIO& io = ImGui::GetIO();
  io.MousePos = ImVec2(-FLT_MAX, FLT_MAX);
  remote_ui_.CaptureAndSendInput();

  ASSERT_EQ(socket->sent.size(), 2u);
  const netui::Input input = CommandIn<netui::Input>(socket->sent[1]);
  EXPECT_EQ(input.screen_size[0], 0u);
  EXPECT_EQ(input.screen_size[1], 65535u);
  EXPECT_EQ(input.mouse_pos[0], -FLT_MAX);
  EXPECT_EQ(input.mouse_pos[1], FLT_MAX);
}

TEST_F(RemoteUiTest, CopiesClipboardMessagesAndInterceptsOpenUrls) {
  FakeWebSocket* socket = ConnectFakeSocket();
  ImGui::SetClipboardText("");

  socket->PushBinary(netui::EncodeClipboard("camera_xml"));
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  EXPECT_STREQ(ImGui::GetClipboardText(), "camera_xml");
  EXPECT_TRUE(socket->sent_text.empty());  // Clipboard messages are not acked.

  // URLs marked with Clipboard::kOpenUrl open in the browser (or, for other
  // schemes, are refused) instead of overwriting the clipboard.
  socket->PushBinary(
      netui::EncodeClipboard("https://mujoco.org", /*open_url=*/true));
  socket->PushBinary(
      netui::EncodeClipboard("javascript:alert(1)", /*open_url=*/true));
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  EXPECT_STREQ(ImGui::GetClipboardText(), "camera_xml");
}

TEST_F(RemoteUiTest, SendsBrowserPasteOverUiSocketWhenRemoteHasFocus) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  ASSERT_EQ(socket->sent.size(), 1u);  // Hello handshake.

  remote_ui_.SendBrowserPaste("pasted text");
  ASSERT_EQ(socket->sent.size(), 2u);
  std::string decoded;
  bool open_url = true;
  ASSERT_TRUE(netui::DecodeClipboard(socket->sent[1], &decoded, &open_url));
  EXPECT_EQ(decoded, "pasted text");
  EXPECT_FALSE(open_url);
}

TEST_F(RemoteUiTest, IgnoresBrowserPasteWithoutDearImGuiContext) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  ASSERT_EQ(socket->sent.size(), 1u);  // Hello handshake.

  ImGui::SetCurrentContext(nullptr);
  remote_ui_.SendBrowserPaste("pasted text");
  ImGui::SetCurrentContext(context_);
  EXPECT_EQ(socket->sent.size(), 1u);  // Nothing went to the server.
}

TEST_F(RemoteUiTest, BrowserPasteLandsInFocusedLocalTextFieldAndKeepsHeldKeys) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  ASSERT_EQ(socket->sent.size(), 1u);  // Hello handshake.

  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(800, 600);
  unsigned char* font_pixels = nullptr;
  int font_w = 0, font_h = 0;
  io.Fonts->GetTexDataAsAlpha8(&font_pixels, &font_w, &font_h);
  io.Fonts->SetTexID(static_cast<ImTextureID>(1));

  char text[64] = "";
  auto run_frame = [&text](bool focus = false) {
    ImGui::NewFrame();
    ImGui::Begin("Local overlay");
    if (focus) ImGui::SetKeyboardFocusHere();
    ImGui::InputText("##field", text, sizeof(text));
    ImGui::End();
    ImGui::Render();
  };
  // Focus a local text field, and hold Shift as for a Shift+Insert paste.
  run_frame(/*focus=*/true);
  io.AddKeyEvent(ImGuiMod_Shift, true);
  run_frame();
  run_frame();
  ASSERT_TRUE(io.WantCaptureKeyboard);
  ASSERT_TRUE(io.KeyShift);

  remote_ui_.SendBrowserPaste("16");
  run_frame();
  EXPECT_STREQ(text, "16");
  EXPECT_EQ(socket->sent.size(), 1u);  // Nothing went to the server.

  // The synthetic keys are released and Shift is still held afterwards.
  run_frame();
  EXPECT_STREQ(text, "16");
  EXPECT_FALSE(ImGui::IsKeyDown(ImGuiKey_V));
  EXPECT_FALSE(io.KeyCtrl);
  EXPECT_TRUE(io.KeyShift);

  // With macOS behaviors the user holds Cmd, which Dear ImGui reports as Ctrl.
  io.AddKeyEvent(ImGuiMod_Shift, false);
  io.ConfigMacOSXBehaviors = true;
  io.AddKeyEvent(ImGuiMod_Super, true);
  run_frame();
  ASSERT_TRUE(io.KeyCtrl);
  remote_ui_.SendBrowserPaste("0");
  run_frame();
  EXPECT_STREQ(text, "160");
  run_frame();
  EXPECT_FALSE(ImGui::IsKeyDown(ImGuiKey_V));
  EXPECT_TRUE(io.KeyCtrl);
  EXPECT_FALSE(io.KeySuper);
}

TEST_F(RemoteUiTest, StateQueueSynchronizesFullPayloadAndBoundsLatency) {
  StateQueue queue;
  EXPECT_TRUE(queue.Empty());

  auto make_payload = [](mjtNum q0, mjtNum q1, int spec, double azimuth,
                         int ngeom) {
    const mjtNum physics[] = {q0, q1};
    mjvCamera cam{};
    cam.azimuth = azimuth;
    mjvPerturb pert{};
    pert.select = spec;
    mjvOption vopt{};
    mjOption opt{};
    mjVisual vis{};
    mjStatistic stat{};
    mjrfRenderOpts render_opts{};
    render_opts.headlight.enable = (ngeom % 2 == 1);
    render_opts.headlight.intensity = static_cast<float>(azimuth * 100.0);
    render_opts.shadow.type =
        (ngeom % 2 == 0) ? mjSHADOW_TYPE_NONE : mjSHADOW_TYPE_SOFT;
    const int32_t draw_mode =
        (ngeom % 2 == 0) ? mjDRAW_MODE_WIREFRAME : mjDRAW_MODE_DEFAULT;
    std::vector<mjvGeom> geoms(ngeom);
    for (int i = 0; i < ngeom; ++i) {
      geoms[i].objid = 100 + i;
    }
    // The viewer input rides along too; tag it with the azimuth to tell the
    // payloads apart.
    const ViewerInputState viewer_input{.camera_generation =
                                            static_cast<uint32_t>(azimuth)};
    return SerializeStatePayload(
        /*model_crc32=*/42u, spec, physics, sizeof(physics), cam, pert, vopt,
        opt, vis, stat, render_opts, draw_mode, geoms.data(), geoms.size(),
        viewer_input);
  };

  const std::vector<std::byte> b1 = make_payload(1.0, 10.0, 7, 15.0, 1);
  const std::vector<std::byte> b2 = make_payload(2.0, 20.0, 7, 30.0, 2);
  const std::vector<std::byte> b3 = make_payload(3.0, 30.0, 3, 45.0, 0);
  const std::vector<std::byte> b4 = make_payload(4.0, 40.0, 4, 60.0, 3);

  StatePayloadView v1, v2, v3, v4;
  ASSERT_TRUE(ParseStatePayload(b1.data(), b1.size(), &v1));
  ASSERT_TRUE(ParseStatePayload(b2.data(), b2.size(), &v2));
  ASSERT_TRUE(ParseStatePayload(b3.data(), b3.size(), &v3));
  ASSERT_TRUE(ParseStatePayload(b4.data(), b4.size(), &v4));

  // Burst of 2 packets in one VSync window followed by 0 in the next:
  // both frames get distinct consecutive physics, camera, and extra_geoms
  // states without lag between physics and render state.
  queue.Push(v1);
  queue.Push(v2);
  EXPECT_EQ(queue.Size(), 2u);

  StateQueue::Entry out;
  ASSERT_TRUE(queue.Pop(&out));
  EXPECT_EQ(out.sig, 7);
  EXPECT_THAT(out.state, testing::ElementsAre(1.0, 10.0));
  ASSERT_TRUE(out.has_render_state);
  EXPECT_DOUBLE_EQ(out.render_state.camera.azimuth, 15.0);
  EXPECT_TRUE(out.render_state.render_opts.headlight.enable);
  EXPECT_FLOAT_EQ(out.render_state.render_opts.headlight.intensity, 1500.0f);
  EXPECT_EQ(out.render_state.render_opts.shadow.type, mjSHADOW_TYPE_SOFT);
  EXPECT_EQ(out.render_state.draw_mode, mjDRAW_MODE_DEFAULT);
  EXPECT_EQ(out.viewer_input.camera_generation, 15u);
  ASSERT_EQ(out.extra_geoms.size(), 1u);
  EXPECT_EQ(out.extra_geoms[0].objid, 100);

  ASSERT_TRUE(queue.Pop(&out));
  EXPECT_EQ(out.sig, 7);
  EXPECT_THAT(out.state, testing::ElementsAre(2.0, 20.0));
  ASSERT_TRUE(out.has_render_state);
  EXPECT_DOUBLE_EQ(out.render_state.camera.azimuth, 30.0);
  EXPECT_FALSE(out.render_state.render_opts.headlight.enable);
  EXPECT_FLOAT_EQ(out.render_state.render_opts.headlight.intensity, 3000.0f);
  EXPECT_EQ(out.render_state.render_opts.shadow.type, mjSHADOW_TYPE_NONE);
  EXPECT_EQ(out.render_state.draw_mode, mjDRAW_MODE_WIREFRAME);
  EXPECT_EQ(out.viewer_input.camera_generation, 30u);
  ASSERT_EQ(out.extra_geoms.size(), 2u);
  EXPECT_EQ(out.extra_geoms[1].objid, 101);
  EXPECT_FALSE(queue.Pop(&out));

  // Overflowing past kMaxDepth (3) drops the oldest unconsumed snapshot.
  v1.physics_spec = 1;
  v2.physics_spec = 2;
  queue.Push(v1);
  queue.Push(v2);
  queue.Push(v3);
  queue.Push(v4);
  EXPECT_EQ(queue.Size(), 3u);

  ASSERT_TRUE(queue.Pop(&out));
  EXPECT_EQ(out.sig, 2);
  EXPECT_THAT(out.state, testing::ElementsAre(2.0, 20.0));
  EXPECT_DOUBLE_EQ(out.render_state.camera.azimuth, 30.0);
  ASSERT_TRUE(queue.Pop(&out));
  EXPECT_EQ(out.sig, 3);
  EXPECT_THAT(out.state, testing::ElementsAre(3.0, 30.0));
  EXPECT_DOUBLE_EQ(out.render_state.camera.azimuth, 45.0);
  EXPECT_TRUE(out.extra_geoms.empty());
  ASSERT_TRUE(queue.Pop(&out));
  EXPECT_EQ(out.sig, 4);
  EXPECT_THAT(out.state, testing::ElementsAre(4.0, 40.0));
  EXPECT_DOUBLE_EQ(out.render_state.camera.azimuth, 60.0);
  EXPECT_EQ(out.extra_geoms.size(), 3u);
  EXPECT_TRUE(queue.Empty());
}

TEST_F(RemoteUiTest, SessionAcceptanceMouseCursorAndTextureCleanupOnShutdown) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);
  EXPECT_FALSE(remote_ui_.IsSessionAccepted());

  netui::Hello server_hello;
  const auto hello_bytes = std::as_bytes(std::span(&server_hello, 1));
  socket->PushBinary(netui::Bytes(hello_bytes.begin(), hello_bytes.end()));
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);
  EXPECT_TRUE(remote_ui_.IsSessionAccepted());

  RegisterDummyTexture(/*tex_id=*/1);
  ASSERT_TRUE(callbacks_.textures.count(100));
  EXPECT_FALSE(callbacks_.textures[100].destroyed);

  netui::SerializedFrame frame = RenderSerializedFrame("Cursor", /*tex_id=*/1);
  frame.mouse_cursor = ImGuiMouseCursor_TextInput;
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/1));
  EXPECT_EQ(remote_ui_.MouseCursor(), ImGuiMouseCursor_TextInput);

  // Out-of-range cursor values fall back to Arrow.
  frame.mouse_cursor = 999;
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/2));
  EXPECT_EQ(remote_ui_.MouseCursor(), ImGuiMouseCursor_Arrow);

  frame.mouse_cursor = ImGuiMouseCursor_ResizeEW;
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(frame, /*frame_index=*/3));
  ASSERT_EQ(remote_ui_.MouseCursor(), ImGuiMouseCursor_ResizeEW);

  // Shutdown destroys live GPU textures and clears session state.
  remote_ui_.Shutdown();
  EXPECT_FALSE(remote_ui_.IsSessionAccepted());
  EXPECT_EQ(remote_ui_.MouseCursor(), ImGuiMouseCursor_Arrow);
  EXPECT_EQ(remote_ui_.RemoteDrawData(), nullptr);
  EXPECT_TRUE(callbacks_.textures[100].destroyed);
}

TEST_F(RemoteUiTest, ExpandsPartialA8TextureUpdateInPlace) {
  std::vector<uint8_t> initial_a8(4 * 4, 10);
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(77, netui::Texture::Action::kCreate,
                     netui::Texture::Format::kAlpha8, 4, 4, initial_a8));
  ASSERT_EQ(callbacks_.upload_calls, 1);

  const std::vector<uint8_t> patch_a8 = {100, 110, 120, 130};
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(77, netui::Texture::Action::kUpdate,
                     netui::Texture::Format::kAlpha8, 2, 2, patch_a8,
                     /*offset_x=*/1, /*offset_y=*/1));
  ASSERT_EQ(callbacks_.upload_calls, 2);

  const auto& rgba = callbacks_.textures[100].rgba;
  ASSERT_EQ(rgba.size(), 4u * 4u * 4u);
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      const size_t idx = (y * 4 + x) * 4;
      EXPECT_EQ(rgba[idx + 0], 255);
      EXPECT_EQ(rgba[idx + 1], 255);
      EXPECT_EQ(rgba[idx + 2], 255);
      if (x >= 1 && x < 3 && y >= 1 && y < 3) {
        EXPECT_EQ(rgba[idx + 3], patch_a8[(y - 1) * 2 + (x - 1)]);
      } else {
        EXPECT_EQ(rgba[idx + 3], 10);
      }
    }
  }

  // Updating an unknown texture ID is ignored without uploading.
  remote_ui_.ProcessTextureMessage(
      MakeTextureMsg(999, netui::Texture::Action::kUpdate,
                     netui::Texture::Format::kAlpha8, 2, 2, patch_a8,
                     /*offset_x=*/0, /*offset_y=*/0));
  EXPECT_EQ(callbacks_.upload_calls, 2);
}

TEST_F(RemoteUiTest, PreservesPhysicalModifierKeysUnderMacOsBehaviors) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);

  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(800, 600);
  io.DisplayFramebufferScale = ImVec2(2.0f, 2.0f);
  io.ConfigInputTrickleEventQueue = false;
  io.ConfigMacOSXBehaviors = true;
  unsigned char* font_pixels = nullptr;
  int font_w = 0, font_h = 0;
  io.Fonts->GetTexDataAsAlpha8(&font_pixels, &font_w, &font_h);
  io.Fonts->SetTexID(static_cast<ImTextureID>(1));

  io.AddKeyEvent(ImGuiKey_LeftSuper, true);
  io.AddKeyEvent(ImGuiMod_Super, true);
  ImGui::NewFrame();
  // Locally, Dear ImGui swaps Super to Ctrl when ConfigMacOSXBehaviors is set.
  EXPECT_TRUE(io.KeyCtrl);
  EXPECT_TRUE(ImGui::IsKeyDown(ImGuiKey_LeftCtrl));

  remote_ui_.CaptureAndSendInput();
  ImGui::EndFrame();

  ASSERT_EQ(socket->sent.size(), 2u);
  const netui::Input sent = CommandIn<netui::Input>(socket->sent[1]);
  EXPECT_FLOAT_EQ(sent.framebuffer_scale, 2.0f);
  EXPECT_NE(sent.header.flags & netui::Input::kMacOsBehaviors, 0u);
  EXPECT_EQ(sent.header.flags & netui::Input::kTouchScreen, 0u);
  EXPECT_TRUE(sent.IsImGuiKeyDown(ImGuiKey_LeftSuper));
  EXPECT_TRUE(sent.IsImGuiKeyDown(ImGuiKey_ReservedForModSuper));
  EXPECT_FALSE(sent.IsImGuiKeyDown(ImGuiKey_LeftCtrl));
  EXPECT_FALSE(sent.IsImGuiKeyDown(ImGuiKey_ReservedForModCtrl));

  io.AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  io.AddMousePosEvent(100.0f, 100.0f);
  ImGui::NewFrame();
  remote_ui_.CaptureAndSendInput();
  ImGui::EndFrame();
  ASSERT_EQ(socket->sent.size(), 3u);
  const netui::Input sent_touch = CommandIn<netui::Input>(socket->sent[2]);
  EXPECT_NE(sent_touch.header.flags & netui::Input::kTouchScreen, 0u);
}

TEST_F(RemoteUiTest, ClipsRegularStatusBarAndOverlayListsSeparately) {
  FakeWebSocket* socket = ConnectFakeSocket();
  RegisterDummyTexture(/*tex_id=*/1);
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);

  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(1280.0f, 720.0f);
  io.AddMousePosEvent(500.0f, 690.0f);
  remote_ui_.SetScreenArea(1280.0f, 720.0f);
  const ImVec4 status_bar_window(360.0f, 688.0f, 740.0f, 32.0f);
  remote_ui_.SetStatusBarBounds(/*bar_height=*/32.0f, status_bar_window);

  // Build two frames (Dear ImGui hides a brand-new AlwaysAutoResize tooltip on
  // Frame 1 to measure it) with a regular window overlapping the bottom bar,
  // an embedded StatusBar wider than status_bar_window, and a tooltip.
  for (int frame = 0; frame < 2; ++frame) {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(10.0f, 660.0f));
    ImGui::SetNextWindowSize(ImVec2(200.0f, 60.0f));
    ImGui::Begin("Floating");
    ImGui::TextUnformatted("Regular");
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(300.0f, 688.0f));
    ImGui::SetNextWindowSize(ImVec2(900.0f, 32.0f));
    ImGui::Begin("StatusBar");
    ImGui::TextUnformatted("Status");
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(500.0f, 680.0f));
    ImGui::BeginTooltip();
    ImGui::TextUnformatted("Tip");
    ImGui::EndTooltip();

    if (frame == 1) {
      remote_ui_.CaptureAndSendInput();
    }
    ImGui::Render();
  }

  // Sent Input carries full viewport + status_bar_window.
  ASSERT_GE(socket->sent.size(), 2u);
  const netui::Input sent = CommandIn<netui::Input>(socket->sent.back());
  EXPECT_EQ(sent.screen_size[0], 1280);
  EXPECT_EQ(sent.screen_size[1], 720);
  EXPECT_EQ(sent.status_bar_window[0], 360);
  EXPECT_EQ(sent.status_bar_window[1], 688);
  EXPECT_EQ(sent.status_bar_window[2], 740);
  EXPECT_EQ(sent.status_bar_window[3], 32);

  netui::SerializedFrame serialized;
  netui::SerializeDrawData(ImGui::GetDrawData(), ImGuiMouseCursor_Arrow,
                           &serialized, /*status_bar_window_name=*/"StatusBar");
  remote_ui_.ProcessDrawFrameMessage(
      netui::EncodeDrawFrame(serialized, /*frame_index=*/1));
  ImDrawData* draw_data = remote_ui_.RemoteDrawData();
  ASSERT_NE(draw_data, nullptr);
  ASSERT_EQ(draw_data->CmdLists.Size, 3);
  EXPECT_FALSE(remote_ui_.IsOverlayList(0));
  EXPECT_FALSE(remote_ui_.IsOverlayList(1));
  EXPECT_TRUE(remote_ui_.IsOverlayList(2));
  EXPECT_FALSE(remote_ui_.IsOverlayList(-1));
  EXPECT_FALSE(remote_ui_.IsOverlayList(3));

  // Regular window is clipped above y = 688 (720 - 32).
  ASSERT_GT(draw_data->CmdLists[0]->CmdBuffer.Size, 0);
  for (const ImDrawCmd& cmd : draw_data->CmdLists[0]->CmdBuffer) {
    EXPECT_LE(cmd.ClipRect.w, 688.0f);
  }
  // StatusBar is clipped to [360, 688, 1100, 720].
  ASSERT_GT(draw_data->CmdLists[1]->CmdBuffer.Size, 0);
  for (const ImDrawCmd& cmd : draw_data->CmdLists[1]->CmdBuffer) {
    EXPECT_GE(cmd.ClipRect.x, 360.0f);
    EXPECT_GE(cmd.ClipRect.y, 688.0f);
    EXPECT_LE(cmd.ClipRect.z, 1100.0f);
    EXPECT_LE(cmd.ClipRect.w, 720.0f);
  }
  // Tooltip overlay may extend into the full 720px viewport.
  ASSERT_GT(draw_data->CmdLists[2]->CmdBuffer.Size, 0);
  bool tooltip_past_scene = false;
  for (const ImDrawCmd& cmd : draw_data->CmdLists[2]->CmdBuffer) {
    if (cmd.ClipRect.w > 688.0f) tooltip_past_scene = true;
  }
  EXPECT_TRUE(tooltip_past_scene);

  // Collapsing status_bar_window width to 0 immediately drops StatusBar
  // commands.
  remote_ui_.SetStatusBarBounds(/*bar_height=*/32.0f,
                                ImVec4(0.0f, 688.0f, 0.0f, 32.0f));
  EXPECT_EQ(draw_data->CmdLists[1]->CmdBuffer.Size, 0);
}

TEST_F(RemoteUiTest, ParsesScreenshotRequestsAndFramesUploads) {
  FakeWebSocket* socket = ConnectFakeSocket();
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/1);

  socket->PushText("screenshot=7:0");
  socket->PushText("screenshot=42:1");
  // Malformed screenshot requests are ignored.
  socket->PushText("screenshot=");
  socket->PushText("screenshot=:1");
  socket->PushText("screenshot=0:0");
  socket->PushText("screenshot=42:0:1");
  socket->PushText("screenshot=4294967296:0");
  socket->PushText("screenshot=abc:1");
  socket->PushText("screenshot=5:2");
  socket->PushText("screenshot=5:01");
  remote_ui_.ReceiveAndProcessCommands(/*frame=*/2);

  EXPECT_THAT(callbacks_.screenshot_requests,
              testing::ElementsAre(testing::Pair(7u, false), testing::Pair(42u, true)));

  const std::vector<std::byte> payload = {std::byte{0x10}, std::byte{0x20},
                                          std::byte{0x30}};
  EXPECT_TRUE(remote_ui_.SendScreenshot({
      .request_id = 42u,
      .width = 1u,
      .height = 1u,
      .include_ui = true,
      .compressed = false,
      .sim_time = 1.625,
      .payload = payload,
  }));
  ASSERT_EQ(socket->sent.size(), 2u);
  const netui::Bytes& frame = socket->sent[1];
  ASSERT_EQ(frame.size(), 31u);
  EXPECT_EQ(std::memcmp(frame.data(), "MJSC", 4), 0);
  uint32_t fields[4] = {};
  std::memcpy(fields, frame.data() + 4, sizeof(fields));
  EXPECT_EQ(fields[0], 42u);
  EXPECT_EQ(fields[1], 1u);
  EXPECT_EQ(fields[2], 1u);
  EXPECT_EQ(fields[3], 1u);
  // 1.625 in IEEE-754 binary64 little-endian is 0x3FFA000000000000.
  const std::byte kExpectedTime[8] = {
      std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00},
      std::byte{0x00}, std::byte{0x00}, std::byte{0xFA}, std::byte{0x3F},
  };
  EXPECT_EQ(std::memcmp(frame.data() + 20, kExpectedTime, 8), 0);
  EXPECT_EQ(frame[28], std::byte{0x10});
  EXPECT_EQ(frame[29], std::byte{0x20});
  EXPECT_EQ(frame[30], std::byte{0x30});

  // SendScreenshotFrame writes the header in place and rejects short buffers.
  netui::Bytes too_short(RemoteUi::kScreenshotHeaderBytes - 1);
  EXPECT_FALSE(remote_ui_.SendScreenshotFrame({.request_id = 46u}, too_short));
  netui::Bytes in_place(RemoteUi::kScreenshotHeaderBytes + 1);
  in_place[RemoteUi::kScreenshotHeaderBytes] = std::byte{0xAB};
  EXPECT_TRUE(remote_ui_.SendScreenshotFrame(
      {.request_id = 46u, .width = 1u, .height = 1u, .compressed = true},
      in_place));
  ASSERT_EQ(socket->sent.size(), 3u);
  const netui::Bytes& in_place_frame = socket->sent[2];
  ASSERT_EQ(in_place_frame.size(), RemoteUi::kScreenshotHeaderBytes + 1);
  EXPECT_EQ(in_place_frame, in_place);
  EXPECT_EQ(std::memcmp(in_place_frame.data(), "MJSC", 4), 0);
  uint32_t in_place_fields[4] = {};
  std::memcpy(in_place_fields, in_place_frame.data() + 4,
              sizeof(in_place_fields));
  EXPECT_EQ(in_place_fields[0], 46u);
  EXPECT_EQ(in_place_fields[1], 1u);
  EXPECT_EQ(in_place_fields[2], 1u);
  EXPECT_EQ(in_place_fields[3], 2u);  // compressed = true, include_ui = false.
  double in_place_time = -1.0;
  std::memcpy(&in_place_time, in_place_frame.data() + 20,
              sizeof(in_place_time));
  EXPECT_EQ(in_place_time, 0.0);
  EXPECT_EQ(in_place_frame[RemoteUi::kScreenshotHeaderBytes], std::byte{0xAB});

  // SendScreenshotError sends a 0x0 frame carrying the UTF-8 reason.
  EXPECT_TRUE(remote_ui_.SendScreenshotError(47u, /*include_ui=*/true, "boom"));
  ASSERT_EQ(socket->sent.size(), 4u);
  const netui::Bytes& err_frame = socket->sent[3];
  ASSERT_EQ(err_frame.size(), RemoteUi::kScreenshotHeaderBytes + 4);
  uint32_t err_fields[4] = {};
  std::memcpy(err_fields, err_frame.data() + 4, sizeof(err_fields));
  EXPECT_EQ(err_fields[0], 47u);
  EXPECT_EQ(err_fields[1], 0u);
  EXPECT_EQ(err_fields[2], 0u);
  EXPECT_EQ(err_fields[3], 1u);
  EXPECT_EQ(std::memcmp(err_frame.data() + RemoteUi::kScreenshotHeaderBytes,
                        "boom", 4),
            0);

  // Non-finite timestamps and sends after shutdown are rejected.
  EXPECT_FALSE(remote_ui_.SendScreenshot({
      .request_id = 43u,
      .sim_time = std::numeric_limits<double>::quiet_NaN(),
  }));
  EXPECT_FALSE(remote_ui_.SendScreenshot({
      .request_id = 44u,
      .sim_time = std::numeric_limits<double>::infinity(),
  }));
  remote_ui_.Shutdown();
  EXPECT_FALSE(remote_ui_.SendScreenshot({.request_id = 45u}));
}

}  // namespace
}  // namespace mujoco::studio
