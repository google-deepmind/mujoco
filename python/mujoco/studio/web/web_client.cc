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

// This file implements the Web Viewer Browser Client. The Studio UI wire codec
// streams remote ImGui draw data over /ui, and the Filament renderer draws
// both the UI and the 3D scene.

#include <emscripten.h>
#include <emscripten/bind.h>
#include <emscripten/fetch.h>
#include <emscripten/val.h>
#include <stdint.h>
#include <stdio.h>

#include <algorithm>
#include <cfloat>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <memory>
#include <new>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <SDL.h>
#include <SDL_opengl.h>
#include <imgui.h>
#include <implot.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/imgui_bridge.h"
#include "render/filament/support/renderer.h"
#include "studio/hal/graphics_mode.h"
#include "studio/hal/window.h"
#include "studio/render/batched_model_scene.h"
#include "studio/sim/model_holder.h"
#include "studio/ux/camera_control.h"
#include "studio/ux/clipboard.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/interaction.h"
#include "studio/ux/theme.h"
#include "studio/ux/touch_gesture.h"
#include "logging.h"
#include "state_payload.h"
#include "web_client_local_ui.h"
#include "web_client_remote_ui.h"
#include "web_client_screenshot.h"
#include "web_client_session.h"
#include "web_client_websocket.h"

#if !defined(__EMSCRIPTEN__)
#error "web_client.cc is only supported for Emscripten builds"
#endif

// No-op wrapper for glGetError(), installed via -Wl,--wrap=glGetError.
// Filament's GL backend calls glGetError() hundreds of times per frame
// through GLUtils::checkGLError/assertGLError. In WebGL each call forces a
// synchronous GPU pipeline flush across the JS-WASM bridge (~0.2ms each).
// This stub eliminates that cost entirely.
extern "C" GLenum __wrap_glGetError(void) { return GL_NO_ERROR; }

using ::mujoco::studio::DisconnectNotice;
using ::mujoco::studio::GlViewportTopY;
using ::mujoco::studio::GuiTheme;
using ::mujoco::studio::kMaxScreenshotDim;
using ::mujoco::studio::kSpecCamFollow;
using ::mujoco::studio::kSpecCamModelBase;
using ::mujoco::studio::kSpecCamTumble;
using ::mujoco::studio::kSpecCamWasd;
using ::mujoco::studio::OpenWebSocket;
using ::mujoco::studio::ParseTheme;
using ::mujoco::studio::RemoteUi;
using ::mujoco::studio::RemoteUiState;
using ::mujoco::studio::ResolveSpectatorCameraMode;
using ::mujoco::studio::RoleWindow;
using ::mujoco::studio::ScreenshotQueue;
using ::mujoco::studio::Session;
using ::mujoco::studio::SessionRole;
using ::mujoco::studio::SessionView;
using ::mujoco::studio::StatePayloadView;
using ::mujoco::studio::ThemeKey;

// Byte-rate telemetry shown in the role window.
struct Telemetry {
  double last_rate_time = 0;
  uint64_t gui_bytes_per_sec = 0;
  uint64_t sim_bytes_per_sec = 0;
};

struct ModelDownloadStatus {
  size_t bytes_downloaded = 0;
  size_t total_bytes = 0;
  int retry_count = 0;
  bool is_downloading = false;
};

// The implementation of every interface needed by the session and remote UI.
class AppCallbacks final : public RemoteUi::Callbacks,
                           public Session::Callbacks {
 public:
  // RemoteUi::Callbacks
  uintptr_t UploadTexture(uintptr_t current, const std::byte* rgba,
                          uint32_t width, uint32_t height) override;
  bool GpuReady() override;
  void OnTheme(std::string_view theme) override;
  void OnScreenshotRequest(uint32_t request_id, bool include_ui) override;

  // Session::Callbacks
  bool ReadyForPayload() override;
  void OnPayload(const StatePayloadView& view) override;
  void OnModelChanged(uint32_t model_crc32) override;
  void ConnectRemoteUi() override;
  void ShutdownRemoteUi() override;
  void OnRoleChanged(SessionRole role) override;
  void SetCameraMode(int mode) override;
  void SetFpsCap(int fps_cap) override;
};

struct App {
  std::unique_ptr<mujoco::studio::Window> window;
  std::unique_ptr<mujoco::Renderer> renderer;
  std::unique_ptr<mujoco::studio::ModelHolder> model_holder;
  // Replacement for model_holder->model()->paths when the model has
  // by-reference textures: the original paths followed by the "asset:" URIs
  // they were rewritten to (see RegisterBundledTextures). Must outlive the
  // model, which points into it.
  std::vector<char> model_paths;
  std::unique_ptr<mujoco::studio::BatchedModelScene> model_scene;
  std::unique_ptr<mujoco::ImguiBridge> imgui_bridge;
  mjvPerturb perturb;
  mjvCamera camera;
  mjvOption vis_options;
  mjrDrawMode draw_mode = mjDRAW_MODE_DEFAULT;
  mjrfRenderOpts render_opts;

  // Local camera control (MoveLocalCamera): shared by spectators in a free
  // camera mode and the controller, which maps input with the viewer's input
  // state from the latest payload and sends the moved camera back.
  int spectator_cam_mode = kSpecCamTumble;
  std::vector<std::string> model_cameras;
  // Model camera name requested via ?camera=... or by picking a model camera,
  // re-resolved against model_cameras whenever a model loads.
  std::string requested_camera_name;
  mujoco::studio::ViewerInputState viewer_input;
  bool view_mouse_focus = false;   // The 3D view has the mouse (drag) focus.
  bool pinch_mouse_focus = false;  // The 3D view has the multi-touch focus.
  float cam_speed = mujoco::studio::kMinFlySpeed;  // WASD fly speed.
  // The viewer's camera generation (ViewerInputState::camera_generation) as of
  // the last payload camera adopted; see client_camera.py. Invalid until this
  // page is the controller and has adopted one.
  uint32_t camera_generation = 0;
  bool camera_generation_valid = false;

  // The part of the canvas above the role bar, in logical pixels (x, y,
  // width, height): the 3D scene renders into it, 3D labels project into it,
  // and regular remote windows are clipped to it. Refreshed every frame from
  // the bar's height, which follows the font scale.
  ImVec4 scene_rect = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);

  Telemetry telemetry;

  // Main loop frame counters (MainLoopImpl): reconnect pacing for the state
  // WebSocket. (The session paces its own /ui claims by time.)
  int frame_count = 0;
  int last_state_retry_frame = 0;

  // Client framerate cap in Hz (0 for Uncapped; defaults to 60).
  int fps_cap = 60;
  double next_frame_time_ms = 0.0;

  // FIFO jitter buffer for state payloads received from the Python simulation
  // via WebSocket, plus a reusable scratch entry for popping on each frame.
  mujoco::studio::StateQueue state_queue;
  mujoco::studio::StateQueue::Entry scratch_state;

  // User-injected geoms received with the state payload.
  std::vector<mjvGeom> extra_geoms;

  // The simulations of a batch received with the state payload
  // (kTagBatchStates). The per-sim model fields are fetched separately (GET
  // /model?batch_fields) when the payload's fields sequence changes, and kept
  // across frames.
  mujoco::studio::BatchPayload batch;
  bool batch_fields_fetching = false;
  uint32_t batch_fields_wanted_seq = 0;
  uint32_t batch_fields_failed_seq = 0;
  int batch_fields_failures = 0;
  double next_batch_fields_retry_ms = 0.0;

  ModelDownloadStatus download_status;
  bool initial_model_loaded = false;
  // Wall-clock timestamp (emscripten_get_now ms) at which to retry a failed
  // initial /model fetch while /state remains accepted, or 0 if none scheduled.
  double next_initial_model_retry_ms = 0.0;

  AppCallbacks callbacks;
  RemoteUi remote_ui{callbacks};
  Session session{callbacks};
  DisconnectNotice disconnect_notice;
  RoleWindow role_window;
  GuiTheme theme = GuiTheme::kDark;

  ScreenshotQueue screenshots;
};
App g_app;

emscripten::val WebPage() { return emscripten::val::global("MuJoCoWebPage"); }

// Copies a rectangle of the WebGL canvas synchronously (while the current
// frame's drawing buffer is still intact) and delivers it via
// Module.onScreenshotCaptured; see captureCanvasScreenshot in
// web_client_page.js.
void CaptureCanvasScreenshot(int sx, int sy, int sw, int sh, int max_dim,
                             uint32_t generation, uint32_t request_id,
                             int include_ui, double sim_time) {
  EM_ASM(
      {
        MuJoCoWebPage.captureCanvasScreenshot(
            Module, $0, $1, $2, $3, $4, $5, $6, $7, $8);
      },
      sx, sy, sw, sh, max_dim, generation, request_id, include_ui, sim_time);
}
// WebSocket base URL matching the page origin, e.g. "ws://host:8080" or
// "wss://tunnel.example.com" behind an HTTPS tunnel. All viewer WebSockets
// are served as paths (/ui, /state) on the same host and port as the page
// itself, so exposing or tunneling that single port exposes the whole
// viewer.
std::string GetWsBaseUrl() {
  return WebPage().call<std::string>("getWsBaseUrl");
}

// Stable per-tab id sent with every WebSocket connect (?sid=...), letting the
// server tie this page's /ui and /state connections together. It lives in
// sessionStorage so it survives page reloads: on a model change every page
// reloads and the server restarts with the controller slot reserved for the
// previous controller's sid, a reload-stable id is what lets the controller
// keep control.
std::string GetSessionId() {
  static const std::string sid =
      WebPage().call<std::string>("getOrCreateSessionId");
  return sid;
}

std::string WsUrl(const char* path) {
  return GetWsBaseUrl() + path + "?sid=" + GetSessionId();
}

// Returns true if the Filament rendering context is initialized and ready for
// GPU texture uploads. The Renderer object is created in main() and is always
// non-null, but the Filament context is only initialized when Renderer::Init()
// is called from SetupScene after the async model fetch completes.
bool IsFilamentReady() {
  return g_app.renderer && g_app.model_holder && g_app.model_holder->ok();
}

void FetchBatchFields(uint32_t seq);
void ApplyBatchFields(const std::byte* data, size_t size);

// Enqueues a parsed state payload to be applied on the next rendered frame.
// Called via AppCallbacks::OnPayload after Session validates model CRC and
// payload readiness.
void ApplyStatePayload(const StatePayloadView& view) {
  // Physics state. While a new model is downloading, buffer it unconditionally
  // (the current model's state size is the old model's); MainLoopImpl checks
  // the size against the model actually in use right before mj_setState.
  if (view.physics != nullptr && g_app.initial_model_loaded &&
      !g_app.download_status.is_downloading) {
    mjModel* model = g_app.model_holder->model();
    const size_t expected_bytes =
        mj_stateSize(model, view.physics_spec) * sizeof(mjtNum);
    if (view.physics_bytes != expected_bytes) {
      LOG(Warning, "Physics state size mismatch (%zu != %zu); dropping",
          view.physics_bytes, expected_bytes);
      return;
    }
  }
  g_app.state_queue.Push(view);
}

constexpr double kBatchFieldsRetryDelayMs = 2000.0;
constexpr int kMaxBatchFieldsFailures = 2;  // initial try + one delayed retry

void ResetBatchFieldsRetry() {
  g_app.batch_fields_failed_seq = 0;
  g_app.batch_fields_failures = 0;
  g_app.next_batch_fields_retry_ms = 0.0;
}

void RecordBatchFieldsFailure() {
  if (g_app.batch_fields_wanted_seq == 0) {
    return;
  }
  if (g_app.batch_fields_failed_seq == g_app.batch_fields_wanted_seq) {
    ++g_app.batch_fields_failures;
  } else {
    g_app.batch_fields_failed_seq = g_app.batch_fields_wanted_seq;
    g_app.batch_fields_failures = 1;
  }
  g_app.next_batch_fields_retry_ms =
      g_app.batch_fields_failures < kMaxBatchFieldsFailures
          ? emscripten_get_now() + kBatchFieldsRetryDelayMs
          : 0.0;
}

// Fetches the per-sim model fields with sequence `seq` from the server (GET
// /model?batch_fields) unless a fetch is already in flight or `seq` is waiting
// on its retry delay / already exhausted retries. The response is kept only if
// it still carries the sequence the latest poses ask for; a stale one is
// dropped and the next poses trigger another fetch.
void FetchBatchFields(uint32_t seq) {
  if (g_app.batch_fields_fetching) {
    return;
  }
  if (seq == g_app.batch_fields_failed_seq) {
    if (g_app.batch_fields_failures >= kMaxBatchFieldsFailures ||
        emscripten_get_now() < g_app.next_batch_fields_retry_ms) {
      return;
    }
  } else if (g_app.batch_fields_failed_seq != 0) {
    ResetBatchFieldsRetry();
  }
  g_app.batch_fields_fetching = true;
  g_app.batch_fields_wanted_seq = seq;
  emscripten_fetch_attr_t attr;
  emscripten_fetch_attr_init(&attr);
  snprintf(attr.requestMethod, sizeof(attr.requestMethod), "GET");
  attr.attributes = EMSCRIPTEN_FETCH_LOAD_TO_MEMORY;
  attr.withCredentials = EM_TRUE;  // Same origin as the page.
  attr.onsuccess = [](emscripten_fetch_t* fetch) {
    g_app.batch_fields_fetching = false;
    ApplyBatchFields(reinterpret_cast<const std::byte*>(fetch->data),
                     static_cast<size_t>(fetch->numBytes));
    emscripten_fetch_close(fetch);
  };
  attr.onerror = [](emscripten_fetch_t* fetch) {
    g_app.batch_fields_fetching = false;
    RecordBatchFieldsFailure();
    LOG(Warning, "Fetching simulation fields failed (HTTP %d)", fetch->status);
    emscripten_fetch_close(fetch);
  };
  const std::string url = "/model?batch_fields&sid=" + GetSessionId();
  emscripten_fetch(&attr, url.c_str());
}

// Keeps a fetched per-simulation model fields payload if it is the one wanted.
void ApplyBatchFields(const std::byte* data, size_t size) {
  mujoco::studio::BatchModelFieldsHeader header;
  if (size < sizeof(header)) {
    RecordBatchFieldsFailure();
    LOG(Warning, "Malformed simulation fields payload (%zu bytes)", size);
    return;
  }
  memcpy(&header, data, sizeof(header));
  if (g_app.batch_fields_wanted_seq == 0 ||
      header.seq != g_app.batch_fields_wanted_seq) {
    return;  // Superseded or cleared across a model reload.
  }
  if (!g_app.batch.SetFields(data, size)) {
    RecordBatchFieldsFailure();
    LOG(Warning, "Malformed simulation fields payload (%zu bytes)", size);
    return;
  }
  ResetBatchFieldsRetry();
}

std::vector<std::string> CollectModelCameras(const mjModel* model) {
  std::vector<std::string> cameras;
  if (!model) return cameras;
  cameras.reserve(model->ncam);
  for (int i = 0; i < model->ncam; ++i) {
    const char* name = mj_id2name(model, mjOBJ_CAMERA, i);
    if (name != nullptr && name[0] != '\0') {
      cameras.emplace_back(name);
    } else {
      cameras.push_back("Camera " + std::to_string(i));
    }
  }
  return cameras;
}

void ApplySpectatorCameraMode(const mjModel* model) {
  if (!model) return;
  if (g_app.spectator_cam_mode >= kSpecCamModelBase &&
      g_app.spectator_cam_mode - kSpecCamModelBase >= model->ncam) {
    g_app.spectator_cam_mode = kSpecCamTumble;
  }
  if (g_app.session.Role() == SessionRole::kControlling) {
    return;
  }
  if (g_app.spectator_cam_mode == kSpecCamTumble) {
    mujoco::studio::SetCamera(model, &g_app.camera,
                              mujoco::studio::kTumbleCameraIdx);
  } else if (g_app.spectator_cam_mode == kSpecCamWasd) {
    mujoco::studio::SetCamera(model, &g_app.camera,
                              mujoco::studio::kFreeCameraIdx);
  } else if (g_app.spectator_cam_mode >= kSpecCamModelBase) {
    const int cam_id = g_app.spectator_cam_mode - kSpecCamModelBase;
    mujoco::studio::SetCamera(model, &g_app.camera, cam_id);
  }
  // kSpecCamFollow: the next state payload restores the controller's camera.
}

void SetSpectatorCameraMode(int mode) {
  const int max_mode =
      kSpecCamModelBase + static_cast<int>(g_app.model_cameras.size()) - 1;
  if (mode < 0 || mode > max_mode) {
    return;
  }
  if (mode < kSpecCamModelBase) {
    g_app.requested_camera_name.clear();
    if (mode == g_app.spectator_cam_mode) {
      return;
    }
  } else {
    g_app.requested_camera_name = g_app.model_cameras[mode - kSpecCamModelBase];
  }
  g_app.spectator_cam_mode = mode;
  if (!g_app.model_holder || !g_app.model_holder->ok()) {
    return;
  }
  ApplySpectatorCameraMode(g_app.model_holder->model());
}

// Moves g_app.camera from this frame's mouse drags/wheel and WASD/QE keys with
// the viewer's own camera controls (ux/camera_control.h), and returns whether
// the camera moved. `viewer_mouse_focus` and `viewer_keyboard_focus` tell
// whether the viewer's UI (for the controller) leaves the mouse/keyboard focus
// to the 3D view; this page's own local UI is checked here as well.
bool MoveLocalCamera(const mjModel* model, bool wasd, bool viewer_mouse_focus,
                     bool viewer_keyboard_focus) {
  mujoco::studio::CameraInput input = mujoco::studio::ReadImGuiCameraInput();
  const ImGuiIO& io = ImGui::GetIO();

  // Mouse motion is normalised by the scene rect (the canvas above the role
  // bar), the area the camera actually renders into, not the whole display.
  const ImVec4& rect = g_app.scene_rect;
  if (rect.z > 0 && rect.w > 0) {
    input.mouse_dx = io.MouseDelta.x / rect.z;
    input.mouse_dy = io.MouseDelta.y / rect.w;
    input.aspect_ratio = rect.z / rect.w;
  } else {
    input.mouse_focus = false;
  }

  const mujoco::studio::TouchGestureState* touch =
      g_app.window ? &g_app.window->GetTouchGesture() : nullptr;
  if (touch != nullptr && touch->active) {
    if (touch->just_started) {
      const ImVec2 origin(touch->origin_x, touch->origin_y);
      const bool in_scene = rect.z > 0 && rect.w > 0 && origin.x >= rect.x &&
                            origin.x < rect.x + rect.z && origin.y >= rect.y &&
                            origin.y < rect.y + rect.w;
      const bool local_hit =
          io.WantCaptureMouse || mujoco::studio::HitTestImGuiWindows(origin);
      const bool remote_hit =
          g_app.session.Role() == SessionRole::kControlling &&
          g_app.remote_ui.HitTest(origin);
      g_app.pinch_mouse_focus = in_scene && !local_hit && !remote_hit;
    }
    input.left_button = 0;
    input.right_button = 0;
    input.middle_button = 0;
    input.mouse_wheel = 0.0f;
    if (rect.z > 0 && rect.w > 0) {
      input.pinch_zoom = touch->pinch_log_scale;
      input.pan_dx = touch->pan_dx_px / rect.z;
      input.pan_dy = touch->pan_dy_px / rect.w;
      input.twist_angle = touch->twist_angle;
    }
    input.mouse_focus = g_app.pinch_mouse_focus;
  } else {
    g_app.pinch_mouse_focus = false;
    // The viewer's mouse focus arrives a round trip late, so whether the view
    // has the mouse focus for a drag is decided as it starts and kept until it
    // ends, as ImGui does for its own UI.
    const bool any_button =
        ((input.left_button | input.right_button | input.middle_button) &
         mujoco::studio::kButtonPressed) != 0;
    const bool any_clicked = ImGui::IsMouseClicked(ImGuiMouseButton_Left) ||
                             ImGui::IsMouseClicked(ImGuiMouseButton_Right) ||
                             ImGui::IsMouseClicked(ImGuiMouseButton_Middle);
    if (!any_button || any_clicked) {
      // Touchscreens have no hover stream before FingerDown, so the remote
      // server's `viewer_mouse_focus` still reflects the previous tap rather
      // than where this touch just landed. Hit-test the cached remote UI on
      // click frames for zero-RTT touch focus.
      bool effective_viewer_mouse_focus = viewer_mouse_focus;
      if (any_clicked && io.MouseSource == ImGuiMouseSource_TouchScreen &&
          g_app.session.Role() == SessionRole::kControlling &&
          g_app.remote_ui.RemoteDrawData() != nullptr) {
        effective_viewer_mouse_focus = !g_app.remote_ui.HitTest(io.MousePos);
      }
      const bool in_scene =
          rect.z > 0 && rect.w > 0 && io.MousePos.x >= rect.x &&
          io.MousePos.x < rect.x + rect.z && io.MousePos.y >= rect.y &&
          io.MousePos.y < rect.y + rect.w;
      g_app.view_mouse_focus =
          in_scene && effective_viewer_mouse_focus && input.mouse_focus;
    }
    input.mouse_focus = g_app.view_mouse_focus;
  }
  input.keyboard_focus = viewer_keyboard_focus && input.keyboard_focus;
  input.cad_navigation = g_app.role_window.cad_navigation;
  input.reverse_scroll = g_app.role_window.reverse_scroll;
  input.body_selected = g_app.session.Role() == SessionRole::kControlling &&
                        g_app.perturb.select > 0;

  bool moved =
      mujoco::studio::MoveCameraWithMouse(model, &g_app.camera, wasd, input);
  if (wasd) {
    moved |= mujoco::studio::MoveCameraWithKeys(model, &g_app.camera, input,
                                                &g_app.cam_speed);
  }
  return moved;
}

// Local camera control for a spectating page: keyboard shortcuts switch
// cameras in any mode, while mouse/touch and WASD movement apply only in the
// free modes. The controller moves its camera in HandleControllerCameraInput
// instead.
void HandleSpectatorCameraInput() {
  if (!g_app.model_holder || !g_app.model_holder->ok() ||
      g_app.download_status.is_downloading) {
    return;
  }
  if (!ImGui::GetIO().WantCaptureKeyboard) {
    const int max_mode =
        kSpecCamModelBase + static_cast<int>(g_app.model_cameras.size()) - 1;
    if (mujoco::studio::ImGui_IsChordJustPressed(ImGuiKey_Escape)) {
      SetSpectatorCameraMode(kSpecCamTumble);
    } else if (mujoco::studio::ImGui_IsChordJustPressed(
                   ImGuiKey_LeftBracket)) {
      SetSpectatorCameraMode(std::max(0, g_app.spectator_cam_mode - 1));
    } else if (mujoco::studio::ImGui_IsChordJustPressed(
                   ImGuiKey_RightBracket)) {
      SetSpectatorCameraMode(std::min(max_mode, g_app.spectator_cam_mode + 1));
    }
  }
  if (g_app.spectator_cam_mode == kSpecCamFollow ||
      g_app.spectator_cam_mode >= kSpecCamModelBase) {
    return;
  }
  const mjModel* model = g_app.model_holder->model();
  const bool wasd = g_app.spectator_cam_mode == kSpecCamWasd;

  // The camera can be fixed on entry (SetupScene honours the model's
  // vis.global.cameraid, and Follow Controller mirrors whatever camera the
  // controller uses), and mjv_moveCamera ignores fixed cameras. Coerce to a
  // free camera so the free modes always respond to input.
  if (g_app.camera.type == mjCAMERA_FIXED) {
    mjv_defaultFreeCamera(model, &g_app.camera);
    if (wasd) {
      mujoco::studio::SetCamera(model, &g_app.camera,
                                mujoco::studio::kFreeCameraIdx);
    }
  }

  MoveLocalCamera(model, wasd, /*viewer_mouse_focus=*/true,
                  /*viewer_keyboard_focus=*/true);
}

// Local camera control for the controlling page. Drags and scrolls over the 3D
// view, and WASD/QE keys in the free camera, move the camera here, at the
// page's frame rate rather than once per network round trip, with the same
// camera controls as the viewer, and the camera is then sent to the viewer.
// The viewer still receives the input (for picking, perturbation and
// shortcuts) but leaves the camera alone (see Viewer.client_camera).
void HandleControllerCameraInput() {
  if (!g_app.model_holder || !g_app.model_holder->ok() ||
      g_app.download_status.is_downloading) {
    return;
  }
  // Until the first payload as controller arrives, the camera (and generation)
  // is still the spectator's, and the viewer's would replace any move anyway.
  if (!g_app.camera_generation_valid) {
    return;
  }
  const mjModel* model = g_app.model_holder->model();
  const mujoco::studio::ViewerInputState& input = g_app.viewer_input;
  const bool wasd = input.camera_index == mujoco::studio::kFreeCameraIdx;
  if (MoveLocalCamera(model, wasd, input.mouse_focus != 0,
                      input.keyboard_focus != 0)) {
    g_app.session.SendCamera(g_app.camera, g_app.camera_generation);
  }
}

// Styles the browser's local ImGui context (the role bar and notices) with
// one of the Studio themes. Remembered in localStorage for spectators and
// reconnects; while this page controls, Studio pushes its active theme on /ui
// connect and View -> Theme changes, and picking a theme in the role bar sends
// it back over /ui (see RemoteUi::SendTheme).
constexpr char kThemeStorageKey[] = "mjwv_theme";
constexpr char kFpsCapStorageKey[] = "mjwv_fps_cap";

// The theme stored by a previous page load, or dark.
GuiTheme LoadTheme() {
  const std::string name =
      WebPage().call<std::string>("readStorage", std::string(kThemeStorageKey));
  return ParseTheme(name).value_or(GuiTheme::kDark);
}

void ApplyTheme(GuiTheme theme) {
  g_app.theme = theme;
  // SetupTheme sizes paddings from FontScaleDpi, which Window set for the
  // display's DPI. The font scale itself stays 1: browser zoom scales the
  // whole page, bar included.
  mujoco::studio::SetupTheme(theme);
  WebPage().call<void>("writeStorage", std::string(kThemeStorageKey),
                       std::string(ThemeKey(theme)));
}

// --- AppCallbacks method bodies (see the class declaration above App). ---

uintptr_t AppCallbacks::UploadTexture(uintptr_t current, const std::byte* rgba,
                                      uint32_t width, uint32_t height) {
  // All GUI textures are RGBA8. When rgba is nullptr this is a destruction
  // request and the format is ignored.
  const size_t num_bytes = width * height * 4;
  if (rgba) {
    return g_app.imgui_bridge->UploadImage(current, {rgba, num_bytes}, width,
                                           height);
  } else {
    return g_app.imgui_bridge->UploadImage(current, {}, width, height);
  }
}

bool AppCallbacks::GpuReady() { return IsFilamentReady(); }

void AppCallbacks::OnTheme(std::string_view theme_name) {
  if (std::optional<GuiTheme> theme = ParseTheme(theme_name);
      theme && *theme != g_app.theme) {
    ApplyTheme(*theme);
  }
}

void AppCallbacks::OnScreenshotRequest(uint32_t request_id, bool include_ui) {
  if (!g_app.remote_ui.HasSocket() ||
      g_app.remote_ui.ConnectionState() != RemoteUi::ReadyState::kOpen) {
    return;
  }
  if (!g_app.screenshots.Enqueue(request_id, include_ui,
                                 emscripten_get_now())) {
    if (!g_app.remote_ui.SendScreenshotError(
            request_id, include_ui, "Browser screenshot queue is full.")) {
      LOG(Warning, "Failed to send overflow reply for screenshot %u",
          request_id);
    }
  }
}

constexpr double kInitialModelRetryDelayMs = 2000.0;

bool AppCallbacks::ReadyForPayload() {
  return g_app.model_holder && g_app.model_holder->ok();
}

void AppCallbacks::OnPayload(const StatePayloadView& view) {
  ApplyStatePayload(view);
}

void AppCallbacks::OnModelChanged(uint32_t model_crc32) {
  // Mark downloading immediately so the main loop stops applying state updates
  // to the old (or placeholder) model while the new one downloads
  // asynchronously. The page loads the bundle from its cache when it was
  // prefetched (synchronously, so the payload that announced the switch
  // already applies to the new model), and fetches it by crc32 otherwise. The
  // crc32 crosses as a signed int; the page restores the unsigned value.
  g_app.next_initial_model_retry_ms = 0.0;
  g_app.download_status = ModelDownloadStatus{};
  g_app.download_status.is_downloading = true;
  g_app.state_queue.Clear();
  g_app.batch.ClearStates();
  g_app.batch.ClearFields();
  g_app.batch_fields_wanted_seq = 0;
  ResetBatchFieldsRetry();
  EM_ASM({ reloadModel($0); }, model_crc32);
}

void AppCallbacks::ConnectRemoteUi() {
  g_app.screenshots.Invalidate();
  g_app.remote_ui.Connect(OpenWebSocket(WsUrl("/ui")));
}

void AppCallbacks::ShutdownRemoteUi() {
  g_app.screenshots.Invalidate();
  g_app.remote_ui.Shutdown();
}

void AppCallbacks::OnRoleChanged(SessionRole role) {
  if (role == SessionRole::kSpectating && g_app.initial_model_loaded &&
      g_app.spectator_cam_mode >= kSpecCamModelBase && g_app.model_holder &&
      g_app.model_holder->ok()) {
    ApplySpectatorCameraMode(g_app.model_holder->model());
  }
}

void AppCallbacks::SetCameraMode(int mode) { SetSpectatorCameraMode(mode); }

void AppCallbacks::SetFpsCap(int fps_cap) {
  fps_cap = std::max(0, fps_cap);
  g_app.fps_cap = fps_cap;
  g_app.next_frame_time_ms = 0.0;
  WebPage().call<void>("writeStorage", std::string(kFpsCapStorageKey),
                       std::to_string(fps_cap));
}

void BuildBrowserGui() {
  // Refresh the byte-rate telemetry the role bar shows.
  const double now = ImGui::GetTime();
  if (now - g_app.telemetry.last_rate_time >= 1.0) {
    g_app.telemetry.gui_bytes_per_sec = g_app.remote_ui.ConsumeByteCount();
    g_app.telemetry.sim_bytes_per_sec = g_app.session.ConsumeByteCount();
    g_app.telemetry.last_rate_time = now;
  }

  const double last_msg = g_app.session.LastMessageTime();
  const double stale_sec =
      last_msg > 0 ? emscripten_get_now() / 1000.0 - last_msg : -1.0;
  g_app.disconnect_notice.Draw(g_app.session.ServerCloseCode(),
                               g_app.session.ServerCloseReason().c_str(),
                               stale_sec, g_app.download_status.is_downloading,
                               g_app.role_window.BarHeight());

  SessionView view;
  g_app.session.FillView(&view);
  view.gui_bytes_per_sec = g_app.telemetry.gui_bytes_per_sec;
  view.sim_bytes_per_sec = g_app.telemetry.sim_bytes_per_sec;
  view.have_remote_frame = g_app.remote_ui.RemoteDrawData() != nullptr;
  view.seconds_since_last_payload = stale_sec;
  view.camera_mode = g_app.spectator_cam_mode;
  view.model_cameras = g_app.model_cameras;
  view.fps_cap = g_app.fps_cap;
  view.is_downloading = g_app.download_status.is_downloading;
  view.bytes_downloaded = g_app.download_status.bytes_downloaded;
  view.total_bytes = g_app.download_status.total_bytes;
  view.retry_count = g_app.download_status.retry_count;
  // The session is the SessionActions implementation: the role window's
  // intents land there directly.
  GuiTheme theme = g_app.theme;
  g_app.role_window.Draw(view, g_app.session, &theme);
  if (theme != g_app.theme) {
    ApplyTheme(theme);
    g_app.remote_ui.SendTheme(ThemeKey(theme));
  }
}

// The canvas's backing store in device pixels: the render target, the
// scene viewport and the UI's orthographic camera all have to be exactly
// this size. SDL sizes it to floor(css size * devicePixelRatio) on each
// axis, so with a fractional ratio the height is not the CSS height times
// the width's scale: that lands one row short for about a quarter of all
// window sizes, which left the top row of the canvas unrendered (a dark
// line above the menu bar) and squashed the UI pass by a row so its bottom
// edges landed between pixels.
static int FramebufferWidth() { return g_app.window->GetDrawableWidth(); }
static int FramebufferHeight() { return g_app.window->GetDrawableHeight(); }

// The scene's viewport in framebuffer pixels (GL convention: origin at the
// bottom-left): the window minus the role bar along the bottom. The bar's
// inset is floored so that at a fractional DPI scale the scene reaches at
// most one pixel under the opaque bar rather than leaving a gap above it.
static mjrRect SceneViewport(int width, int height) {
  const float scale_y = static_cast<float>(height) /
                        static_cast<float>(g_app.window->GetHeight());
  const int bar_px =
      static_cast<int>(std::floor(g_app.role_window.BarHeight() * scale_y));
  const int scene_height = std::max(1, height - bar_px);
  return {0, height - scene_height, width, scene_height};
}

static mujoco::Renderer::View GetSceneView() {
  const mjModel* model = g_app.model_holder->model();
  const mjData* data = g_app.model_holder->data();
  const int width = FramebufferWidth();
  const int height = FramebufferHeight();

  mujoco::Renderer::View view;
  view.scene = g_app.renderer->GetSceneHandle("studio");
  // The renderer truncates rel_viewport * target size to whole pixels; the
  // half pixel keeps float error from landing one pixel short of the bar.
  const mjrRect viewport = SceneViewport(width, height);
  const float aspect_ratio = viewport.height > 0
                                 ? static_cast<float>(viewport.width) /
                                       static_cast<float>(viewport.height)
                                 : 1.0f;
  view.camera =
      mujoco::studio::ViewCamera(model, data, &g_app.camera, aspect_ratio);
  if (g_app.camera.type != mjCAMERA_FREE) {
    if (const mujoco::studio::BatchView* batch = g_app.batch.view();
        batch != nullptr && batch->active_sim >= 0 &&
        batch->active_sim < batch->nsim && batch->offsets != nullptr) {
      const float* offset = batch->offsets + 3 * batch->active_sim;
      view.camera.pos[0] += offset[0];
      view.camera.pos[1] += offset[1];
      view.camera.pos[2] += offset[2];
    }
  }
  view.rel_viewport[1] = (viewport.bottom + 0.5f) / height;
  view.rel_viewport[3] = (viewport.height + 0.5f) / height;
  view.draw_mode = g_app.draw_mode;
  view.render_opts = g_app.render_opts;
  return view;
}

static mujoco::Renderer::View GetUxView() {
  const int width = FramebufferWidth();
  const int height = FramebufferHeight();

  mujoco::Renderer::View view;
  view.scene = g_app.renderer->GetSceneHandle("ux");
  view.render_opts.post_processing = false;
  view.render_opts.shadow.type = mjSHADOW_TYPE_NONE;
  view.camera.orthographic = true;
  view.camera.pos[0] = 0.0f;
  view.camera.pos[1] = 0.0f;
  view.camera.pos[2] = 1.0f;
  view.camera.forward[0] = 0.0f;
  view.camera.forward[1] = 0.0f;
  view.camera.forward[2] = -1.0f;
  view.camera.up[0] = 0.0f;
  view.camera.up[1] = 1.0f;
  view.camera.up[2] = 0.0f;
  view.camera.frustum_top = 0.0f;
  view.camera.frustum_near = 0.0f;
  view.camera.frustum_far = 1.0f;
  view.camera.frustum_center = width / 2.0f;
  view.camera.frustum_width = width / 2.0f;
  view.camera.frustum_bottom = height;
  return view;
}

//=================================================================================================
// Main loop — called once per frame.
//=================================================================================================
void MainLoopImpl();

void MainLoop() {
  // An exception escaping the requestAnimationFrame callback kills the main
  // loop silently causing the canvas to freeze on the last rendered frame and
  // input capture to stop with only an opaque "Uncaught <ptr>" in the console.
  // Here we catch, log, and stop explicitly instead.
  try {
    MainLoopImpl();
  } catch (const std::exception& e) {
    LOG(Error, "FATAL: uncaught exception in MainLoop: %s", e.what());
    emscripten_cancel_main_loop();
  } catch (...) {
    LOG(Error, "FATAL: uncaught non-std exception in MainLoop");
    emscripten_cancel_main_loop();
  }
}

void MainLoopImpl() {
  if (g_app.fps_cap > 0) {
    const double now_ms = emscripten_get_now();
    const double period_ms = 1000.0 / static_cast<double>(g_app.fps_cap);
    // Allow 2ms of VSync timestamp jitter so a 60 FPS cap on a 60Hz display
    // never skips a VSync, while cleanly throttling on 120Hz+ displays.
    if (g_app.next_frame_time_ms > 0.0 &&
        now_ms + 2.0 < g_app.next_frame_time_ms) {
      return;
    }
    if (g_app.next_frame_time_ms <= 0.0 ||
        now_ms - g_app.next_frame_time_ms > period_ms) {
      g_app.next_frame_time_ms = now_ms + period_ms;
    } else {
      g_app.next_frame_time_ms += period_ms;
    }
  }

  g_app.frame_count++;

  // Session upkeep (the liveness heartbeat).
  g_app.session.Update();

  // Reconnect the state WebSocket if it dropped. Receiving a payload with a
  // different model identity then triggers a page reload (Session). Deliberate
  // server closes (session full, inactivity, the viewer stopped with an error)
  // are transient; retry them too, using a gentler pace.
  const int state_retry_interval =
      g_app.session.ServerCloseCode() != 0 ? 300 : 60;
  if (!g_app.session.HasSocket() && g_app.model_holder &&
      g_app.model_holder->ok() && !g_app.download_status.is_downloading &&
      g_app.frame_count - g_app.last_state_retry_frame > state_retry_interval) {
    g_app.last_state_retry_frame = g_app.frame_count;
    LOG(Info, "State WebSocket down; reconnecting...");
    g_app.session.Connect(OpenWebSocket(WsUrl("/state")));
  }

  // Retry a failed initial /model fetch while /state stays accepted so a
  // transient network blip does not leave the viewer stuck on an empty scene.
  if (!g_app.initial_model_loaded && !g_app.download_status.is_downloading &&
      g_app.session.SessionAccepted() &&
      g_app.next_initial_model_retry_ms > 0.0 &&
      emscripten_get_now() >= g_app.next_initial_model_retry_ms) {
    if (std::optional<uint32_t> crc = g_app.session.ModelCrc32()) {
      LOG(Info, "Retrying initial model download...");
      g_app.callbacks.OnModelChanged(*crc);
    }
  }

  // Pass the remote UI (/ui) WebSocket state to the session state machine.
  // The session uses this to manage attempts to claim the single controller
  // slot, handle retry pacing if a claim is rejected or dropped, and drive role
  // transitions (Controlling vs Spectating).
  RemoteUiState ui_state = RemoteUiState::kNoSocket;
  if (g_app.remote_ui.HasSocket()) {
    switch (g_app.remote_ui.ConnectionState()) {
      case RemoteUi::ReadyState::kOpen:
        ui_state = g_app.remote_ui.IsSessionAccepted()
                       ? RemoteUiState::kOpen
                       : RemoteUiState::kConnecting;
        break;
      case RemoteUi::ReadyState::kClosed:
      case RemoteUi::ReadyState::kError:
        ui_state = RemoteUiState::kClosedOrError;
        break;
      default:
        ui_state = RemoteUiState::kConnecting;
        break;
    }
  }
  if (ui_state == RemoteUiState::kClosedOrError &&
      g_app.screenshots.HasActive()) {
    // Drop queued/in-flight captures immediately rather than waiting for the
    // reconnect retry delay, since the server already failed them on close.
    g_app.screenshots.Invalidate();
  }
  g_app.session.HandleRemoteUiState(ui_state, g_app.remote_ui.CloseCode());

  // Process incoming UI data BEFORE the ImGui frame: textures and draw
  // frames must be ready before we start the local ImGui frame and render.
  // The role bar's height (it follows the font scale) sets `scene_rect` above
  // the bar; the remote UI receives the full viewport size alongside the role
  // bar bounds so regular windows clip above the bar while the embedded
  // StatusBar renders in `status_bar_window`.
  if (g_app.window) {
    const float win_w = static_cast<float>(g_app.window->GetWidth());
    const float win_h = static_cast<float>(g_app.window->GetHeight());
    const float bar_h = g_app.role_window.BarHeight();
    g_app.scene_rect = ImVec4(0.0f, 0.0f, win_w, std::max(0.0f, win_h - bar_h));
    g_app.remote_ui.SetScreenArea(win_w, win_h);
    g_app.remote_ui.SetStatusBarBounds(bar_h,
                                       g_app.role_window.StatusBarWindow());
  }
  g_app.remote_ui.ReceiveAndProcessCommands(g_app.frame_count);

  // Event loop and ImGui NewFrame via window abstraction.
  mujoco::studio::Window::Status status = g_app.window->NewFrame();
  if (status == mujoco::studio::Window::kQuitting) {
    // NewFrame() started an ImGui frame; end it before bailing out.
    ImGui::EndFrame();
    emscripten_cancel_main_loop();
    return;
  }

  // For the controller, the camera moves here (HandleControllerCameraInput) and
  // is sent to the headless viewer, while all other scene interaction
  // (perturbation, picking) is handled by the viewer: CaptureAndSendInput()
  // forwards this frame's input over /ui, and the resulting state streams back
  // over the state WebSocket (see ApplyStatePayload). Spectators have no input
  // channel; in a free camera mode they drive their local camera directly.
  g_app.remote_ui.CaptureAndSendInput();
  if (g_app.session.Role() == SessionRole::kControlling) {
    if (!ImGui::GetIO().WantCaptureMouse) {
      ImGui::SetMouseCursor(g_app.remote_ui.MouseCursor());
    }
    HandleControllerCameraInput();
  } else {
    g_app.camera_generation_valid = false;
    if (g_app.session.Role() == SessionRole::kSpectating) {
      HandleSpectatorCameraInput();
    }
  }

  BuildBrowserGui();
  // Refresh the remote status-bar clip rect immediately so any resize or
  // role-cluster width change this frame never overlaps local bar controls.
  if (g_app.window) {
    g_app.remote_ui.SetStatusBarBounds(g_app.role_window.BarHeight(),
                                       g_app.role_window.StatusBarWindow());
  }

  // Sync the 3D scene before ImGui::Render() because ModelScene::Sync() calls
  // DrawTextAt, which emits 3D label text into the active ImGui frame via
  // ImGui::Begin("labels", ...).
  bool can_submit = false;
  if (g_app.renderer && g_app.model_holder && g_app.model_holder->ok()) {
    // Pop one queued state payload per rendered frame so network micro-bursts
    // play out smoothly across consecutive VSync intervals with physics state,
    // camera, perturbation, options, and extra geoms kept in sync.
    if (g_app.initial_model_loaded && !g_app.download_status.is_downloading &&
        g_app.state_queue.Pop(&g_app.scratch_state)) {
      mjModel* model = g_app.model_holder->model();
      mjData* data = g_app.model_holder->data();
      if (g_app.scratch_state.has_render_state) {
        const mujoco::studio::RenderStateView& rs =
            g_app.scratch_state.render_state;
        // Spectators in a free camera mode keep their own local camera, and
        // those in Follow Controller mirror the controller's camera. The
        // controller moves its camera itself and sends it to the viewer, so the
        // payload camera is mostly an echo of one it sent; it adopts it only
        // when the viewer changed the camera itself (a new generation, see
        // client_camera.py), e.g. from a camera shortcut or the view gizmo.
        bool adopt_camera;
        if (g_app.session.Role() == SessionRole::kControlling) {
          const uint32_t generation =
              g_app.scratch_state.viewer_input.camera_generation;
          adopt_camera = !g_app.camera_generation_valid ||
                         generation != g_app.camera_generation;
          g_app.camera_generation = generation;
          g_app.camera_generation_valid = true;
        } else {
          adopt_camera = g_app.session.Role() != SessionRole::kSpectating ||
                         g_app.spectator_cam_mode == kSpecCamFollow;
          // Adopt again once controlling.
          g_app.camera_generation_valid = false;
        }
        if (adopt_camera) {
          g_app.camera = rs.camera;
        } else if (g_app.session.Role() == SessionRole::kSpectating &&
                   g_app.spectator_cam_mode >= kSpecCamModelBase) {
          const int cam_id = g_app.spectator_cam_mode - kSpecCamModelBase;
          if (cam_id < model->ncam && (g_app.camera.type != mjCAMERA_FIXED ||
                                       g_app.camera.fixedcamid != cam_id)) {
            mujoco::studio::SetCamera(model, &g_app.camera, cam_id);
          }
        }
        g_app.perturb = rs.perturb;
        g_app.vis_options = rs.vis_options;
        model->opt = rs.opt;
        model->vis = rs.vis;
        model->stat = rs.stat;
        g_app.render_opts = rs.render_opts;
        g_app.draw_mode = static_cast<mjrDrawMode>(rs.draw_mode);
      }
      if (!g_app.scratch_state.state.empty()) {
        const size_t expected_size =
            static_cast<size_t>(mj_stateSize(model, g_app.scratch_state.sig));
        if (g_app.scratch_state.state.size() == expected_size) {
          mj_setState(model, data, g_app.scratch_state.state.data(),
                      g_app.scratch_state.sig);
          mj_forward(model, data);
        }
      }
      g_app.extra_geoms.swap(g_app.scratch_state.extra_geoms);
      g_app.viewer_input = g_app.scratch_state.viewer_input;
      g_app.batch.ClearStates();
      if (!g_app.scratch_state.has_batch_states) {
        g_app.batch.ClearFields();
        ResetBatchFieldsRetry();
      } else if (g_app.batch.SetStates(g_app.scratch_state.batch_states.data(),
                                       g_app.scratch_state.batch_states.size(),
                                       model)) {
        if (g_app.batch.header().fields_seq == 0) {
          g_app.batch.ClearFields();
          ResetBatchFieldsRetry();
        }
      }
    }

    if (g_app.initial_model_loaded && !g_app.download_status.is_downloading &&
        g_app.batch.has_states()) {
      const mujoco::studio::BatchStatesHeader& h = g_app.batch.header();
      if (h.fields_seq != 0 &&
          (!g_app.batch.has_fields() ||
           h.fields_seq != g_app.batch.fields_seq() ||
           h.nsim != g_app.batch.fields_nsim())) {
        FetchBatchFields(h.fields_seq);
      }
    }

    const int width = FramebufferWidth();
    const int height = FramebufferHeight();
    if (width > 0 && height > 0) {
      g_app.renderer->ResizeRenderTarget(mujoco::Renderer::kWindowRenderTarget,
                                         width, height);

      if (g_app.model_scene) {
        g_app.model_scene->Sync(
            g_app.model_holder->model(), g_app.model_holder->data(),
            SceneViewport(width, height), &g_app.vis_options, &g_app.perturb,
            &g_app.camera, std::span(g_app.extra_geoms), g_app.batch.view());
      }
      can_submit = true;
    }
  }

  // Finalize the local ImGui draw data. ImguiBridge::Update() will call
  // ImGui::Render() again, but that is a no-op once the frame has already been
  // rendered.
  ImGui::Render();

  // Inject remote draw lists into the local ImDrawData so that Filament's
  // ImguiBridge renders them alongside the local UI. 3D scene labels render
  // behind remote UI, and browser-local UI (role/disconnect overlays) renders
  // in the foreground. Note that ImGui::GetDrawData() is only valid after
  // ImGui::Render() and until the next call to ImGui::NewFrame().
  ImDrawData* remote_draw_data = g_app.remote_ui.RemoteDrawData();
  if (remote_draw_data && remote_draw_data->Valid &&
      g_app.session.Role() == SessionRole::kControlling) {
    ImDrawData* local_draw_data = ImGui::GetDrawData();
    if (local_draw_data) {
      // Save local draw lists.
      ImVector<ImDrawList*> local_lists;
      local_lists.reserve(local_draw_data->CmdLists.Size);
      for (int i = 0; i < local_draw_data->CmdLists.Size; ++i) {
        local_lists.push_back(local_draw_data->CmdLists[i]);
      }

      // Clear and rebuild in back-to-front order:
      // 1. 3D scene labels.
      // 2. Opaque bottom bar backdrop (behind the embedded remote StatusBar).
      // 3. Regular remote windows and embedded StatusBar.
      // 4. Local bottom bar clusters (left/right controls or fallback bar).
      // 5. Remote popups and tooltips (so they draw above the bar clusters).
      // 6. Local overlays (combo popups, toasts, disconnect notices).
      local_draw_data->CmdLists.resize(0);
      local_draw_data->TotalVtxCount = 0;
      local_draw_data->TotalIdxCount = 0;

      auto is_label_list = [](const ImDrawList* list) {
        return list->_OwnerName != nullptr &&
               std::strncmp(list->_OwnerName, "labels", 6) == 0;
      };
      auto is_bar_bg_list = [](const ImDrawList* list) {
        return list->_OwnerName != nullptr &&
               std::strcmp(list->_OwnerName, "##RoleBarBg") == 0;
      };
      auto is_bar_cluster_list = [](const ImDrawList* list) {
        return list->_OwnerName != nullptr &&
               (std::strcmp(list->_OwnerName, "##RoleBarLeft") == 0 ||
                std::strcmp(list->_OwnerName, "##RoleBarRight") == 0 ||
                std::strcmp(list->_OwnerName, "##RoleBar") == 0);
      };

      // 1. 3D scene labels (background).
      for (int i = 0; i < local_lists.Size; ++i) {
        if (is_label_list(local_lists[i])) {
          local_draw_data->AddDrawList(local_lists[i]);
        }
      }

      // 2. Opaque bottom bar backdrop (behind remote StatusBar).
      for (int i = 0; i < local_lists.Size; ++i) {
        if (is_bar_bg_list(local_lists[i])) {
          local_draw_data->AddDrawList(local_lists[i]);
        }
      }

      // 3. Regular remote windows and embedded StatusBar.
      for (int i = 0; i < remote_draw_data->CmdLists.Size; ++i) {
        if (!g_app.remote_ui.IsOverlayList(i)) {
          local_draw_data->AddDrawList(remote_draw_data->CmdLists[i]);
        }
      }

      // 4. Local bottom bar clusters.
      for (int i = 0; i < local_lists.Size; ++i) {
        if (is_bar_cluster_list(local_lists[i])) {
          local_draw_data->AddDrawList(local_lists[i]);
        }
      }

      // 5. Remote popups and tooltips (above local bar clusters).
      for (int i = 0; i < remote_draw_data->CmdLists.Size; ++i) {
        if (g_app.remote_ui.IsOverlayList(i)) {
          local_draw_data->AddDrawList(remote_draw_data->CmdLists[i]);
        }
      }

      // 6. Foreground local overlays (local combo popups, toasts, notices).
      for (int i = 0; i < local_lists.Size; ++i) {
        if (!is_label_list(local_lists[i]) && !is_bar_bg_list(local_lists[i]) &&
            !is_bar_cluster_list(local_lists[i])) {
          local_draw_data->AddDrawList(local_lists[i]);
        }
      }
    }
  }

  // Render the scene and all ImGui UI (local and remote), fulfilling at most
  // one pending screenshot request per frame while the drawing buffer is live.
  if (can_submit) {
    g_app.imgui_bridge->Update();

    // Service at most one capture per frame once a model is loaded and not
    // mid-switch, avoiding the emscripten_get_now() JS call on idle frames.
    const mujoco::Renderer::View views[] = {GetSceneView(), GetUxView()};
    ScreenshotQueue::NextAction shot;
    if (g_app.screenshots.HasPending()) {
      const bool ui_ready =
          g_app.remote_ui.HasSocket() &&
          g_app.remote_ui.ConnectionState() == RemoteUi::ReadyState::kOpen &&
          g_app.remote_ui.IsSessionAccepted();
      const bool model_ready =
          g_app.initial_model_loaded && !g_app.download_status.is_downloading;
      shot = g_app.screenshots.PopReady(
          emscripten_get_now(),
          {
              .ui_ready = ui_ready,
              .model_ready = model_ready,
              .is_controlling =
                  g_app.session.Role() == SessionRole::kControlling,
              .have_remote_ui = remote_draw_data != nullptr,
              .sim_time = model_ready ? g_app.model_holder->data()->time : 0.0,
          });
      if (shot.kind == ScreenshotQueue::NextAction::Kind::kReject) {
        // Fail immediately instead of waiting for the server's 10 s timeout.
        if (!g_app.remote_ui.SendScreenshotError(
                shot.request_id, shot.include_ui, shot.error)) {
          LOG(Warning, "Failed to send error reply for screenshot %u",
              shot.request_id);
        }
      }
    }
    const bool do_capture =
        shot.kind == ScreenshotQueue::NextAction::Kind::kCapture;

    // Only a scene-only capture needs an extra pass before drawing the UI.
    if (do_capture && !shot.include_ui) {
      const int height = FramebufferHeight();
      const mjrRect vp = SceneViewport(FramebufferWidth(), height);
      g_app.renderer->Render(std::span(views).first(1));
      CaptureCanvasScreenshot(vp.left,
                              GlViewportTopY(height, vp.bottom, vp.height),
                              vp.width, vp.height, kMaxScreenshotDim,
                              shot.generation, shot.request_id, 0,
                              shot.sim_time);
    }

    // Present the same full frame whether or not a capture was requested.
    g_app.renderer->Render(views);
    if (do_capture && shot.include_ui) {
      CaptureCanvasScreenshot(0, 0, FramebufferWidth(), FramebufferHeight(),
                              kMaxScreenshotDim, shot.generation,
                              shot.request_id, 1, shot.sim_time);
    }
  }

  g_app.window->Present();
}

void SetupScene(mjModel* m) {
  g_app.model_scene.reset();
  g_app.batch.ClearStates();
  g_app.batch.ClearFields();
  g_app.batch_fields_wanted_seq = 0;
  ResetBatchFieldsRetry();
  if (m) {
    // 3D labels project into the scene rect, not the whole window: the
    // scene renders above the role bar.
    g_app.model_scene = std::make_unique<mujoco::studio::BatchedModelScene>(
        g_app.renderer->GetContext(), g_app.renderer->GetScene("studio"), m,
        [](const char* text, float x, float y, float z) {
          mujoco::studio::DrawTextAtInRect(text, x, y, z, g_app.scene_rect);
        });
    mjrf_modelRenderOpts(&g_app.render_opts, m);
  }

  // Upload any CPU-buffered streamed UI textures without GPU handles yet.
  g_app.remote_ui.UpdateTextures();

  g_app.model_cameras = CollectModelCameras(m);

  // Only initialize default camera/perturb/vis_options on the initial model
  // load; on subsequent model reloads, keep the current camera and visual
  // state streamed from the Python viewer so the view does not snap to the
  // default camera for a frame.
  if (!g_app.initial_model_loaded) {
    mjv_defaultPerturb(&g_app.perturb);
    mjv_defaultCamera(&g_app.camera);
    mjv_defaultOption(&g_app.vis_options);

    const int model_cam = m->vis.global.cameraid;
    if (model_cam >= 0 && model_cam < m->ncam) {
      mujoco::studio::SetCamera(m, &g_app.camera, model_cam);
    } else {
      mjv_defaultFreeCamera(m, &g_app.camera);
    }
  }

  // Resolve any requested model camera (from ?camera=... or a previous model's
  // selection) against the loaded model's cameras, without letting built-in
  // mode names shadow model cameras named e.g. "follow" or "free".
  if (m && !g_app.requested_camera_name.empty()) {
    auto it = std::find(g_app.model_cameras.begin(), g_app.model_cameras.end(),
                        g_app.requested_camera_name);
    if (it != g_app.model_cameras.end()) {
      g_app.spectator_cam_mode =
          kSpecCamModelBase +
          static_cast<int>(it - g_app.model_cameras.begin());
      ApplySpectatorCameraMode(m);
    } else if (g_app.initial_model_loaded &&
               g_app.spectator_cam_mode >= kSpecCamModelBase) {
      g_app.spectator_cam_mode = kSpecCamTumble;
      ApplySpectatorCameraMode(m);
    }
  } else if (m && g_app.spectator_cam_mode >=
                      kSpecCamModelBase +
                          static_cast<int>(g_app.model_cameras.size())) {
    g_app.spectator_cam_mode = kSpecCamTumble;
    ApplySpectatorCameraMode(m);
  } else if (m && !g_app.initial_model_loaded &&
             g_app.spectator_cam_mode == kSpecCamWasd) {
    ApplySpectatorCameraMode(m);
  }
}

// Holds assets that the resource providers below resolve without a
// filesystem: Filament assets and local ImGui fonts pushed in by the page via
// the registerAsset() binding (owned copies), and the by-reference textures of
// the current model bundle (non-owning views into the download buffer, see
// RegisterBundledTextures).
class AssetRegistry {
 public:
  static AssetRegistry& Instance() {
    static AssetRegistry instance;
    return instance;
  }

  // Registers an owned copy of `contents`.
  void RegisterAsset(std::string filename, std::string contents) {
    std::string& owned = owned_[filename];
    owned = std::move(contents);
    assets_[std::move(filename)] = owned;
  }

  // Registers a view of `contents`, which the caller must keep alive until the
  // asset is cleared again.
  void RegisterAssetView(std::string filename, std::string_view contents) {
    assets_[std::move(filename)] = contents;
  }

  // Removes every asset whose name starts with `prefix`.
  void ClearPrefix(std::string_view prefix) {
    std::erase_if(assets_, [prefix](const auto& kv) {
      return std::string_view(kv.first).starts_with(prefix);
    });
    std::erase_if(owned_, [prefix](const auto& kv) {
      return std::string_view(kv.first).starts_with(prefix);
    });
  }

  // Looks up "<provider>:<filename>"; empty if unknown.
  std::string_view Get(std::string_view filename) const {
    filename = filename.substr(filename.find_first_of(':') + 1);
    auto it = assets_.find(std::string(filename));
    return it != assets_.end() ? it->second : std::string_view();
  }

 private:
  std::unordered_map<std::string, std::string_view> assets_;
  std::unordered_map<std::string, std::string> owned_;
};

// Prefix of the AssetRegistry names of the current model's textures.
constexpr std::string_view kBundledTexturePrefix = "tex_";

// Makes the by-reference textures shipped in `bundle` loadable by `m`.
//
// mj_loadTexture() (called for every by-reference texture when SetupScene()
// builds the scene) opens m->paths + tex_pathadr[i] with no VFS, so the only
// hook the browser has is a resource provider selected by URI prefix. Each
// texture's path is therefore rewritten to "asset:tex_<i><ext>" and its bytes
// registered under that name. The names are deliberately flat: the VFS would
// try to mount any ".mjz/" segment of the original path as an archive. The
// extension is kept so the content type can still be derived from it.
//
// The rewritten paths live in g_app.model_paths. Only m->paths is redirected
// there; m->npaths is left alone so the model stays consistent with its own
// buffer for mj_sizeModel/mj_copyModel/mj_saveModel, which would all still
// see the original paths.
static void RegisterBundledTextures(mjModel* m,
                                    const mujoco::studio::ModelBundleView& b) {
  std::vector<char>& paths = g_app.model_paths;
  paths.assign(m->paths, m->paths + m->npaths);
  bool rewritten = false;
  for (int i = 0; i < m->ntex; ++i) {
    if (m->tex_adr[i] != -1 || m->tex_pathadr[i] < 0) continue;
    std::string_view path(m->paths + m->tex_pathadr[i]);
    auto it = std::find_if(b.resources.begin(), b.resources.end(),
                           [path](const auto& r) { return r.path == path; });
    if (it == b.resources.end()) {
      LOG(Warning, "Texture %d (%.*s) is not in the model bundle", i,
          static_cast<int>(path.size()), path.data());
      continue;
    }
    size_t dot = path.find_last_of('.');
    size_t slash = path.find_last_of("/\\");
    std::string_view ext =
        dot != std::string_view::npos &&
                (slash == std::string_view::npos || dot > slash)
            ? path.substr(dot)
            : std::string_view();
    std::string name = std::string(kBundledTexturePrefix) + std::to_string(i) +
                       std::string(ext);
    AssetRegistry::Instance().RegisterAssetView(
        name,
        std::string_view(reinterpret_cast<const char*>(it->data), it->size));
    const std::string uri = "asset:" + name;
    m->tex_pathadr[i] = static_cast<int>(paths.size());
    paths.insert(paths.end(), uri.begin(), uri.end());
    paths.push_back('\0');
    rewritten = true;
  }
  if (rewritten) m->paths = paths.data();
}

// Parses a model bundle and installs its model; returns the bundle's crc32
// (the identity the state payloads carry), or 0 on failure.
uint32_t ParseModelBufferImpl(const char* data, size_t size) {
  LOG(Info, "Fetched model bundle, size: %zu", size);
  mujoco::studio::ModelBundleView bundle;
  if (!mujoco::studio::ParseModelBundle(data, size, &bundle)) {
    LOG(Error, "Failed to load model: malformed model bundle");
    return 0;
  }
  LOG(Info, "Model bundle: %zu byte MJB, %zu texture file(s)", bundle.mjb_size,
      bundle.resources.size());
  g_app.model_holder = mujoco::studio::ModelHolder::FromBuffer(
      std::span<const std::byte>(bundle.mjb, bundle.mjb_size),
      "application/mjb", "model.mjb");
  if (g_app.model_holder && g_app.model_holder->ok()) {
    mjModel* m = g_app.model_holder->model();
    if (m && m->name_pluginadr) {
      for (int i = 0; i < m->nplugin; ++i) {
        if (m->name_pluginadr[i] < 0) continue;
        std::string_view iname(m->names + m->name_pluginadr[i]);
        if (iname.empty()) continue;
        for (int s = 0; s < mjp_pluginCount(); ++s) {
          const mjpPlugin* p = mjp_getPluginAtSlot(s);
          if (!p || !p->name) continue;
          std::string_view pname(p->name);
          if (pname == iname ||
              (pname.size() > iname.size() && pname.ends_with(iname) &&
               pname[pname.size() - iname.size() - 1] == '.')) {
            m->plugin[i] = s;
            break;
          }
        }
      }
    }
    if (m) RegisterBundledTextures(m, bundle);
    const uint32_t crc = mujoco::studio::Crc32(data, size);
    g_app.session.SetModelCrc32(crc);
    LOG(Info, "Model parsed successfully!");
    return crc;
  }
  LOG(Error, "Failed to load model: %s",
      g_app.model_holder ? g_app.model_holder->error().data()
                         : "Unknown error");
  return 0;
}

void UpdateModelDownloadProgress(size_t bytes_downloaded, size_t total_bytes,
                                 int retry_count) {
  g_app.download_status.is_downloading = true;
  g_app.download_status.bytes_downloaded = bytes_downloaded;
  g_app.download_status.total_bytes = total_bytes;
  g_app.download_status.retry_count = retry_count;
}

void OnBrowserPaste(std::string text) {
  g_app.remote_ui.SendBrowserPaste(text);
}

void OnScreenshotCaptured(uint32_t generation, uint32_t request_id,
                          uint32_t width, uint32_t height, bool include_ui,
                          bool compressed, double sim_time,
                          emscripten::val contents) {
  if (!g_app.screenshots.CompleteEncoding(generation)) {
    return;  // Drop async captures from an earlier /ui session.
  }
  const bool is_bytes =
      contents.instanceof(emscripten::val::global("Uint8Array"));
  const size_t len = is_bytes ? contents["length"].as<size_t>() : 0;
  if (!is_bytes || len > RemoteUi::kMaxScreenshotPayloadBytes) {
    if (!g_app.remote_ui.SendScreenshotError(
            request_id, include_ui,
            "Browser screenshot payload exceeded the size limit.")) {
      LOG(Warning, "Failed to send error reply for screenshot %u", request_id);
    }
    return;
  }
  // Copy straight past the reserved MJSC header to avoid a second WASM copy.
  std::vector<std::byte> frame(RemoteUi::kScreenshotHeaderBytes + len);
  if (len > 0) {
    emscripten::val memory_view(emscripten::typed_memory_view(
        len, reinterpret_cast<uint8_t*>(frame.data() +
                                        RemoteUi::kScreenshotHeaderBytes)));
    memory_view.call<void>("set", contents);
  }
  if (!g_app.remote_ui.SendScreenshotFrame(
          {
              .request_id = request_id,
              .width = width,
              .height = height,
              .include_ui = include_ui,
              .compressed = compressed,
              .sim_time = sim_time,
          },
          frame)) {
    LOG(Warning, "Failed to send screenshot %u", request_id);
  }
}

void OnModelDownloadFailed() {
  // A failed model change keeps the download bar up: clearing the flag would
  // apply the new model's state to the old model still on screen.
  if (g_app.initial_model_loaded) return;
  g_app.download_status.is_downloading = false;
  g_app.state_queue.Clear();
  g_app.next_initial_model_retry_ms =
      emscripten_get_now() + kInitialModelRetryDelayMs;
}

void FinishModelLoad() {
  mj_forward(g_app.model_holder->model(), g_app.model_holder->data());
  if (g_app.window) {
    SetupScene(g_app.model_holder->model());
  }
  g_app.initial_model_loaded = true;
  g_app.next_initial_model_retry_ms = 0.0;
  g_app.download_status.is_downloading = false;
  LOG(Info, "Model loaded and scene initialized successfully!");
}

// Allocates a buffer in WASM linear memory for zero-copy streaming chunk
// downloads. The caller owns the returned pointer and must free it via
// FreeModelBuffer when done.
uintptr_t AllocModelBuffer(size_t size) {
  char* ptr = new (std::nothrow) char[size];
  if (!ptr) {
    LOG(Error, "Failed to allocate WASM model buffer of size %zu", size);
    return 0;
  }
  return reinterpret_cast<uintptr_t>(ptr);
}

// Frees a buffer previously returned by AllocModelBuffer.
void FreeModelBuffer(uintptr_t ptr_val) {
  if (ptr_val) {
    delete[] reinterpret_cast<char*>(ptr_val);
  }
}

// Parses a model bundle from a buffer and rebuilds the scene from it. The
// buffer is the page's to free once this returns. Returns the bundle's crc32,
// under which the page caches the bundle, or 0 if it failed to load.
uint32_t ParseModelBuffer(uintptr_t ptr_val, size_t size) {
  const uint32_t crc =
      ParseModelBufferImpl(reinterpret_cast<char*>(ptr_val), size);
  if (crc != 0) {
    FinishModelLoad();
  }
  // SetupScene() has uploaded every bundled texture to the GPU, and nothing
  // reads the encoded bytes again; drop the views before the buffer they
  // point into is freed. A re-upload would need the bundle fetched again.
  AssetRegistry::Instance().ClearPrefix(kBundledTexturePrefix);
  return crc;
}

// Exposed to JS (see EMSCRIPTEN_BINDINGS): the page calls this once per asset.
void RegisterAsset(std::string filename, emscripten::val contents) {
  std::string data;
  if (contents.typeOf().as<std::string>() == "string") {
    data = contents.as<std::string>();
  } else if (contents.instanceof(emscripten::val::global("Uint8Array")) ||
             contents.hasOwnProperty("length")) {
    size_t len = contents["length"].as<size_t>();
    data.resize(len);
    if (len > 0) {
      emscripten::val memory_view =
          emscripten::val(emscripten::typed_memory_view(len, data.data()));
      memory_view.call<void>("set", contents);
    }
  } else if (contents.instanceof(emscripten::val::global("ArrayBuffer"))) {
    emscripten::val u8 = emscripten::val::global("Uint8Array").new_(contents);
    size_t len = u8["length"].as<size_t>();
    data.resize(len);
    if (len > 0) {
      emscripten::val memory_view =
          emscripten::val(emscripten::typed_memory_view(len, data.data()));
      memory_view.call<void>("set", u8);
    }
  }
  AssetRegistry::Instance().RegisterAsset(std::move(filename), std::move(data));
}

// Registers resource providers so that "filament:", "font:" and "asset:"
// requests resolve from the AssetRegistry: the first two are populated by
// registerAsset(), the last by RegisterBundledTextures().
static void RegisterAssetProviders() {
  mjpResourceProvider resource_provider;
  mjp_defaultProvider(&resource_provider);

  resource_provider.open = [](mjResource* resource) {
    AssetRegistry& r = AssetRegistry::Instance();
    return static_cast<int>(r.Get(resource->name).size());
  };
  resource_provider.read = [](mjResource* resource, const void** buffer) {
    AssetRegistry& r = AssetRegistry::Instance();
    std::string_view contents = r.Get(resource->name);
    *buffer = contents.data();
    return static_cast<int>(contents.size());
  };
  resource_provider.close = [](mjResource* resource) {};
  for (const char* prefix : {"filament", "font", "asset"}) {
    resource_provider.prefix = prefix;
    mjp_registerProvider(&resource_provider);
  }
}

// Starts the viewer once the page has registered every asset. Exposed to JS
// and called from index.html after the fetches complete.
void StartApp() {
  mujoco::studio::Window::Config config;
  config.gfx_mode = mujoco::studio::GraphicsMode::FilamentWebGl;
  // Load the Studio UI fonts for the browser's local ImGui (the role window);
  // the "font:" resource provider above resolves them from the AssetRegistry.
  // (The streamed/remote UI carries its own font atlas separately.)
  config.load_fonts = true;

  g_app.window = std::make_unique<mujoco::studio::Window>("MuJoCo Web Viewer",
                                                          1400, 720, config);
  // Text copied in the browser-side UI also goes to the browser's clipboard.
  mujoco::studio::SyncClipboardWithBrowser();
  ImPlot::CreateContext();  // Needed if the server app uses ImPlot.
  // The local UI's theme from the first frame: the one this browser last
  // chose, or dark.
  ApplyTheme(LoadTheme());
  mjrf_defaultRenderOpts(&g_app.render_opts);

  mjrfContextConfig renderer_config;
  mjrf_defaultContextConfig(&renderer_config);
  renderer_config.native_window = g_app.window->GetNativeWindowHandle();
  renderer_config.graphics_api = mjGRAPHICS_API_OPENGL;
  g_app.renderer = std::make_unique<mujoco::Renderer>(renderer_config);
  g_app.imgui_bridge = std::make_unique<mujoco::ImguiBridge>(
      g_app.renderer->GetContext(), g_app.renderer->GetScene("ux"));

  // Initialize an empty dummy scene so Filament and ImGui are ready to render
  // the "DOWNLOADING..." progress bar while /model downloads asynchronously
  g_app.model_holder = mujoco::studio::ModelHolder::FromSpec(mj_makeSpec());
  if (g_app.model_holder && g_app.model_holder->ok()) {
    SetupScene(g_app.model_holder->model());
  }

  SDL_StartTextInput();

  const std::string saved_fps_str = WebPage().call<std::string>(
      "readStorage", std::string(kFpsCapStorageKey));
  int saved_fps_cap = 60;
  if (!saved_fps_str.empty()) {
    char* end = nullptr;
    const long parsed = std::strtol(saved_fps_str.c_str(), &end, 10);
    if (end != saved_fps_str.c_str() && *end == '\0' && parsed >= 0) {
      saved_fps_cap = static_cast<int>(parsed);
    }
  }
  g_app.callbacks.SetFpsCap(saved_fps_cap);

  const std::string url_cam =
      WebPage().call<std::string>("getUrlParam", std::string("camera"));
  if (!url_cam.empty()) {
    const int resolved =
        ResolveSpectatorCameraMode(url_cam, g_app.model_cameras);
    if (resolved >= 0) {
      g_app.spectator_cam_mode = resolved;
    } else {
      g_app.requested_camera_name = url_cam;
    }
  }

  // Connect /state first so the server can reject surplus browsers before this
  // page fetches /model or tries to claim /ui.
  g_app.session.Connect(OpenWebSocket(WsUrl("/state")));

  emscripten_set_main_loop(MainLoop, 0, 0);
}

emscripten::val GetModelCameras() {
  emscripten::val arr = emscripten::val::array();
  for (size_t i = 0; i < g_app.model_cameras.size(); ++i) {
    arr.set(i, g_app.model_cameras[i]);
  }
  return arr;
}

bool SetSpectatorCamera(std::string spec) {
  const int resolved = ResolveSpectatorCameraMode(spec, g_app.model_cameras);
  if (resolved < 0) return false;
  SetSpectatorCameraMode(resolved);
  return true;
}

int main(int argc, char** argv) {
  RegisterAssetProviders();
  return 0;
}

EMSCRIPTEN_BINDINGS(web_client_bindings) {
  // Registers staged static files fetched by index.html into the C++ in-memory
  // AssetRegistry before startApp() runs.
  emscripten::function("registerAsset", &RegisterAsset);

  // Allocates a buffer in WASM linear memory for zero-copy streaming model
  // chunk downloads. The caller must free it via freeModelBuffer when done.
  emscripten::function("allocModelBuffer", &AllocModelBuffer);

  // Frees a buffer previously allocated by allocModelBuffer.
  emscripten::function("freeModelBuffer", &FreeModelBuffer);

  // Parses a completed model bundle buffer (MJB plus by-reference textures)
  // and reinitializes the Filament scene. Returns the bundle's crc32 (0 on
  // failure), the key the page caches the bundle under.
  emscripten::function("parseModelBuffer", &ParseModelBuffer);

  // Initializes the Filament window, ImGui context, WebSocket connections, and
  // starts the Emscripten main simulation loop.
  emscripten::function("startApp", &StartApp);

  // Updates the model download progress in C++ so the ImGui role window can
  // display a real-time progress bar and status while downloading.
  emscripten::function("updateModelDownloadProgress",
                       &UpdateModelDownloadProgress);

  // Forwards plain-text clipboard data from a browser DOM "paste" event to
  // the remote Studio UI over /ui.
  emscripten::function("onBrowserPaste", &OnBrowserPaste);

  // Sends a captured RGB screenshot (optionally zlib-compressed) back over /ui.
  emscripten::function("onScreenshotCaptured", &OnScreenshotCaptured);

  // Clears the downloading flag when the initial /model fetch fails.
  emscripten::function("onModelDownloadFailed", &OnModelDownloadFailed);

  // Returns the display names of all cameras defined in the loaded model.
  emscripten::function("getModelCameras", &GetModelCameras);

  // Selects a spectator camera mode ("tumble", "wasd", "follow", or an exact
  // model camera name). Returns false if unrecognized.
  emscripten::function("setSpectatorCamera", &SetSpectatorCamera);
}
