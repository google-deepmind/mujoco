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

#include <algorithm>
#include <cfloat>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <string>

#include <imgui.h>
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/status_bar.h"
#include "logging.h"
#include "web_client_session.h"

namespace mujoco::studio {
namespace {

// Semantic colours: grey = normal, green = you control, amber = attention,
// red = destructive to someone else. The light theme gets darker accents:
// the dark theme's read as pastel on its near-white background.
struct Palette {
  ImVec4 neutral;
  ImVec4 controlling;
  ImVec4 attention;
  ImVec4 danger;
};
const Palette kDarkPalette = {
    ImVec4(0.62f, 0.62f, 0.62f, 1.0f), ImVec4(0.30f, 0.85f, 0.40f, 1.0f),
    ImVec4(1.00f, 0.68f, 0.15f, 1.0f), ImVec4(0.90f, 0.30f, 0.30f, 1.0f)};
const Palette kLightPalette = {
    ImVec4(0.45f, 0.47f, 0.50f, 1.0f), ImVec4(0.12f, 0.55f, 0.25f, 1.0f),
    ImVec4(0.78f, 0.46f, 0.00f, 1.0f), ImVec4(0.75f, 0.15f, 0.15f, 1.0f)};

const Palette& PaletteFor(GuiTheme theme) {
  return theme == GuiTheme::kLight ? kLightPalette : kDarkPalette;
}

// The widest button label; every bar button is sized to it so the cluster
// keeps its width across roles.
constexpr char kButtonWidthText[] = "Request control";
// Space between Steal control and the polite action next to it, unscaled.
constexpr float kStealGap = 8.0f;
// Space between the left tokens and the right-aligned buttons, unscaled.
constexpr float kClusterGap = 14.0f;
// Gaps shared between drawing and controller width measurement, unscaled.
constexpr float kRoleChipGap = 2.0f;
constexpr float kQueueGap = 10.0f;
// Minimum steady width for the data-rate token in controller mode, so the
// remote status_bar_window next to it does not jitter once per second.
constexpr char kMinDataRateText[] = "9999 KiB/s";

struct DataRateText {
  std::string text;
  bool stalled;
};

std::string FormatCapacityText(const SessionView& view) {
  char buf[48];
  snprintf(buf, sizeof(buf), "%d/%d spectators", std::max(0, view.viewers - 1),
           std::max(0, view.max_spectators));
  return buf;
}

DataRateText FormatDataRateText(const SessionView& view,
                                double stall_after_sec) {
  char buf[64];
  if (view.seconds_since_last_payload > stall_after_sec) {
    snprintf(buf, sizeof(buf), "%s stalled %.0fs", ICON_FA_EXCLAMATION_TRIANGLE,
             view.seconds_since_last_payload);
    return {buf, /*stalled=*/true};
  }
  const uint64_t total_kib =
      view.sim_bytes_per_sec / 1024 + view.gui_bytes_per_sec / 1024;
  snprintf(buf, sizeof(buf), "%" PRIu64 " KiB/s", total_kib);
  return {buf, /*stalled=*/false};
}

std::string FormatQueueText(int queue_len) {
  char buf[32];
  snprintf(buf, sizeof(buf), "%d waiting", queue_len);
  return buf;
}

// Framerate cap options shared between DrawFpsCapToken and width measurement.
constexpr const char* kFpsLabels[] = {"30 FPS", "60 FPS", "120 FPS",
                                      "Uncapped"};
constexpr int kFpsValues[] = {30, 60, 120, 0};

float FpsComboWidth() {
  float widest = 0.0f;
  for (const char* label : kFpsLabels) {
    widest = std::max(widest, ImGui::CalcTextSize(label).x);
  }
  return widest + 2.0f * ImGui::GetStyle().FramePadding.x;
}

float ActionButtonWidth(bool compact, float scale) {
  const float pad_x = 2.0f * ImGui::GetStyle().FramePadding.x;
  return std::ceil(compact ? (ImGui::CalcTextSize("Request").x + pad_x)
                           : (ImGui::CalcTextSize(kButtonWidthText).x + pad_x +
                              8.0f * scale));
}

float ThemeButtonWidth() {
  return std::ceil(ImGui::CalcTextSize(ICON_FA_PAINT_BRUSH).x +
                   2.0f * ImGui::GetStyle().FramePadding.x);
}

// The bar's UI scale: the main viewport's DPI scale, which unlike
// GetWindowDpiScale() is valid outside a window, times the font scale.
float UiScale() {
  const float dpi_scale = ImGui::GetMainViewport()->DpiScale;
  return (dpi_scale > 0.0f ? dpi_scale : 1.0f) * ImGui::GetIO().FontGlobalScale;
}

// Draws one DISCONNECTED window centred in the canvas above bottom_inset,
// capped and word-wrapped to fit narrow smartphone viewports cleanly on the
// very first frame. Empty lines are skipped.
void DrawDisconnectWindow(const char* window_id,
                          std::initializer_list<const char*> lines,
                          float bottom_inset) {
  const ImGuiIO& io = ImGui::GetIO();
  const ImGuiStyle& style = ImGui::GetStyle();
  const float scale = UiScale();
  const float max_w =
      std::min(520.0f * scale,
               std::max(160.0f * scale, io.DisplaySize.x - 24.0f * scale));
  const float pad_x = 2.0f * style.WindowPadding.x;
  const float max_text_w = std::max(60.0f * scale, max_w - pad_x);

  float content_w =
      std::min(max_text_w, ImGui::CalcTextSize("DISCONNECTED").x * 1.6f);
  float content_h = std::ceil(ImGui::GetFontSize() * 1.6f);
  for (const char* line : lines) {
    if (line == nullptr || line[0] == '\0') {
      continue;
    }
    const ImVec2 sz = ImGui::CalcTextSize(line, nullptr, false, max_text_w);
    content_w = std::max(content_w, std::min(sz.x, max_text_w));
    content_h += style.ItemSpacing.y + sz.y;
  }
  const float win_w = std::min(max_w, std::ceil(content_w + pad_x));
  const float win_h = std::ceil(content_h + 2.0f * style.WindowPadding.y);
  const float pos_x = std::floor((io.DisplaySize.x - win_w) * 0.5f);
  const float pos_y =
      std::floor((io.DisplaySize.y - bottom_inset - win_h) * 0.5f);

  ImGui::SetNextWindowPos(ImVec2(pos_x, pos_y), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(win_w, win_h), ImGuiCond_Always);
  ImGui::Begin(window_id, nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                   ImGuiWindowFlags_NoSavedSettings);
  CenteredBanner("DISCONNECTED", ImVec4(1.0f, 0.3f, 0.3f, 1.0f));
  const float wrap_w = std::max(1.0f, ImGui::GetContentRegionAvail().x);
  for (const char* line : lines) {
    if (line == nullptr || line[0] == '\0') {
      continue;
    }
    if (ImGui::CalcTextSize(line).x <= wrap_w) {
      CenteredLine(line, nullptr);
    } else {
      ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + wrap_w);
      ImGui::TextUnformatted(line);
      ImGui::PopTextWrapPos();
    }
  }
  ImGui::End();
}

constexpr float kStatusDotRadius = 4.0f;
constexpr float kStatusDotPadX = 2.0f;

float StatusDotWidth(float scale) {
  return 2.0f * (kStatusDotRadius + kStatusDotPadX) * scale;
}

// A coloured status dot, vertically centred on the current frame line, with
// its sizes multiplied by `scale`.
void StatusDot(const ImVec4& color, float scale = 1.0f) {
  const float radius = kStatusDotRadius * scale;
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const float h = ImGui::GetFrameHeight();
  ImGui::GetWindowDrawList()->AddCircleFilled(
      ImVec2(pos.x + radius + kStatusDotPadX * scale, pos.y + h * 0.5f), radius,
      ImGui::GetColorU32(color));
  ImGui::Dummy(ImVec2(StatusDotWidth(scale), h));
}

// A button tinted with color (nullptr for the default button colours).
bool TintedButton(const char* label, const ImVec4* color, const ImVec2& size) {
  if (color != nullptr) {
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(color->x, color->y, color->z, 0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(color->x, color->y, color->z, 0.6f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(color->x, color->y, color->z, 0.8f));
  }
  const bool clicked = ImGui::Button(label, size);
  if (color != nullptr) {
    ImGui::PopStyleColor(3);
  }
  return clicked;
}

}  // namespace

void DisconnectNotice::Draw(int server_close_code,
                            const char* server_close_reason,
                            double seconds_since_last_payload,
                            bool is_downloading, float bottom_inset) {
  if (server_close_code != 0) {
    const char* what = "Disconnected by the viewer.";
    const char* detail = "";
    if (server_close_code == kWsCloseSessionFull) {
      what = "Session is full: too many viewers connected.";
    } else if (server_close_code == kWsCloseInactive) {
      what = "Disconnected after inactivity.";
    } else if (server_close_code == kWsCloseViewerError) {
      what = "The viewer stopped with an error (see terminal for traceback):";
      detail = server_close_reason;  // E.g. "RuntimeError: broken handler".
    }
    DrawDisconnectWindow("##disconnected_by_server",
                         {what, detail, "Retrying; reconnects automatically."},
                         bottom_inset);
  }

  // The silence notice keys on state-stream staleness rather than socket
  // state: a killed, suspended (Ctrl+Z), or unreachable server all go
  // silent, but only a killed one closes its sockets. Clears itself when
  // traffic resumes. Suppressed before the first payload (negative
  // staleness), after a deliberate server-side close (its own notice
  // above), and while a new model is downloading.
  const bool link_stale =
      seconds_since_last_payload > kServerSilenceNoticeSec &&
      server_close_code == 0 && !is_downloading;
  if (!link_stale) {
    logged_ = false;
    return;
  }
  if (!logged_) {
    LOG(Info, "Showing server-not-reachable notice");
    logged_ = true;
  }
  DrawDisconnectWindow(
      "##disconnected",
      {"Viewer server is not reachable: the Python script may have stopped.",
       "This page reconnects automatically if the viewer comes back."},
      bottom_inset);
}

void RoleWindow::Draw(const SessionView& view, SessionActions& actions,
                      GuiTheme* theme) {
  const double now = ImGui::GetTime();
  theme_ = *theme;
  scale_ = UiScale();
  UpdateTransitions(view, now);
  DrawBar(view, actions, theme);
  DrawToast(view, now);
}

// Hands the role to the transition detector and starts the toast it picks.
void RoleWindow::UpdateTransitions(const SessionView& view, double now) {
  if (const char* toast = transitions_.Update(view.role, now)) {
    toast_text_ = toast;
    toast_at_ = now;
  }
}

float RoleWindow::BarHeight() const {
  return std::floor(kStatusBarHeight * UiScale());
}

void RoleWindow::DrawBar(const SessionView& view, SessionActions& actions,
                         GuiTheme* theme) {
  const ImGuiIO& io = ImGui::GetIO();
  const float bar_h = BarHeight();
  const float bar_y = io.DisplaySize.y - bar_h;
  const bool compact = io.DisplaySize.x < Px(560.0f);
  const float border = kStatusBarBorder;

  // Push FramePadding first: GetFrameHeight() depends on it, and the
  // vertical window padding must centre the frames actually drawn.
  ImGui::PushStyleVar(
      ImGuiStyleVar_FramePadding,
      ImVec2(Px(compact ? 4.0f : kStatusBarEmbeddedFramePadding.x),
             Px(kStatusBarEmbeddedFramePadding.y)));
  const float vpad = std::floor(
      std::max(0.0f, (bar_h - 2.0f * border - ImGui::GetFrameHeight()) * 0.5f));

  // Opaque whatever the theme's window alpha: the scene is rendered right
  // up to the bar (and, at a fractional DPI scale, a pixel under it) and
  // must not show through.
  ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
  bg.w = 1.0f;

  // Split the desktop controller bar around the remote "StatusBar" window
  // (see studio/ux/status_bar.h for the full layout and compositing overview).
  // When too narrow to fit both clusters plus a gap, fall through to ##RoleBar.
  if (view.role == SessionRole::kControlling && !view.is_downloading &&
      !compact) {
    const float pad_x = Px(8.0f);
    const float window_right_gap = Px(10.0f);
    const float left_w = MeasureControllerLeftWidth(view, pad_x);
    const float right_w = MeasureControllerRightWidth(view, pad_x);
    const float right_x = std::floor(io.DisplaySize.x - right_w);
    const float window_right = std::floor(right_x - window_right_gap);
    if (window_right >= left_w + Px(16.0f)) {
      ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
      ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, border);
      ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
      ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
      ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);
      ImGui::SetNextWindowPos(ImVec2(0.0f, bar_y), ImGuiCond_Always);
      ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x, bar_h),
                               ImGuiCond_Always);
      ImGui::Begin(
          "##RoleBarBg", nullptr,
          ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
              ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
              ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings |
              ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNav |
              ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoInputs);
      ImGui::End();
      ImGui::PopStyleColor();
      ImGui::PopStyleVar(4);

      const float inner_y = bar_y + border;
      const float inner_h = std::max(1.0f, bar_h - 2.0f * border);

      constexpr ImGuiWindowFlags kClusterFlags =
          ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
          ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
          ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoDocking |
          ImGuiWindowFlags_NoSavedSettings |
          ImGuiWindowFlags_NoBringToFrontOnFocus |
          ImGuiWindowFlags_NoBackground;

      ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
      ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
      ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
      ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, vpad));

      ImGui::SetNextWindowPos(ImVec2(0.0f, inner_y), ImGuiCond_Always);
      ImGui::SetNextWindowSize(ImVec2(left_w, inner_h), ImGuiCond_Always);
      ImGui::Begin("##RoleBarLeft", nullptr, kClusterFlags);
      ImGui::SetCursorPosX(pad_x);
      DrawRoleChip(view);
      StatusBarSeparator();
      DrawCapacityToken(view);
      StatusBarSeparator();
      DrawDataRate(view, /*fixed_width=*/true);
      StatusBarSeparator();
      DrawFpsCapToken(view, actions);
      const float left_end_x = std::ceil(ImGui::GetItemRectMax().x);
      ImGui::End();

      ImGui::SetNextWindowPos(ImVec2(right_x, inner_y), ImGuiCond_Always);
      ImGui::SetNextWindowSize(ImVec2(right_w, inner_h), ImGuiCond_Always);
      ImGui::Begin("##RoleBarRight", nullptr, kClusterFlags);
      DrawActions(view, actions, theme, /*compact=*/false);
      ImGui::End();

      ImGui::PopStyleVar(5);

      const float window_x = std::max(left_w, left_end_x);
      const float window_w = std::max(0.0f, window_right - window_x);
      status_bar_window_ = ImVec4(window_x, bar_y, window_w, bar_h);
      return;
    }
  }

  // Non-controlling, downloading, or narrow viewport: one single local bar
  // window and no embedded remote status bar window (height is still reported
  // so remote docking stays above the bar).
  status_bar_window_ = ImVec4(0.0f, bar_y, 0.0f, bar_h);

  ImGui::SetNextWindowPos(ImVec2(0.0f, bar_y), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x, bar_h), ImGuiCond_Always);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, border);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,
                      ImVec2(Px(compact ? 6.0f : 8.0f), vpad));
  // Without borders, a table puts a cell padding on each side of the gap
  // between columns and (with NoPadOuterX) none at its outer edges.
  ImGui::PushStyleVar(ImGuiStyleVar_CellPadding,
                      ImVec2(Px(compact ? 6.0f : kClusterGap) * 0.5f, 0.0f));
  ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);

  ImGui::Begin("##RoleBar", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                   ImGuiWindowFlags_NoDocking |
                   ImGuiWindowFlags_NoSavedSettings |
                   ImGuiWindowFlags_NoBringToFrontOnFocus);
  if (view.is_downloading) {
    DrawDownloading(view, compact);
  } else if (ImGui::BeginTable("##RoleBarTable", 2,
                               ImGuiTableFlags_NoPadOuterX)) {
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableNextColumn();
    // On narrow portrait screens (< 560 scaled px), omit secondary telemetry
    // and shorten button/camera labels so the role chip, camera mode, and
    // control actions fit within 350-360 px without clipping.
    DrawRoleChip(view);
    if (view.role == SessionRole::kSpectating) {
      StatusBarSeparator();
      DrawCameraToken(view, actions, compact);
    }
    // Controller fallback omits DrawCapacityToken so medium widths (>= 560 px,
    // too narrow to split) still fit the queue counter and stall warning.
    if (!compact) {
      StatusBarSeparator();
      DrawDataRate(view);
      StatusBarSeparator();
      DrawFpsCapToken(view, actions);
    }

    ImGui::TableNextColumn();
    DrawActions(view, actions, theme, compact);
    ImGui::EndTable();
  }
  ImGui::End();

  ImGui::PopStyleColor();
  ImGui::PopStyleVar(6);
}

float RoleWindow::MeasureControllerLeftWidth(const SessionView& view,
                                             float pad_x) const {
  const float sep_w = StatusBarSeparatorWidth();
  const float chip_w = StatusDotWidth(scale_) + Px(kRoleChipGap) +
                       ImGui::CalcTextSize("Controlling").x;
  const float cap_w = ImGui::CalcTextSize(FormatCapacityText(view).c_str()).x;
  const DataRateText rate = FormatDataRateText(view, kStallAfterSec);
  const float rate_w = std::max(ImGui::CalcTextSize(kMinDataRateText).x,
                                ImGui::CalcTextSize(rate.text.c_str()).x);

  // Small safety slack (+2 px) covers subpixel cursor rounding between items.
  return std::ceil(pad_x + chip_w + sep_w + cap_w + sep_w + rate_w + sep_w +
                   FpsComboWidth()) +
         2.0f;
}

float RoleWindow::MeasureControllerRightWidth(const SessionView& view,
                                              float pad_x) const {
  float queue_w = 0.0f;
  if (view.queue_len > 0) {
    queue_w = ImGui::CalcTextSize(FormatQueueText(view.queue_len).c_str()).x +
              Px(kQueueGap);
  }
  return std::ceil(queue_w + ActionButtonWidth(/*compact=*/false, scale_) +
                   Px(kStealGap) + ThemeButtonWidth() + pad_x) +
         2.0f;
}

void RoleWindow::DrawDownloading(const SessionView& view, bool compact) {
  const bool done_downloading =
      view.total_bytes > 0 && view.bytes_downloaded >= view.total_bytes;
  StatusDot(PaletteFor(theme_).neutral, scale_);
  ImGui::SameLine(0.0f, Px(2.0f));
  ImGui::AlignTextToFramePadding();
  if (done_downloading) {
    ImGui::TextColored(PaletteFor(theme_).neutral, "Parsing model...");
    return;
  }
  ImGui::TextUnformatted(compact ? "Downloading" : "Downloading model");
  const float gap = Px(compact ? 8.0f : 10.0f);
  ImGui::SameLine(0.0f, gap);
  const float progress = view.total_bytes > 0
                             ? static_cast<float>(view.bytes_downloaded) /
                                   static_cast<float>(view.total_bytes)
                             : 0.0f;
  char buf[32];
  snprintf(buf, sizeof(buf), "%.0f%%", progress * 100.0f);
  char retry_buf[48] = "";
  float retry_reserve = 0.0f;
  if (view.retry_count > 0) {
    snprintf(retry_buf, sizeof(retry_buf),
             compact ? "Retry %d..." : "Retrying chunk (%d)...",
             view.retry_count);
    retry_reserve = ImGui::CalcTextSize(retry_buf).x + gap;
  }
  const float avail = ImGui::GetContentRegionAvail().x - retry_reserve;
  const float bar_w =
      std::min(Px(220.0f), std::max(Px(48.0f), std::floor(avail)));
  ImGui::ProgressBar(progress, ImVec2(bar_w, 0.0f), buf);
  if (view.retry_count > 0) {
    ImGui::SameLine(0.0f, gap);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(PaletteFor(theme_).attention, "%s", retry_buf);
  }
}

// Left: me. The dot answers "am I controlling?" (green = yes, grey =
// spectating, amber = spectating but waiting in the queue).
void RoleWindow::DrawRoleChip(const SessionView& view) {
  const char* word = "Connecting...";
  ImVec4 color = PaletteFor(theme_).neutral;
  if (view.role == SessionRole::kControlling) {
    word = "Controlling";
    color = PaletteFor(theme_).controlling;
  } else if (view.role == SessionRole::kSpectating) {
    word = "Spectating";
    if (view.queue_pos > 0) color = PaletteFor(theme_).attention;
  }
  StatusDot(color, scale_);
  ImGui::SameLine(0.0f, Px(kRoleChipGap));
  ImGui::AlignTextToFramePadding();
  ImGui::TextColored(color, "%s", word);
}

// The spectator's camera: a combo drawn as plain text (no arrow; the hover
// highlight is affordance enough) followed by the word "camera", so it
// reads "Controller camera" or "wrist_cam camera". Lists the built-in free
// and follow modes followed by any fixed cameras defined in the model.
void RoleWindow::DrawCameraToken(const SessionView& view,
                                 SessionActions& actions, bool compact) {
  static constexpr const char* kModes[] = {"Tumble", "WASD", "Controller"};
  static constexpr const char* kCompactModes[] = {"Tumble", "WASD", "Follow"};
  constexpr int kNumBuiltInModes = kSpecCamModelBase;
  const int num_model_cams = static_cast<int>(view.model_cameras.size());
  const int num_total = kNumBuiltInModes + num_model_cams;
  const char* const* preview_modes = compact ? kCompactModes : kModes;
  const int current = std::clamp(view.camera_mode, 0, num_total - 1);

  const char* preview_label =
      current < kNumBuiltInModes
          ? preview_modes[current]
          : view.model_cameras[current - kSpecCamModelBase].c_str();
  const char* full_label =
      current < kNumBuiltInModes
          ? kModes[current]
          : view.model_cameras[current - kSpecCamModelBase].c_str();

  // Size to at least the widest built-in mode so switching built-in modes does
  // not shift the bar, growing for longer model camera names up to a safe cap
  // (in compact portrait viewports, stay within the built-in width so the role
  // bar never overflows).
  float widest = 0.0f;
  for (int i = 0; i < kNumBuiltInModes; ++i) {
    widest = std::max(widest, ImGui::CalcTextSize(preview_modes[i]).x);
  }
  const float max_text_w = compact ? widest : Px(180.0f);
  const float text_w = std::min(
      max_text_w, std::max(widest, ImGui::CalcTextSize(preview_label).x));
  ImGui::SetNextItemWidth(
      std::ceil(text_w + 2.0f * ImGui::GetStyle().FramePadding.x));

  if (ImGui::BeginCombo("##camera", preview_label,
                        ImGuiComboFlags_NoArrowButton)) {
    for (int i = 0; i < kNumBuiltInModes; ++i) {
      if (ImGui::Selectable(kModes[i], i == current)) {
        actions.SetCameraMode(i);
      }
    }
    if (num_model_cams > 0) {
      ImGui::Separator();
      for (int i = 0; i < num_model_cams; ++i) {
        ImGui::PushID(i);
        const int mode = kSpecCamModelBase + i;
        if (ImGui::Selectable(view.model_cameras[i].c_str(), mode == current)) {
          actions.SetCameraMode(mode);
        }
        ImGui::PopID();
      }
    }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("Camera: %s", full_label);
  if (!compact) {
    ImGui::SameLine(0.0f, Px(4.0f));
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("camera");
  }
}

// Draws the controller's read-only spectator count and host limit.
void RoleWindow::DrawCapacityToken(const SessionView& view) {
  const int spectators = std::max(0, view.viewers - 1);
  const int limit = std::max(0, view.max_spectators);
  const bool spectators_disabled = limit == 0;
  const bool full = !spectators_disabled && spectators >= limit;
  const ImVec4 color = full ? PaletteFor(theme_).attention
                            : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);

  ImGui::AlignTextToFramePadding();
  ImGui::TextColored(color, "%s", FormatCapacityText(view).c_str());
  if (spectators_disabled) {
    ImGui::SetItemTooltip("Spectators are disabled by the host.");
  } else {
    ImGui::SetItemTooltip("Connected spectators out of the host limit.");
  }
}

void RoleWindow::DrawFpsCapToken(const SessionView& view,
                                 SessionActions& actions) {
  constexpr int kNumOptions = sizeof(kFpsLabels) / sizeof(kFpsLabels[0]);
  ImGui::SetNextItemWidth(FpsComboWidth());
  int current = 1;  // Default: 60 FPS
  for (int i = 0; i < kNumOptions; ++i) {
    if (view.fps_cap == kFpsValues[i]) {
      current = i;
      break;
    }
  }
  if (ImGui::BeginCombo("##fps_cap", kFpsLabels[current],
                        ImGuiComboFlags_NoArrowButton)) {
    for (int i = 0; i < kNumOptions; ++i) {
      if (ImGui::Selectable(kFpsLabels[i], i == current)) {
        actions.SetFpsCap(kFpsValues[i]);
      }
    }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("Client framerate cap");
}

void RoleWindow::DrawActions(const SessionView& view, SessionActions& actions,
                             GuiTheme* theme, bool compact) {
  const float pad_x = 2.0f * ImGui::GetStyle().FramePadding.x;
  const ImVec2 size(ActionButtonWidth(compact, scale_), 0.0f);
  const ImVec2 steal_size =
      compact ? ImVec2(std::ceil(ImGui::CalcTextSize("Steal").x + pad_x), 0.0f)
              : size;
  const float gap = Px(compact ? 4.0f : kStealGap);
  if (view.role == SessionRole::kSpectating) {
    // The queue is told in the tooltips: the amber dot is the only inline
    // cue that this page is in it.
    char queue_line[96];
    if (TintedButton(compact ? "Steal" : "Steal control",
                     &PaletteFor(theme_).danger, steal_size)) {
      transitions_.ExpectToast("You took control", ImGui::GetTime());
      actions.StealControl();
    }
    // Slower tooltip: it reads as a warning, not a label.
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip |
                             ImGuiHoveredFlags_DelayNormal)) {
      if (view.queue_pos > 0) {
        snprintf(queue_line, sizeof(queue_line), "\nYou are #%d in the queue.",
                 view.queue_pos);
      } else if (view.queue_len > 0) {
        snprintf(queue_line, sizeof(queue_line), "\n%d spectator%s waiting.",
                 view.queue_len, view.queue_len == 1 ? " is" : "s are");
      } else {
        queue_line[0] = '\0';
      }
      ImGui::SetTooltip(
          "Take control immediately\nfrom the current controller.%s",
          queue_line);
    }
    ImGui::SameLine(0.0f, gap);
    if (view.queue_pos == 0) {
      if (TintedButton(compact ? "Request" : "Request control", nullptr,
                       size)) {
        // A steal the server ignored is moot now.
        transitions_.ClearExpectedToast();
        actions.RequestControl();
      }
      if (view.queue_len == 0) {
        snprintf(queue_line, sizeof(queue_line), "No one is waiting.");
      } else {
        snprintf(queue_line, sizeof(queue_line),
                 "%d spectator%s already waiting.", view.queue_len,
                 view.queue_len == 1 ? " is" : "s are");
      }
      ImGui::SetItemTooltip("Join the queue for control.\n%s", queue_line);
    } else {
      if (TintedButton(compact ? "Cancel" : "Cancel request", nullptr, size)) {
        transitions_.ClearExpectedToast();
        actions.LeaveQueue();
      }
      if (view.queue_pos == 1) {
        snprintf(queue_line, sizeof(queue_line),
                 "You're next — waiting for\nthe controller to release.");
      } else {
        snprintf(queue_line, sizeof(queue_line),
                 "%d ahead of you (the controller\nand %d queued spectator%s).",
                 view.queue_pos, view.queue_pos - 1,
                 view.queue_pos - 1 == 1 ? "" : "s");
      }
      ImGui::SetItemTooltip("Leave the queue.\n%s", queue_line);
    }
  } else if (view.role == SessionRole::kControlling) {
    // The queue sits right next to the button that serves it, growing
    // leftwards (the cluster is right-aligned as a whole).
    if (view.queue_len > 0) {
      ImGui::AlignTextToFramePadding();
      ImGui::TextColored(PaletteFor(theme_).attention, "%s",
                         FormatQueueText(view.queue_len).c_str());
      ImGui::SetItemTooltip("Spectators waiting for control.");
      ImGui::SameLine(0.0f, Px(compact ? 6.0f : kQueueGap));
    }
    const bool spectators_disabled = view.max_spectators <= 0;
    ImGui::BeginDisabled(spectators_disabled);
    if (TintedButton(compact ? "Release" : "Release control", nullptr, size)) {
      transitions_.ExpectToast(view.queue_len > 0
                                   ? "Control passed to the next in queue"
                                   : "You released control",
                               ImGui::GetTime());
      actions.ReleaseControl();
    }
    ImGui::EndDisabled();
    if (spectators_disabled) {
      ImGui::SetItemTooltip("Spectators are disabled by the host.");
    }
  } else {
    ImGui::Dummy(size);  // Connecting: keep the cluster's width.
  }
  ImGui::SameLine(0.0f, gap);
  DrawThemeButton(theme);
}

// A paint-brush button that drops down the list of themes (the same combo
// drawn as plain text as the camera token).
void RoleWindow::DrawThemeButton(GuiTheme* theme) {
  static constexpr GuiTheme kThemes[] = {GuiTheme::kLight, GuiTheme::kDark,
                                         GuiTheme::kClassic};
  ImGui::SetNextItemWidth(ThemeButtonWidth());
  if (ImGui::BeginCombo("##theme", ICON_FA_PAINT_BRUSH,
                        ImGuiComboFlags_NoArrowButton)) {
    ImGui::Checkbox("CAD navigation", &cad_navigation);
    ImGui::Checkbox("Reverse scroll zoom", &reverse_scroll);
    ImGui::Separator();
    for (GuiTheme item : kThemes) {
      if (ImGui::Selectable(ThemeName(item), item == *theme)) {
        *theme = item;
      }
    }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("Navigation and theme: %s", ThemeName(theme_));
}

// The download rate, after the role's own token: dim, at its natural
// width (or padded to a steady minimum width in controller mode so the
// remote status_bar_window next to it doesn't jitter once per second), and
// amber only when the state stream has gone quiet.
void RoleWindow::DrawDataRate(const SessionView& view, bool fixed_width) {
  const uint64_t sim_kib = view.sim_bytes_per_sec / 1024;
  const uint64_t gui_kib = view.gui_bytes_per_sec / 1024;
  const DataRateText rate = FormatDataRateText(view, kStallAfterSec);
  ImGui::AlignTextToFramePadding();
  if (rate.stalled) {
    ImGui::TextColored(PaletteFor(theme_).attention, "%s", rate.text.c_str());
  } else {
    ImGui::TextDisabled("%s", rate.text.c_str());
  }
  ImGui::SetItemTooltip("Sim data rate: %" PRIu64
                        " KiB/s\n"
                        "GUI data rate: %" PRIu64 " KiB/s",
                        sim_kib, gui_kib);
  if (fixed_width) {
    const float min_w = ImGui::CalcTextSize(kMinDataRateText).x;
    const float used_w = ImGui::GetItemRectSize().x;
    if (used_w < min_w) {
      ImGui::SameLine(0.0f, 0.0f);
      ImGui::Dummy(ImVec2(min_w - used_w, 0.0f));
    }
  }
}

// The transition moment: a small rounded toast at the top centre of the
// canvas that drops in, holds, and fades out. Takes no input and no
// focus so it never gets in the way of the scene or the remote UI.
void RoleWindow::DrawToast(const SessionView& view, double now) {
  const double age = now - toast_at_;
  if (toast_text_ == nullptr || age > kToastSec) {
    return;
  }
  // Drop in over the first 0.18s (eased), fade out over the last 20%.
  const double drop_linear = std::min(1.0, age / 0.18);
  const float drop = static_cast<float>(1.0 - std::pow(1.0 - drop_linear, 3.0));
  const double hold_until = kToastSec * 0.8;
  const float alpha =
      age < hold_until
          ? 1.0f
          : static_cast<float>(1.0 - (age - hold_until) / (kToastSec * 0.2));
  const ImGuiIO& io = ImGui::GetIO();
  const float y = ImGui::GetFrameHeight() + 10.0f + 26.0f * drop;
  ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, y), ImGuiCond_Always,
                          ImVec2(0.5f, 0.0f));
  ImGui::SetNextWindowSizeConstraints(
      ImVec2(0.0f, 0.0f),
      ImVec2(std::max(160.0f, io.DisplaySize.x - 24.0f), FLT_MAX));
  ImGui::SetNextWindowBgAlpha(0.92f * alpha);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f, 6.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_Alpha, alpha);
  ImGui::Begin(
      "##RoleToast", nullptr,
      ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
          ImGuiWindowFlags_NoSavedSettings |
          ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav |
          ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoDocking);
  const Palette& palette = PaletteFor(theme_);
  StatusDot(view.role == SessionRole::kControlling ? palette.controlling
                                                   : palette.neutral);
  ImGui::SameLine(0.0f, 4.0f);
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(toast_text_);
  ImGui::End();
  ImGui::PopStyleVar(3);
}

}  // namespace mujoco::studio
