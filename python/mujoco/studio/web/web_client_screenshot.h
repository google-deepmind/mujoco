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

// Browser-side screenshot request queue and lifecycle state for the web viewer.
// Kept free of Emscripten and rendering headers so it can be unit-tested on the
// host (see web_client_screenshot_test.cc).

#ifndef MUJOCO_PYTHON_STUDIO_WEB_WEB_CLIENT_SCREENSHOT_H_
#define MUJOCO_PYTHON_STUDIO_WEB_WEB_CLIENT_SCREENSHOT_H_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string_view>

namespace mujoco::studio {

inline constexpr int kMaxScreenshotDim = 1920;

inline constexpr size_t kMaxPendingScreenshots = 16;
// Matches SCREENSHOT_TIMEOUT_SEC in web_server.py.
inline constexpr double kScreenshotTimeoutMs = 10000.0;

// Converts a GL bottom-left viewport rectangle to a top-left canvas Y origin.
inline int GlViewportTopY(int framebuffer_height, int bottom, int height) {
  return framebuffer_height - (bottom + height);
}

// Tracks queued and in-flight screenshot captures for one /ui session.
class ScreenshotQueue {
 public:
  struct FrameState {
    bool ui_ready = false;
    bool model_ready = false;  // Initial model loaded and not mid-download.
    bool is_controlling = false;
    bool have_remote_ui = false;  // A draw frame has arrived for this session.
    double sim_time = 0.0;
  };

  struct NextAction {
    enum class Kind { kNone, kCapture, kReject };
    Kind kind = Kind::kNone;
    uint32_t request_id = 0;
    bool include_ui = false;
    uint32_t generation = 0;
    double sim_time = 0.0;
    std::string_view error;
  };

  // Drops queued and in-flight state and bumps the generation so late async
  // callbacks from an earlier /ui session are ignored.
  void Invalidate();

  // Drops expired queued requests, then enqueues `request_id` if queued plus
  // encoding captures are below kMaxPendingScreenshots. Returns false when
  // full; the caller should send an error reply for `request_id`.
  bool Enqueue(uint32_t request_id, bool include_ui, double now_ms);

  // Drops expired queued requests and, when `state` can service the oldest
  // request, pops it. Returns kCapture (incrementing encoding_count) for a
  // finite sim_time, kReject with a reason for a non-finite sim_time, or kNone
  // when nothing is ready.
  NextAction PopReady(double now_ms, const FrameState& state);

  // Marks one async capture complete if `generation` matches the current
  // session. Returns false for stale callbacks that must be dropped.
  bool CompleteEncoding(uint32_t generation);

  bool HasPending() const { return !pending_.empty(); }
  bool HasActive() const { return !pending_.empty() || encoding_ > 0; }
  size_t pending_count() const { return pending_.size(); }
  size_t encoding_count() const { return encoding_; }
  uint32_t generation() const { return generation_; }

 private:
  struct Request {
    uint32_t id = 0;
    bool include_ui = false;
    double queued_at_ms = 0.0;
  };

  void DropExpired(double now_ms);

  uint32_t generation_ = 0;
  std::deque<Request> pending_;
  size_t encoding_ = 0;
};

}  // namespace mujoco::studio

#endif  // MUJOCO_PYTHON_STUDIO_WEB_WEB_CLIENT_SCREENSHOT_H_
