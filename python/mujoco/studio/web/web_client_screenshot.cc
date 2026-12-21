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

#include "web_client_screenshot.h"

#include <cmath>
#include <cstdint>

namespace mujoco::studio {

void ScreenshotQueue::Invalidate() {
  ++generation_;
  pending_.clear();
  encoding_ = 0;
}

bool ScreenshotQueue::Enqueue(uint32_t request_id, bool include_ui,
                              double now_ms) {
  DropExpired(now_ms);
  if (pending_.size() + encoding_ >= kMaxPendingScreenshots) {
    return false;
  }
  pending_.push_back({request_id, include_ui, now_ms});
  return true;
}

ScreenshotQueue::NextAction ScreenshotQueue::PopReady(double now_ms,
                                                      const FrameState& state) {
  DropExpired(now_ms);
  if (pending_.empty() || !state.ui_ready || !state.model_ready) {
    return {};
  }
  // The controller can be promoted before its first Studio UI frame arrives.
  if (pending_.front().include_ui &&
      (!state.is_controlling || !state.have_remote_ui)) {
    return {};
  }

  const Request next = pending_.front();
  pending_.pop_front();
  if (!std::isfinite(state.sim_time)) {
    return {
        .kind = NextAction::Kind::kReject,
        .request_id = next.id,
        .include_ui = next.include_ui,
        .generation = generation_,
        .error = "Cannot capture with a non-finite simulation time.",
    };
  }

  ++encoding_;
  return {
      .kind = NextAction::Kind::kCapture,
      .request_id = next.id,
      .include_ui = next.include_ui,
      .generation = generation_,
      .sim_time = state.sim_time,
  };
}

bool ScreenshotQueue::CompleteEncoding(uint32_t generation) {
  if (generation != generation_) {
    return false;
  }
  if (encoding_ > 0) {
    --encoding_;
  }
  return true;
}

void ScreenshotQueue::DropExpired(double now_ms) {
  while (!pending_.empty() &&
         now_ms - pending_.front().queued_at_ms >= kScreenshotTimeoutMs) {
    pending_.pop_front();
  }
}

}  // namespace mujoco::studio
