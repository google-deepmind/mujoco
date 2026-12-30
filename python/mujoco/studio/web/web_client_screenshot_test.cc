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

#include <cstddef>
#include <cstdint>
#include <limits>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace mujoco::studio {
namespace {

using Kind = ScreenshotQueue::NextAction::Kind;

ScreenshotQueue::FrameState ReadyState(double sim_time = 1.5) {
  return {
      .ui_ready = true,
      .model_ready = true,
      .is_controlling = true,
      .have_remote_ui = true,
      .sim_time = sim_time,
  };
}

TEST(ScreenshotQueueTest, GlViewportTopYFlipsOrigin) {
  EXPECT_EQ(GlViewportTopY(/*framebuffer_height=*/1000, /*bottom=*/40,
                           /*height=*/960),
            0);
  EXPECT_EQ(GlViewportTopY(/*framebuffer_height=*/1000, /*bottom=*/40,
                           /*height=*/900),
            60);
}

TEST(ScreenshotQueueTest, CapacityCountsPendingAndEncoding) {
  ScreenshotQueue queue;
  for (size_t i = 0; i < kMaxPendingScreenshots; ++i) {
    EXPECT_TRUE(queue.Enqueue(static_cast<uint32_t>(i + 1), false, 100.0));
  }
  EXPECT_FALSE(queue.Enqueue(99, false, 100.0));
  EXPECT_EQ(queue.pending_count(), kMaxPendingScreenshots);

  // Moving a request to encoding still occupies a slot until completed.
  const auto action = queue.PopReady(100.0, ReadyState());
  ASSERT_EQ(action.kind, Kind::kCapture);
  EXPECT_EQ(action.request_id, 1u);
  EXPECT_EQ(queue.encoding_count(), 1u);
  EXPECT_FALSE(queue.Enqueue(99, false, 100.0));

  EXPECT_TRUE(queue.CompleteEncoding(action.generation));
  EXPECT_EQ(queue.encoding_count(), 0u);
  EXPECT_TRUE(queue.Enqueue(99, false, 100.0));
}

TEST(ScreenshotQueueTest, ExpiryDropsStaleRequestsOnEnqueueAndPop) {
  ScreenshotQueue queue;
  EXPECT_TRUE(queue.Enqueue(1, false, 0.0));
  EXPECT_TRUE(queue.Enqueue(2, false, 5000.0));

  // At t = 10000 ms, request 1 has expired while request 2 is still live.
  const auto action = queue.PopReady(kScreenshotTimeoutMs, ReadyState(2.25));
  ASSERT_EQ(action.kind, Kind::kCapture);
  EXPECT_EQ(action.request_id, 2u);
  EXPECT_EQ(action.sim_time, 2.25);
  EXPECT_FALSE(queue.HasPending());
  EXPECT_TRUE(queue.HasActive());

  // Expired entries also free capacity during Enqueue.
  ScreenshotQueue full;
  for (size_t i = 0; i < kMaxPendingScreenshots; ++i) {
    EXPECT_TRUE(full.Enqueue(static_cast<uint32_t>(i + 1), false, 0.0));
  }
  EXPECT_TRUE(full.Enqueue(100, true, kScreenshotTimeoutMs));
  EXPECT_EQ(full.pending_count(), 1u);
}

TEST(ScreenshotQueueTest, ReadinessGatingAndControllingRole) {
  ScreenshotQueue queue;
  EXPECT_TRUE(queue.Enqueue(1, /*include_ui=*/false, 0.0));
  EXPECT_TRUE(queue.Enqueue(2, /*include_ui=*/true, 0.0));

  auto state = ReadyState();
  state.ui_ready = false;
  EXPECT_EQ(queue.PopReady(10.0, state).kind, Kind::kNone);

  state = ReadyState();
  state.model_ready = false;
  EXPECT_EQ(queue.PopReady(10.0, state).kind, Kind::kNone);

  // Scene-only capture works without kControlling; include_ui waits for it.
  state = ReadyState();
  state.is_controlling = false;
  const auto scene = queue.PopReady(10.0, state);
  ASSERT_EQ(scene.kind, Kind::kCapture);
  EXPECT_EQ(scene.request_id, 1u);
  EXPECT_FALSE(scene.include_ui);

  EXPECT_EQ(queue.PopReady(10.0, state).kind, Kind::kNone);
  state.is_controlling = true;
  const auto ui = queue.PopReady(10.0, state);
  ASSERT_EQ(ui.kind, Kind::kCapture);
  EXPECT_EQ(ui.request_id, 2u);
  EXPECT_TRUE(ui.include_ui);
}

TEST(ScreenshotQueueTest, OnlyUiCapturesWaitForFirstRemoteFrame) {
  ScreenshotQueue queue;
  ASSERT_TRUE(queue.Enqueue(1, /*include_ui=*/false, 0.0));
  ASSERT_TRUE(queue.Enqueue(2, /*include_ui=*/true, 0.0));

  auto state = ReadyState();
  state.have_remote_ui = false;
  const auto scene = queue.PopReady(10.0, state);
  ASSERT_EQ(scene.kind, Kind::kCapture);
  EXPECT_EQ(scene.request_id, 1u);
  EXPECT_EQ(queue.PopReady(20.0, state).kind, Kind::kNone);

  state.have_remote_ui = true;
  const auto ui = queue.PopReady(30.0, state);
  ASSERT_EQ(ui.kind, Kind::kCapture);
  EXPECT_EQ(ui.request_id, 2u);
  EXPECT_TRUE(ui.include_ui);
}

TEST(ScreenshotQueueTest, NonFiniteSimTimeRejectsWithoutEncoding) {
  ScreenshotQueue queue;
  EXPECT_TRUE(queue.Enqueue(1, true, 0.0));
  EXPECT_TRUE(queue.Enqueue(2, false, 0.0));

  for (double bad : {std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    const auto action = queue.PopReady(1.0, ReadyState(bad));
    ASSERT_EQ(action.kind, Kind::kReject);
    EXPECT_THAT(action.error, testing::HasSubstr("non-finite"));
    EXPECT_EQ(queue.encoding_count(), 0u);
  }
  EXPECT_FALSE(queue.HasActive());
}

TEST(ScreenshotQueueTest, InvalidateDropsStateAndRejectsStaleCallbacks) {
  ScreenshotQueue queue;
  EXPECT_TRUE(queue.Enqueue(1, false, 0.0));
  EXPECT_TRUE(queue.Enqueue(2, false, 0.0));
  const auto old_action = queue.PopReady(1.0, ReadyState());
  ASSERT_EQ(old_action.kind, Kind::kCapture);

  queue.Invalidate();
  EXPECT_FALSE(queue.HasActive());
  EXPECT_NE(queue.generation(), old_action.generation);

  EXPECT_TRUE(queue.Enqueue(3, false, 2.0));
  const auto new_action = queue.PopReady(2.0, ReadyState());
  ASSERT_EQ(new_action.kind, Kind::kCapture);

  // A late callback from the old session must not decrement the new count.
  EXPECT_FALSE(queue.CompleteEncoding(old_action.generation));
  EXPECT_EQ(queue.encoding_count(), 1u);
  EXPECT_TRUE(queue.CompleteEncoding(new_action.generation));
  EXPECT_EQ(queue.encoding_count(), 0u);
  // Extra completion on the current generation does not underflow.
  EXPECT_TRUE(queue.CompleteEncoding(new_action.generation));
  EXPECT_EQ(queue.encoding_count(), 0u);
}

}  // namespace
}  // namespace mujoco::studio
