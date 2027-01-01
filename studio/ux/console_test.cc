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

#include "studio/ux/console.h"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "testing/base/public/gmock.h"
#include "testing/base/public/gunit.h"
#include <imgui.h>
#include <imgui_internal.h>
#include <mujoco/mujoco.h>
#include "studio/ux/clipboard.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {
namespace {

using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::IsEmpty;
using ::testing::MatchesRegex;
using ::testing::Not;

// --- Direct unit tests for detail data structures ---

TEST(LogBufferTest, AddSplitsLinesNormalizesCrlfAndTracksIssueStarts) {
  detail::LogBuffer buf(Console::kMaxBytes);

  buf.Add(mjLOG_INFO, "first\r\nsecond\n", "");
  buf.Add(mjLOG_WARNING, "warn head\nwarn tail", "body 1\r\nbody 2");
  buf.Add(mjLOG_ERROR, "ERROR: already prefixed", "");

  ASSERT_EQ(buf.Lines().size(), 7);
  EXPECT_EQ(buf.DroppedLines(), 0);
  EXPECT_EQ(buf.EndAbsLine(), 7);
  EXPECT_EQ(buf.Counts().messages, 3);
  EXPECT_EQ(buf.Counts().warnings, 1);
  EXPECT_EQ(buf.Counts().errors, 1);
  EXPECT_THAT(buf.IssueLines(), ElementsAre(2, 6));
  EXPECT_THAT(buf.ErrorLines(), ElementsAre(6));

  EXPECT_EQ(buf.LineAt(-1), nullptr);
  EXPECT_EQ(buf.LineAt(7), nullptr);
  ASSERT_NE(buf.LineAt(0), nullptr);
  EXPECT_EQ(buf.LineAt(0)->text, "INFO: first");
  EXPECT_EQ(buf.LineAt(1)->text, "second");
  EXPECT_EQ(buf.LineAt(2)->text, "WARNING: warn head");
  EXPECT_EQ(buf.LineAt(3)->text, "warn tail");
  EXPECT_EQ(buf.LineAt(4)->text, "body 1");
  EXPECT_EQ(buf.LineAt(5)->text, "body 2");
  EXPECT_EQ(buf.LineAt(6)->text, "ERROR: already prefixed");
}

TEST(LogBufferTest, EvictionDropsOldestLinesPrunesIssuesAndRetainsSingleOversizedLine) {
  const std::string payload(40, 'x');
  // Cap fits two lines (~86 bytes each) but not three.
  const size_t two_line_cap = Console::LineBytes("ERROR: e0 " + payload) * 2 + 8;
  detail::LogBuffer buf(two_line_cap);

  buf.Add(mjLOG_ERROR, "e0 " + payload, "");
  buf.Add(mjLOG_WARNING, "w1 " + payload, "");
  buf.Add(mjLOG_INFO, "i2 " + payload, "");
  buf.Add(mjLOG_ERROR, "e3 " + payload, "");

  EXPECT_EQ(buf.DroppedLines(), 2);
  EXPECT_EQ(buf.EndAbsLine(), 4);
  EXPECT_EQ(buf.LineAt(0), nullptr);
  EXPECT_EQ(buf.LineAt(1), nullptr);
  ASSERT_NE(buf.LineAt(2), nullptr);
  EXPECT_EQ(buf.LineAt(2)->text, "INFO: i2 " + payload);
  EXPECT_THAT(buf.IssueLines(), ElementsAre(3));
  EXPECT_THAT(buf.ErrorLines(), ElementsAre(3));

  // A single line larger than max_bytes still remains as the sole entry.
  const std::string giant(two_line_cap * 2, 'z');
  buf.Add(mjLOG_INFO, giant, "");
  EXPECT_EQ(buf.Lines().size(), 1);
  EXPECT_EQ(buf.DroppedLines(), 4);
  EXPECT_THAT(buf.IssueLines(), IsEmpty());
  EXPECT_THAT(buf.ErrorLines(), IsEmpty());
  ASSERT_NE(buf.LineAt(4), nullptr);
  EXPECT_EQ(buf.LineAt(4)->text, "INFO: " + giant);
}

TEST(LogBufferTest, ClearResetsStateAndIncrementsClearEpoch) {
  detail::LogBuffer buf(256);
  buf.Add(mjLOG_ERROR, std::string(120, 'a'), "");
  buf.Add(mjLOG_WARNING, std::string(120, 'b'), "");
  buf.Add(mjLOG_INFO, std::string(120, 'c'), "");
  const uint64_t initial_epoch = buf.ClearEpoch();

  buf.Clear();

  EXPECT_THAT(buf.Lines(), IsEmpty());
  EXPECT_EQ(buf.DroppedLines(), 0);
  EXPECT_EQ(buf.EndAbsLine(), 0);
  EXPECT_EQ(buf.Counts().messages, 0);
  EXPECT_EQ(buf.Counts().warnings, 0);
  EXPECT_EQ(buf.Counts().errors, 0);
  EXPECT_THAT(buf.ErrorLines(), IsEmpty());
  EXPECT_THAT(buf.IssueLines(), IsEmpty());
  EXPECT_EQ(buf.ClearEpoch(), initial_epoch + 1);
}

TEST(FilterStateTest, ParseIncludeExcludeWhitespaceCaseAndBareBang) {
  detail::FilterState filter;
  std::snprintf(filter.InputBuf(), detail::FilterState::kInputSize, " alpha ,  beta , ! bad , ! ");

  filter.Parse();
  filter.ConsumeChunk(/*min_abs=*/0, /*chunk_start_abs=*/0,
                      {"ALPHA one", "Beta two", "alpha BAD", "gamma three"});

  EXPECT_TRUE(filter.Active());
  EXPECT_EQ(filter.Epoch(), 1);
  EXPECT_THAT(filter.MatchedLines(), ElementsAre(0, 1));
  EXPECT_TRUE(filter.ContainsAbsLine(0));
  EXPECT_TRUE(filter.ContainsAbsLine(1));
  EXPECT_FALSE(filter.ContainsAbsLine(2));
  EXPECT_FALSE(filter.ContainsAbsLine(3));
}

TEST(FilterStateTest, ParseWhitespaceAndBareBangLeavesFilterInactive) {
  detail::FilterState filter;
  std::snprintf(filter.InputBuf(), detail::FilterState::kInputSize, "alpha");
  filter.Parse();
  filter.ConsumeChunk(/*min_abs=*/0, /*chunk_start_abs=*/0, {"alpha"});

  std::snprintf(filter.InputBuf(), detail::FilterState::kInputSize, " ! ,  ");
  filter.Parse();

  EXPECT_FALSE(filter.Active());
  EXPECT_EQ(filter.Epoch(), 2);
  EXPECT_THAT(filter.MatchedLines(), IsEmpty());
  EXPECT_TRUE(filter.ContainsAbsLine(42));
}

TEST(FilterStateTest, ConsumeChunkMultiChunkPreservesEarlierMatchesAndPrunesEvicted) {
  detail::FilterState filter;
  std::snprintf(filter.InputBuf(), detail::FilterState::kInputSize, "hit");
  filter.Parse();

  // Chunk 1 [0, 3) and Chunk 2 [3, 6) with no eviction yet: earlier match stays.
  filter.ConsumeChunk(/*min_abs=*/0, /*chunk_start_abs=*/0, {"miss", "hit 1", "miss"});
  filter.ConsumeChunk(/*min_abs=*/0, /*chunk_start_abs=*/3, {"miss", "hit 4", "miss"});
  // Chunk 3 [6, 8) after lines 0..2 were evicted: match at 1 is dropped, 4 survives.
  filter.ConsumeChunk(/*min_abs=*/3, /*chunk_start_abs=*/6, {"miss", "hit 7"});

  EXPECT_THAT(filter.MatchedLines(), ElementsAre(4, 7));
  EXPECT_EQ(filter.DroppedMatched(), 1);
  EXPECT_EQ(filter.SyncedEndAbs(), 8);
  EXPECT_FALSE(filter.ContainsAbsLine(1));
  EXPECT_TRUE(filter.ContainsAbsLine(4));
  EXPECT_TRUE(filter.ContainsAbsLine(7));
}

TEST(FilterStateTest, PruneBeforeAndResetMatchesUpdateAccountingAndEpoch) {
  detail::FilterState filter;
  std::snprintf(filter.InputBuf(), detail::FilterState::kInputSize, "keep");
  filter.Parse();
  filter.ConsumeChunk(/*min_abs=*/0, /*chunk_start_abs=*/0,
                      {"keep 0", "keep 1", "drop 2", "keep 3"});

  filter.PruneBefore(/*min_abs=*/2);

  EXPECT_THAT(filter.MatchedLines(), ElementsAre(3));
  EXPECT_EQ(filter.DroppedMatched(), 2);
  EXPECT_FALSE(filter.ContainsAbsLine(0));
  EXPECT_TRUE(filter.ContainsAbsLine(3));

  const uint64_t epoch_before_reset = filter.Epoch();
  filter.ResetMatches();

  EXPECT_TRUE(filter.Active());
  EXPECT_THAT(filter.MatchedLines(), IsEmpty());
  EXPECT_EQ(filter.DroppedMatched(), 0);
  EXPECT_EQ(filter.SyncedEndAbs(), 0);
  EXPECT_EQ(filter.Epoch(), epoch_before_reset + 1);
}

TEST(SelectionStateTest, OnClickSelectsAndReclickWithoutDragDeselectsOnRelease) {
  detail::SelectionState sel;

  sel.OnClick(/*abs_line=*/5, /*shift_held=*/false);
  EXPECT_TRUE(sel.Dragging());
  EXPECT_TRUE(sel.Contains(5));
  sel.FinishDrag();
  EXPECT_FALSE(sel.Dragging());
  EXPECT_TRUE(sel.Contains(5));

  // Clicking the same single selected row again toggles it off on mouse release.
  sel.OnClick(/*abs_line=*/5, /*shift_held=*/false);
  sel.FinishDrag();
  EXPECT_FALSE(sel.GetRange().has_value());
  EXPECT_FALSE(sel.Dragging());
  EXPECT_FALSE(sel.Contains(5));
}

TEST(SelectionStateTest, ShiftClickExtendsForwardAndBackwardFromAnchor) {
  detail::SelectionState sel;

  sel.OnClick(/*abs_line=*/5, /*shift_held=*/false);
  sel.FinishDrag();
  sel.OnClick(/*abs_line=*/8, /*shift_held=*/true);
  sel.FinishDrag();
  ASSERT_TRUE(sel.GetRange().has_value());
  EXPECT_EQ(sel.GetRange()->First(), 5);
  EXPECT_EQ(sel.GetRange()->Last(), 8);

  sel.OnClick(/*abs_line=*/2, /*shift_held=*/true);
  sel.FinishDrag();
  ASSERT_TRUE(sel.GetRange().has_value());
  EXPECT_EQ(sel.GetRange()->First(), 2);
  EXPECT_EQ(sel.GetRange()->Last(), 5);
  EXPECT_TRUE(sel.Contains(2));
  EXPECT_TRUE(sel.Contains(5));
  EXPECT_FALSE(sel.Contains(1));
  EXPECT_FALSE(sel.Contains(6));
}

TEST(SelectionStateTest, ExtendDragCancelsPendingDeselect) {
  detail::SelectionState sel;

  sel.OnClick(/*abs_line=*/5, /*shift_held=*/false);
  sel.FinishDrag();
  // Press on already-selected line 5, then drag to 3 before releasing.
  sel.OnClick(/*abs_line=*/5, /*shift_held=*/false);
  sel.ExtendDrag(/*abs_line=*/3);
  sel.FinishDrag();

  ASSERT_TRUE(sel.GetRange().has_value());
  EXPECT_EQ(sel.GetRange()->First(), 3);
  EXPECT_EQ(sel.GetRange()->Last(), 5);
  EXPECT_FALSE(sel.Dragging());
}

TEST(SelectionStateTest, PruneClampsPartiallyEvictedRangeAndClearsFullyEvicted) {
  detail::SelectionState sel;
  sel.OnClick(/*abs_line=*/8, /*shift_held=*/false);
  sel.ExtendDrag(/*abs_line=*/4);

  sel.Prune(/*first_abs=*/6);
  ASSERT_TRUE(sel.GetRange().has_value());
  EXPECT_EQ(sel.GetRange()->anchor, 8);
  EXPECT_EQ(sel.GetRange()->focus, 6);
  EXPECT_FALSE(sel.Contains(5));
  EXPECT_TRUE(sel.Contains(6));
  EXPECT_TRUE(sel.Contains(8));

  sel.Prune(/*first_abs=*/9);
  EXPECT_FALSE(sel.GetRange().has_value());
  EXPECT_FALSE(sel.Dragging());
}

TEST(SelectionStateTest, SelectRangeAndClearResetDragState) {
  detail::SelectionState sel;
  sel.OnClick(/*abs_line=*/4, /*shift_held=*/false);

  sel.SelectRange(/*first=*/2, /*last=*/7);
  EXPECT_FALSE(sel.Dragging());
  ASSERT_TRUE(sel.GetRange().has_value());
  EXPECT_EQ(sel.GetRange()->First(), 2);
  EXPECT_EQ(sel.GetRange()->Last(), 7);

  sel.Clear();
  EXPECT_FALSE(sel.GetRange().has_value());
  EXPECT_FALSE(sel.Dragging());
}

TEST(WrapHeightCacheTest, PrepareEvictsLeadingRowsIncrementallyWithoutRebuild) {
  detail::WrapHeightCache cache;
  const detail::WrapMetrics metrics{/*wrap_width=*/200.0f, /*line_h=*/14.0f,
                                    /*cell_pad_y=*/3.0f, /*char_width=*/7.0f,
                                    /*is_monospace=*/true};

  cache.Prepare(metrics, /*epoch=*/1, /*vis_base=*/10);
  cache.PushHeight(20.0f);
  cache.PushHeight(40.0f);
  cache.PushHeight(20.0f);
  cache.PushHeight(60.0f);
  ASSERT_EQ(cache.CachedCount(), 4);
  ASSERT_FALSE(cache.Empty());

  // Advancing vis_base by 2 evicts the first two rows (20, 40), keeping (20, 60).
  cache.Prepare(metrics, /*epoch=*/1, /*vis_base=*/12);
  EXPECT_EQ(cache.CachedCount(), 2);

  // Appending a 30 px row yields surviving heights [20, 60, 30] (total 110 px).
  cache.PushHeight(30.0f);
  EXPECT_EQ(cache.CachedCount(), 3);
  const detail::WrapHeightCache::Slice slice = cache.ComputeSlice(
      /*scroll_y=*/90.0f, /*viewport_h=*/20.0f, /*scroll_target_vis=*/-1,
      /*do_scroll_bottom=*/false);
  // view_top = 90 hits row 2 [80, 110); 1-row overscan starts at row 1 (top spacer = 20).
  EXPECT_EQ(slice.start_vis, 1);
  EXPECT_EQ(slice.end_vis, 3);
  EXPECT_FLOAT_EQ(slice.top_spacer, 20.0f);
  EXPECT_FLOAT_EQ(slice.bottom_spacer, 0.0f);
}

TEST(WrapHeightCacheTest, PrepareInvalidatesOnMetricEpochOrOutOfRangeVisBaseChange) {
  detail::WrapHeightCache cache;
  const detail::WrapMetrics base{/*wrap_width=*/200.0f, /*line_h=*/14.0f,
                                 /*cell_pad_y=*/3.0f, /*char_width=*/7.0f,
                                 /*is_monospace=*/true};
  auto seed = [&]() {
    cache.Prepare(base, /*epoch=*/1, /*vis_base=*/5);
    cache.PushHeight(20.0f);
    cache.PushHeight(20.0f);
  };

  // Within wrap_width tolerance (<= 0.5 px) keeps cached rows.
  seed();
  detail::WrapMetrics within_tol = base;
  within_tol.wrap_width = 200.4f;
  cache.Prepare(within_tol, /*epoch=*/1, /*vis_base=*/5);
  EXPECT_EQ(cache.CachedCount(), 2);

  // Larger wrap_width change invalidates.
  detail::WrapMetrics wider = base;
  wider.wrap_width = 202.0f;
  cache.Prepare(wider, /*epoch=*/1, /*vis_base=*/5);
  EXPECT_EQ(cache.CachedCount(), 0);

  // Epoch change invalidates.
  seed();
  cache.Prepare(base, /*epoch=*/2, /*vis_base=*/5);
  EXPECT_EQ(cache.CachedCount(), 0);

  // Backward vis_base jump invalidates.
  seed();
  cache.Prepare(base, /*epoch=*/1, /*vis_base=*/4);
  EXPECT_EQ(cache.CachedCount(), 0);

  // vis_base jumping past next_vis_id (5 + 2 = 7) invalidates.
  seed();
  cache.Prepare(base, /*epoch=*/1, /*vis_base=*/8);
  EXPECT_EQ(cache.CachedCount(), 0);
}

TEST(WrapHeightCacheTest, ComputeSliceClipsViewportHonorsTargetAndBottomPin) {
  detail::WrapHeightCache cache;
  const detail::WrapHeightCache::Slice empty_slice =
      cache.ComputeSlice(/*scroll_y=*/0.0f, /*viewport_h=*/40.0f, -1, false);
  EXPECT_EQ(empty_slice.start_vis, 0);
  EXPECT_EQ(empty_slice.end_vis, 0);
  EXPECT_FLOAT_EQ(empty_slice.top_spacer, 0.0f);
  EXPECT_FLOAT_EQ(empty_slice.bottom_spacer, 0.0f);

  const detail::WrapMetrics metrics{/*wrap_width=*/200.0f, /*line_h=*/14.0f,
                                    /*cell_pad_y=*/3.0f, /*char_width=*/7.0f,
                                    /*is_monospace=*/true};
  cache.Prepare(metrics, /*epoch=*/1, /*vis_base=*/0);
  // 10 rows x 20 px = 200 px total.
  for (int i = 0; i < 10; ++i) cache.PushHeight(20.0f);

  // Viewport [80, 120) covers rows 4..5; 1-row overscan yields [3, 7), spacers 60/60.
  const detail::WrapHeightCache::Slice mid = cache.ComputeSlice(
      /*scroll_y=*/80.0f, /*viewport_h=*/40.0f, /*scroll_target_vis=*/-1,
      /*do_scroll_bottom=*/false);
  EXPECT_EQ(mid.start_vis, 3);
  EXPECT_EQ(mid.end_vis, 7);
  EXPECT_FLOAT_EQ(mid.top_spacer, 60.0f);
  EXPECT_FLOAT_EQ(mid.bottom_spacer, 60.0f);

  // Explicit scroll target row 6 (y = 120) overrides scroll_y = 0 -> slice [5, 9).
  const detail::WrapHeightCache::Slice jumped = cache.ComputeSlice(
      /*scroll_y=*/0.0f, /*viewport_h=*/40.0f, /*scroll_target_vis=*/6,
      /*do_scroll_bottom=*/false);
  EXPECT_EQ(jumped.start_vis, 5);
  EXPECT_EQ(jumped.end_vis, 9);
  EXPECT_FLOAT_EQ(jumped.top_spacer, 100.0f);
  EXPECT_FLOAT_EQ(jumped.bottom_spacer, 20.0f);

  // Bottom pin forces end_vis == 10 with zero bottom spacer.
  const detail::WrapHeightCache::Slice bottom = cache.ComputeSlice(
      /*scroll_y=*/0.0f, /*viewport_h=*/40.0f, /*scroll_target_vis=*/-1,
      /*do_scroll_bottom=*/true);
  EXPECT_EQ(bottom.start_vis, 7);
  EXPECT_EQ(bottom.end_vis, 10);
  EXPECT_FLOAT_EQ(bottom.top_spacer, 140.0f);
  EXPECT_FLOAT_EQ(bottom.bottom_spacer, 0.0f);
}

TEST(WrapHeightCacheTest, ResolveWrapWidthUsesMeasuredWidthAndSurvivesClear) {
  detail::WrapHeightCache cache;
  // Unmeasured estimate: 300 - 40 - 4*4 = 244 px.
  EXPECT_FLOAT_EQ(cache.ResolveWrapWidth(/*table_avail_x=*/300.0f, /*col0_w=*/40.0f,
                                         /*cell_pad_x=*/4.0f, /*char_width=*/7.0f),
                  244.0f);

  cache.RecordMeasuredWidth(/*wrap_width=*/238.5f, /*table_avail_x=*/300.0f, /*col0_w=*/40.0f);
  cache.Clear();

  // Measured width persists across Clear() while layout stays within 0.5 px.
  EXPECT_FLOAT_EQ(cache.ResolveWrapWidth(/*table_avail_x=*/300.3f, /*col0_w=*/40.2f,
                                         /*cell_pad_x=*/4.0f, /*char_width=*/7.0f),
                  238.5f);

  // Changing table width beyond 0.5 px reverts to the estimate (360 - 40 - 16 = 304).
  EXPECT_FLOAT_EQ(cache.ResolveWrapWidth(/*table_avail_x=*/360.0f, /*col0_w=*/40.0f,
                                         /*cell_pad_x=*/4.0f, /*char_width=*/7.0f),
                  304.0f);
}

class ConsoleTest : public ::testing::Test {
 protected:
  void SetUp() override {
    orig_config_ = mju_getLogConfig();
    mjLogConfig cfg = orig_config_;
    cfg.logto_console = true;
    cfg.logto_file = false;
    mju_setLogConfig(cfg);
    console_.Clear();
  }

  void TearDown() override { mju_setLogConfig(orig_config_); }

  mjLogConfig orig_config_;
  Console& console_ = Console::Get();
};

TEST_F(ConsoleTest, AddsPrefixedLinesAndCountsMessages) {
  console_.Add(mjLOG_INFO, "info");
  console_.Add(mjLOG_WARNING, "two\nlines");
  console_.Add(mjLOG_ERROR, "ERROR: already prefixed");

  EXPECT_THAT(console_.GetLines(),
              ElementsAre("INFO: info", "WARNING: two", "lines", "ERROR: already prefixed"));
  const ConsoleCounts counts = console_.GetCounts();
  EXPECT_EQ(counts.messages, 3);
  EXPECT_EQ(counts.warnings, 1);
  EXPECT_EQ(counts.errors, 1);
}

TEST_F(ConsoleTest, EmptyMessageAddsPrefixOnly) {
  console_.Add(mjLOG_INFO, "");
  EXPECT_THAT(console_.GetLines(), ElementsAre("INFO: "));
}

TEST_F(ConsoleTest, AddsBodyLinesAfterMessage) {
  console_.Add(mjLOG_WARNING, "subject", "body\nmore body");

  // Only the first line gets the prefix, and it all counts as one message.
  EXPECT_THAT(console_.GetLines(), ElementsAre("WARNING: subject", "body", "more body"));
  const ConsoleCounts counts = console_.GetCounts();
  EXPECT_EQ(counts.messages, 1);
  EXPECT_EQ(counts.warnings, 1);
}

TEST_F(ConsoleTest, OnlyLogPrints) {
  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  console_.Log(mjLOG_INFO, "printed");
  console_.Log(mjLOG_ERROR, "ERROR: printed");
  console_.Add(mjLOG_ERROR, "not printed");

  // Like the default handler, with a blank line after each message.
  EXPECT_EQ(testing::internal::GetCapturedStdout(), "INFO: printed\n\n");
  EXPECT_EQ(testing::internal::GetCapturedStderr(), "ERROR: printed\n\n");
  EXPECT_THAT(console_.GetLines(),
              ElementsAre("INFO: printed", "ERROR: printed", "ERROR: not printed"));
}

TEST_F(ConsoleTest, LogPrintsAndWritesPerLogConfig) {
  const std::string log_path = testing::TempDir() + "/console_test_log.txt";
  std::remove(log_path.c_str());

  mjLogConfig cfg = mju_getLogConfig();
  cfg.logto_console = false;
  cfg.logto_file = true;
  std::snprintf(cfg.logfile, sizeof(cfg.logfile), "%s", log_path.c_str());
  mju_setLogConfig(cfg);

  testing::internal::CaptureStderr();
  console_.Log(mjLOG_ERROR, "load failed");
  EXPECT_EQ(testing::internal::GetCapturedStderr(), "");
  // The console still gets the message; only printing is off.
  EXPECT_THAT(console_.GetLines(), ElementsAre("ERROR: load failed"));

  // Log file entries carry a timestamp, like the default handler's.
  std::ifstream file(log_path);
  std::string file_contents((std::istreambuf_iterator<char>(file)),
                            std::istreambuf_iterator<char>());
  EXPECT_THAT(file_contents, MatchesRegex("ERROR .+: load failed\n\n"));
  std::remove(log_path.c_str());
}

TEST_F(ConsoleTest, ClearRemovesLinesAndResetsCounts) {
  console_.Add(mjLOG_WARNING, "warning");
  console_.Add(mjLOG_ERROR, "error");
  console_.Clear();

  EXPECT_THAT(console_.GetLines(), IsEmpty());
  const ConsoleCounts counts = console_.GetCounts();
  EXPECT_EQ(counts.messages, 0);
  EXPECT_EQ(counts.warnings, 0);
  EXPECT_EQ(counts.errors, 0);
}

TEST_F(ConsoleTest, KeepsOnlyTheMostRecentBytes) {
  constexpr size_t kSmallMaxBytes = 1024;
  Console console(kSmallMaxBytes);
  const std::string filler(128, 'x');
  const int num_lines = static_cast<int>(kSmallMaxBytes / filler.size()) + 5;
  for (int i = 0; i < num_lines; ++i) {
    console.Add(mjLOG_INFO, std::to_string(i) + ' ' + filler);
  }

  const std::vector<std::string> lines = console.GetLines();
  ASSERT_THAT(lines, Not(IsEmpty()));
  EXPECT_LT(lines.size(), num_lines);
  size_t bytes = 0;
  for (const std::string& line : lines) {
    bytes += Console::LineBytes(line);
  }
  EXPECT_LE(bytes, kSmallMaxBytes);
  EXPECT_GT(bytes + 2 * filler.size(), kSmallMaxBytes);  // Not too eager.
  // The oldest lines were dropped and the most recent ones kept.
  const int first_kept = num_lines - static_cast<int>(lines.size());
  EXPECT_TRUE(lines.front().starts_with("INFO: " + std::to_string(first_kept) + ' '))
      << lines.front().substr(0, 20);
  EXPECT_TRUE(lines.back().starts_with("INFO: " + std::to_string(num_lines - 1) + ' '))
      << lines.back().substr(0, 20);
  EXPECT_EQ(console.GetCounts().messages, num_lines);
}

// Console::Init installs its handler only once per process, so this is the
// only test that calls it.
TEST_F(ConsoleTest, InitAddsEngineMessagesAndPassesThemOn) {
  static auto* passed_on = new std::vector<std::string>();
  const mjfLogHandler original =
      mju_setLogHandler([](const mjLogMessage* msg) { passed_on->push_back(msg->subject); });
  Console::Init();
  Console::Init();  // Does nothing, so messages are passed on only once.

  mju_warning("engine warning");

  // Turning off terminal printing does not affect the console.
  mjLogConfig cfg = mju_getLogConfig();
  cfg.logto_console = false;
  mju_setLogConfig(cfg);
  mju_warning("not printed");

  // Info messages from topics that are not enabled are skipped, like in the
  // default handler.
  mju_info(mjTOPIC_SLEEP, "topic off");
  cfg.topics |= 1 << (mjTOPIC_SLEEP - 1);
  mju_setLogConfig(cfg);
  mju_info(mjTOPIC_SLEEP, "topic on");

  mju_setLogHandler(original);

  EXPECT_THAT(console_.GetLines(),
              ElementsAre("WARNING: engine warning", "WARNING: not printed", "INFO: topic on"));
  EXPECT_THAT(*passed_on, ElementsAre("engine warning", "not printed", "topic off", "topic on"));
}

class ConsoleGuiTest : public ::testing::Test {
 protected:
  static constexpr int kColFilter = 0;
  static constexpr int kColTopics = 1;
  static constexpr int kColSpacer = 2;
  static constexpr int kColWrap = 3;
  static constexpr int kColAutoScroll = 4;
  static constexpr int kColPrevIssue = 5;
  static constexpr int kColNextIssue = 6;
  static constexpr int kColMore = 7;

  void SetUp() override {
    orig_log_config_ = mju_getLogConfig();
    mjLogConfig cfg = orig_log_config_;
    cfg.logto_console = true;
    cfg.logto_file = false;
    cfg.topics = 0;
    mju_setLogConfig(cfg);
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* pixels = nullptr;
    int width = 0;
    int height = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
    CopiedText().clear();
    SetClipboardCopyCallback(&OnClipboardCopy);
  }

  void TearDown() override {
    SetClipboardCopyCallback(nullptr);
    ImGui::DestroyContext();
    mju_setLogConfig(orig_log_config_);
  }

  mjLogConfig orig_log_config_;

  static std::string& CopiedText() {
    static auto* text = new std::string();
    return *text;
  }

  static void OnClipboardCopy(const char* text) { CopiedText() = text ? text : ""; }

  void RunFrame(Console& console, ImVec2 win_size = ImVec2(480, 200)) {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(win_size, ImGuiCond_Always);
    if (ImGui::Begin("Console")) {
      console.WindowGui();
    }
    ImGui::End();
    ImGui::Render();
  }

  void RunFrames(Console& console, int count, ImVec2 win_size = ImVec2(480, 200)) {
    for (int i = 0; i < count; ++i) {
      RunFrame(console, win_size);
    }
  }

  ImGuiWindow* ConsoleWindow() { return ImGui::FindWindowByName("Console"); }

  ImGuiWindow* TableWindow() {
    ImGuiWindow* parent = ConsoleWindow();
    if (!parent) return nullptr;
    ImGuiContext& g = *GImGui;
    for (ImGuiWindow* win : g.Windows) {
      if (win->RootWindow == parent && std::strstr(win->Name, "##ConsoleTable") != nullptr) {
        return win;
      }
    }
    return nullptr;
  }

  ImGuiTable* ToolbarTable() {
    ImGuiWindow* parent = ConsoleWindow();
    EXPECT_NE(parent, nullptr);
    ImGuiID id = parent->GetID("##ConsoleToolbar");
    ImGuiTable* table = ImGui::TableFindByID(id);
    EXPECT_NE(table, nullptr);
    return table;
  }

  ImVec2 ToolbarButtonCenter(int col) {
    ImGuiTable* table = ToolbarTable();
    const ImGuiTableColumn& c = table->Columns[col];
    return ImVec2((c.WorkMinX + c.WorkMaxX) * 0.5f,
                  (table->OuterRect.Min.y + table->OuterRect.Max.y) * 0.5f);
  }

  ImGuiWindow* ActivePopupWindow() {
    ImGuiContext& g = *GImGui;
    for (int i = g.Windows.Size - 1; i >= 0; --i) {
      ImGuiWindow* win = g.Windows[i];
      if (win->Active && (win->Flags & ImGuiWindowFlags_Popup) != 0) {
        return win;
      }
    }
    return nullptr;
  }

  void ClickMoreMenuItem(Console& console, int menu_item_index,
                         ImVec2 win_size = ImVec2(480, 200)) {
    ClickAt(console, ToolbarButtonCenter(kColMore), ImGuiMouseButton_Left, win_size);
    ImGuiWindow* popup = ActivePopupWindow();
    ASSERT_NE(popup, nullptr);
    const ImGuiStyle& style = ImGui::GetStyle();
    const float line_h = ImGui::GetTextLineHeight();
    const float stride = ImGui::GetFrameHeight();
    const float y =
        popup->InnerRect.Min.y + style.WindowPadding.y + menu_item_index * stride + line_h * 0.5f;
    ClickAt(console, ImVec2(popup->InnerRect.GetCenter().x, y), ImGuiMouseButton_Left, win_size);
  }

  void TypeText(Console& console, const char* text, ImVec2 win_size = ImVec2(480, 200)) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddInputCharactersUTF8(text);
    RunFrames(console, 2, win_size);
  }

  void SetFilterText(Console& console, const char* text, ImVec2 win_size = ImVec2(600, 260)) {
    ClickAt(console, ToolbarButtonCenter(kColFilter), ImGuiMouseButton_Left, win_size);
    PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
    PressChord(console, ImGuiKey_None, ImGuiKey_Backspace, win_size);
    if (text != nullptr && text[0] != '\0') {
      TypeText(console, text, win_size);
    }
    // Press Enter to commit and leave the filter input unfocused.
    PressChord(console, ImGuiKey_None, ImGuiKey_Enter, win_size);
  }

  float RowHeight() const {
    return ImGui::GetTextLineHeight() + ImGui::GetStyle().CellPadding.y * 2.0f;
  }

  ImVec2 RowPoint(int visible_row, float x_offset = 12.0f) {
    ImGuiWindow* table_win = TableWindow();
    EXPECT_NE(table_win, nullptr);
    return ImVec2(table_win->InnerRect.Min.x + x_offset,
                  table_win->InnerRect.Min.y + (visible_row + 0.5f) * RowHeight());
  }

  void ClickAt(Console& console, ImVec2 pos, ImGuiMouseButton button = ImGuiMouseButton_Left,
               ImVec2 win_size = ImVec2(480, 200)) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(pos.x, pos.y);
    RunFrame(console, win_size);
    io.AddMouseButtonEvent(button, true);
    RunFrame(console, win_size);
    io.AddMouseButtonEvent(button, false);
    RunFrames(console, 2, win_size);
  }

  void ShiftClickAt(Console& console, ImVec2 pos, ImVec2 win_size = ImVec2(480, 200)) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(pos.x, pos.y);
    io.AddKeyEvent(ImGuiMod_Shift, true);
    RunFrame(console, win_size);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    RunFrame(console, win_size);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    io.AddKeyEvent(ImGuiMod_Shift, false);
    RunFrames(console, 2, win_size);
  }

  void DragFromTo(Console& console, ImVec2 from, ImVec2 to, ImVec2 win_size = ImVec2(480, 200)) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(from.x, from.y);
    RunFrame(console, win_size);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    RunFrame(console, win_size);
    io.AddMousePosEvent(to.x, to.y);
    RunFrames(console, 2, win_size);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    RunFrames(console, 2, win_size);
  }

  void PressChord(Console& console, ImGuiKey mod, ImGuiKey key,
                  ImVec2 win_size = ImVec2(480, 200)) {
    ImGuiIO& io = ImGui::GetIO();
    if (mod != ImGuiKey_None) {
      io.AddKeyEvent(mod, true);
      RunFrame(console, win_size);
    }
    io.AddKeyEvent(key, true);
    RunFrame(console, win_size);
    io.AddKeyEvent(key, false);
    if (mod != ImGuiKey_None) {
      io.AddKeyEvent(mod, false);
    }
    RunFrames(console, 2, win_size);
  }
};

TEST_F(ConsoleGuiTest, OuterWindowHasNoScrollbar) {
  Console console;
  for (int i = 0; i < 60; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 3);
  ASSERT_NE(ConsoleWindow(), nullptr);
  EXPECT_EQ(ConsoleWindow()->ScrollMax.y, 0.0f);
  ASSERT_NE(TableWindow(), nullptr);
  EXPECT_GT(TableWindow()->ScrollMax.y, 0.0f);
}

TEST_F(ConsoleGuiTest, WrapLinesToggleViaButtonAndAltZ) {
  Console console;
  std::string long_line;
  for (int i = 0; i < 40; ++i) {
    long_line += "word" + std::to_string(i) + " ";
  }
  console.Add(mjLOG_INFO, long_line);

  const ImVec2 win_size(300, 200);
  RunFrames(console, 3, win_size);

  // Unwrapped by default: long line triggers horizontal scrolling.
  ASSERT_NE(TableWindow(), nullptr);
  const float unwrapped_scroll_max_x = TableWindow()->ScrollMax.x;
  const float unwrapped_content_h = TableWindow()->ContentSize.y;
  EXPECT_GT(unwrapped_scroll_max_x, 0.0f);

  // Click the Wrap toggle button: horizontal scroll disappears and row wraps taller.
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_EQ(TableWindow()->ScrollMax.x, 0.0f);
  EXPECT_GT(TableWindow()->ContentSize.y, unwrapped_content_h);

  // Alt+Z toggles wrap back off while the Console window is focused.
  PressChord(console, ImGuiMod_Alt, ImGuiKey_Z, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_GT(TableWindow()->ScrollMax.x, 0.0f);
}

TEST_F(ConsoleGuiTest, SelectDragShiftClickAndCopyToClipboard) {
  Console console;
  for (int i = 0; i < 8; ++i) {
    console.Add(mjLOG_INFO, "msg " + std::to_string(i));
  }
  const ImVec2 win_size(480, 260);
  RunFrames(console, 3, win_size);

  // Click row 1 (line number column) and copy via Ctrl+C. Focusing a log line
  // does not set WantCaptureKeyboard globally so scene shortcuts keep working.
  ClickAt(console, RowPoint(1, 10.0f), ImGuiMouseButton_Left, win_size);
  EXPECT_FALSE(ImGui::GetIO().WantCaptureKeyboard);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: msg 1");

  // Shift+Click row 3 extends selection to rows 1..3.
  ShiftClickAt(console, RowPoint(3, 10.0f), win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: msg 1\nINFO: msg 2\nINFO: msg 3");

  // Dragging directly across the log text column selects a range (rows 5..3).
  DragFromTo(console, RowPoint(5, 80.0f), RowPoint(3, 80.0f), win_size);
  ClickMoreMenuItem(console, /*menu_item_index=*/1, win_size);
  EXPECT_EQ(CopiedText(), "INFO: msg 3\nINFO: msg 4\nINFO: msg 5");

  // Escape clears selection; Ctrl+C does nothing when nothing is selected.
  PressChord(console, ImGuiKey_None, ImGuiKey_Escape, win_size);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  // Clicking row 2 selects it; clicking the title bar keeps the selection,
  // while clicking empty space in the toolbar spacer or below the rows clears it.
  ClickAt(console, RowPoint(2, 80.0f), ImGuiMouseButton_Left, win_size);
  ClickAt(console, ConsoleWindow()->TitleBarRect().GetCenter(), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: msg 2");

  ClickAt(console, ToolbarButtonCenter(kColSpacer), ImGuiMouseButton_Left, win_size);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  ClickAt(console, RowPoint(2, 80.0f), ImGuiMouseButton_Left, win_size);
  ImVec2 empty_space(TableWindow()->InnerRect.Min.x + 80.0f, TableWindow()->InnerRect.Max.y - 8.0f);
  ClickAt(console, empty_space, ImGuiMouseButton_Left, win_size);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  // Clicking single selected row again without dragging deselects it.
  ClickAt(console, RowPoint(4, 10.0f), ImGuiMouseButton_Left, win_size);
  ClickAt(console, RowPoint(4, 10.0f), ImGuiMouseButton_Left, win_size);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  // Ctrl+A selects all lines, after which Ctrl+C copies them all.
  ClickAt(console, RowPoint(1, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(),
            "INFO: msg 0\nINFO: msg 1\nINFO: msg 2\nINFO: msg 3\n"
            "INFO: msg 4\nINFO: msg 5\nINFO: msg 6\nINFO: msg 7");
}

TEST_F(ConsoleGuiTest, DragSelectingLogTextDoesNotMoveFloatingWindow) {
  Console console;
  for (int i = 0; i < 8; ++i) {
    console.Add(mjLOG_INFO, "msg " + std::to_string(i));
  }

  const ImVec2 initial_pos(40.0f, 40.0f);
  const ImVec2 win_size(480.0f, 260.0f);
  auto run_floating_frame = [&]() {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(initial_pos, ImGuiCond_Once);
    ImGui::SetNextWindowSize(win_size, ImGuiCond_Once);
    if (ImGui::Begin("Console")) {
      console.WindowGui();
    }
    ImGui::End();
    ImGui::Render();
  };
  auto drag_floating = [&](ImVec2 from, ImVec2 to) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(from.x, from.y);
    run_floating_frame();
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    run_floating_frame();
    io.AddMousePosEvent(to.x, to.y);
    run_floating_frame();
    run_floating_frame();
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    run_floating_frame();
    run_floating_frame();
  };

  ASSERT_FALSE(ImGui::GetIO().ConfigWindowsMoveFromTitleBarOnly);
  for (int i = 0; i < 3; ++i) {
    run_floating_frame();
  }
  ASSERT_NE(ConsoleWindow(), nullptr);
  ASSERT_EQ(ConsoleWindow()->Pos.x, initial_pos.x);
  ASSERT_EQ(ConsoleWindow()->Pos.y, initial_pos.y);

  // Dragging across the log text column selects rows without moving the window.
  drag_floating(RowPoint(5, 80.0f), RowPoint(2, 140.0f));
  EXPECT_EQ(ConsoleWindow()->Pos.x, initial_pos.x);
  EXPECT_EQ(ConsoleWindow()->Pos.y, initial_pos.y);

  ImGuiIO& io = ImGui::GetIO();
  io.AddKeyEvent(ImGuiMod_Ctrl, true);
  run_floating_frame();
  io.AddKeyEvent(ImGuiKey_C, true);
  run_floating_frame();
  io.AddKeyEvent(ImGuiKey_C, false);
  io.AddKeyEvent(ImGuiMod_Ctrl, false);
  run_floating_frame();
  EXPECT_EQ(CopiedText(), "INFO: msg 2\nINFO: msg 3\nINFO: msg 4\nINFO: msg 5");

  // Dragging in empty space below the rows also keeps the floating window fixed.
  const ImVec2 empty_start(TableWindow()->InnerRect.Min.x + 80.0f,
                           TableWindow()->InnerRect.Max.y - 8.0f);
  drag_floating(empty_start, ImVec2(empty_start.x + 40.0f, empty_start.y - 20.0f));
  EXPECT_EQ(ConsoleWindow()->Pos.x, initial_pos.x);
  EXPECT_EQ(ConsoleWindow()->Pos.y, initial_pos.y);

  // Dragging the Console title bar still moves the floating window normally.
  const ImVec2 title_center = ConsoleWindow()->TitleBarRect().GetCenter();
  drag_floating(title_center, ImVec2(title_center.x + 50.0f, title_center.y + 30.0f));
  EXPECT_NEAR(ConsoleWindow()->Pos.x, initial_pos.x + 50.0f, 1.0f);
  EXPECT_NEAR(ConsoleWindow()->Pos.y, initial_pos.y + 30.0f, 1.0f);
}

TEST_F(ConsoleGuiTest, SelectionStaysPinnedWhenOldLinesAreDropped) {
  // Small byte cap so appending additional lines evicts older lines.
  Console console(1024);
  const std::string pad(64, 'a');
  for (int i = 0; i < 6; ++i) {
    console.Add(mjLOG_INFO, "row " + std::to_string(i) + " " + pad);
  }
  RunFrames(console, 3);

  // Select row 4 (index 4).
  ClickAt(console, RowPoint(4, 10.0f));
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C);
  EXPECT_EQ(CopiedText(), "INFO: row 4 " + pad);

  // Push enough new lines to evict rows 0..2 while row 4 stays in the buffer.
  for (int i = 6; i < 10; ++i) {
    console.Add(mjLOG_INFO, "row " + std::to_string(i) + " " + pad);
  }
  RunFrames(console, 2);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C);
  EXPECT_EQ(CopiedText(), "INFO: row 4 " + pad);
}

TEST_F(ConsoleGuiTest, AutoScrollToggleAndMouseWheel) {
  Console console;
  for (int i = 0; i < 80; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);

  ASSERT_NE(TableWindow(), nullptr);
  ASSERT_GT(TableWindow()->ScrollMax.y, 0.0f);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Turning off auto-scroll via toolbar button while at the bottom keeps it off
  // as new lines arrive.
  const float pinned_scroll_y = TableWindow()->Scroll.y;
  ClickAt(console, ToolbarButtonCenter(kColAutoScroll));
  for (int i = 80; i < 110; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);
  EXPECT_NEAR(TableWindow()->Scroll.y, pinned_scroll_y, 1.0f);
  EXPECT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y - 20.0f);

  // Turning auto-scroll back on jumps immediately to the bottom.
  ClickAt(console, ToolbarButtonCenter(kColAutoScroll));
  RunFrames(console, 3);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Scrolling up with the mouse wheel disables auto-scroll.
  ImGuiIO& io = ImGui::GetIO();
  const ImVec2 mid = TableWindow()->InnerRect.GetCenter();
  io.AddMousePosEvent(mid.x, mid.y);
  RunFrame(console);
  io.AddMouseWheelEvent(0.0f, 3.0f);
  RunFrames(console, 3);
  const float scrolled_up_y = TableWindow()->Scroll.y;
  EXPECT_LT(scrolled_up_y, TableWindow()->ScrollMax.y - 10.0f);

  for (int i = 110; i < 130; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 3);
  EXPECT_NEAR(TableWindow()->Scroll.y, scrolled_up_y, 1.0f);

  // Scrolling back down to the bottom with the mouse wheel re-enables auto-scroll.
  for (int step = 0; step < 15 && TableWindow()->Scroll.y < TableWindow()->ScrollMax.y - 1.0f;
       ++step) {
    io.AddMouseWheelEvent(0.0f, -5.0f);
    RunFrame(console);
  }
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  for (int i = 130; i < 160; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Shift+clicking the vertical scrollbar track jumps to the clicked position
  // without a mouse wheel event: jumping up disables auto-scroll, and jumping
  // back to the bottom re-enables it.
  const ImRect sb_rect = ImGui::GetWindowScrollbarRect(TableWindow(), ImGuiAxis_Y);
  ShiftClickAt(console, ImVec2(sb_rect.GetCenter().x, sb_rect.Min.y + 4.0f));
  RunFrames(console, 2);
  const float sb_top_y = TableWindow()->Scroll.y;
  EXPECT_LT(sb_top_y, TableWindow()->ScrollMax.y - 20.0f);

  for (int i = 160; i < 180; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 3);
  EXPECT_NEAR(TableWindow()->Scroll.y, sb_top_y, 1.0f);

  ShiftClickAt(console, ImVec2(sb_rect.GetCenter().x, sb_rect.Max.y - 4.0f));
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  for (int i = 180; i < 200; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);
}

TEST_F(ConsoleGuiTest, ScrollingUpDisengagesAutoScrollWhileStreaming) {
  Console console;
  int next_line = 0;
  auto stream_lines = [&](int count) {
    for (int i = 0; i < count; ++i) {
      console.Add(mjLOG_INFO, "stream " + std::to_string(next_line++));
    }
  };

  stream_lines(80);
  RunFrames(console, 4);
  ASSERT_NE(TableWindow(), nullptr);
  ASSERT_GT(TableWindow()->ScrollMax.y, 0.0f);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Continuously stream lines every frame and confirm auto-scroll tracks bottom.
  for (int f = 0; f < 5; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  RunFrame(console);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Scroll up with the mouse wheel while lines continue streaming every frame.
  ImGuiIO& io = ImGui::GetIO();
  const ImVec2 mid = TableWindow()->InnerRect.GetCenter();
  io.AddMousePosEvent(mid.x, mid.y);
  stream_lines(5);
  RunFrame(console);
  io.AddMouseWheelEvent(0.0f, 3.0f);
  stream_lines(5);
  RunFrame(console);
  const float wheel_pinned_y = TableWindow()->Scroll.y;

  for (int f = 0; f < 6; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  EXPECT_NEAR(TableWindow()->Scroll.y, wheel_pinned_y, 1.0f);
  EXPECT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y - 50.0f);

  // Re-enable auto-scroll via toolbar button while streaming.
  ClickAt(console, ToolbarButtonCenter(kColAutoScroll));
  for (int f = 0; f < 4; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  RunFrame(console);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  // Jump up via the vertical scrollbar track while lines stream every frame.
  const ImRect sb_rect = ImGui::GetWindowScrollbarRect(TableWindow(), ImGuiAxis_Y);
  io.AddMousePosEvent(sb_rect.GetCenter().x, sb_rect.Min.y + 4.0f);
  io.AddKeyEvent(ImGuiMod_Shift, true);
  stream_lines(5);
  RunFrame(console);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  stream_lines(5);
  RunFrame(console);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  io.AddKeyEvent(ImGuiMod_Shift, false);
  stream_lines(5);
  RunFrame(console);
  const float sb_pinned_y = TableWindow()->Scroll.y;
  EXPECT_LT(sb_pinned_y, TableWindow()->ScrollMax.y - 50.0f);

  for (int f = 0; f < 6; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  EXPECT_NEAR(TableWindow()->Scroll.y, sb_pinned_y, 1.0f);

  // Re-enable auto-scroll, then verify even a small upward wheel tick (<20px)
  // disengages auto-scroll while streaming.
  ClickAt(console, ToolbarButtonCenter(kColAutoScroll));
  for (int f = 0; f < 4; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  RunFrame(console);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  io.AddMousePosEvent(mid.x, mid.y);
  stream_lines(5);
  RunFrame(console);
  io.AddMouseWheelEvent(0.0f, 0.2f);
  stream_lines(5);
  RunFrame(console);
  const float small_tick_pinned_y = TableWindow()->Scroll.y;

  for (int f = 0; f < 6; ++f) {
    stream_lines(5);
    RunFrame(console);
  }
  EXPECT_NEAR(TableWindow()->Scroll.y, small_tick_pinned_y, 1.0f);
  EXPECT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y - 50.0f);
}

TEST_F(ConsoleGuiTest, NavigatePrevAndNextErrorsAndWarnings) {
  Console console;
  // Build 120 lines with multi-line errors and warnings at known indices:
  //   line 10..12: ERROR (3 lines)
  //   line 35..36: WARNING (2 lines)
  //   line 70:     ERROR (1 line)
  //   line 95:     WARNING (1 line)
  int cur = 0;
  while (cur < 120) {
    if (cur == 10) {
      console.Add(mjLOG_ERROR, "err 10\nerr 11\nerr 12");
      cur += 3;
    } else if (cur == 35) {
      console.Add(mjLOG_WARNING, "warn 35\nwarn 36");
      cur += 2;
    } else if (cur == 70) {
      console.Add(mjLOG_ERROR, "err 70");
      cur += 1;
    } else if (cur == 95) {
      console.Add(mjLOG_WARNING, "warn 95");
      cur += 1;
    } else {
      console.Add(mjLOG_INFO, "info " + std::to_string(cur));
      cur += 1;
    }
  }

  RunFrames(console, 4);
  const float row_h = RowHeight();
  auto expected_top_y = [&](int line_idx) { return line_idx * row_h; };

  // Start at bottom (~lines 110..120). LMB Prev steps through 95 -> 70 -> 35 -> 10.
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(95), row_h * 1.5f);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(70), row_h * 1.5f);

  // Notice multi-line warning at 35..36 is visited once (at line 35).
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(35), row_h * 1.5f);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(10), row_h * 1.5f);

  // RMB Next skips the warning at 35 and jumps directly from error 10 to error 70.
  ClickAt(console, ToolbarButtonCenter(kColNextIssue), ImGuiMouseButton_Right);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(70), row_h * 1.5f);

  // LMB Next visits the warning at 95.
  ClickAt(console, ToolbarButtonCenter(kColNextIssue), ImGuiMouseButton_Left);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(95), row_h * 1.5f);

  // RMB Prev from 95 skips back to error 70, then skips warning 35 to error 10.
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Right);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(70), row_h * 1.5f);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Right);
  RunFrames(console, 2);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_top_y(10), row_h * 1.5f);

  // Clear Console menu item in the overflow menu empties the console.
  ClickMoreMenuItem(console, /*menu_item_index=*/2);
  EXPECT_THAT(console.GetLines(), IsEmpty());
  EXPECT_EQ(console.GetCounts().messages, 0);
}

TEST_F(ConsoleGuiTest, PageUpAndPageDownScrollConsole) {
  Console console;
  for (int i = 0; i < 100; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);
  const float bottom_y = TableWindow()->Scroll.y;
  EXPECT_GT(bottom_y, 0.0f);

  // Focus console, then PageUp scrolls up and disables auto-scroll.
  ClickAt(console, TableWindow()->InnerRect.GetCenter());
  PressChord(console, ImGuiKey_None, ImGuiKey_PageUp);
  RunFrames(console, 2);
  const float after_pgup = TableWindow()->Scroll.y;
  EXPECT_LT(after_pgup, bottom_y);

  for (int i = 100; i < 120; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 3);
  EXPECT_NEAR(TableWindow()->Scroll.y, after_pgup, 1.0f);

  // PageDown scrolls down; paging all the way to the bottom re-enables auto-scroll.
  PressChord(console, ImGuiKey_None, ImGuiKey_PageDown);
  RunFrames(console, 2);
  EXPECT_GT(TableWindow()->Scroll.y, after_pgup);

  for (int step = 0; step < 20 && TableWindow()->Scroll.y < TableWindow()->ScrollMax.y - 1.0f;
       ++step) {
    PressChord(console, ImGuiKey_None, ImGuiKey_PageDown);
    RunFrames(console, 2);
  }
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);

  for (int i = 120; i < 140; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  RunFrames(console, 4);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);
}

TEST_F(ConsoleGuiTest, WrappedModeSupportsIssueNavigationAndSelection) {
  Console console;
  const std::string long_body(160, 'x');
  for (int i = 0; i < 40; ++i) {
    if (i == 5) {
      console.Add(mjLOG_ERROR, "first error " + long_body);
    } else if (i == 25) {
      console.Add(mjLOG_WARNING, "mid warning " + long_body);
    } else {
      console.Add(mjLOG_INFO, "entry " + std::to_string(i) + " " + long_body);
    }
  }
  const ImVec2 win_size(260, 200);
  RunFrames(console, 4, win_size);

  // Enable wrap mode.
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 3, win_size);
  EXPECT_EQ(TableWindow()->ScrollMax.x, 0.0f);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 2.0f);

  // Navigate to previous warning (25), then previous error (5).
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 3, win_size);
  const float warn_scroll_y = TableWindow()->Scroll.y;
  EXPECT_LT(warn_scroll_y, TableWindow()->ScrollMax.y);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 3, win_size);
  const float err_scroll_y = TableWindow()->Scroll.y;
  EXPECT_LT(err_scroll_y, warn_scroll_y);

  // Clicking on the visible wrapped error row (near top of viewport) selects
  // the full untruncated line.
  ClickAt(console,
          ImVec2(TableWindow()->InnerRect.Min.x + 60.0f, TableWindow()->InnerRect.Min.y + 8.0f),
          ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "ERROR: first error " + long_body);
}

TEST_F(ConsoleGuiTest, ShortcutsIgnoreInputWhenAnotherWindowIsFocused) {
  Console console;
  console.Add(mjLOG_INFO, "a very long line " + std::string(160, 'z'));

  auto run_with_other_window = [&]() {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(300, 200), ImGuiCond_Always);
    if (ImGui::Begin("Console")) {
      console.WindowGui();
    }
    ImGui::End();
    ImGui::SetNextWindowPos(ImVec2(320, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(200, 200), ImGuiCond_Always);
    if (ImGui::Begin("Other")) {
      ImGui::TextUnformatted("Other window");
    }
    ImGui::End();
    ImGui::Render();
  };

  for (int i = 0; i < 3; ++i) {
    run_with_other_window();
  }
  // Click inside the "Other" window to focus it.
  ImGuiIO& io = ImGui::GetIO();
  io.AddMousePosEvent(400.0f, 100.0f);
  run_with_other_window();
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  run_with_other_window();
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  run_with_other_window();
  run_with_other_window();

  EXPECT_FALSE(io.WantCaptureKeyboard);
  const float scroll_max_x_before = TableWindow()->ScrollMax.x;
  EXPECT_GT(scroll_max_x_before, 0.0f);

  // Send Ctrl+C and Alt+Z while "Other" is focused: Console must not react.
  CopiedText().clear();
  io.AddKeyEvent(ImGuiMod_Ctrl, true);
  run_with_other_window();
  io.AddKeyEvent(ImGuiKey_C, true);
  run_with_other_window();
  io.AddKeyEvent(ImGuiKey_C, false);
  io.AddKeyEvent(ImGuiMod_Ctrl, false);
  run_with_other_window();
  EXPECT_THAT(CopiedText(), IsEmpty());

  io.AddKeyEvent(ImGuiMod_Alt, true);
  run_with_other_window();
  io.AddKeyEvent(ImGuiKey_Z, true);
  run_with_other_window();
  io.AddKeyEvent(ImGuiKey_Z, false);
  io.AddKeyEvent(ImGuiMod_Alt, false);
  run_with_other_window();
  run_with_other_window();
  EXPECT_GT(TableWindow()->ScrollMax.x, 0.0f);
}

TEST_F(ConsoleGuiTest, DraggingNearTopEdgeAutoScrollsAndExtendsSelection) {
  Console console;
  for (int i = 0; i < 60; ++i) {
    console.Add(mjLOG_INFO, "row " + std::to_string(i));
  }
  RunFrames(console, 4);

  const float start_scroll_y = TableWindow()->Scroll.y;
  ASSERT_GT(start_scroll_y, 0.0f);

  // Press on a middle row, then drag past the drag threshold into the top edge
  // auto-scroll zone.
  ImGuiIO& io = ImGui::GetIO();
  const ImVec2 start_pt = RowPoint(4, 10.0f);
  const ImVec2 top_edge_pt(TableWindow()->InnerRect.Min.x + 10.0f, TableWindow()->Pos.y + 4.0f);
  io.AddMousePosEvent(start_pt.x, start_pt.y);
  RunFrame(console);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  RunFrame(console);
  io.AddMousePosEvent(top_edge_pt.x, top_edge_pt.y);
  RunFrames(console, 5);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  RunFrames(console, 2);

  EXPECT_LT(TableWindow()->Scroll.y, start_scroll_y);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C);
  EXPECT_THAT(CopiedText(), HasSubstr("\n"));
}

TEST_F(ConsoleGuiTest, TruncatesLongLinesForDisplayWhileCopyingFullContent) {
  Console console;
  // Place a 2-byte UTF-8 sequence ("é") straddling byte 1000 of the prefixed
  // line ("INFO: " is 6 bytes, so index 993 in the payload is byte 999).
  std::string long_payload(993, 'a');
  long_payload += "\xC3\xA9";
  long_payload.append(1500, 'b');
  const std::string expected_full = "INFO: " + long_payload;
  console.Add(mjLOG_INFO, long_payload);

  const ImVec2 win_size(400, 200);
  RunFrames(console, 3, win_size);

  ASSERT_NE(TableWindow(), nullptr);
  const float char_w = ImGui::CalcTextSize("a").x;
  // Unwrapped display is capped near 1000 chars + "... [truncated]", not 2500.
  EXPECT_GT(TableWindow()->ContentSize.x, 900.0f * char_w);
  EXPECT_LT(TableWindow()->ContentSize.x, 1400.0f * char_w);

  // Selecting and copying still yields the full untruncated line.
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), expected_full);
  EXPECT_THAT(console.GetLines(), ElementsAre(expected_full));

  // Wrapped mode also renders truncated height and still copies full text.
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_EQ(TableWindow()->ScrollMax.x, 0.0f);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), expected_full);
}

TEST_F(ConsoleGuiTest, StatusGuiTogglesVisibilityAndUsesIconCounts) {
  Console console;
  console.Add(mjLOG_INFO, "hello");
  console.Add(mjLOG_INFO, "world");
  console.Add(mjLOG_WARNING, "careful");
  console.Add(mjLOG_ERROR, "boom");

  bool show_console = false;
  ImRect btn_rect;
  auto run_status_frame = [&](bool* flag) {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(320, 60), ImGuiCond_Always);
    if (ImGui::Begin("Bar")) {
      console.StatusGui(flag);
      btn_rect = ImRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    }
    ImGui::End();
    ImGui::Render();
  };

  run_status_frame(&show_console);
  run_status_frame(&show_console);
  EXPECT_GT(btn_rect.GetWidth(), 0.0f);

  ImGuiIO& io = ImGui::GetIO();
  const ImVec2 center = btn_rect.GetCenter();
  io.AddMousePosEvent(center.x, center.y);
  run_status_frame(&show_console);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  run_status_frame(&show_console);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  run_status_frame(&show_console);
  EXPECT_TRUE(show_console);

  // Null flag is safe to click without crashing.
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  run_status_frame(nullptr);
  io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  run_status_frame(nullptr);
}

TEST_F(ConsoleGuiTest, TopToolbarLayoutFilterWidthAndRightAlignedIcons) {
  Console console;
  console.Add(mjLOG_INFO, "hello");
  const ImVec2 win_size(600, 220);
  RunFrames(console, 3, win_size);

  ASSERT_NE(TableWindow(), nullptr);
  ImGuiTable* toolbar = ToolbarTable();
  ASSERT_NE(toolbar, nullptr);

  // Toolbar sits above the log table.
  EXPECT_LE(toolbar->OuterRect.Max.y, TableWindow()->Pos.y);

  // Filter column takes ~20% of the console content width and resizes dynamically.
  const float avail_w_600 = toolbar->OuterRect.GetWidth();
  const ImGuiTableColumn& filter_col_600 = toolbar->Columns[kColFilter];
  EXPECT_NEAR(filter_col_600.WorkMaxX - filter_col_600.WorkMinX, avail_w_600 * 0.20f, 4.0f);

  // Topics combo sits immediately after the Filter box, and icon buttons sit flush right.
  EXPECT_GT(ToolbarButtonCenter(kColTopics).x, filter_col_600.WorkMaxX);
  const ImGuiTableColumn& more_col = toolbar->Columns[kColMore];
  EXPECT_NEAR(more_col.WorkMaxX, toolbar->OuterRect.Max.x, 4.0f);
  EXPECT_LT(ToolbarButtonCenter(kColWrap).x, ToolbarButtonCenter(kColAutoScroll).x);
  EXPECT_LT(ToolbarButtonCenter(kColAutoScroll).x, ToolbarButtonCenter(kColPrevIssue).x);
  EXPECT_LT(ToolbarButtonCenter(kColPrevIssue).x, ToolbarButtonCenter(kColNextIssue).x);
  EXPECT_LT(ToolbarButtonCenter(kColNextIssue).x, ToolbarButtonCenter(kColMore).x);

  // Resize window wider and verify the Filter box scales to 20% of the new width.
  const ImVec2 wider_size(780, 220);
  RunFrames(console, 3, wider_size);
  toolbar = ToolbarTable();
  const float avail_w_780 = toolbar->OuterRect.GetWidth();
  const ImGuiTableColumn& filter_col_780 = toolbar->Columns[kColFilter];
  EXPECT_NEAR(filter_col_780.WorkMaxX - filter_col_780.WorkMinX, avail_w_780 * 0.20f, 4.0f);
}

TEST_F(ConsoleGuiTest, TextFilterIncludeExcludeAndShortcuts) {
  Console console;
  console.Add(mjLOG_INFO, "Included alpha");
  console.Add(mjLOG_INFO, "included excluded noise");
  console.Add(mjLOG_INFO, "other beta");
  console.Add(mjLOG_WARNING, "included warn");
  console.Add(mjLOG_ERROR, "excluded err");
  console.Add(mjLOG_ERROR, "INCLUDED err");

  const ImVec2 win_size(600, 260);
  RunFrames(console, 3, win_size);

  // Click Filter input and type "included, !excluded".
  ClickAt(console, ToolbarButtonCenter(kColFilter), ImGuiMouseButton_Left, win_size);
  TypeText(console, "included, !excluded", win_size);

  // While the Filter box is focused, Ctrl+C belongs to the text input, not the log table.
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "included, !excluded");

  // Move focus to the log table and copy all visible (filtered) rows.
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: Included alpha\nWARNING: included warn\nERROR: INCLUDED err");

  // Replace filter with exclusion-only "!excluded": all lines without "excluded" appear.
  ClickAt(console, ToolbarButtonCenter(kColFilter), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  TypeText(console, "!excluded", win_size);

  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(),
            "INFO: Included alpha\nINFO: other beta\nWARNING: included warn\nERROR: INCLUDED err");
}

TEST_F(ConsoleGuiTest, TopicsMultiselectComboTogglesMultipleTopics) {
  Console console;
  const ImVec2 win_size(600, 260);
  RunFrames(console, 3, win_size);
  ASSERT_EQ(mju_getLogConfig().topics, 0);

  // Open the Topics multiselect combo.
  ClickAt(console, ToolbarButtonCenter(kColTopics), ImGuiMouseButton_Left, win_size);
  ImGuiWindow* popup = ActivePopupWindow();
  ASSERT_NE(popup, nullptr);

  const ImGuiStyle& style = ImGui::GetStyle();
  const float frame_h = ImGui::GetFrameHeight();
  const float stride = ImGui::GetFrameHeightWithSpacing();
  auto topic_pt = [&](int idx) {
    return ImVec2(popup->InnerRect.Min.x + style.WindowPadding.x + frame_h * 0.5f,
                  popup->InnerRect.Min.y + style.WindowPadding.y + idx * stride + frame_h * 0.5f);
  };

  // Toggle topic 0 on; the multiselect combo popup stays open for further selections.
  ClickAt(console, topic_pt(0), ImGuiMouseButton_Left, win_size);
  EXPECT_EQ(mju_getLogConfig().topics, 1 << 0);
  ASSERT_NE(ActivePopupWindow(), nullptr);

  // Toggle topic 2 on while the popup is still open.
  ClickAt(console, topic_pt(2), ImGuiMouseButton_Left, win_size);
  EXPECT_EQ(mju_getLogConfig().topics, (1 << 0) | (1 << 2));
  ASSERT_NE(ActivePopupWindow(), nullptr);

  // Toggle topic 0 back off; topic 2 stays enabled.
  ClickAt(console, topic_pt(0), ImGuiMouseButton_Left, win_size);
  EXPECT_EQ(mju_getLogConfig().topics, 1 << 2);
}

TEST_F(ConsoleGuiTest, OverflowMenuControlsCopyClearAndLoggingDestinations) {
  Console console;
  console.Add(mjLOG_INFO, "first");
  console.Add(mjLOG_WARNING, "second");
  const ImVec2 win_size(600, 260);
  RunFrames(console, 3, win_size);
  ASSERT_TRUE(mju_getLogConfig().logto_console);
  ASSERT_FALSE(mju_getLogConfig().logto_file);

  // Open the triple-dot overflow menu and toggle Log to terminal and Log to file.
  ClickAt(console, ToolbarButtonCenter(kColMore), ImGuiMouseButton_Left, win_size);
  ImGuiWindow* popup = ActivePopupWindow();
  ASSERT_NE(popup, nullptr);

  const ImGuiStyle& style = ImGui::GetStyle();
  const float line_h = ImGui::GetTextLineHeight();
  const float frame_h = ImGui::GetFrameHeight();
  const float after_menu_items_y = popup->InnerRect.Min.y + style.WindowPadding.y + 3 * frame_h;
  // Separator adds 1px + ItemSpacing.y; checkboxes below use GetFrameHeightWithSpacing().
  const float term_cb_y = after_menu_items_y + 1.0f + style.ItemSpacing.y + frame_h * 0.5f;
  const float file_cb_y = term_cb_y + ImGui::GetFrameHeightWithSpacing();
  const float cb_x = popup->InnerRect.Min.x + style.WindowPadding.x + frame_h * 0.5f;

  ClickAt(console, ImVec2(cb_x, term_cb_y), ImGuiMouseButton_Left, win_size);
  EXPECT_FALSE(mju_getLogConfig().logto_console);
  ASSERT_NE(ActivePopupWindow(), nullptr);

  ClickAt(console, ImVec2(cb_x, file_cb_y), ImGuiMouseButton_Left, win_size);
  EXPECT_TRUE(mju_getLogConfig().logto_file);
  ASSERT_NE(ActivePopupWindow(), nullptr);

  // Copy Selection is disabled when nothing is selected.
  CopiedText().clear();
  const float copy_y = popup->InnerRect.Min.y + style.WindowPadding.y + frame_h + line_h * 0.5f;
  ClickAt(console, ImVec2(popup->InnerRect.GetCenter().x, copy_y), ImGuiMouseButton_Left, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());
  ASSERT_NE(ActivePopupWindow(), nullptr);

  // Select All from the overflow menu selects all lines and closes the popup.
  const float select_all_y = popup->InnerRect.Min.y + style.WindowPadding.y + line_h * 0.5f;
  ClickAt(console, ImVec2(popup->InnerRect.GetCenter().x, select_all_y), ImGuiMouseButton_Left,
          win_size);
  EXPECT_EQ(ActivePopupWindow(), nullptr);

  // Copy Selection from the overflow menu now copies all selected lines.
  ClickMoreMenuItem(console, /*menu_item_index=*/1, win_size);
  EXPECT_EQ(CopiedText(), "INFO: first\nWARNING: second");

  // Reopen the overflow menu and click Clear Console.
  ClickMoreMenuItem(console, /*menu_item_index=*/2, win_size);
  EXPECT_THAT(console.GetLines(), IsEmpty());
  EXPECT_EQ(console.GetCounts().messages, 0);
}

TEST_F(ConsoleGuiTest, FilteredViewSupportsIssueNavigationStreamingAndEviction) {
  Console console;
  for (int i = 0; i < 100; ++i) {
    if (i == 10) {
      console.Add(mjLOG_ERROR, "keep err 10");
    } else if (i == 30) {
      console.Add(mjLOG_WARNING, "drop warn 30");
    } else if (i == 50) {
      console.Add(mjLOG_WARNING, "keep warn 50");
    } else if (i == 70) {
      console.Add(mjLOG_ERROR, "drop err 70");
    } else if (i == 85) {
      console.Add(mjLOG_ERROR, "keep err 85");
    } else {
      console.Add(mjLOG_INFO, "keep info " + std::to_string(i));
    }
  }

  const ImVec2 win_size(600, 220);
  RunFrames(console, 4, win_size);

  // Exclude the two "drop" issues: visible indices become 10 (err), 49 (warn), 83 (err).
  SetFilterText(console, "!drop", win_size);
  RunFrames(console, 3, win_size);

  const float row_h = RowHeight();
  auto expected_vis_y = [&](int vis_idx) { return vis_idx * row_h; };

  // LMB Prev steps through 83 -> 49 -> 10, skipping filtered-out issues 70 and 30.
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_vis_y(83), row_h * 1.5f);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_vis_y(49), row_h * 1.5f);

  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_vis_y(10), row_h * 1.5f);

  // RMB Next jumps from error 10 straight to error 83, skipping warning 49 and dropped error 70.
  ClickAt(console, ToolbarButtonCenter(kColNextIssue), ImGuiMouseButton_Right, win_size);
  RunFrames(console, 2, win_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, expected_vis_y(83), row_h * 1.5f);

  // When a filter hides the currently selected row, Ctrl+C does nothing.
  SetFilterText(console, "", win_size);
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Right, win_size);
  RunFrames(console, 2, win_size);
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  ASSERT_THAT(CopiedText(), Not(IsEmpty()));
  const std::string selected_line = CopiedText();

  SetFilterText(console, "keep err 85", win_size);
  ASSERT_NE(selected_line, "ERROR: keep err 85");
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  // Streaming + byte-cap eviction while a filter is active keeps filtered indices valid.
  Console small_console(1024);
  RunFrames(small_console, 2, win_size);
  SetFilterText(small_console, "keep, !noise", win_size);
  const std::string pad(60, 'p');
  for (int i = 0; i < 30; ++i) {
    if (i % 3 == 0) {
      small_console.Add(mjLOG_INFO, "keep " + std::to_string(i) + " " + pad);
    } else if (i % 3 == 1) {
      small_console.Add(mjLOG_INFO, "keep noise " + std::to_string(i) + " " + pad);
    } else {
      small_console.Add(mjLOG_INFO, "other " + std::to_string(i) + " " + pad);
    }
    RunFrame(small_console, win_size);
  }
  RunFrames(small_console, 2, win_size);
  ClickAt(small_console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), HasSubstr("keep 27 "));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("keep 0 ")));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("noise")));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("other")));
}

TEST_F(ConsoleGuiTest, FilterHandlesMultipleTermsBareBangAndPreservesFilterOnClear) {
  Console console;
  console.Add(mjLOG_INFO, "alpha one");
  console.Add(mjLOG_INFO, "BETA two");
  console.Add(mjLOG_INFO, "alpha bad");
  console.Add(mjLOG_INFO, "gamma three");
  const ImVec2 win_size(600, 260);
  RunFrames(console, 3, win_size);

  // Multiple include terms (OR) with whitespace, case-insensitivity, !exclude, and a bare !.
  SetFilterText(console, " alpha ,  beta , ! bad , ! ", win_size);
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: alpha one\nINFO: BETA two");

  // Bare "!" and separators alone leave the filter inactive so all lines are shown.
  SetFilterText(console, " ! ,  ", win_size);
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: alpha one\nINFO: BETA two\nINFO: alpha bad\nINFO: gamma three");

  // Clear Console preserves the active filter for subsequent messages.
  SetFilterText(console, "keep", win_size);
  ClickMoreMenuItem(console, /*menu_item_index=*/2, win_size);
  ASSERT_THAT(console.GetLines(), IsEmpty());

  console.Add(mjLOG_INFO, "keep after clear");
  console.Add(mjLOG_INFO, "drop after clear");
  RunFrames(console, 2, win_size);
  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: keep after clear");
}

TEST_F(ConsoleGuiTest, ContextMenuSupportsSelectCopyAndClearConsole) {
  Console console;
  console.Add(mjLOG_INFO, "one");
  console.Add(mjLOG_INFO, "two");
  console.Add(mjLOG_INFO, "three");
  const ImVec2 win_size(600, 260);
  RunFrames(console, 3, win_size);

  // Focusing empty space in the log table with nothing selected: Ctrl+C does nothing.
  const ImVec2 empty_pt(TableWindow()->InnerRect.Min.x + 80.0f,
                        TableWindow()->InnerRect.Max.y - 8.0f);
  ClickAt(console, empty_pt, ImGuiMouseButton_Left, win_size);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  auto click_context_item = [&](int item_index, bool after_second_separator) {
    ClickAt(console, empty_pt, ImGuiMouseButton_Right, win_size);
    ImGuiWindow* popup = ActivePopupWindow();
    ASSERT_NE(popup, nullptr);
    const ImGuiStyle& style = ImGui::GetStyle();
    const float line_h = ImGui::GetTextLineHeight();
    const float item_stride = line_h + style.ItemSpacing.y;
    const float sep_h = 1.0f + style.ItemSpacing.y;
    // Header text + separator precede Select All (0), Copy Selection (1), Clear Selection (2),
    // followed by a second separator and Clear Console.
    float y = popup->InnerRect.Min.y + style.WindowPadding.y + item_stride + sep_h;
    if (after_second_separator) {
      y += 3 * item_stride + sep_h + line_h * 0.5f;
    } else {
      y += item_index * item_stride + line_h * 0.5f;
    }
    ClickAt(console, ImVec2(popup->InnerRect.GetCenter().x, y), ImGuiMouseButton_Left, win_size);
  };

  // Copy Selection is disabled when nothing is selected.
  CopiedText().clear();
  click_context_item(/*item_index=*/1, /*after_second_separator=*/false);
  EXPECT_THAT(CopiedText(), IsEmpty());
  PressChord(console, ImGuiKey_None, ImGuiKey_Escape, win_size);

  // Select All followed by Copy Selection from the context menu copies all lines.
  click_context_item(/*item_index=*/0, /*after_second_separator=*/false);
  click_context_item(/*item_index=*/1, /*after_second_separator=*/false);
  EXPECT_EQ(CopiedText(), "INFO: one\nINFO: two\nINFO: three");

  // Clear Selection from the context menu disables Ctrl+C again.
  click_context_item(/*item_index=*/2, /*after_second_separator=*/false);
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());

  // Clear Console from the context menu empties the console.
  click_context_item(/*item_index=*/0, /*after_second_separator=*/true);
  EXPECT_THAT(console.GetLines(), IsEmpty());
}

TEST_F(ConsoleGuiTest, SceneShortcutsStayAvailableWhileConsoleShortcutsStayLocal) {
  Console console;
  for (int i = 0; i < 40; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i));
  }
  const ImVec2 win_size(480, 220);
  RunFrames(console, 3, win_size);

  // Click a log line to focus and select inside Console.
  ClickAt(console, RowPoint(1, 10.0f), ImGuiMouseButton_Left, win_size);
  EXPECT_FALSE(ImGui::GetIO().WantCaptureKeyboard);

  // Simulate App::Update order: check scene chord helper right after NewFrame(),
  // before Console::WindowGui() runs.
  auto press_and_check_scene_chord = [&](ImGuiKey mod, ImGuiKey key, ImGuiKeyChord scene_chord) {
    ImGuiIO& io = ImGui::GetIO();
    if (mod != ImGuiKey_None) {
      io.AddKeyEvent(mod, true);
      RunFrame(console, win_size);
    }
    io.AddKeyEvent(key, true);
    ImGui::NewFrame();
    const bool leaked_to_scene =
        !ImGui::GetIO().WantCaptureKeyboard && ImGui_IsChordJustPressed(scene_chord);
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(win_size, ImGuiCond_Always);
    if (ImGui::Begin("Console")) {
      console.WindowGui();
    }
    ImGui::End();
    ImGui::Render();

    io.AddKeyEvent(key, false);
    if (mod != ImGuiKey_None) {
      io.AddKeyEvent(mod, false);
    }
    RunFrames(console, 2, win_size);
    return leaked_to_scene;
  };

  // Unclaimed scene shortcuts (e.g. Space to pause) still reach scene handlers.
  EXPECT_TRUE(press_and_check_scene_chord(ImGuiKey_None, ImGuiKey_Space, ImGuiKey_Space));

  // Console-owned shortcuts are consumed locally and do not leak to scene handlers.
  CopiedText().clear();
  EXPECT_FALSE(press_and_check_scene_chord(ImGuiMod_Ctrl, ImGuiKey_C, ImGuiMod_Ctrl | ImGuiKey_C));
  EXPECT_THAT(CopiedText(), HasSubstr("INFO: line "));
  EXPECT_FALSE(press_and_check_scene_chord(ImGuiMod_Ctrl, ImGuiKey_A, ImGuiMod_Ctrl | ImGuiKey_A));
  EXPECT_FALSE(press_and_check_scene_chord(ImGuiKey_None, ImGuiKey_PageUp, ImGuiKey_PageUp));

  // Escape is claimed while a selection exists, then released once cleared.
  EXPECT_FALSE(press_and_check_scene_chord(ImGuiKey_None, ImGuiKey_Escape, ImGuiKey_Escape));
  EXPECT_TRUE(press_and_check_scene_chord(ImGuiKey_None, ImGuiKey_Escape, ImGuiKey_Escape));

  // Typing in the filter box still sets WantCaptureKeyboard so scene keys do not fire.
  ClickAt(console, ToolbarButtonCenter(kColFilter), ImGuiMouseButton_Left, win_size);
  EXPECT_TRUE(ImGui::GetIO().WantCaptureKeyboard);
}

TEST_F(ConsoleGuiTest, WrappedModeClipsLargeLogHandlesResizeAndEviction) {
  Console console;
  std::string long_body;
  for (int w = 0; w < 20; ++w) {
    long_body += "word" + std::to_string(w) + " ";
  }
  for (int i = 0; i < 1500; ++i) {
    if (i == 50) {
      console.Add(mjLOG_ERROR, "target error " + long_body);
    } else {
      console.Add(mjLOG_INFO, "entry " + std::to_string(i) + " " + long_body);
    }
  }

  const ImVec2 narrow_size(260, 200);
  RunFrames(console, 3, narrow_size);

  // Enable wrap mode: full wrapped scroll range is preserved while only the
  // visible slice is submitted to the draw list (not all 1,500 wrapped rows).
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, narrow_size);
  RunFrames(console, 3, narrow_size);
  ASSERT_NE(TableWindow(), nullptr);
  EXPECT_EQ(TableWindow()->ScrollMax.x, 0.0f);
  const float narrow_content_h = TableWindow()->ContentSize.y;
  EXPECT_GT(narrow_content_h, 1500.0f * RowHeight() * 1.5f);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 2.0f);
  // 1,500 full lines of ~140 chars would emit >800k vertices; clipping keeps it small.
  EXPECT_LT(TableWindow()->DrawList->VtxBuffer.Size, 30000);

  // Navigating to the error at line 50 jumps there and allows selecting it accurately.
  ClickAt(console, ToolbarButtonCenter(kColPrevIssue), ImGuiMouseButton_Left, narrow_size);
  RunFrames(console, 3, narrow_size);
  EXPECT_LT(TableWindow()->Scroll.y, narrow_content_h * 0.2f);
  ClickAt(console,
          ImVec2(TableWindow()->InnerRect.Min.x + 60.0f, TableWindow()->InnerRect.Min.y + 8.0f),
          ImGuiMouseButton_Left, narrow_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, narrow_size);
  EXPECT_EQ(CopiedText(), "ERROR: target error " + long_body);

  // Resizing wider re-wraps cached heights so total content height shrinks.
  const ImVec2 wide_size(560, 200);
  RunFrames(console, 3, wide_size);
  EXPECT_LT(TableWindow()->ContentSize.y, narrow_content_h * 0.75f);

  // Streaming + byte-cap eviction while wrap mode is active stays pinned to bottom.
  Console small_console(4096);
  RunFrames(small_console, 2, narrow_size);
  ClickAt(small_console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, narrow_size);
  for (int i = 0; i < 80; ++i) {
    small_console.Add(mjLOG_INFO, "evict " + std::to_string(i) + " " + long_body);
    if (i % 8 == 7) {
      RunFrame(small_console, narrow_size);
    }
  }
  RunFrames(small_console, 3, narrow_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 2.0f);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_A, narrow_size);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_C, narrow_size);
  EXPECT_THAT(CopiedText(), HasSubstr("INFO: evict 79 "));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("INFO: evict 0 ")));
}

TEST_F(ConsoleGuiTest, StatusGuiColorsErrorAndWarningIconsOnlyWhenNonZero) {
  auto draw_list_has_color = [](const ImDrawList* dl, ImU32 target) {
    for (int i = 0; i < dl->VtxBuffer.Size; ++i) {
      if (dl->VtxBuffer[i].col == target) {
        return true;
      }
    }
    return false;
  };

  auto render_status_bar = [](Console& console, bool* show_console) -> const ImDrawList* {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(320, 60), ImGuiCond_Always);
    if (ImGui::Begin("Bar")) {
      console.StatusGui(show_console);
    }
    ImGui::End();
    ImGui::Render();
    ImGuiWindow* bar = ImGui::FindWindowByName("Bar");
    return bar ? bar->DrawList : nullptr;
  };

  Console console;
  console.Add(mjLOG_INFO, "just info");
  bool show_console = true;
  const ImDrawList* dl = render_status_bar(console, &show_console);
  ASSERT_NE(dl, nullptr);

  const ImU32 err_col = ImGui::GetColorU32(LogLevelColor(mjLOG_ERROR));
  const ImU32 warn_col = ImGui::GetColorU32(LogLevelColor(mjLOG_WARNING));
  const ImU32 active_bg = ImGui::GetColorU32(ImGuiCol_ButtonActive);

  // Zero errors/warnings: icons stay default text color, and open state does
  // not tint the button background with ButtonActive.
  EXPECT_FALSE(draw_list_has_color(dl, err_col));
  EXPECT_FALSE(draw_list_has_color(dl, warn_col));
  EXPECT_FALSE(draw_list_has_color(dl, active_bg));

  // Warning present: only warning icon is tinted.
  console.Add(mjLOG_WARNING, "warn");
  dl = render_status_bar(console, &show_console);
  EXPECT_FALSE(draw_list_has_color(dl, err_col));
  EXPECT_TRUE(draw_list_has_color(dl, warn_col));

  // Error present: both error and warning icons are tinted.
  console.Add(mjLOG_ERROR, "err");
  dl = render_status_bar(console, &show_console);
  EXPECT_TRUE(draw_list_has_color(dl, err_col));
  EXPECT_TRUE(draw_list_has_color(dl, warn_col));
}

TEST_F(ConsoleGuiTest, DebugLinesRenderWithDebugLogLevelColor) {
  Console console;
  console.Add(mjLOG_DEBUG, "debug trace");
  const ImVec2 win_size(480, 200);
  RunFrames(console, 3, win_size);

  ASSERT_NE(TableWindow(), nullptr);
  const ImDrawList* dl = TableWindow()->DrawList;
  const ImU32 debug_col = ImGui::GetColorU32(LogLevelColor(mjLOG_DEBUG));
  const ImU32 info_col = ImGui::GetColorU32(ImGuiCol_Text);
  ASSERT_NE(debug_col, info_col);

  // Check vertices inside the log-text column (past the 4-char line number column).
  const float log_col_min_x = TableWindow()->InnerRect.Min.x + ImGui::CalcTextSize("0").x * 6.0f;
  bool found_debug_col = false;
  bool found_info_col = false;
  for (int i = 0; i < dl->VtxBuffer.Size; ++i) {
    if (dl->VtxBuffer[i].pos.x >= log_col_min_x) {
      if (dl->VtxBuffer[i].col == debug_col) {
        found_debug_col = true;
      }
      if (dl->VtxBuffer[i].col == info_col) {
        found_info_col = true;
      }
    }
  }
  EXPECT_TRUE(found_debug_col);
  EXPECT_FALSE(found_info_col);
}

TEST_F(ConsoleGuiTest, FilteredWrappedModeHandlesMultiChunkFilterAndEviction) {
  // Exercise multi-chunk filter scanning (> 4,096 lines) with matches across chunks.
  Console console;
  for (int i = 0; i < 4500; ++i) {
    if (i == 10 || i == 4490) {
      console.Add(mjLOG_WARNING, "needle " + std::to_string(i));
    } else {
      console.Add(mjLOG_INFO, "filler " + std::to_string(i));
    }
  }
  const ImVec2 win_size(320, 200);
  RunFrames(console, 2, win_size);
  SetFilterText(console, "needle", win_size);
  RunFrames(console, 2, win_size);

  ClickAt(console, RowPoint(0, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "WARNING: needle 10\nWARNING: needle 4490");

  // Exercise incremental filtered wrap-height eviction under a tight byte cap.
  Console small_console(4096);
  const std::string long_body(120, 'w');
  RunFrames(small_console, 2, win_size);
  SetFilterText(small_console, "keep", win_size);
  ClickAt(small_console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  for (int i = 0; i < 90; ++i) {
    small_console.Add(mjLOG_INFO,
                      (i % 2 == 0 ? "keep " : "drop ") + std::to_string(i) + " " + long_body);
    if (i % 10 == 9) RunFrame(small_console, win_size);
  }
  RunFrames(small_console, 3, win_size);
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 2.0f);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(small_console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), HasSubstr("INFO: keep 88 "));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("INFO: keep 0 ")));
  EXPECT_THAT(CopiedText(), Not(HasSubstr("drop")));
}

TEST_F(ConsoleGuiTest, WrapTogglePreservesScrollPositionWhenAutoScrollIsOff) {
  Console console;
  const std::string long_body(160, 'w');
  for (int i = 0; i < 80; ++i) {
    console.Add(mjLOG_INFO, "line " + std::to_string(i) + " " + long_body);
  }
  const ImVec2 win_size(300, 200);
  RunFrames(console, 4, win_size);

  // Jump near the top so auto-scroll is off and top visible line is near the beginning.
  const ImRect sb_rect = ImGui::GetWindowScrollbarRect(TableWindow(), ImGuiAxis_Y);
  ShiftClickAt(console, ImVec2(sb_rect.GetCenter().x, sb_rect.Min.y + 4.0f), win_size);
  RunFrames(console, 3, win_size);
  ASSERT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y * 0.25f);

  // Enabling wrap keeps viewport anchored near the top rather than jumping to the bottom.
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 3, win_size);
  EXPECT_EQ(TableWindow()->ScrollMax.x, 0.0f);
  EXPECT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y * 0.25f);

  // Disabling wrap also keeps the viewport near the top.
  ClickAt(console, ToolbarButtonCenter(kColWrap), ImGuiMouseButton_Left, win_size);
  RunFrames(console, 3, win_size);
  EXPECT_GT(TableWindow()->ScrollMax.x, 0.0f);
  EXPECT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y * 0.25f);
}

TEST_F(ConsoleGuiTest, ProgrammaticClearResetsUiSelectionAndResumesAutoScroll) {
  Console console;
  for (int i = 0; i < 80; ++i) {
    console.Add(mjLOG_INFO, "before " + std::to_string(i));
  }
  const ImVec2 win_size(480, 200);
  RunFrames(console, 4, win_size);

  // Select a row and disengage auto-scroll via PageUp.
  ClickAt(console, RowPoint(1, 10.0f), ImGuiMouseButton_Left, win_size);
  PressChord(console, ImGuiKey_None, ImGuiKey_PageUp, win_size);
  RunFrames(console, 2, win_size);
  ASSERT_LT(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y - 10.0f);

  // Clear from outside WindowGui (e.g. another thread), then repopulate.
  console.Clear();
  for (int i = 0; i < 80; ++i) {
    console.Add(mjLOG_INFO, "after " + std::to_string(i));
  }
  RunFrames(console, 4, win_size);

  // Old selection is gone and auto-scroll has reset back to following the bottom.
  CopiedText().clear();
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_THAT(CopiedText(), IsEmpty());
  EXPECT_NEAR(TableWindow()->Scroll.y, TableWindow()->ScrollMax.y, 1.0f);
}

TEST_F(ConsoleGuiTest, PageUpClampsWhenFilteredRowsShrinkBetweenFrames) {
  // Byte cap holds ~80 lines of ~95 bytes so pushing noise evicts earlier matches.
  Console console(8192);
  const std::string pad(40, 'p');
  const ImVec2 win_size(480, 200);
  RunFrames(console, 2, win_size);
  SetFilterText(console, "keep", win_size);

  for (int i = 0; i < 60; ++i) {
    console.Add(mjLOG_INFO, "keep " + std::to_string(i) + " " + pad);
  }
  RunFrames(console, 4, win_size);
  // Focus the log table while scrolled to the bottom (first_vis ~50).
  ClickAt(console, RowPoint(1, 10.0f), ImGuiMouseButton_Left, win_size);
  ASSERT_GT(TableWindow()->Scroll.y, 100.0f);

  // Without rendering a frame, evict all 60 earlier matches and leave only 2.
  for (int i = 0; i < 120; ++i) {
    console.Add(mjLOG_INFO, "noise " + std::to_string(i) + " " + pad);
  }
  console.Add(mjLOG_INFO, "keep tail 0");
  console.Add(mjLOG_INFO, "keep tail 1");

  // PageUp runs before DrawLogTable refreshes visible row bounds; must clamp safely.
  PressChord(console, ImGuiKey_None, ImGuiKey_PageUp, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_A, win_size);
  PressChord(console, ImGuiMod_Ctrl, ImGuiKey_C, win_size);
  EXPECT_EQ(CopiedText(), "INFO: keep tail 0\nINFO: keep tail 1");
}

}  // namespace
}  // namespace mujoco::studio
