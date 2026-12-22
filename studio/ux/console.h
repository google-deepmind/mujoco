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

#ifndef MUJOCO_STUDIO_UX_CONSOLE_H_
#define MUJOCO_STUDIO_UX_CONSOLE_H_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco/mujoco.h>

namespace mujoco::studio {

// Message counts for the Studio Console since it was last cleared.
struct ConsoleCounts {
  int64_t messages = 0;
  int64_t warnings = 0;
  int64_t errors = 0;
};

namespace detail {

// A single formatted log line and its severity level.
struct Line {
  mjtLogLevel level = mjLOG_INFO;
  std::string text;
};

// Thread-shared log ring buffer (guarded by Console::mutex_) with monotonic line indices.
class LogBuffer {
 public:
  // Constructs a buffer capped at max_bytes of stored line memory.
  explicit LogBuffer(size_t max_bytes);
  LogBuffer(const LogBuffer&) = delete;
  LogBuffer& operator=(const LogBuffer&) = delete;

  // Appends message and body lines, updating counts, issue indices, and byte-cap eviction.
  void Add(mjtLogLevel level, std::string_view message, std::string_view body);

  // Empties the buffer, resets counts, and increments ClearEpoch().
  void Clear();

  // Returns the line at abs_line, or nullptr if evicted or out of range.
  const Line* LineAt(int64_t abs_line) const;

  // Returns one past the last stored absolute line index.
  int64_t EndAbsLine() const;

  const std::deque<Line>& Lines() const;
  const ConsoleCounts& Counts() const;
  int64_t DroppedLines() const;
  const std::deque<int64_t>& ErrorLines() const;
  const std::deque<int64_t>& IssueLines() const;
  uint64_t ClearEpoch() const;

 private:
  // Splits text on newlines, prefixes the first line if needed, and enforces max_bytes_.
  void AppendLines(mjtLogLevel level, std::string_view prefix, std::string_view text);

  const size_t max_bytes_;
  std::deque<Line> lines_;
  size_t total_bytes_ = 0;  // sum of Console::LineBytes over lines_
  int64_t dropped_lines_ = 0;
  ConsoleCounts counts_;
  std::deque<int64_t> error_lines_;  // sorted abs starting lines of errors
  std::deque<int64_t> issue_lines_;  // sorted abs starting lines of warnings/errors
  uint64_t clear_epoch_ = 0;
};

// Case-insensitive comma-separated display filter (e.g. "included, !excluded").
class FilterState {
 public:
  static constexpr size_t kInputSize = 256;

  FilterState() = default;
  FilterState(const FilterState&) = delete;
  FilterState& operator=(const FilterState&) = delete;

  // Parses InputBuf() into include/exclude terms (exclude wins) and resets matches.
  void Parse();

  // Clears matched lines and increments Epoch() so downstream caches invalidate.
  void ResetMatches();

  // Drops matched lines older than min_abs and advances DroppedMatched().
  void PruneBefore(int64_t min_abs);

  // Prunes evicted matches and appends matches from a contiguous line chunk.
  void ConsumeChunk(int64_t min_abs, int64_t chunk_start_abs,
                    const std::vector<std::string>& lines);

  // Returns true if any include or exclude filter term is active.
  bool Active() const;

  // Returns true if abs_line passes the active filter (or if no filter is active).
  bool ContainsAbsLine(int64_t abs_line) const;

  char* InputBuf();
  const std::deque<int64_t>& MatchedLines() const;
  int64_t DroppedMatched() const;
  int64_t SyncedEndAbs() const;
  uint64_t Epoch() const;

 private:
  // Returns true if text matches the parsed include/exclude terms.
  bool Matches(std::string_view text) const;

  char input_[kInputSize] = {};
  std::vector<std::string> include_terms_;
  std::vector<std::string> exclude_terms_;
  std::deque<int64_t> matched_lines_;  // sorted abs_line indices matching filter
  int64_t dropped_matched_ = 0;
  int64_t synced_end_abs_ = 0;
  uint64_t epoch_ = 0;
};

// Line-range selection and pointer-drag state in absolute line coordinates.
class SelectionState {
 public:
  // Inclusive selection endpoints in absolute line coordinates.
  struct Range {
    int64_t anchor = 0;
    int64_t focus = 0;

    int64_t First() const;
    int64_t Last() const;
  };

  SelectionState() = default;
  SelectionState(const SelectionState&) = delete;
  SelectionState& operator=(const SelectionState&) = delete;

  // Clears the selection and resets drag state.
  void Clear();

  // Selects [first, last] and ends any active drag.
  void SelectRange(int64_t first, int64_t last);

  // Handles a row click, extending from anchor on Shift or arming toggle-deselect.
  void OnClick(int64_t abs_line, bool shift_held);

  // Moves the active drag focus to abs_line and cancels pending deselect.
  void ExtendDrag(int64_t abs_line);

  // Ends pointer dragging, deselecting if a single-row re-click did not drag.
  void FinishDrag();

  // Clamps the selection to first_abs, or clears it if completely evicted.
  void Prune(int64_t first_abs);

  // Returns true if abs_line lies within the selected range.
  bool Contains(int64_t abs_line) const;

  const std::optional<Range>& GetRange() const;
  bool Dragging() const;

 private:
  std::optional<Range> range_;
  bool dragging_ = false;
  bool pending_deselect_on_release_ = false;
};

// Auto-scroll, programmatic jump target, and last rendered visible row bounds.
struct ScrollState {
  // First and one-past-last rows rendered on screen during the previous frame.
  struct VisibleRange {
    int64_t first_abs = 0;
    int64_t end_abs = 0;
    int first_vis = 0;
    int end_vis = 0;
  };
  bool auto_scroll = true;
  float last_scroll_y = 0.0f;
  std::optional<int64_t> scroll_to_line;
  std::optional<int64_t> last_nav_target;
  VisibleRange visible;
};

// Font and column geometry used to measure soft-wrapped row heights.
struct WrapMetrics {
  float wrap_width = 0.0f;
  float line_h = 0.0f;
  float cell_pad_y = 0.0f;
  float char_width = 0.0f;
  bool is_monospace = false;
};

// Cumulative wrapped row height cache for O(log N) viewport clipping.
class WrapHeightCache {
 public:
  // Visible wrapped row index range and top/bottom clipping spacer heights.
  struct Slice {
    int start_vis = 0;
    int end_vis = 0;
    float top_spacer = 0.0f;
    float bottom_spacer = 0.0f;
  };

  WrapHeightCache() = default;
  WrapHeightCache(const WrapHeightCache&) = delete;
  WrapHeightCache& operator=(const WrapHeightCache&) = delete;

  // Frees cached row heights while preserving the last measured column width.
  void Clear();

  // Invalidates on metric/epoch mismatch, or evicts leading rows in O(evicted).
  void Prepare(const WrapMetrics& metrics, uint64_t epoch, int64_t vis_base);

  // Appends one wrapped row height to the prefix sum.
  void PushHeight(float row_height);

  // Returns the measured wrap width if layout matches, or an estimate otherwise.
  float ResolveWrapWidth(float table_avail_x, float col0_w, float cell_pad_x,
                         float char_width) const;

  // Stores the observed wrap width for the given table and gutter widths.
  void RecordMeasuredWidth(float wrap_width, float table_avail_x, float col0_w);

  // Computes the visible row slice and spacer heights for the current scroll offset.
  Slice ComputeSlice(float scroll_y, float viewport_h, int scroll_target_vis,
                     bool do_scroll_bottom) const;

  // Returns the number of visible rows currently cached.
  int CachedCount() const;

  bool Empty() const;

 private:
  std::deque<double> prefix_y_;
  WrapMetrics metrics_;
  int64_t first_vis_id_ = 0;
  int64_t next_vis_id_ = 0;
  uint64_t epoch_ = 0;
  float measured_wrap_width_ = 0.0f;
  float measured_table_avail_x_ = 0.0f;
  float measured_col0_w_ = 0.0f;
};

// Snapshot of one visible row copied under the lock for unlocked ImGui drawing.
struct RenderRow {
  int vis_row = 0;
  int64_t abs_line = 0;
  mjtLogLevel level = mjLOG_INFO;
  std::string text;
  bool is_truncated = false;
  bool is_selected = false;
};

// UI-thread-only console state accessed exclusively from Console::WindowGui().
struct UiState {
  uint64_t clear_epoch = 0;
  int64_t log_first_abs = 0;
  int64_t log_end_abs = 0;
  bool wrap_lines = false;
  FilterState filter;
  SelectionState selection;
  ScrollState scroll;
  WrapHeightCache wrap_cache;
  std::vector<RenderRow> render_rows;
  std::vector<std::string> text_chunk;
};

}  // namespace detail

// Displays engine and Studio logs in a Console window and summarizes counts in the status bar.
// There is one process-wide instance (Console::Get()); log access is thread-safe.
class Console {
 public:
  // The console keeps only the most recent lines that fit in this much memory:
  // their text plus a per-line overhead of sizeof(Line), 32-40 bytes depending
  // on the standard library (see LineBytes).
  //
  // Assuming ~80 chars per line (~112 bytes with overhead, ~9,300 lines/MiB):
  //   64 MiB (desktop) holds ~600k lines: ~10 min at a worst-case 1 kHz
  //     (1 line/step, ~112 KiB/s), or ~1.6 hours at 100 lines/s.
  //   16 MiB (browser, 32-bit WASM heap) holds ~150k lines: ~2.5 min at 1 kHz,
  //     or ~25 min at 100 lines/s.
#ifdef __EMSCRIPTEN__
  static constexpr size_t kMaxBytes = size_t{16} << 20;
#else
  static constexpr size_t kMaxBytes = size_t{64} << 20;
#endif

  // Returns the process-wide console.
  static Console& Get();

  // Hooks mju_setLogHandler once to capture enabled engine logs and forward to the prior handler.
  static void Init();

  // Returns the memory a line with this text counts for towards the cap.
  static size_t LineBytes(std::string_view text);

  // Constructs a console capped at max_bytes of stored line memory.
  explicit Console(size_t max_bytes = kMaxBytes);
  Console(const Console&) = delete;
  Console& operator=(const Console&) = delete;

  // Clears all messages and resets the counts.
  void Clear();

  // Adds the message to the console and prints/logs it to file per mju_getLogConfig().
  void Log(mjtLogLevel level, std::string_view message);

  // Adds message and optional body lines to the console without printing or logging to file.
  void Add(mjtLogLevel level, std::string_view message, std::string_view body = "");

  // Returns the number of messages, warnings, and errors.
  ConsoleCounts GetCounts() const;

  // Returns a copy of the lines currently in the console, oldest first.
  std::vector<std::string> GetLines() const;

  // Builds the GUI for the Console window.
  void WindowGui();

  // Builds the status bar console summary button; clicking toggles *show_console if non-null.
  void StatusGui(bool* show_console);

 private:
  mutable std::mutex mutex_;
  detail::LogBuffer log_;  // guarded by mutex_
  detail::UiState ui_;     // UI-thread-only (WindowGui)
};

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_CONSOLE_H_
