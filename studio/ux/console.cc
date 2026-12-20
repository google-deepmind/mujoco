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

// Studio Console implementation: separates thread-shared log storage
// (LogBuffer, guarded by Console::mutex_) from UI-thread-only view state
// (UiState: filter, selection, scroll/navigation, and wrapped-row height
// cache). Lines use three index spaces:
//   - abs_line: monotonic 0-based index since last Clear (dropped_lines + i)
//   - vis_row:  0-based row in the current filtered (or unfiltered) table
//   - vis_id:   monotonic visible-row index (VisibleBase + vis_row) used for
//               O(1) incremental append and eviction in WrapHeightCache.

#include "studio/ux/console.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <imgui.h>
#include <mujoco/mujoco.h>
#include "studio/ux/clipboard.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {
namespace {

// Cap rendered line length so giant single lines do not stall ImGui glyph
// layout; the full untruncated text stays in LogBuffer for copying and GetLines().
constexpr size_t kMaxDisplayLineBytes = 1000;
constexpr std::string_view kTruncatedSuffix = "... [truncated]";
constexpr const char kTruncatedTooltip[] =
    "Line is truncated for display.\n"
    "Select and copy to get the full content.";

constexpr float kAutoScrollBottomTolerancePx = 15.0f;
constexpr int kScanChunkSize = 4096;  // max rows copied per lock during filter/wrap scans
constexpr float kDragScrollEdgePx = 25.0f;
constexpr float kDragScrollStepPx = 15.0f;

std::string_view LevelPrefix(mjtLogLevel level) {
  switch (level) {
    case mjLOG_ERROR:
      return "ERROR: ";
    case mjLOG_WARNING:
      return "WARNING: ";
    case mjLOG_INFO:
      return "INFO: ";
    case mjLOG_DEBUG:
      return "DEBUG: ";
  }
  return "DEBUG: ";  // Levels out of range, which Python can pass.
}

// Copies up to kMaxDisplayLineBytes (on a UTF-8 boundary) plus kTruncatedSuffix into `buf`.
std::string_view FormatTruncatedLine(std::string_view text, char* buf) {
  size_t cut = kMaxDisplayLineBytes;
  while (cut > 0 && (static_cast<unsigned char>(text[cut]) & 0xC0) == 0x80) {
    --cut;
  }
  std::memcpy(buf, text.data(), cut);
  std::memcpy(buf + cut, kTruncatedSuffix.data(), kTruncatedSuffix.size());
  return std::string_view(buf, cut + kTruncatedSuffix.size());
}

std::string_view TrimAsciiWhitespace(std::string_view sv) {
  while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) sv.remove_prefix(1);
  while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back()))) sv.remove_suffix(1);
  return sv;
}

std::string ToLowerAscii(std::string_view sv) {
  std::string out;
  out.reserve(sv.size());
  for (char c : sv) out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  return out;
}

bool ContainsCaseInsensitive(std::string_view haystack, std::string_view lower_needle) {
  if (lower_needle.empty()) return true;
  if (lower_needle.size() > haystack.size()) return false;
  return std::search(haystack.begin(), haystack.end(), lower_needle.begin(), lower_needle.end(),
                     [](unsigned char a, unsigned char b) {
                       return static_cast<unsigned char>(std::tolower(a)) == b;
                     }) != haystack.end();
}

}  // namespace

// --- detail member function definitions ---

namespace detail {

LogBuffer::LogBuffer(size_t max_bytes) : max_bytes_(max_bytes) {}

void LogBuffer::Add(mjtLogLevel level, std::string_view message, std::string_view body) {
  ++counts_.messages;
  const int64_t prev_dropped = dropped_lines_;
  const int64_t msg_start = EndAbsLine();
  if (level == mjLOG_WARNING) {
    ++counts_.warnings;
    issue_lines_.push_back(msg_start);
  } else if (level >= mjLOG_ERROR) {
    ++counts_.errors;
    error_lines_.push_back(msg_start);
    issue_lines_.push_back(msg_start);
  }
  AppendLines(level, LevelPrefix(level), message);
  if (!body.empty()) AppendLines(level, "", body);
  if (dropped_lines_ > prev_dropped) {
    while (!error_lines_.empty() && error_lines_.front() < dropped_lines_) {
      error_lines_.pop_front();
    }
    while (!issue_lines_.empty() && issue_lines_.front() < dropped_lines_) {
      issue_lines_.pop_front();
    }
  }
}

void LogBuffer::Clear() {
  lines_.clear();
  total_bytes_ = 0;
  dropped_lines_ = 0;
  counts_ = ConsoleCounts();
  error_lines_.clear();
  issue_lines_.clear();
  ++clear_epoch_;
}

const Line* LogBuffer::LineAt(int64_t abs_line) const {
  if (abs_line < dropped_lines_ || abs_line >= EndAbsLine()) return nullptr;
  return &lines_[static_cast<size_t>(abs_line - dropped_lines_)];
}

int64_t LogBuffer::EndAbsLine() const {
  return dropped_lines_ + static_cast<int64_t>(lines_.size());
}

const std::deque<Line>& LogBuffer::Lines() const { return lines_; }

const ConsoleCounts& LogBuffer::Counts() const { return counts_; }

int64_t LogBuffer::DroppedLines() const { return dropped_lines_; }

const std::deque<int64_t>& LogBuffer::ErrorLines() const { return error_lines_; }

const std::deque<int64_t>& LogBuffer::IssueLines() const { return issue_lines_; }

uint64_t LogBuffer::ClearEpoch() const { return clear_epoch_; }

void LogBuffer::AppendLines(mjtLogLevel level, std::string_view prefix, std::string_view text) {
  bool first = true;
  size_t pos = 0;
  while (pos <= text.size()) {
    const size_t next = text.find('\n', pos);
    std::string_view line =
        (next == std::string_view::npos) ? text.substr(pos) : text.substr(pos, next - pos);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (next == std::string_view::npos && line.empty() && !first) break;
    std::string full_line;
    if (first && !prefix.empty() && !line.starts_with(prefix)) {
      full_line.reserve(prefix.size() + line.size());
      full_line.append(prefix);
      full_line.append(line);
    } else {
      full_line.assign(line);
    }
    lines_.push_back(Line{level, std::move(full_line)});
    total_bytes_ += Console::LineBytes(lines_.back().text);
    while (total_bytes_ > max_bytes_ && lines_.size() > 1) {
      total_bytes_ -= Console::LineBytes(lines_.front().text);
      lines_.pop_front();
      ++dropped_lines_;
    }
    first = false;
    if (next == std::string_view::npos) break;
    pos = next + 1;
  }
}

void FilterState::Parse() {
  include_terms_.clear();
  exclude_terms_.clear();
  std::string_view remaining(input_);
  while (!remaining.empty()) {
    const size_t comma = remaining.find(',');
    std::string_view token = TrimAsciiWhitespace(
        comma == std::string_view::npos ? remaining : remaining.substr(0, comma));
    if (!token.empty()) {
      if (token.front() == '!') {
        token = TrimAsciiWhitespace(token.substr(1));
        if (!token.empty()) exclude_terms_.push_back(ToLowerAscii(token));
      } else {
        include_terms_.push_back(ToLowerAscii(token));
      }
    }
    if (comma == std::string_view::npos) break;
    remaining.remove_prefix(comma + 1);
  }
  ResetMatches();
}

void FilterState::ResetMatches() {
  matched_lines_.clear();
  dropped_matched_ = 0;
  synced_end_abs_ = 0;
  ++epoch_;
}

void FilterState::PruneBefore(int64_t min_abs) {
  while (!matched_lines_.empty() && matched_lines_.front() < min_abs) {
    matched_lines_.pop_front();
    ++dropped_matched_;
  }
}

void FilterState::ConsumeChunk(int64_t min_abs, int64_t chunk_start_abs,
                               const std::vector<std::string>& lines) {
  PruneBefore(min_abs);
  for (size_t i = 0; i < lines.size(); ++i) {
    if (Matches(lines[i])) matched_lines_.push_back(chunk_start_abs + static_cast<int64_t>(i));
  }
  synced_end_abs_ = chunk_start_abs + static_cast<int64_t>(lines.size());
}

bool FilterState::Active() const { return !include_terms_.empty() || !exclude_terms_.empty(); }

bool FilterState::ContainsAbsLine(int64_t abs_line) const {
  return !Active() || std::binary_search(matched_lines_.begin(), matched_lines_.end(), abs_line);
}

char* FilterState::InputBuf() { return input_; }

const std::deque<int64_t>& FilterState::MatchedLines() const { return matched_lines_; }

int64_t FilterState::DroppedMatched() const { return dropped_matched_; }

int64_t FilterState::SyncedEndAbs() const { return synced_end_abs_; }

uint64_t FilterState::Epoch() const { return epoch_; }

bool FilterState::Matches(std::string_view text) const {
  for (const std::string& term : exclude_terms_) {
    if (ContainsCaseInsensitive(text, term)) return false;
  }
  if (include_terms_.empty()) return true;
  for (const std::string& term : include_terms_) {
    if (ContainsCaseInsensitive(text, term)) return true;
  }
  return false;
}

int64_t SelectionState::Range::First() const { return std::min(anchor, focus); }

int64_t SelectionState::Range::Last() const { return std::max(anchor, focus); }

void SelectionState::Clear() {
  range_.reset();
  dragging_ = false;
  pending_deselect_on_release_ = false;
}

void SelectionState::SelectRange(int64_t first, int64_t last) {
  range_ = Range{first, last};
  dragging_ = false;
  pending_deselect_on_release_ = false;
}

void SelectionState::OnClick(int64_t abs_line, bool shift_held) {
  dragging_ = true;
  if (shift_held && range_.has_value()) {
    range_->focus = abs_line;
    pending_deselect_on_release_ = false;
    return;
  }
  const bool was_single_same =
      range_.has_value() && range_->anchor == abs_line && range_->focus == abs_line;
  range_ = Range{abs_line, abs_line};
  pending_deselect_on_release_ = was_single_same;
}

void SelectionState::ExtendDrag(int64_t abs_line) {
  if (dragging_ && range_.has_value() && range_->focus != abs_line) {
    range_->focus = abs_line;
    pending_deselect_on_release_ = false;
  }
}

void SelectionState::FinishDrag() {
  if (pending_deselect_on_release_) {
    range_.reset();
    pending_deselect_on_release_ = false;
  }
  dragging_ = false;
}

void SelectionState::Prune(int64_t first_abs) {
  if (!range_.has_value()) return;
  if (range_->Last() < first_abs) {
    Clear();
  } else {
    range_->anchor = std::max(range_->anchor, first_abs);
    range_->focus = std::max(range_->focus, first_abs);
  }
}

bool SelectionState::Contains(int64_t abs_line) const {
  return range_.has_value() && abs_line >= range_->First() && abs_line <= range_->Last();
}

const std::optional<SelectionState::Range>& SelectionState::GetRange() const { return range_; }

bool SelectionState::Dragging() const { return dragging_; }

void WrapHeightCache::Clear() {
  std::deque<double>().swap(prefix_y_);
  first_vis_id_ = 0;
  next_vis_id_ = 0;
}

void WrapHeightCache::Prepare(const WrapMetrics& metrics, uint64_t epoch, int64_t vis_base) {
  const bool metrics_match = std::abs(metrics_.wrap_width - metrics.wrap_width) <= 0.5f &&
                             std::abs(metrics_.line_h - metrics.line_h) <= 0.01f &&
                             std::abs(metrics_.cell_pad_y - metrics.cell_pad_y) <= 0.01f;
  const bool valid = !prefix_y_.empty() && metrics_match && epoch_ == epoch &&
                     vis_base >= first_vis_id_ && vis_base <= next_vis_id_;
  if (!valid) {
    prefix_y_ = {0.0};
    metrics_ = metrics;
    epoch_ = epoch;
    first_vis_id_ = vis_base;
    next_vis_id_ = vis_base;
    return;
  }
  const int64_t evicted = vis_base - first_vis_id_;
  for (int64_t k = 0; k < evicted && prefix_y_.size() > 1; ++k) prefix_y_.pop_front();
  first_vis_id_ = vis_base;
}

void WrapHeightCache::PushHeight(float row_height) {
  prefix_y_.push_back(prefix_y_.back() + row_height);
  ++next_vis_id_;
}

float WrapHeightCache::ResolveWrapWidth(float table_avail_x, float col0_w, float cell_pad_x,
                                        float char_width) const {
  if (measured_wrap_width_ > 0.0f && std::abs(table_avail_x - measured_table_avail_x_) <= 0.5f &&
      std::abs(col0_w - measured_col0_w_) <= 0.5f) {
    return measured_wrap_width_;
  }
  return std::max(char_width, table_avail_x - col0_w - cell_pad_x * 4.0f);
}

void WrapHeightCache::RecordMeasuredWidth(float wrap_width, float table_avail_x, float col0_w) {
  measured_wrap_width_ = wrap_width;
  measured_table_avail_x_ = table_avail_x;
  measured_col0_w_ = col0_w;
}

WrapHeightCache::Slice WrapHeightCache::ComputeSlice(float scroll_y, float viewport_h,
                                                     int scroll_target_vis,
                                                     bool do_scroll_bottom) const {
  const int cached = CachedCount();
  if (cached <= 0) return {};
  const double base_y = prefix_y_.front();
  const double total_h = prefix_y_.back() - base_y;

  float effective_scroll_y = scroll_y;
  if (scroll_target_vis >= 0 && scroll_target_vis < cached) {
    effective_scroll_y = static_cast<float>(prefix_y_[scroll_target_vis] - base_y);
  } else if (do_scroll_bottom) {
    effective_scroll_y = static_cast<float>(std::max(0.0, total_h - viewport_h));
  }

  const double view_top = base_y + std::max(0.0f, effective_scroll_y);
  const auto it_start = std::upper_bound(prefix_y_.begin() + 1, prefix_y_.end(), view_top);
  const int start_vis = std::max(
      0, std::clamp(static_cast<int>((it_start - prefix_y_.begin()) - 1), 0, cached - 1) - 1);

  const auto it_end =
      std::lower_bound(prefix_y_.begin() + start_vis + 1, prefix_y_.end(), view_top + viewport_h);
  const int end_vis =
      do_scroll_bottom
          ? cached
          : std::clamp(static_cast<int>(it_end - prefix_y_.begin()) + 1, start_vis + 1, cached);
  return Slice{
      start_vis,
      end_vis,
      start_vis > 0 ? static_cast<float>(prefix_y_[start_vis] - base_y) : 0.0f,
      end_vis < cached ? static_cast<float>(prefix_y_[cached] - prefix_y_[end_vis]) : 0.0f,
  };
}

int WrapHeightCache::CachedCount() const {
  return prefix_y_.empty() ? 0 : static_cast<int>(prefix_y_.size()) - 1;
}

bool WrapHeightCache::Empty() const { return prefix_y_.empty(); }

}  // namespace detail

namespace {

std::atomic<mjfLogHandler> prev_log_handler{nullptr};

void LogHandler(const mjLogMessage* msg) {
  // Like the default handler, skip info and debug messages from disabled topics.
  const bool topic_disabled = (msg->level == mjLOG_INFO || msg->level == mjLOG_DEBUG) &&
                              msg->topic > 0 &&
                              !(mju_getLogConfig().topics & (1 << (msg->topic - 1)));
  if (!topic_disabled) {
    Console::Get().Add(static_cast<mjtLogLevel>(msg->level), msg->subject,
                       msg->body ? msg->body : "");
  }
  if (mjfLogHandler prev = prev_log_handler.load(); prev != nullptr) {
    prev(msg);
  }
}

void WriteToLogSinks(mjtLogLevel level, std::string_view message) {
  const mjLogConfig cfg = mju_getLogConfig();
  const bool log_to_file = cfg.logto_file && cfg.logfile[0] != '\0';
  if (!cfg.logto_console && !log_to_file) return;
  const std::string_view prefix = LevelPrefix(level);
  if (message.starts_with(prefix)) message.remove_prefix(prefix.size());
  const std::string_view name = prefix.substr(0, prefix.size() - 2);  // No ": "
  const char* const end = level == mjLOG_DEBUG ? "\n" : "\n\n";
  if (cfg.logto_console) {
    FILE* stream = level >= mjLOG_WARNING ? stderr : stdout;
    std::fprintf(stream, "%.*s: %.*s%s", static_cast<int>(name.size()), name.data(),
                 static_cast<int>(message.size()), message.data(), end);
    std::fflush(stream);
  }
  if (log_to_file) {
    if (FILE* fp = std::fopen(cfg.logfile, "a+t")) {
      const std::time_t now = std::time(nullptr);
      std::tm local_time{};
#ifdef _WIN32
      localtime_s(&local_time, &now);
#else
      localtime_r(&now, &local_time);
#endif
      char time_str[64];
      std::strftime(time_str, sizeof(time_str), "%c", &local_time);
      std::fprintf(fp, "%.*s %s: %.*s%s", static_cast<int>(name.size()), name.data(), time_str,
                   static_cast<int>(message.size()), message.data(), end);
      std::fclose(fp);
    }
  }
}

// --- Cross-cutting UiState coordinate, selection, and scroll helpers ---

int VisibleCount(const detail::UiState& ui) {
  return ui.filter.Active() ? static_cast<int>(ui.filter.MatchedLines().size())
                            : static_cast<int>(ui.log_end_abs - ui.log_first_abs);
}

int64_t VisibleBase(const detail::UiState& ui) {
  return ui.filter.Active() ? ui.filter.DroppedMatched() : ui.log_first_abs;
}

int64_t VisibleRowToAbsLine(const detail::UiState& ui, int vis_row) {
  const int count = VisibleCount(ui);
  if (count <= 0) return ui.log_first_abs;
  vis_row = std::clamp(vis_row, 0, count - 1);
  return ui.filter.Active() ? ui.filter.MatchedLines()[vis_row] : ui.log_first_abs + vis_row;
}

void SelectAllVisible(detail::UiState& ui) {
  const int count = VisibleCount(ui);
  if (count > 0) {
    ui.selection.SelectRange(VisibleRowToAbsLine(ui, 0), VisibleRowToAbsLine(ui, count - 1));
  }
}

int64_t SelectedVisibleCount(const detail::UiState& ui) {
  const auto& range = ui.selection.GetRange();
  if (!range.has_value() || ui.log_first_abs >= ui.log_end_abs) return 0;
  const int64_t start = std::max(ui.log_first_abs, range->First());
  const int64_t end = std::min(ui.log_end_abs - 1, range->Last());
  if (start > end) return 0;
  if (!ui.filter.Active()) return end - start + 1;
  const std::deque<int64_t>& matched = ui.filter.MatchedLines();
  const auto lo = std::lower_bound(matched.begin(), matched.end(), start);
  return static_cast<int64_t>(std::upper_bound(lo, matched.end(), end) - lo);
}

void UpdateAutoScroll(detail::ScrollState& scroll, float scroll_y, float scroll_max_y,
                      bool hovered_tree, float wheel) {
  if (scroll.auto_scroll) {
    if ((hovered_tree && wheel > 0.0f) ||
        (scroll_y < scroll.last_scroll_y - 0.5f && scroll_y < scroll_max_y - 1.0f)) {
      scroll.auto_scroll = false;
    }
  } else if (scroll_max_y > 0.0f) {
    const bool scrolled_down =
        scroll_y > scroll.last_scroll_y + 0.5f || (hovered_tree && wheel < 0.0f);
    if (scrolled_down && scroll_y >= scroll_max_y - kAutoScrollBottomTolerancePx) {
      scroll.auto_scroll = true;
    }
  }
  scroll.last_scroll_y = scroll_y;
}

int ResolveScrollTarget(detail::UiState& ui) {
  if (!ui.scroll.scroll_to_line.has_value()) return -1;
  const int64_t target = *ui.scroll.scroll_to_line;
  if (target < ui.log_first_abs || target >= ui.log_end_abs) {
    ui.scroll.scroll_to_line.reset();
    return -1;
  }
  if (!ui.filter.Active()) return static_cast<int>(target - ui.log_first_abs);
  const std::deque<int64_t>& matched = ui.filter.MatchedLines();
  const auto it = std::lower_bound(matched.begin(), matched.end(), target);
  if (it == matched.end()) {
    ui.scroll.scroll_to_line.reset();
    return -1;
  }
  ui.scroll.scroll_to_line = *it;
  return static_cast<int>(it - matched.begin());
}

void OnWrapToggled(detail::UiState& ui) {
  const int count = VisibleCount(ui);
  if (count == 0) return;
  if (ui.scroll.auto_scroll) {
    ui.scroll.scroll_to_line.reset();
  } else {
    ui.scroll.scroll_to_line = std::clamp(ui.scroll.visible.first_abs, VisibleRowToAbsLine(ui, 0),
                                          VisibleRowToAbsLine(ui, count - 1));
  }
}

float MeasureWrappedRowHeight(std::string_view text, const detail::WrapMetrics& m,
                              size_t max_single_line_chars) {
  if (m.is_monospace && text.size() <= max_single_line_chars &&
      std::all_of(text.begin(), text.end(),
                  [](unsigned char c) { return c >= 0x20 && c < 0x7F; })) {
    return m.line_h + m.cell_pad_y * 2.0f;
  }
  const float text_h =
      ImGui::CalcTextSize(text.data(), text.data() + text.size(), false, m.wrap_width).y;
  return std::max(m.line_h, text_h) + m.cell_pad_y * 2.0f;
}

// --- Synchronized LogBuffer <-> UiState bridge (only UI code that locks mutex) ---

// Pairs LogBuffer with its mutex so callers cannot access shared log state unlocked.
struct SharedLog {
  std::mutex& mutex;
  detail::LogBuffer& buf;
};

void SyncFilterFromLog(SharedLog log, detail::UiState& ui) {
  detail::FilterState& filter = ui.filter;
  if (!filter.Active()) return;

  filter.PruneBefore(ui.log_first_abs);

  // Scan newly appended lines in bounded chunks so mutex is never held during matching.
  int64_t scan_abs = std::max(filter.SyncedEndAbs(), ui.log_first_abs);
  while (scan_abs < ui.log_end_abs) {
    int64_t current_dropped = ui.log_first_abs;
    ui.text_chunk.clear();
    {
      std::lock_guard<std::mutex> lock(log.mutex);
      if (log.buf.ClearEpoch() != ui.clear_epoch) break;
      current_dropped = log.buf.DroppedLines();
      scan_abs = std::max(scan_abs, current_dropped);
      const int64_t chunk_end =
          std::min({ui.log_end_abs, log.buf.EndAbsLine(), scan_abs + kScanChunkSize});
      if (scan_abs >= chunk_end) break;
      ui.text_chunk.reserve(static_cast<size_t>(chunk_end - scan_abs));
      for (int64_t a = scan_abs; a < chunk_end; ++a) {
        ui.text_chunk.push_back(log.buf.LineAt(a)->text);
      }
    }
    filter.ConsumeChunk(current_dropped, scan_abs, ui.text_chunk);
    scan_abs = filter.SyncedEndAbs();
  }
}

void SyncUiWithLog(SharedLog log, detail::UiState& ui) {
  uint64_t clear_epoch = 0;
  int64_t first_abs = 0;
  int64_t end_abs = 0;
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    clear_epoch = log.buf.ClearEpoch();
    first_abs = log.buf.DroppedLines();
    end_abs = log.buf.EndAbsLine();
  }
  if (clear_epoch != ui.clear_epoch) {
    ui.clear_epoch = clear_epoch;
    ui.selection.Clear();
    ui.scroll = {};
    ui.wrap_cache.Clear();
    ui.filter.ResetMatches();
  }
  ui.log_first_abs = first_abs;
  ui.log_end_abs = end_abs;

  ui.selection.Prune(first_abs);
  if (ui.scroll.scroll_to_line.has_value() && *ui.scroll.scroll_to_line < first_abs) {
    ui.scroll.scroll_to_line.reset();
  }
  if (ui.scroll.last_nav_target.has_value() && *ui.scroll.last_nav_target < first_abs) {
    ui.scroll.last_nav_target.reset();
  }
  SyncFilterFromLog(log, ui);
}

void ClearAndSync(SharedLog log, detail::UiState& ui) {
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    log.buf.Clear();
  }
  SyncUiWithLog(log, ui);
}

bool HasVisibleIssues(SharedLog log, const detail::FilterState& filter) {
  std::lock_guard<std::mutex> lock(log.mutex);
  const std::deque<int64_t>& issues = log.buf.IssueLines();
  if (issues.empty()) return false;
  if (!filter.Active()) return true;
  return std::any_of(issues.begin(), issues.end(),
                     [&](int64_t abs_line) { return filter.ContainsAbsLine(abs_line); });
}

void NavigateIssue(SharedLog log, const detail::FilterState& filter, detail::ScrollState& scroll,
                   bool errors_only, bool is_next) {
  int64_t anchor = scroll.visible.first_abs;
  if (scroll.last_nav_target.has_value() &&
      (scroll.scroll_to_line.has_value() || (*scroll.last_nav_target >= scroll.visible.first_abs &&
                                             *scroll.last_nav_target <= scroll.visible.end_abs))) {
    anchor = *scroll.last_nav_target;
  }

  int64_t target = -1;
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    const std::deque<int64_t>& candidates =
        errors_only ? log.buf.ErrorLines() : log.buf.IssueLines();
    if (is_next) {
      for (auto it = std::upper_bound(candidates.begin(), candidates.end(), anchor);
           it != candidates.end(); ++it) {
        if (filter.ContainsAbsLine(*it)) {
          target = *it;
          break;
        }
      }
    } else {
      auto it = std::lower_bound(candidates.begin(), candidates.end(), anchor);
      while (it != candidates.begin()) {
        if (filter.ContainsAbsLine(*--it)) {
          target = *it;
          break;
        }
      }
    }
  }
  if (target >= 0) {
    scroll.scroll_to_line = target;
    scroll.auto_scroll = false;
    scroll.last_nav_target = target;
  }
}

std::string CopySelectionText(SharedLog log, const detail::UiState& ui) {
  if (SelectedVisibleCount(ui) == 0) return {};
  const int64_t start = std::max(ui.log_first_abs, ui.selection.GetRange()->First());
  const int64_t end = std::min(ui.log_end_abs - 1, ui.selection.GetRange()->Last());

  std::lock_guard<std::mutex> lock(log.mutex);
  std::string out;
  bool first_out = true;
  auto append = [&](int64_t abs_line) {
    const detail::Line* line = log.buf.LineAt(abs_line);
    if (line == nullptr) return;
    if (!first_out) out.push_back('\n');
    out.append(line->text);
    first_out = false;
  };
  if (!ui.filter.Active()) {
    const int64_t lo = std::max(start, log.buf.DroppedLines());
    const int64_t hi = std::min(end, log.buf.EndAbsLine() - 1);
    for (int64_t a = lo; a <= hi; ++a) append(a);
  } else {
    const std::deque<int64_t>& matched = ui.filter.MatchedLines();
    for (auto it = std::lower_bound(matched.begin(), matched.end(), start);
         it != matched.end() && *it <= end; ++it) {
      append(*it);
    }
  }
  return out;
}

void SnapshotRenderRows(SharedLog log, detail::UiState& ui, int start_vis, int end_vis) {
  ui.render_rows.clear();
  const int clamped_end = std::min(end_vis, VisibleCount(ui));
  if (start_vis >= clamped_end) return;
  ui.render_rows.reserve(static_cast<size_t>(clamped_end - start_vis));
  char truncated_buf[kMaxDisplayLineBytes + kTruncatedSuffix.size()];

  std::lock_guard<std::mutex> lock(log.mutex);
  for (int vis_row = start_vis; vis_row < clamped_end; ++vis_row) {
    const int64_t abs_line = VisibleRowToAbsLine(ui, vis_row);
    const detail::Line* line = log.buf.LineAt(abs_line);
    if (line == nullptr) continue;
    const bool is_truncated = line->text.size() > kMaxDisplayLineBytes;
    const std::string_view display_text = is_truncated
                                              ? FormatTruncatedLine(line->text, truncated_buf)
                                              : std::string_view(line->text);
    ui.render_rows.push_back(detail::RenderRow{vis_row, abs_line, line->level,
                                               std::string(display_text), is_truncated,
                                               ui.selection.Contains(abs_line)});
  }
}

void UpdateWrapHeightCache(SharedLog log, detail::UiState& ui, const detail::WrapMetrics& metrics) {
  ui.wrap_cache.Prepare(metrics, ui.filter.Epoch(), VisibleBase(ui));
  const int vis_count = VisibleCount(ui);
  const size_t max_single_line_chars =
      metrics.char_width > 0.0f
          ? static_cast<size_t>(
                std::max(0.0f, std::floor((metrics.wrap_width - 1.0f) / metrics.char_width)))
          : 0;
  char truncated_buf[kMaxDisplayLineBytes + kTruncatedSuffix.size()];

  for (int next_vis = ui.wrap_cache.CachedCount(); next_vis < vis_count;) {
    const int chunk_end = std::min(vis_count, next_vis + kScanChunkSize);
    ui.text_chunk.clear();
    {
      std::lock_guard<std::mutex> lock(log.mutex);
      if (log.buf.ClearEpoch() != ui.clear_epoch) break;
      ui.text_chunk.reserve(static_cast<size_t>(chunk_end - next_vis));
      for (int vis_row = next_vis; vis_row < chunk_end; ++vis_row) {
        const detail::Line* line = log.buf.LineAt(VisibleRowToAbsLine(ui, vis_row));
        if (line == nullptr) break;
        ui.text_chunk.emplace_back(line->text.size() > kMaxDisplayLineBytes
                                       ? FormatTruncatedLine(line->text, truncated_buf)
                                       : std::string_view(line->text));
      }
    }
    if (ui.text_chunk.empty()) break;
    for (const std::string& text : ui.text_chunk) {
      ui.wrap_cache.PushHeight(MeasureWrappedRowHeight(text, metrics, max_single_line_chars));
    }
    next_vis += static_cast<int>(ui.text_chunk.size());
  }
}

// --- UI rendering functions (ImGui drawing always runs outside mutex) ---

void DrawTopicsCombo(float width) {
  mjLogConfig cfg = mju_getLogConfig();
  int enabled_count = 0;
  for (int i = 0; i < mjNTOPIC; ++i) enabled_count += ((cfg.topics & (1 << i)) != 0);

  char preview[32];
  if (enabled_count == 0) {
    std::snprintf(preview, sizeof(preview), "Topics");
  } else if (enabled_count == mjNTOPIC) {
    std::snprintf(preview, sizeof(preview), "Topics (all)");
  } else {
    std::snprintf(preview, sizeof(preview), "Topics (%d/%d)", enabled_count, mjNTOPIC);
  }

  ImGui::SetNextItemWidth(width);
  if (ImGui::BeginCombo("##ConsoleTopics", preview)) {
    for (int i = 0; i < mjNTOPIC; ++i) {
      bool enabled = (cfg.topics & (1 << i)) != 0;
      if (ImGui::Checkbox(mjTOPICSTRING[i], &enabled)) {
        cfg.topics = enabled ? (cfg.topics | (1 << i)) : (cfg.topics & ~(1 << i));
        mju_setLogConfig(cfg);
      }
    }
    ImGui::EndCombo();
  } else if (ImGui::IsItemHovered()) {
    if (enabled_count == 0) {
      ImGui::SetTooltip("Log topics (none enabled)");
    } else {
      std::string active;
      for (int i = 0; i < mjNTOPIC; ++i) {
        if ((cfg.topics & (1 << i)) != 0) {
          if (!active.empty()) active += ", ";
          active += mjTOPICSTRING[i];
        }
      }
      ImGui::SetTooltip("Log topics\nEnabled: %s", active.c_str());
    }
  }
}

void DrawToolbar(SharedLog log, detail::UiState& ui, std::optional<std::string>& copy_to_clipboard,
                 bool& filter_input_active) {
  bool has_issues = HasVisibleIssues(log, ui.filter);

  const float avail_w = ImGui::GetContentRegionAvail().x;
  const float filter_w = std::max(1.0f, std::floor(avail_w * 0.20f));
  const float frame_h = ImGui::GetFrameHeight();
  const ImVec2 icon_btn_size(frame_h, frame_h);
  const float topics_w =
      ImGui::CalcTextSize("Topics (99/99)").x + ImGui::GetStyle().FramePadding.x * 2.0f + frame_h;
  const bool mac = ImGui::GetIO().ConfigMacOSXBehaviors;

  ScopedStyle toolbar_style;
  toolbar_style.Var(ImGuiStyleVar_CellPadding,
                    ImVec2(ImGui::GetStyle().ItemSpacing.x * 0.5f, 0.0f));
  if (!ImGui::BeginTable("##ConsoleToolbar", 8,
                         ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoPadOuterX)) {
    return;
  }

  ImGui::TableSetupColumn("Filter", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("Topics", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("Spacer", ImGuiTableColumnFlags_WidthStretch);
  ImGui::TableSetupColumn("Wrap", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("AutoScroll", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("PrevIssue", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("NextIssue", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("More", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableNextRow();

  // Text filter input (20% of console content width).
  ImGui::TableNextColumn();
  ImGui::SetNextItemWidth(filter_w);
  if (ImGui::InputTextWithHint("##ConsoleFilter", "Filter (e.g., included, !excluded)",
                               ui.filter.InputBuf(), detail::FilterState::kInputSize)) {
    ui.filter.Parse();
    SyncUiWithLog(log, ui);
    has_issues = HasVisibleIssues(log, ui.filter);
  }
  filter_input_active = ImGui::IsItemActive();
  ImGui::SetItemTooltip("Filter log lines (comma-separated)\nUse !term to exclude");

  // Logging topics multiselect combo and stretch spacer.
  ImGui::TableNextColumn();
  DrawTopicsCombo(topics_w);
  ImGui::TableNextColumn();

  // Wrap toggle button.
  ImGui::TableNextColumn();
  {
    char label[32];
    std::snprintf(label, sizeof(label), "%s###ConsoleWrap", ICON_FA_PARAGRAPH);
    if (ImGui_IconToggle(label, &ui.wrap_lines, icon_btn_size)) OnWrapToggled(ui);
    ImGui::SetItemTooltip("Wrap lines (Alt+Z): %s", ui.wrap_lines ? "on" : "off");
  }

  // Auto-scroll toggle button.
  ImGui::TableNextColumn();
  {
    char label[32];
    std::snprintf(label, sizeof(label), "%s###ConsoleAutoScroll", ICON_FA_ANCHOR);
    if (ImGui_IconToggle(label, &ui.scroll.auto_scroll, icon_btn_size) && ui.scroll.auto_scroll) {
      ui.scroll.scroll_to_line.reset();
    }
    ImGui::SetItemTooltip("Auto-scroll: %s", ui.scroll.auto_scroll ? "on" : "off");
  }

  // Previous / Next error or warning buttons.
  auto draw_nav_button = [&](const char* icon, const char* id, const char* tooltip, bool is_next) {
    ImGui::TableNextColumn();
    ImGui::BeginDisabled(!has_issues);
    char label[32];
    std::snprintf(label, sizeof(label), "%s###%s", icon, id);
    const bool lmb = ImGui::Button(label, icon_btn_size);
    const bool rmb = has_issues && ImGui::IsItemClicked(ImGuiMouseButton_Right);
    ImGui::EndDisabled();
    if (lmb || rmb) NavigateIssue(log, ui.filter, ui.scroll, /*errors_only=*/!lmb, is_next);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tooltip);
  };
  draw_nav_button(ICON_FA_CHEVRON_LEFT, "ConsolePrevIssue",
                  "LMB: Prev Error/Warning\nRMB: Prev Error", /*is_next=*/false);
  draw_nav_button(ICON_FA_CHEVRON_RIGHT, "ConsoleNextIssue",
                  "LMB: Next Error/Warning\nRMB: Next Error", /*is_next=*/true);

  // Overflow menu button (...) with Clear, Copy, and terminal/file logging toggles.
  ImGui::TableNextColumn();
  {
    char label[32];
    std::snprintf(label, sizeof(label), "%s###ConsoleMore", ICON_FA_ELLIPSIS_V);
    if (ImGui::Button(label, icon_btn_size)) ImGui::OpenPopup("##ConsoleMoreMenu");
    const ImVec2 btn_max = ImGui::GetItemRectMax();
    ImGui::SetItemTooltip("More actions");

    if (ImGui::IsPopupOpen("##ConsoleMoreMenu")) {
      ImGui::SetNextWindowPos(btn_max, ImGuiCond_Appearing, ImVec2(1.0f, 0.0f));
    }
    if (ImGui::BeginPopup("##ConsoleMoreMenu")) {
      {
        // Give menu actions the same FrameHeight pitch as the checkboxes below.
        const ImGuiStyle& style = ImGui::GetStyle();
        ScopedStyle item_style;
        item_style.Var(ImGuiStyleVar_ItemSpacing,
                       ImVec2(style.ItemSpacing.x, style.FramePadding.y * 2.0f));
        if (ImGui::MenuItem("Select All###ConsoleMenuSelectAll", mac ? "Cmd+A" : "Ctrl+A", false,
                            VisibleCount(ui) > 0)) {
          SelectAllVisible(ui);
        }
        if (ImGui::MenuItem("Copy Selection###ConsoleMenuCopy", mac ? "Cmd+C" : "Ctrl+C", false,
                            SelectedVisibleCount(ui) > 0)) {
          copy_to_clipboard = CopySelectionText(log, ui);
        }
        if (ImGui::MenuItem("Clear Console###ConsoleMenuClear", nullptr, false,
                            ui.log_end_abs > ui.log_first_abs)) {
          ClearAndSync(log, ui);
        }
      }
      ImGui::Separator();
      mjLogConfig cfg = mju_getLogConfig();
      bool log_terminal = cfg.logto_console;
      bool log_file = cfg.logto_file;
      if (ImGui::Checkbox("Log to terminal", &log_terminal)) {
        cfg.logto_console = log_terminal;
        mju_setLogConfig(cfg);
      }
      if (ImGui::Checkbox("Log to file", &log_file)) {
        cfg.logto_file = log_file;
        mju_setLogConfig(cfg);
      }
      if (cfg.logfile[0] != '\0' && ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Log file: %s", cfg.logfile);
      }
      ImGui::EndPopup();
    }
  }

  ImGui::EndTable();
}

void HandleShortcuts(SharedLog log, detail::UiState& ui,
                     std::optional<std::string>& copy_to_clipboard) {
  const int num_visible = VisibleCount(ui);
  constexpr ImGuiInputFlags kRouteFlags =
      ImGuiInputFlags_RouteFocused | ImGuiInputFlags_RouteFromRootWindow;

  if (ImGui::Shortcut(ImGuiMod_Alt | ImGuiKey_Z, kRouteFlags)) {
    ui.wrap_lines = !ui.wrap_lines;
    OnWrapToggled(ui);
  }
  if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_A, kRouteFlags) && num_visible > 0) {
    SelectAllVisible(ui);
  }
  if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_C, kRouteFlags) && SelectedVisibleCount(ui) > 0) {
    copy_to_clipboard = CopySelectionText(log, ui);
  }
  // Only claim Escape while a selection exists so scene Escape still works otherwise.
  if (ui.selection.GetRange().has_value() && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId) &&
      ImGui::Shortcut(ImGuiKey_Escape, kRouteFlags)) {
    ui.selection.Clear();
  }

  if (num_visible > 0) {
    const int visible_span = std::max(1, ui.scroll.visible.end_vis - ui.scroll.visible.first_vis);
    const int step_size = std::max(1, visible_span - 2);
    const int last_vis_idx = num_visible - 1;
    if (ImGui::Shortcut(ImGuiKey_PageDown, kRouteFlags | ImGuiInputFlags_Repeat)) {
      const int target_vis = std::clamp(ui.scroll.visible.first_vis + step_size, 0, last_vis_idx);
      if (target_vis + visible_span > last_vis_idx) {
        ui.scroll.auto_scroll = true;
        ui.scroll.scroll_to_line.reset();
      } else {
        ui.scroll.scroll_to_line = VisibleRowToAbsLine(ui, target_vis);
        ui.scroll.auto_scroll = false;
      }
    } else if (ImGui::Shortcut(ImGuiKey_PageUp, kRouteFlags | ImGuiInputFlags_Repeat)) {
      const int target_vis = std::clamp(ui.scroll.visible.first_vis - step_size, 0, last_vis_idx);
      ui.scroll.scroll_to_line = VisibleRowToAbsLine(ui, target_vis);
      ui.scroll.auto_scroll = false;
    }
  }
}

void DrawContextMenu(SharedLog log, detail::UiState& ui,
                     std::optional<std::string>& copy_to_clipboard) {
  if (!ImGui::BeginPopupContextWindow("##ConsoleContext")) return;
  const int64_t total = ui.log_end_abs - ui.log_first_abs;
  const int64_t visible = VisibleCount(ui);
  const int64_t selected = SelectedVisibleCount(ui);
  if (selected > 0) {
    ImGui::TextDisabled("%" PRId64 "/%" PRId64 " lines selected", selected, visible);
  } else if (ui.filter.Active()) {
    ImGui::TextDisabled("%" PRId64 "/%" PRId64 " lines", visible, total);
  } else {
    ImGui::TextDisabled("%" PRId64 " %s", total, total == 1 ? "line" : "lines");
  }
  ImGui::Separator();

  const bool mac = ImGui::GetIO().ConfigMacOSXBehaviors;
  if (ImGui::MenuItem("Select All", mac ? "Cmd+A" : "Ctrl+A", false, visible > 0)) {
    SelectAllVisible(ui);
  }
  if (ImGui::MenuItem("Copy Selection###ConsoleCtxCopy", mac ? "Cmd+C" : "Ctrl+C", false,
                      selected > 0)) {
    copy_to_clipboard = CopySelectionText(log, ui);
  }
  if (ImGui::MenuItem("Clear Selection", "Esc", false, ui.selection.GetRange().has_value())) {
    ui.selection.Clear();
  }
  ImGui::Separator();
  if (ImGui::MenuItem("Clear Console", nullptr, false, total > 0)) ClearAndSync(log, ui);
  ImGui::EndPopup();
}

// Per-frame read-only drawing context shared across all visible rows.
struct RowContext {
  ImVec4 text_col;
  ImVec4 line_num_col;
  ImVec4 debug_col;
  ImVec4 warning_col;
  ImVec4 error_col;
  ImU32 selected_bg = 0;
  ImU32 row_bg_even = 0;
  ImU32 row_bg_odd = 0;
  float cell_pad_y = 0.0f;
  ImVec2 win_pos;
  ImVec2 win_size;
  ImVec2 mouse_pos;
  bool left_clicked_in_content = false;
  bool wrap_lines = false;
  bool do_scroll_bottom = false;
  int bottom_vis_row = 0;
};

RowContext MakeRowContext(bool wrap_lines, bool do_scroll_bottom, int num_visible,
                          float scroll_max_y) {
  RowContext ctx;
  ctx.text_col = ImGui::GetStyleColorVec4(ImGuiCol_Text);
  ctx.line_num_col = ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
  ctx.debug_col = LogLevelColor(mjLOG_DEBUG);
  ctx.warning_col = LogLevelColor(mjLOG_WARNING);
  ctx.error_col = LogLevelColor(mjLOG_ERROR);
  ctx.selected_bg = ImGui::GetColorU32(ImGuiCol_TextSelectedBg);
  ctx.row_bg_even = ImGui::GetColorU32(ImGuiCol_TableRowBg);
  ctx.row_bg_odd = ImGui::GetColorU32(ImGuiCol_TableRowBgAlt);
  ctx.cell_pad_y = ImGui::GetStyle().CellPadding.y;
  ctx.win_pos = ImGui::GetWindowPos();
  ctx.win_size = ImGui::GetWindowSize();
  ctx.mouse_pos = ImGui::GetMousePos();
  const float sb_w = scroll_max_y > 0.0f ? ImGui::GetStyle().ScrollbarSize : 0.0f;
  const float sb_h = ImGui::GetScrollMaxX() > 0.0f ? ImGui::GetStyle().ScrollbarSize : 0.0f;
  const bool mouse_in_content =
      ctx.mouse_pos.x >= ctx.win_pos.x && ctx.mouse_pos.x < ctx.win_pos.x + ctx.win_size.x - sb_w &&
      ctx.mouse_pos.y >= ctx.win_pos.y && ctx.mouse_pos.y < ctx.win_pos.y + ctx.win_size.y - sb_h;
  ctx.left_clicked_in_content = !ImGui::IsPopupOpen("##ConsoleContext") &&
                                ImGui::IsWindowHovered(ImGuiHoveredFlags_None) &&
                                mouse_in_content && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
  ctx.wrap_lines = wrap_lines;
  ctx.do_scroll_bottom = do_scroll_bottom;
  ctx.bottom_vis_row = num_visible - 1;
  return ctx;
}

// Per-frame outputs accumulated while drawing visible log rows.
struct RowDrawResult {
  detail::ScrollState::VisibleRange visible;
  std::optional<int64_t> applied_scroll_to_line;
  bool did_scroll_bottom = false;
  bool row_clicked = false;
  float actual_wrap_width = 0.0f;
};

void DrawRow(const detail::RenderRow& row, const RowContext& ctx,
             std::optional<int64_t>& scroll_to_line, detail::SelectionState& sel,
             RowDrawResult& out) {
  ImGui::TableNextRow();
  if (ctx.wrap_lines) {
    // Explicit parity striping so top clipping spacers never flip row backgrounds.
    ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0,
                           (row.vis_row & 1) ? ctx.row_bg_odd : ctx.row_bg_even);
  }
  if (row.is_selected) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ctx.selected_bg);

  // Line number column.
  ImGui::TableNextColumn();
  char line_label[48];
  std::snprintf(line_label, sizeof(line_label), "%" PRId64 "##ConsoleLine", row.abs_line + 1);
  {
    ScopedStyle num_style;
    num_style.Color(ImGuiCol_Text, row.is_selected ? ctx.text_col : ctx.line_num_col);
    if (row.is_selected) num_style.Color(ImGuiCol_Header, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::Selectable(line_label, row.is_selected);
  }
  const ImVec2 col0_min = ImGui::GetItemRectMin();
  const ImVec2 col0_max = ImGui::GetItemRectMax();
  const bool col0_activated = ImGui::IsItemActivated();
  const bool col0_hovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem |
                                                 ImGuiHoveredFlags_RectOnly);
  const bool col0_visible = ImGui::IsItemVisible();
  if (row.is_truncated && !sel.Dragging() && ImGui::IsItemHovered()) {
    ImGui::SetTooltip("%s", kTruncatedTooltip);
  }

  // Log text column.
  ImGui::TableNextColumn();
  if (ctx.wrap_lines) {
    if (out.actual_wrap_width <= 0.0f) out.actual_wrap_width = ImGui::GetContentRegionAvail().x;
    ImGui::PushTextWrapPos(0.0f);
  }
  {
    ScopedStyle text_style;
    if (row.level >= mjLOG_ERROR) {
      text_style.Color(ImGuiCol_Text, ctx.error_col);
    } else if (row.level == mjLOG_WARNING) {
      text_style.Color(ImGuiCol_Text, ctx.warning_col);
    } else if (row.level <= mjLOG_DEBUG) {
      text_style.Color(ImGuiCol_Text, ctx.debug_col);
    }
    ImGui::TextUnformatted(row.text.data(), row.text.data() + row.text.size());
  }
  if (ctx.wrap_lines) ImGui::PopTextWrapPos();
  const ImVec2 col1_min = ImGui::GetItemRectMin();
  const ImVec2 col1_max = ImGui::GetItemRectMax();
  const bool col1_visible = ImGui::IsItemVisible();
  if (row.is_truncated && !sel.Dragging() && ImGui::IsItemHovered()) {
    ImGui::SetTooltip("%s", kTruncatedTooltip);
  }

  // Selection click and drag across the full row band.
  const bool mouse_in_row_y =
      ctx.mouse_pos.y >= std::min(col0_min.y, col1_min.y) - ctx.cell_pad_y &&
      ctx.mouse_pos.y < std::max(col0_max.y, col1_max.y) + ctx.cell_pad_y;
  if (col0_activated || (ctx.left_clicked_in_content && !out.row_clicked && mouse_in_row_y)) {
    out.row_clicked = true;
    sel.OnClick(row.abs_line, ImGui::GetIO().KeyShift);
  } else if (sel.Dragging() && ImGui::IsMouseDown(ImGuiMouseButton_Left) &&
             (col0_hovered || mouse_in_row_y)) {
    sel.ExtendDrag(row.abs_line);
  }

  if (ctx.do_scroll_bottom && row.vis_row == ctx.bottom_vis_row) {
    ImGui::SetScrollHereY(1.0f);
    out.did_scroll_bottom = true;
  }
  if (scroll_to_line.has_value() && row.abs_line == *scroll_to_line) {
    ImGui::SetScrollHereY(0.0f);
    out.applied_scroll_to_line = row.abs_line;
    scroll_to_line.reset();
  }
  if (col0_visible || col1_visible) {
    out.visible.first_abs = std::min(out.visible.first_abs, row.abs_line);
    out.visible.end_abs = std::max(out.visible.end_abs, row.abs_line + 1);
    out.visible.first_vis = std::min(out.visible.first_vis, row.vis_row);
    out.visible.end_vis = std::max(out.visible.end_vis, row.vis_row + 1);
  }
}

void DrawLogTable(SharedLog log, detail::UiState& ui,
                  std::optional<std::string>& copy_to_clipboard) {
  // Non-movable child so BeginTable inherits NoMove via public API and drag
  // selection never drags a floating Console window.
  const ImGuiWindowFlags host_flags =
      ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
  if (!ImGui::BeginChild("##ConsoleLogRegion", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None,
                         host_flags)) {
    ImGui::EndChild();
    return;
  }

  ImGuiTableFlags table_flags =
      ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY;
  if (!ui.wrap_lines) table_flags |= ImGuiTableFlags_ScrollX;
  if (!ImGui::BeginTable("##ConsoleTable", 2, table_flags, ImVec2(0.0f, 0.0f))) {
    ImGui::EndChild();
    return;
  }
  if (ui.wrap_lines && ImGui::GetScrollX() != 0.0f) ImGui::SetScrollX(0.0f);

  // Context menu (drawn in the default UI font before switching to monospace).
  DrawContextMenu(log, ui, copy_to_clipboard);

  const float scroll_y = ImGui::GetScrollY();
  const float scroll_max_y = ImGui::GetScrollMaxY();
  const int num_visible = VisibleCount(ui);
  if (num_visible > 0) {
    UpdateAutoScroll(ui.scroll, scroll_y, scroll_max_y,
                     ImGui::IsWindowHovered(ImGuiHoveredFlags_RootAndChildWindows),
                     ImGui::GetIO().MouseWheel);
  } else {
    ui.scroll.last_scroll_y = 0.0f;
  }

  const int scroll_target_vis = ResolveScrollTarget(ui);
  const bool do_scroll_bottom =
      ui.scroll.auto_scroll && !ui.scroll.scroll_to_line.has_value() && num_visible > 0;
  RowContext ctx = MakeRowContext(ui.wrap_lines, do_scroll_bottom, num_visible, scroll_max_y);

  RowDrawResult result;
  result.visible =
      detail::ScrollState::VisibleRange{ui.log_end_abs, ui.log_first_abs, num_visible, 0};

  // Render visible rows in monospace font completely outside mutex.
  {
    ScopedStyle mono_style;
    mono_style.Font(ScopedFont::kMono);

    const int digits =
        ui.log_end_abs > 0 ? std::max(3, static_cast<int>(std::log10(ui.log_end_abs)) + 1) : 3;
    const float char_width = ImGui::CalcTextSize("0").x;
    const float line_h = ImGui::GetTextLineHeight();
    const float col0_w = (digits + 1) * char_width;

    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, col0_w);
    ImGui::TableSetupColumn(
        "Log", ui.wrap_lines ? ImGuiTableColumnFlags_WidthStretch : ImGuiTableColumnFlags_None);
    ImGui::TableSetupScrollFreeze(ui.wrap_lines ? 0 : 1, 0);

    if (num_visible > 0 && ui.wrap_lines) {
      const float table_avail_x = ImGui::GetContentRegionAvail().x;
      const detail::WrapMetrics metrics{
          ui.wrap_cache.ResolveWrapWidth(table_avail_x, col0_w, ImGui::GetStyle().CellPadding.x,
                                         char_width),
          line_h,
          ctx.cell_pad_y,
          char_width,
          std::abs(ImGui::CalcTextSize("W").x - ImGui::CalcTextSize("i").x) < 0.01f,
      };
      UpdateWrapHeightCache(log, ui, metrics);

      const int cached = ui.wrap_cache.CachedCount();
      if (cached > 0) {
        ctx.bottom_vis_row = cached - 1;
        const detail::WrapHeightCache::Slice slice =
            ui.wrap_cache.ComputeSlice(scroll_y, std::max(line_h, ImGui::GetWindowHeight()),
                                       scroll_target_vis, do_scroll_bottom);
        SnapshotRenderRows(log, ui, slice.start_vis, slice.end_vis);
        if (slice.top_spacer > 0.0f) {
          ImGui::TableNextRow(ImGuiTableRowFlags_None, slice.top_spacer);
          ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, 0);
        }
        for (const detail::RenderRow& row : ui.render_rows) {
          DrawRow(row, ctx, ui.scroll.scroll_to_line, ui.selection, result);
        }
        if (slice.bottom_spacer > 0.0f) {
          ImGui::TableNextRow(ImGuiTableRowFlags_None, slice.bottom_spacer);
          ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, 0);
        }
        if (result.actual_wrap_width > 0.0f) {
          ui.wrap_cache.RecordMeasuredWidth(result.actual_wrap_width, table_avail_x, col0_w);
        }
      }
    } else if (num_visible > 0) {
      if (!ui.wrap_cache.Empty()) ui.wrap_cache.Clear();
      ImGuiListClipper clipper;
      clipper.Begin(num_visible);
      if (do_scroll_bottom) clipper.IncludeItemByIndex(num_visible - 1);
      if (scroll_target_vis >= 0) clipper.IncludeItemByIndex(scroll_target_vis);
      while (clipper.Step()) {
        SnapshotRenderRows(log, ui, clipper.DisplayStart, clipper.DisplayEnd);
        for (const detail::RenderRow& row : ui.render_rows) {
          DrawRow(row, ctx, ui.scroll.scroll_to_line, ui.selection, result);
        }
      }
    } else if (!ui.wrap_cache.Empty()) {
      ui.wrap_cache.Clear();
    }

    if (result.visible.first_abs < result.visible.end_abs) {
      ui.scroll.visible = result.visible;
    } else if (num_visible == 0) {
      ui.scroll.visible =
          detail::ScrollState::VisibleRange{ui.log_first_abs, ui.log_first_abs, 0, 0};
    }

    // Auto-scroll and extend selection while dragging past the top or bottom edge.
    if (ui.selection.Dragging() && ui.selection.GetRange().has_value() && num_visible > 0 &&
        ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
      if (ctx.mouse_pos.y < ctx.win_pos.y + kDragScrollEdgePx) {
        ImGui::SetScrollY(std::max(0.0f, ImGui::GetScrollY() - kDragScrollStepPx));
        ui.scroll.auto_scroll = false;
        ui.selection.ExtendDrag(VisibleRowToAbsLine(
            ui, std::clamp(ui.scroll.visible.first_vis - 1, 0, num_visible - 1)));
      } else if (ctx.mouse_pos.y > ctx.win_pos.y + ctx.win_size.y - kDragScrollEdgePx) {
        ImGui::SetScrollY(
            std::min(ImGui::GetScrollMaxY(), ImGui::GetScrollY() + kDragScrollStepPx));
        ui.selection.ExtendDrag(
            VisibleRowToAbsLine(ui, std::clamp(ui.scroll.visible.end_vis, 0, num_visible - 1)));
      }
    }
  }

  // Keep saved scroll and visible anchor consistent with programmatic scrolls.
  if (result.applied_scroll_to_line.has_value()) {
    ui.scroll.last_scroll_y = scroll_max_y;
    ui.scroll.visible.first_abs = *result.applied_scroll_to_line;
    ui.scroll.visible.end_abs =
        std::max(ui.scroll.visible.end_abs, *result.applied_scroll_to_line + 1);
  } else if (result.did_scroll_bottom) {
    ui.scroll.last_scroll_y = std::max(scroll_y, scroll_max_y);
  }

  ImGui::EndTable();
  ImGui::EndChild();
}

}  // namespace

// --- Console public API ---

Console& Console::Get() {
  static auto* console = new Console();
  return *console;
}

void Console::Init() {
  static std::once_flag once;
  std::call_once(once, [] { prev_log_handler = mju_setLogHandler(&LogHandler); });
}

size_t Console::LineBytes(std::string_view text) { return sizeof(detail::Line) + text.size(); }

Console::Console(size_t max_bytes) : log_(max_bytes) {}

void Console::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  log_.Clear();
}

void Console::Log(mjtLogLevel level, std::string_view message) {
  Add(level, message);
  WriteToLogSinks(level, message);
}

void Console::Add(mjtLogLevel level, std::string_view message, std::string_view body) {
  std::lock_guard<std::mutex> lock(mutex_);
  log_.Add(level, message, body);
}

ConsoleCounts Console::GetCounts() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return log_.Counts();
}

std::vector<std::string> Console::GetLines() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> result;
  result.reserve(log_.Lines().size());
  for (const detail::Line& line : log_.Lines()) result.push_back(line.text);
  return result;
}

void Console::WindowGui() {
  SharedLog log{mutex_, log_};
  std::optional<std::string> copy_to_clipboard;
  const float content_top_y = ImGui::GetCursorScreenPos().y;

  SyncUiWithLog(log, ui_);
  if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) ui_.selection.FinishDrag();

  bool filter_input_active = false;
  DrawToolbar(log, ui_, copy_to_clipboard, filter_input_active);
  if (!filter_input_active) HandleShortcuts(log, ui_, copy_to_clipboard);
  DrawLogTable(log, ui_, copy_to_clipboard);

  // Clicking empty space in the Console content area clears the selection.
  if (!ui_.selection.Dragging() && ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
      ImGui::GetMousePos().y >= content_top_y &&
      ImGui::IsWindowHovered(ImGuiHoveredFlags_RootAndChildWindows |
                             ImGuiHoveredFlags_NoPopupHierarchy) &&
      !ImGui::IsAnyItemHovered() && !ImGui::IsAnyItemActive() &&
      !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId)) {
    ui_.selection.Clear();
  }

  if (copy_to_clipboard.has_value()) MaybeSaveToClipboard(*copy_to_clipboard);
}

void Console::StatusGui(bool* show_console) {
  const ConsoleCounts counts = GetCounts();
  const int64_t info_count =
      std::max<int64_t>(0, counts.messages - counts.warnings - counts.errors);
  char err_num[32];
  char warn_num[32];
  char info_part[48];
  std::snprintf(err_num, sizeof(err_num), " %" PRId64 "  ", counts.errors);
  std::snprintf(warn_num, sizeof(warn_num), " %" PRId64 "  ", counts.warnings);
  std::snprintf(info_part, sizeof(info_part), "%s %" PRId64, ICON_FA_INFO_CIRCLE, info_count);

  const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
  const ImU32 err_col =
      counts.errors > 0 ? ImGui::GetColorU32(LogLevelColor(mjLOG_ERROR)) : text_col;
  const ImU32 warn_col =
      counts.warnings > 0 ? ImGui::GetColorU32(LogLevelColor(mjLOG_WARNING)) : text_col;

  // One colored text span inside the status bar summary button.
  struct Segment {
    const char* text;
    ImU32 color;
    float width = 0.0f;
  };
  Segment segments[] = {
      {ICON_FA_TIMES_CIRCLE, err_col},
      {err_num, text_col},
      {ICON_FA_EXCLAMATION_TRIANGLE, warn_col},
      {warn_num, text_col},
      {info_part, text_col},
  };
  float total_w = 0.0f;
  for (Segment& seg : segments) {
    seg.width = ImGui::CalcTextSize(seg.text).x;
    total_w += seg.width;
  }

  const ImGuiStyle& style = ImGui::GetStyle();
  const ImVec2 btn_size(total_w + style.FramePadding.x * 2.0f,
                        ImGui::GetTextLineHeight() + style.FramePadding.y * 2.0f);

  // The status bar owns the frame padding (see BeginStatusBarWindow).
  const bool is_open = show_console && *show_console;
  if (ImGui::Button("###ConsoleStatus", btn_size) && show_console) *show_console = !*show_console;

  if (ImGui::IsItemVisible()) {
    const ImVec2 rect_min = ImGui::GetItemRectMin();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    float x = rect_min.x + style.FramePadding.x;
    const float y = rect_min.y + style.FramePadding.y;
    for (const Segment& seg : segments) {
      dl->AddText(ImVec2(x, y), seg.color, seg.text);
      x += seg.width;
    }
  }

  ImGui::SetItemTooltip("%s\n(%" PRId64 " %s, %" PRId64 " %s, %" PRId64 " info)",
                        is_open ? "Minimize Console to Status Bar" : "Open Console", counts.errors,
                        counts.errors == 1 ? "error" : "errors", counts.warnings,
                        counts.warnings == 1 ? "warning" : "warnings", info_count);
}

}  // namespace mujoco::studio
