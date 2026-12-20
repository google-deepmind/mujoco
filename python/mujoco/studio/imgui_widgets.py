# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Reusable Dear ImGui helpers for MuJoCo Studio Python plugins.

Keep this module limited to generic widgets and layout helpers that depend only
on Dear ImGui (and the Python standard library). Helpers here are kept in Python
for fast iteration and may graduate to the shared C++ ``imgui_widgets`` library
(exposed via ``mujoco.studio.ux``) once they settle or are needed from C++.
"""

from collections.abc import Iterator, Sequence
import contextlib
import dataclasses

from mujoco.studio.dear_imgui import dear_imgui as imgui


@contextlib.contextmanager
def card_child(
    label_id: str,
    size: imgui.Vec2,
    *,
    auto_resize_y: bool = False,
    rounding: float = 5.0,
) -> Iterator[bool]:
  """Opens a bordered, non-scrolling child card with standard padding."""
  child_flags = int(imgui.ChildFlags.Borders)
  if auto_resize_y:
    child_flags |= int(imgui.ChildFlags.AutoResizeY) | int(
        imgui.ChildFlags.AlwaysUseWindowPadding
    )
  win_flags = int(imgui.WindowFlags.NoScrollbar) | int(
      imgui.WindowFlags.NoScrollWithMouse
  )
  imgui.PushStyleVar(imgui.StyleVar.ChildRounding, rounding)
  imgui.PushStyleVar(imgui.StyleVar.WindowPadding, imgui.Vec2(8.0, 6.0))
  try:
    yield bool(imgui.BeginChild(label_id, size, child_flags, win_flags))
  finally:
    imgui.EndChild()
    imgui.PopStyleVar(2)


_SPLITTER_BAR_INSET = 2.0


@dataclasses.dataclass(frozen=True)
class SplitterSegment:
  """One hit-tested, drawn segment of a resize splitter in screen coords."""

  id: str
  x: float
  y: float
  width: float
  height: float


@dataclasses.dataclass(frozen=True)
class DragAnchor:
  """Starting pointer coordinate and pane value for a splitter drag."""

  start_pos: float
  start_value: float


@dataclasses.dataclass(frozen=True)
class SplitterResult:
  """Updated pane size, drag anchor, and interaction state from a splitter."""

  value: float
  anchor: DragAnchor | None
  hovered: bool
  active: bool


def _draw_splitter_bar(
    dl: imgui.DrawList,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    *,
    vertical: bool,
    hovered: bool,
    active: bool,
) -> None:
  """Draws a centered rounded splitter bar without ImGui's AddLine +0.5 bias."""
  col = imgui.GetColorU32(
      imgui.Col.SeparatorActive
      if active
      else (imgui.Col.SeparatorHovered if hovered else imgui.Col.Border)
  )
  # 2 px at rest sits between ImGui's 1 px Separator and 3 px SeparatorText.
  thick = 3.0 if (hovered or active) else 2.0
  half = thick * 0.5
  if vertical:
    cx = (x0 + x1) * 0.5
    dl.AddRectFilled(
        imgui.Vec2(cx - half, y0), imgui.Vec2(cx + half, y1), col, half
    )
  else:
    cy = (y0 + y1) * 0.5
    dl.AddRectFilled(
        imgui.Vec2(x0, cy - half), imgui.Vec2(x1, cy + half), col, half
    )


def drag_splitter(
    segments: Sequence[SplitterSegment],
    *,
    vertical: bool,
    value: float,
    min_val: float,
    max_val: float,
    anchor: DragAnchor | None,
    can_start: bool = True,
    check_hover_rect: bool = True,
    invert: bool = False,
    tooltip: str = '',
) -> SplitterResult:
  """Runs a one- or multi-segment resize splitter and draws its bars.

  Args:
    segments: Coupled hit-test rectangles drawn and dragged as one splitter.
    vertical: True for a left/right resize bar, False for up/down.
    value: Current pane size along the dragged axis.
    min_val: Lower clamp for the returned value.
    max_val: Upper clamp for the returned value.
    anchor: Drag state returned from the previous frame, or None when idle.
    can_start: Set False while another drag owns the pointer.
    check_hover_rect: Also require the pointer to be inside the segment rect,
      guarding against overlapping ImGui items reporting hover; set False when
      the splitter sits alone (for example, a drawer's top edge).
    invert: Set True when dragging left or up should increase ``value`` (for
      example, a bottom-docked drawer).
    tooltip: Optional tooltip shown while any segment is hovered.

  Returns:
    A SplitterResult with the clamped value, updated anchor, and hover/active
    flags for the combined segments.
  """
  hovered = False
  active = False
  visible_segments: list[SplitterSegment] = []
  mouse = imgui.GetMousePos()
  axis_pos = float(mouse.x if vertical else mouse.y)

  # Hit-test each splitter segment and record the drag anchor on press.
  for seg in segments:
    if seg.width <= 0.0 or seg.height <= 0.0:
      continue
    imgui.SetCursorScreenPos(imgui.Vec2(seg.x, seg.y))
    imgui.InvisibleButton(seg.id, imgui.Vec2(seg.width, seg.height))
    if imgui.IsItemVisible():
      visible_segments.append(seg)
    in_rect = not check_hover_rect or imgui.IsMouseHoveringRect(
        imgui.GetItemRectMin(), imgui.GetItemRectMax()
    )
    if imgui.IsItemHovered() and in_rect:
      hovered = True
    if imgui.IsItemActive():
      active = True
    if can_start and imgui.IsItemActivated() and in_rect:
      anchor = DragAnchor(axis_pos, value)
    if tooltip and in_rect:
      imgui.SetItemTooltip(tooltip)

  # Update the clamped value while dragging and show the resize cursor.
  if active and anchor is not None:
    delta = (
        anchor.start_pos - axis_pos if invert else axis_pos - anchor.start_pos
    )
    value = min(max_val, max(min_val, anchor.start_value + delta))
  elif not active:
    anchor = None
  dragging = anchor is not None
  if hovered or dragging:
    imgui.SetMouseCursor(
        imgui.MouseCursor.ResizeEW if vertical else imgui.MouseCursor.ResizeNS
    )

  # Inset the ends of each visible bar without shrinking its hit target.
  dl = imgui.GetWindowDrawList()
  inset = _SPLITTER_BAR_INSET
  dx, dy = (0.0, inset) if vertical else (inset, 0.0)
  for seg in visible_segments:
    if (seg.height if vertical else seg.width) > 2.0 * inset:
      _draw_splitter_bar(
          dl,
          seg.x + dx,
          seg.y + dy,
          seg.x + seg.width - dx,
          seg.y + seg.height - dy,
          vertical=vertical,
          hovered=hovered,
          active=dragging,
      )
  return SplitterResult(value, anchor, hovered, dragging)


def close_icon_button(
    label_id: str,
    size: float,
    *,
    rest_bg: imgui.Vec4 | None = None,
    hover_bg: imgui.Vec4 | None = None,
    rest_icon: imgui.Vec4 | None = None,
    hover_icon: imgui.Vec4 | None = None,
) -> bool:
  """Draws a compact icon button with a centered cross matching ImGui's 'x'."""
  if size <= 0.0:
    return False
  pos = imgui.GetCursorScreenPos()
  clicked = bool(imgui.InvisibleButton(label_id, imgui.Vec2(size, size)))
  if not imgui.IsItemVisible():
    return clicked
  hovered = bool(imgui.IsItemHovered())
  active = bool(imgui.IsItemActive())
  dl = imgui.GetWindowDrawList()

  # A pressed button keeps its hover colors even when dragged outside.
  if active or hovered:
    default_bg = imgui.Col.ButtonActive if active else imgui.Col.ButtonHovered
    bg = hover_bg if hover_bg is not None else default_bg
    icon = hover_icon if hover_icon is not None else imgui.Col.Text
  else:
    bg = rest_bg
    icon = rest_icon if rest_icon is not None else imgui.Col.TextDisabled

  # Center the cross on the same square as the optional background.
  if bg is not None:
    dl.AddRectFilled(
        pos, imgui.Vec2(pos.x + size, pos.y + size), imgui.GetColorU32(bg), 4.0
    )
  icon_col = imgui.GetColorU32(icon)
  cx = pos.x + size * 0.5
  cy = pos.y + size * 0.5
  r = max(3.0, size * 0.22)
  dl.AddLine(
      imgui.Vec2(cx - r, cy - r), imgui.Vec2(cx + r, cy + r), icon_col, 1.6
  )
  dl.AddLine(
      imgui.Vec2(cx + r, cy - r), imgui.Vec2(cx - r, cy + r), icon_col, 1.6
  )
  return clicked


def draw_multiline_hint(text: str, hint: str) -> None:
  """Draws muted placeholder text in an empty, inactive InputTextMultiline.

  Draws onto the enclosing window's draw list after ``InputTextMultiline``
  returns. Callers must ensure that window has already emitted vertices into its
  own draw list (for example, a preceding heading) and has no overlapping prior
  child, so Dear ImGui keeps the input's background on the parent draw list
  instead of painting it over the hint in a separate child draw list.

  Args:
    text: Current contents of the multiline text input.
    hint: Placeholder text to render when ``text`` is empty.
  """
  if text or not hint or imgui.IsItemActive() or not imgui.IsItemVisible():
    return
  rmin = imgui.GetItemRectMin()
  rmax = imgui.GetItemRectMax()
  pad_x = float(imgui.GetStyle().FramePadding.x)
  pad_y = max(3.0, (imgui.GetFrameHeight() - imgui.GetTextLineHeight()) * 0.5)
  dl = imgui.GetWindowDrawList()
  imgui.PushClipRect(rmin, rmax, True)
  dl.AddText(
      imgui.Vec2(rmin.x + pad_x, rmin.y + pad_y),
      imgui.GetColorU32(imgui.Col.TextDisabled),
      hint,
  )
  imgui.PopClipRect()
