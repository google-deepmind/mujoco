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
r"""Studio plugin for capturing and annotating screenshots for debugging.

Prompt Composer captures a scene (F8) or the whole window (Shift+F8). Add
notes to the sequence, to individual frames, or to pixels using pins and
freehand paths. Pixel notes are numbered across the whole sequence and keep
their numbers when other notes or frames are deleted, so that one note can
refer to another. Copy Prompt saves PNGs (both annotated and original for
marked frames) on the viewer's machine and copies their paths, coordinates,
and notes to the clipboard.

Run with the Studio viewer::

  python -m mujoco.studio.viewer \
      --gfx=web \
      --model=model/humanoid/humanoid.xml \
      --plugins=python/mujoco/studio/prompt_composer_plugin.py
"""

import collections
from collections.abc import Callable, Sequence
import dataclasses
import datetime
import logging
import math
import os
import tempfile
import threading
import time
from typing import Any

import mujoco
from mujoco.studio import imgui_widgets
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import prompt_composer
from mujoco.studio import ux
import numpy as np

from mujoco.studio.dear_imgui import dear_imgui as imgui

logger = logging.getLogger(__name__)

_MODAL_POPUP_ID = '###PromptComposerModal'
_HELP_WINDOW_TITLE = 'Prompt Composer Help'
_REFUSAL_MESSAGES: dict[plugin.ScreenshotErrorCode, str] = {
    plugin.ScreenshotErrorCode.UNSUPPORTED: (
        'Unable to capture: this viewer does not support screenshots.'
    ),
    plugin.ScreenshotErrorCode.CLOSED: (
        'Unable to capture: the viewer is closed.'
    ),
    plugin.ScreenshotErrorCode.NO_CONTROLLER: (
        'Unable to capture: take control of the viewer first.'
    ),
    plugin.ScreenshotErrorCode.CONTROLLER_CHANGED: (
        'Unable to capture: viewer control changed. Try again.'
    ),
    plugin.ScreenshotErrorCode.QUEUE_FULL: (
        'Unable to capture: queue is full. Try again after pending captures'
        ' finish.'
    ),
}
_HELP_INTRO = (
    'Capture frames, mark what to change, and copy a prompt with image paths'
    ' and notes for your agent.'
)
_HELP_STEPS: tuple[str, ...] = (
    (
        'Capture: click Capture Scene (F8) or Capture with UI (Shift+F8).'
        ' Both shortcuts work while the editor is open. FYI: each capture grabs'
        ' the next rendered frame after the request, so pause first if you need'
        ' to capture an exact moment in time.'
    ),
    'Open: click Annotate Sequence after queuing one or more frames.',
    (
        'Mark: pick Pin (click, then drag away to point like an arrow) or'
        ' Draw path (click and drag to sketch).'
    ),
    (
        'Crop and note: drag inward from the checkered border to crop (click'
        ' the border to reset), then add sequence, frame, or pixel notes.'
    ),
    (
        'Export: click Copy Prompt and paste into your agent. Marked frames'
        ' save both the annotated and original PNG.'
    ),
)
_HELP_IDEA_GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    (
        'Assets & scenes',
        (
            (
                'Single-asset edits: label parts to change geometry,'
                ' materials, or proportions.'
            ),
            (
                'Multiple angles: orbit the camera and mark the same object'
                ' from each viewpoint.'
            ),
            (
                'Insert an asset: paste an asset path or URI in a note to'
                ' add it at the marked spot.'
            ),
        ),
    ),
    (
        'Motion & physics',
        (
            (
                'Trajectory replay: capture while replaying or scrubbing to'
                ' flag bad motion, clipping, or drift.'
            ),
            (
                'Physics overlays: turn on contacts, joint axes, or collision'
                ' geoms before capturing to explain contact bugs.'
            ),
        ),
    ),
    (
        'Marking & export',
        (
            (
                'Arrows and sketches: drag Pin markers to point at tight'
                ' spots; use Draw path to circle things to remove, sketch a'
                ' shape to model, or trace a path.'
            ),
            (
                'Exact colors: set a note swatch and refer to "this color" in'
                ' your note; its RGBA value is sent in the prompt.'
            ),
            (
                'Note references: write "same color as note 2" to refer to'
                ' another note on any frame; notes keep their numbers when you'
                ' delete others.'
            ),
            'UI screenshots: use Capture with UI for panel layout bugs.',
        ),
    ),
)
_CAPTURE_SHORTCUT = int(imgui.Key.F8)
_CAPTURE_SHORTCUT_LABEL = 'F8'
_CAPTURE_UI_SHORTCUT = int(imgui.Key.F8) | int(imgui.Key.Shift)
_CAPTURE_UI_SHORTCUT_LABEL = 'Shift+F8'
_COPY_BUTTON_LABEL = 'Copy Prompt'
# Delay showing a "Capturing..." label past NN/g's 1 s threshold so fast
# captures never flicker or get baked into UI screenshots.
_SHOW_CAPTURING_DELAY_SEC = 1.0
_CAPTURE_PULSE_SEC = 0.35
_MAX_PREVIEW_DIM = 1440
_MAX_THUMB_DIM = 320
_CHECKER_TILE_SIZE = 256
_CHECKER_CELL_SIZE = 16
_CROP_EDGE_GRAB_PX = 6.0
_PATH_MIN_DISPLAY_THICK = 2.5
_PATH_MIN_STEP_PX = 2.0
_MAX_CACHED_PREVIEWS = 8

_Point = prompt_composer.Point
_Rgb = prompt_composer.Rgb
_Crop = prompt_composer.Crop
_IconDrawFn = Callable[[imgui.DrawList, float, float, float, int, int], None]


def _rgb_to_vec4(rgb: _Rgb, alpha: float = 1.0) -> imgui.Vec4:
  return imgui.Vec4(rgb[0] / 255.0, rgb[1] / 255.0, rgb[2] / 255.0, alpha)


def _log_level_color(level: mujoco.mjtLogLevel) -> imgui.Vec4:
  """Returns Studio's theme-adapted RGBA color for a log severity level."""
  return imgui.Vec4(*ux.log_level_color(int(level)))


def _accent_text_vec4(accent: imgui.Vec4) -> imgui.Vec4:
  rgb = (
      min(255, max(0, int(round(accent.x * 255.0)))),
      min(255, max(0, int(round(accent.y * 255.0)))),
      min(255, max(0, int(round(accent.z * 255.0)))),
  )
  return _rgb_to_vec4(prompt_composer.contrast_text_rgb(rgb))


def _make_checker_rgba(dark: bool) -> bytes:
  """Returns a tileable RGBA8 checkerboard texture for the canvas backdrop."""
  coords = np.arange(_CHECKER_TILE_SIZE) // _CHECKER_CELL_SIZE
  parity = (coords[:, None] + coords[None, :]) & 1
  rgba = np.empty((_CHECKER_TILE_SIZE, _CHECKER_TILE_SIZE, 4), dtype=np.uint8)
  rgba[parity == 0, :3] = (44, 48, 55) if dark else (238, 240, 244)
  rgba[parity == 1, :3] = (28, 31, 36) if dark else (212, 216, 222)
  rgba[..., 3] = 255
  return rgba.tobytes()


def _draw_icon_pin(
    dl: imgui.DrawList, cx: float, cy: float, s: float, fg: int, bg: int
) -> None:
  """Draws a numberless teardrop pin marker icon pointing downward."""
  del bg
  r = s * 0.46
  head_y = cy - s * 0.28
  tip_y = cy + s * 0.80
  dist = tip_y - head_y
  sin_a = r / dist
  cos_a = math.sqrt(max(0.0, 1.0 - sin_a * sin_a))
  tan_y = head_y + r * sin_a
  dl.AddTriangleFilled(
      imgui.Vec2(cx, tip_y),
      imgui.Vec2(cx - r * cos_a, tan_y),
      imgui.Vec2(cx + r * cos_a, tan_y),
      fg,
  )
  dl.AddCircleFilled(imgui.Vec2(cx, head_y), r, fg, 24)


def _draw_icon_pencil(
    dl: imgui.DrawList, cx: float, cy: float, s: float, fg: int, bg: int
) -> None:
  """Draws a diagonal pencil icon pointing down-left."""
  del bg
  inv_s2 = math.sqrt(0.5)
  w = 0.27

  def _pt(along: float, across: float) -> imgui.Vec2:
    return imgui.Vec2(
        cx + (along + across) * inv_s2 * s,
        cy + (-along + across) * inv_s2 * s,
    )

  # Clockwise in screen space (+y down) for crisp anti-aliased convex fills.
  dl.AddConvexPolyFilled(
      [
          _pt(-0.96, 0.0),
          _pt(-0.42, -w),
          _pt(0.40, -w),
          _pt(0.40, w),
          _pt(-0.42, w),
      ],
      fg,
  )
  dl.AddConvexPolyFilled(
      [_pt(0.54, -w), _pt(0.88, -w), _pt(0.88, w), _pt(0.54, w)],
      fg,
  )


# Toolbar radio: (value, icon, tooltip) for each segment, in display order.
_MARKER_STYLE_ITEMS: tuple[
    tuple[prompt_composer.MarkerStyle, _IconDrawFn, str], ...
] = (
    (prompt_composer.MarkerStyle.PIN, _draw_icon_pin, 'Pin marker'),
    (prompt_composer.MarkerStyle.PATH, _draw_icon_pencil, 'Draw path'),
)


def _icon_radio(
    radio_id: str,
    segments: Sequence[ux.RadioSegment],
    selected: int,
    size: imgui.Vec2,
    icons: Sequence[_IconDrawFn],
) -> int:
  """Draws a segmented radio of ``icons`` and returns the selected index."""

  def draw_icon(
      index: int, rect_min: _Point, rect_max: _Point, fg: int, bg: int
  ) -> None:
    icons[index](
        imgui.GetWindowDrawList(),
        (rect_min[0] + rect_max[0]) * 0.5,
        (rect_min[1] + rect_max[1]) * 0.5,
        min(rect_max[0] - rect_min[0], rect_max[1] - rect_min[1]) * 0.33,
        fg,
        bg,
    )

  _, new_selected = ux.segmented_icon_radio(
      radio_id, segments, selected, (float(size.x), float(size.y)), draw_icon
  )
  return new_selected


def _draw_inline_badge(number: int, color: _Rgb, size: float) -> None:
  """Draws a small solid numbered circle inline to match the canvas marker."""
  pos = imgui.GetCursorScreenPos()
  imgui.Dummy(imgui.Vec2(size, size))
  dl = imgui.GetWindowDrawList()
  cx = pos.x + size * 0.5
  cy = pos.y + size * 0.5
  dl.AddCircleFilled(
      imgui.Vec2(cx, cy), size * 0.5, imgui.GetColorU32(_rgb_to_vec4(color)), 24
  )
  label = str(number)
  ts = imgui.CalcTextSize(label)
  text_col = imgui.GetColorU32(
      _rgb_to_vec4(prompt_composer.contrast_text_rgb(color))
  )
  dl.AddText(imgui.Vec2(cx - ts.x * 0.5, cy - ts.y * 0.5), text_col, label)


@dataclasses.dataclass
class _CropDrag:
  """Active interactive crop-edge drag on the image canvas."""

  frame_uid: int
  edges: tuple[str, ...]
  origin_crop: _Crop | None
  start_pos: _Point
  started_in_checkered: bool
  moved: bool = False


@dataclasses.dataclass(frozen=True)
class _ImageRect:
  """Screen-space placement of an image alongside its pixel dimensions."""

  pos: imgui.Vec2
  img_w: int
  img_h: int
  scale: float  # Screen pixels per image pixel, the same on both axes.


def _hit_test_crop_edges(
    mouse: imgui.Vec2, rect: _ImageRect, crop: _Crop | None
) -> tuple[str, ...]:
  """Returns crop edge names targeted by screen-space point ``mouse``."""
  mx, my = float(mouse.x), float(mouse.y)
  img_x, img_y = float(rect.pos.x), float(rect.pos.y)
  img_w, img_h, scale = rect.img_w, rect.img_h, rect.scale
  rx0, ry0, rx1, ry1 = crop or (0, 0, img_w, img_h)
  left_x = img_x + rx0 * scale + (_CROP_EDGE_GRAB_PX if rx0 > 0 else 0.0)
  right_x = img_x + rx1 * scale - (_CROP_EDGE_GRAB_PX if rx1 < img_w else 0.0)
  top_y = img_y + ry0 * scale + (_CROP_EDGE_GRAB_PX if ry0 > 0 else 0.0)
  bottom_y = img_y + ry1 * scale - (_CROP_EDGE_GRAB_PX if ry1 < img_h else 0.0)
  if left_x > right_x:
    left_x = right_x = img_x + (rx0 + rx1) * 0.5 * scale
  if top_y > bottom_y:
    top_y = bottom_y = img_y + (ry0 + ry1) * 0.5 * scale
  edges: list[str] = []
  if mx < left_x:
    edges.append('left')
  elif mx > right_x:
    edges.append('right')
  if my < top_y:
    edges.append('top')
  elif my > bottom_y:
    edges.append('bottom')
  return tuple(edges)


def _crop_cursor(edges: tuple[str, ...]) -> imgui.MouseCursor:
  has_h = 'left' in edges or 'right' in edges
  has_v = 'top' in edges or 'bottom' in edges
  if has_h and has_v:
    return (
        imgui.MouseCursor.ResizeNWSE
        if ('left' in edges) == ('top' in edges)
        else imgui.MouseCursor.ResizeNESW
    )
  return imgui.MouseCursor.ResizeEW if has_h else imgui.MouseCursor.ResizeNS


def _drag_crop(
    drag: _CropDrag,
    rect: _ImageRect,
    mouse: imgui.Vec2,
    in_checkered: bool,
    released: bool,
) -> _Crop | None:
  """Resizes the grabbed edges, or resets the crop on a border click."""
  # A click in the border resets only if the pointer never entered the image.
  if drag.started_in_checkered and not drag.moved:
    dx, dy = mouse.x - drag.start_pos[0], mouse.y - drag.start_pos[1]
    if in_checkered and math.hypot(dx, dy) < 4.0:
      return None if released else drag.origin_crop
    drag.moved = True

  # Keep the opposite edges fixed, even when dragging past them.
  w, h = rect.img_w, rect.img_h
  x0, y0, x1, y1 = drag.origin_crop or (0, 0, w, h)
  x = round((mouse.x - rect.pos.x) / rect.scale)
  y = round((mouse.y - rect.pos.y) / rect.scale)
  min_w = min(prompt_composer.MIN_CROP_DIM, w)
  min_h = min(prompt_composer.MIN_CROP_DIM, h)
  if 'left' in drag.edges:
    x0 = min(x1 - min_w, max(0, x))
  if 'right' in drag.edges:
    x1 = max(x0 + min_w, min(w, x))
  if 'top' in drag.edges:
    y0 = min(y1 - min_h, max(0, y))
  if 'bottom' in drag.edges:
    y1 = max(y0 + min_h, min(h, y))
  return None if (x0, y0, x1, y1) == (0, 0, w, h) else (x0, y0, x1, y1)


def _drag_marker(
    marker: prompt_composer.Marker,
    rect: _ImageRect,
    mouse: imgui.Vec2,
    crop: _Crop | None,
) -> None:
  """Extends a path or moves a pin badge without moving the clicked pixel."""
  # Keep the badge or stroke inside the visible image.
  x0, y0, x1, y1 = crop or (0, 0, rect.img_w, rect.img_h)
  scale = rect.scale
  x = min(x1 - 1.0, max(float(x0), (mouse.x - rect.pos.x) / scale))
  y = min(y1 - 1.0, max(float(y0), (mouse.y - rect.pos.y) / scale))

  # Sample strokes at a fixed spacing in screen pixels.
  if marker.style == prompt_composer.MarkerStyle.PATH:
    if not marker.path:
      marker.path = ((x, y),)
      return
    last_x, last_y = marker.path[-1]
    distance = math.hypot((x - last_x) * scale, (y - last_y) * scale)
    if distance >= _PATH_MIN_STEP_PX:
      marker.path += ((x, y),)
    return

  # Measure the actual drag, even when the mouse has left the crop.
  dx = mouse.x - (rect.pos.x + marker.x * scale)
  dy = mouse.y - (rect.pos.y + marker.y * scale)
  radius = prompt_composer.marker_radius(rect.img_w, rect.img_h) * scale
  if math.hypot(dx, dy) > _display_marker_radius(radius):
    marker.circle_x, marker.circle_y = x, y
  else:
    marker.circle_x = marker.circle_y = None


def _draw_crop_scrim(
    dl: imgui.DrawList, rect: _ImageRect, crop: _Crop
) -> tuple[float, float, float, float]:
  """Draws dimmed bands over the cropped-out regions and returns inner rect."""
  x, y, s = float(rect.pos.x), float(rect.pos.y), rect.scale
  w, h = rect.img_w * s, rect.img_h * s
  rx0, ry0, rx1, ry1 = crop
  cx0 = x + rx0 * s
  cy0 = y + ry0 * s
  cx1 = x + rx1 * s
  cy1 = y + ry1 * s
  scrim = imgui.GetColorU32(imgui.Vec4(0.0, 0.0, 0.0, 0.58))
  if cy0 > y:
    dl.AddRectFilled(imgui.Vec2(x, y), imgui.Vec2(x + w, cy0), scrim)
  if cy1 < y + h:
    dl.AddRectFilled(imgui.Vec2(x, cy1), imgui.Vec2(x + w, y + h), scrim)
  if cx0 > x:
    dl.AddRectFilled(imgui.Vec2(x, cy0), imgui.Vec2(cx0, cy1), scrim)
  if cx1 < x + w:
    dl.AddRectFilled(imgui.Vec2(cx1, cy0), imgui.Vec2(x + w, cy1), scrim)
  return cx0, cy0, cx1, cy1


def _draw_note_header(
    marker: prompt_composer.Marker, target: tuple[int, int], crop: _Crop | None
) -> bool:
  """Draws the note controls and returns whether to remove this marker."""
  row_flags = int(imgui.TableFlags.SizingStretchProp) | int(
      imgui.TableFlags.NoPadOuterX
  )
  if not imgui.BeginTable('##hdr', 2, row_flags):
    return False
  try:
    # Show the same coordinates as the prompt, even outside the crop.
    tx, ty = target
    header_h = max(18.0, float(imgui.GetFrameHeight()))
    line_h = imgui.GetTextLineHeight()
    imgui.TableSetupColumn(
        'Label', int(imgui.TableColumnFlags.WidthStretch), 1.0
    )
    imgui.TableSetupColumn('Actions', int(imgui.TableColumnFlags.WidthFixed))
    imgui.TableNextRow()
    imgui.TableNextColumn()
    _draw_inline_badge(marker.number, marker.color, header_h)
    imgui.SameLine(0.0, 6.0)
    coord_pos = imgui.GetCursorScreenPos()
    coord_y = coord_pos.y + (header_h - line_h) * 0.5
    imgui.SetCursorScreenPos(imgui.Vec2(coord_pos.x, coord_y))
    outside_crop = crop is not None and not prompt_composer.in_crop(
        tx, ty, crop
    )
    if crop is not None and not outside_crop:
      tx -= crop[0]
      ty -= crop[1]
    ux.text_disabled(f'({tx}, {ty})')
    if outside_crop:
      imgui.SameLine(0.0, 6.0)
      warn_pos = imgui.GetCursorScreenPos()
      imgui.SetCursorScreenPos(imgui.Vec2(warn_pos.x, coord_y))
      imgui.PushStyleColor(
          imgui.Col.Text,
          _log_level_color(mujoco.mjtLogLevel.mjLOG_WARNING),
      )
      imgui.TextUnformatted(ux.ICON_FA_EXCLAMATION_TRIANGLE)
      imgui.PopStyleColor()
      imgui.SetItemTooltip(
          'Outside crop; exported with full-frame coordinates.'
      )

    # Keep the exact picker value for the prompt and opaque RGB for drawing.
    imgui.TableNextColumn()
    cur_rgba = prompt_composer.marker_rgba(marker)
    picker_flags = (
        int(imgui.ColorEditFlags.NoInputs)
        | int(imgui.ColorEditFlags.NoLabel)
        | int(imgui.ColorEditFlags.NoTooltip)
        | int(imgui.ColorEditFlags.AlphaBar)
        | int(imgui.ColorEditFlags.AlphaPreviewHalf)
        | int(imgui.ColorEditFlags.Float)
    )
    changed, next_col = imgui.ColorEdit4(
        '##MarkerColor', list(cur_rgba), picker_flags
    )
    if changed:
      nr, ng, nb, na = (min(1.0, max(0.0, float(v))) for v in next_col)
      marker.rgba = (nr, ng, nb, na)
      marker.color = (
          int(round(nr * 255.0)),
          int(round(ng * 255.0)),
          int(round(nb * 255.0)),
      )
    imgui.SetItemTooltip(
        'Set note color. The color is\n'
        'included in the prompt so you\n'
        'can refer to it in your note.'
    )
    imgui.SameLine(0.0, 4.0)
    remove = imgui_widgets.close_icon_button('##RemoveMarker', header_h)
    imgui.SetItemTooltip(f'Remove note {marker.number}')
    return remove
  finally:
    imgui.EndTable()


def _display_marker_radius(raw_radius: float) -> float:
  """Clamps a scaled marker radius up toward 9 px without exceeding 1.6x."""
  return min(max(9.0, raw_radius), raw_radius * 1.6)


class PromptComposerPlugin(plugin.ViewerPlugin):
  """Viewer plugin for capturing, marking up, and saving debug screenshots."""

  # Settings are declared on the class, as hot reloading expects: a live
  # instance then sees a setting added by an edit without re-running __init__.
  _output_dir_is_private: bool = False
  _marker_style: prompt_composer.MarkerStyle = prompt_composer.MarkerStyle.PIN
  _help_visible: bool = False
  _help_bring_to_front: bool = False
  _panel_pos: tuple[float, float] | None = None
  _panel_width: float = 220.0
  # Number given to the next pixel note. Notes cite each other by number
  # ("same color as note 2"), so numbers are unique across all frames and
  # permanent: deleting a note or a frame leaves a gap instead of renumbering
  # the notes after it, which would silently point those citations at the
  # wrong note. Numbering restarts only when the last frame is cleared
  # (_reset_sequence), once no note is left to cite.
  _next_marker_number: int = 1

  def __init__(
      self,
      *,
      output_dir: str | None = None,
  ) -> None:
    self._output_dir: str | None = output_dir or None
    self._output_dir_is_private = self._output_dir is None
    self._next_uid = 1
    self._save_counter = 0

    self._pending_captures: dict[int, float] = {}
    self._last_capture_at = 0.0
    self._last_update_time = 0.0
    # TODO(matijak): Drafts live in the viewer process rather than per web
    # client. If Alice captures screenshots and starts writing notes without
    # copying the prompt yet, and Bob then takes control of the same shared
    # viewer, Bob sees Alice's unfinished draft (in-flight captures are dropped
    # on handoff, but already-captured frames stay). Scope drafts per controller
    # before attaching sensitive data, without silently losing Alice's work.
    self._frames: list[prompt_composer.AnnotationFrame] = []
    self._sequence_note = ''

    self._modal_open = False
    self._open_modal_requested = False
    self._active_index = 0
    self._draft_marker: prompt_composer.Marker | None = None
    self._crop_drag: _CropDrag | None = None
    self._scroll_to_active_thumb = False
    self._split_ratio = 0.68
    self._strip_height = 0.0
    self._col_drag: imgui_widgets.DragAnchor | None = None
    self._row_drag: imgui_widgets.DragAnchor | None = None
    self._preview_drag: imgui_widgets.DragAnchor | None = None
    self._focus_marker_uid: int | None = None
    self._scroll_marker_uid: int | None = None
    self._scroll_marker_frames = 0
    self._hovered_marker_uid: int | None = None
    self._any_input_active_prev = False
    self._show_copied_text = False
    self._preview_height = 0.0

    self._preview_textures: collections.OrderedDict[
        int, tuple[int, int, int]
    ] = collections.OrderedDict()
    self._thumb_textures: dict[int, tuple[int, int, int]] = {}
    self._failed_thumb_uids: set[int] = set()
    self._checker_tex_id = 0
    self._checker_is_dark: bool | None = None
    self._textures_to_free: list[int] = []

    self._save_lock = threading.Lock()
    self._save_thread: threading.Thread | None = None
    self._save_result: tuple[int, str | None] | None = None
    self._last_save_dir = ''
    self._last_clipboard_text = ''
    self._last_copied_fingerprint: object = None
    self._status = ''
    self._status_is_error = False

  # -- Event handlers ---------------------------------------------------------

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self._rebuild_frames()

  @messages.handler
  def on_screenshot(self, event: plugin.ScreenshotEvent) -> None:
    """Appends a captured frame or surfaces an error for our own requests."""
    if self._pending_captures.pop(event.request_id, None) is None:
      return
    shot = event.screenshot
    if shot is None:
      self._set_status(f'Screenshot failed: {event.error}', error=True)
      return

    # Keep the captured pixels at full resolution for export.
    self._frames.append(
        prompt_composer.AnnotationFrame(
            uid=self._alloc_uid(),
            pixels=shot.pixels,
            sim_time=shot.sim_time,
            include_ui=shot.include_ui,
        )
    )
    self._last_capture_at = time.monotonic()
    if self._modal_open:
      self._select_frame(len(self._frames) - 1)

  @messages.handler
  def on_update(self, _: messages.UpdateEvent) -> None:
    """Polls completed saves and updates textures."""
    self._poll_save_result()
    self._flush_textures_to_free()
    self._last_update_time = time.monotonic()

    # Keep preview, thumbnail, and checkerboard textures uploaded while open.
    if self._modal_open and self._frames:
      self._active_index = min(self._active_index, len(self._frames) - 1)
      self._ensure_preview_texture(self._frames[self._active_index])
      # Build at most one missing thumbnail per tick to avoid a frame hitch.
      for frame in self._frames:
        if (
            frame.uid not in self._thumb_textures
            and frame.uid not in self._failed_thumb_uids
        ):
          self._ensure_thumb_texture(frame)
          break
      self._ensure_checker_texture()
    self._flush_textures_to_free()

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    """Handles capture shortcuts, submits the panel, and renders the modal."""
    # Check the Shift chord before the bare key so Shift+F8 never falls through.
    if imgui.IsKeyChordPressed(_CAPTURE_UI_SHORTCUT):
      self._start_capture(include_ui=True)
    elif imgui.IsKeyChordPressed(_CAPTURE_SHORTCUT):
      self._start_capture(include_ui=False)

    # The help window follows the panel, not the modal editor.
    panel = self.submit_hosted_gui(
        'Prompt Composer',
        self._build_panel_gui,
        default_open=True,
        description='Capture and annotate screenshots for debugging.',
        shape_hint=plugin.GuiShapeHint.SQUARE,
    )
    if not panel.open:
      self._help_visible = False
      self._help_bring_to_front = False
    elif self._help_visible:
      self._build_help_gui()
    self._build_modal_gui()

  @messages.handler
  def on_exit(self, event: messages.ExitEvent) -> None:
    """Releases uploaded textures and waits briefly for an active save."""
    del event
    self._help_visible = False
    self._help_bring_to_front = False
    self.wait_for_save(timeout=2.0)
    if self._save_thread is not None and self._save_thread.is_alive():
      logger.warning(
          'Exiting while screenshot save to %s is still running; copied image'
          ' paths may be incomplete.',
          self._last_save_dir,
      )
    for cache in (self._preview_textures, self._thumb_textures):
      self._textures_to_free.extend(tex_id for tex_id, _, _ in cache.values())
      cache.clear()
    self._failed_thumb_uids.clear()
    self._schedule_checker_texture_free()
    self._flush_textures_to_free()

  # -- State and texture helpers ----------------------------------------------

  def _rebuild_frames(self) -> None:
    """Rebuilds held enums and dataclasses onto the reloaded module's classes."""
    # A member of a pre-reload StrEnum class looks up by its string value.
    self._marker_style = prompt_composer.MarkerStyle(self._marker_style)

    # Copy fields that still exist on the current dataclass; added fields take
    # defaults and removed or renamed fields are ignored.
    marker_fields = {
        f.name for f in dataclasses.fields(prompt_composer.Marker) if f.init
    }
    frame_fields = {
        f.name
        for f in dataclasses.fields(prompt_composer.AnnotationFrame)
        if f.init
    }
    rebuilt: list[prompt_composer.AnnotationFrame] = []
    for frame in self._frames:
      markers: list[prompt_composer.Marker] = []
      for m in frame.markers:
        fields: dict[str, Any] = {
            k: v for k, v in vars(m).items() if k in marker_fields
        }
        fields['style'] = prompt_composer.MarkerStyle(m.style)
        markers.append(prompt_composer.Marker(**fields))
      fields = {k: v for k, v in vars(frame).items() if k in frame_fields}
      fields['markers'] = markers
      rebuilt.append(prompt_composer.AnnotationFrame(**fields))
    self._frames = rebuilt

    # An in-progress drag still refers to the old objects.
    self._reset_drags()
    self._active_index = min(self._active_index, max(0, len(self._frames) - 1))
    if not self._frames:
      self._close_modal()

  def _alloc_uid(self) -> int:
    uid = self._next_uid
    self._next_uid += 1
    return uid

  def _schedule_frame_textures_free(self, frame_uid: int) -> None:
    self._failed_thumb_uids.discard(frame_uid)
    for cache in (self._preview_textures, self._thumb_textures):
      texture = cache.pop(frame_uid, None)
      if texture is not None:
        self._textures_to_free.append(texture[0])

  def _flush_textures_to_free(self) -> None:
    if not self._textures_to_free or self._viewer is None:
      return
    pending = self._textures_to_free
    self._textures_to_free = []
    for tex_id in pending:
      if tex_id:
        self._viewer.upload_image(tex_id, b'', 0, 0, 0)

  def _ensure_preview_texture(
      self, frame: prompt_composer.AnnotationFrame
  ) -> None:
    if frame.uid in self._preview_textures:
      self._preview_textures.move_to_end(frame.uid)
      return
    rgba, width, height = prompt_composer.downsample_rgba(
        frame.pixels, _MAX_PREVIEW_DIM
    )
    tex_id = self.viewer.upload_image(0, rgba, width, height, 4)
    if tex_id:
      self._preview_textures[frame.uid] = (tex_id, width, height)
      while len(self._preview_textures) > _MAX_CACHED_PREVIEWS:
        _, (old_id, _, _) = self._preview_textures.popitem(last=False)
        self._textures_to_free.append(old_id)

  def _ensure_thumb_texture(
      self, frame: prompt_composer.AnnotationFrame
  ) -> None:
    if frame.uid in self._thumb_textures:
      return
    rgba, width, height = prompt_composer.downsample_rgba(
        frame.pixels, _MAX_THUMB_DIM
    )
    tex_id = self.viewer.upload_image(0, rgba, width, height, 4)
    if tex_id:
      self._thumb_textures[frame.uid] = (tex_id, width, height)
    else:
      self._failed_thumb_uids.add(frame.uid)

  def _ensure_checker_texture(self) -> None:
    is_dark = not ux.has_light_background()
    if self._checker_tex_id and self._checker_is_dark == is_dark:
      return
    self._schedule_checker_texture_free()
    rgba = _make_checker_rgba(is_dark)
    tex_id = self.viewer.upload_image(
        0, rgba, _CHECKER_TILE_SIZE, _CHECKER_TILE_SIZE, 4
    )
    if tex_id:
      self._checker_tex_id = tex_id
      self._checker_is_dark = is_dark

  def _schedule_checker_texture_free(self) -> None:
    if self._checker_tex_id:
      self._textures_to_free.append(self._checker_tex_id)
      self._checker_tex_id = 0
      self._checker_is_dark = None

  def _set_status(self, message: str, *, error: bool = False) -> None:
    self._status = message
    self._status_is_error = error

  def _start_capture(self, *, include_ui: bool = False) -> None:
    result = self.viewer.request_screenshot(include_ui=include_ui)
    if isinstance(result, plugin.ScreenshotErrorCode):
      self._set_status(_REFUSAL_MESSAGES[result], error=True)
      return
    if self._status_is_error:
      self._set_status('')
    self._pending_captures[result] = time.monotonic()

  def _slow_capture_text(self) -> str:
    """Returns a busy label only once a capture exceeds the 1 s threshold."""
    if not self._pending_captures:
      return ''
    oldest = min(self._pending_captures.values())
    if self._last_update_time - oldest < _SHOW_CAPTURING_DELAY_SEC:
      return ''
    count = len(self._pending_captures)
    return 'Capturing...' if count == 1 else f'Capturing ({count})...'

  def _reset_drags(self) -> None:
    self._draft_marker = None
    self._crop_drag = None
    self._col_drag = None
    self._row_drag = None
    self._preview_drag = None

  def _clear_marker_focus(self) -> None:
    self._focus_marker_uid = None
    self._scroll_marker_uid = None
    self._scroll_marker_frames = 0

  def _select_frame(self, index: int) -> None:
    self._scroll_to_active_thumb = True
    if index != self._active_index:
      self._active_index = index
      self._draft_marker = None
      self._crop_drag = None
      self._clear_marker_focus()

  def _open_modal(self) -> None:
    if not self._frames:
      return
    self._active_index = min(self._active_index, len(self._frames) - 1)
    self._scroll_to_active_thumb = True
    self._reset_drags()
    self._clear_marker_focus()
    self._show_copied_text = False
    self._modal_open = True
    self._open_modal_requested = True

  def _close_modal(self) -> None:
    self._modal_open = False
    self._open_modal_requested = False
    self._reset_drags()
    self._clear_marker_focus()
    self._hovered_marker_uid = None
    self._any_input_active_prev = False
    self._failed_thumb_uids.clear()
    # Evict large preview textures so browser reconnects do not re-send them
    # while the modal is closed; thumbnails stay cached for quick reopen.
    self._textures_to_free.extend(
        tex_id for tex_id, _, _ in self._preview_textures.values()
    )
    self._preview_textures.clear()
    self._schedule_checker_texture_free()

  def _reset_sequence(self) -> None:
    """Forgets sequence-wide state and drops pending captures."""
    self._pending_captures.clear()
    self._sequence_note = ''
    self._active_index = 0
    # The only place where note numbering restarts.
    self._next_marker_number = 1
    self._close_modal()

  def _clear_frames(self) -> None:
    for frame in self._frames:
      self._schedule_frame_textures_free(frame.uid)
    self._frames.clear()
    self._reset_sequence()
    self._set_status('')

  def _remove_frame(self, index: int) -> None:
    if not 0 <= index < len(self._frames):
      return
    removed = self._frames.pop(index)
    self._schedule_frame_textures_free(removed.uid)
    self._draft_marker = None
    self._crop_drag = None
    self._clear_marker_focus()
    if not self._frames:
      self._reset_sequence()
    else:
      if index < self._active_index:
        self._active_index -= 1
      self._active_index = min(self._active_index, len(self._frames) - 1)
      self._scroll_to_active_thumb = True

  def _start_save_and_copy(
      self, frames: Sequence[prompt_composer.AnnotationFrame]
  ) -> None:
    if self._save_thread is not None or not frames:
      return

    # Plan output paths and snapshot frame tasks for the background worker.
    base_dir = self._output_dir
    is_private = self._output_dir_is_private
    if base_dir is None or is_private:
      try:
        base_dir = prompt_composer.ensure_private_output_dir(base_dir)
      except OSError as exc:
        self._set_status(f'Failed to save screenshots: {exc}', error=True)
        return
      self._output_dir = base_dir
    self._save_counter += 1
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
    out_dir = os.path.join(base_dir, f'{stamp}_{self._save_counter:03d}')
    single_mode = len(frames) == 1
    image_paths = prompt_composer.frame_image_paths(frames, out_dir)
    tasks = [
        prompt_composer.FrameSaveTask(
            pixels=frame.pixels,
            markers=tuple(dataclasses.replace(m) for m in frame.markers),
            crop=frame.crop,
            unmodified_path=raw_p,
            annotated_path=ann_p,
        )
        for frame, (raw_p, ann_p) in zip(frames, image_paths)
    ]

    seq_note = '' if single_mode else self._sequence_note
    clipboard_text = prompt_composer.format_annotations(
        frames, image_paths, sequence_note=seq_note
    )
    self._last_save_dir = out_dir
    self._last_clipboard_text = clipboard_text
    self._last_copied_fingerprint = self._export_fingerprint(frames)

    # Copy synchronously during the click frame while browser user activation is
    # fresh; PNG encoding runs in the background so the viewer loop never stalls.
    imgui.SetClipboardText(clipboard_text)

    # Encode and write PNGs off the viewer thread.
    self._set_status('Saving images...')

    def _worker() -> None:
      written = 0
      error: str | None = 'Failed to save screenshots: interrupted.'
      try:
        written = prompt_composer.write_frame_tasks(
            out_dir, tasks, private=is_private
        )
        error = None
      except OSError as exc:
        error = f'Failed to save screenshots: {exc}'
      except Exception as exc:  # pylint: disable=broad-exception-caught
        logger.exception('Unexpected error saving screenshots.')
        error = f'Failed to save screenshots: {exc}'
      finally:
        with self._save_lock:
          self._save_result = (written, error)

    # Only the viewer thread owns this handle; the worker posts its result.
    thread = threading.Thread(
        target=_worker, name='prompt-composer-save', daemon=True
    )
    thread.start()
    self._save_thread = thread

  def _export_fingerprint(
      self, frames: Sequence[prompt_composer.AnnotationFrame]
  ) -> object:
    return (
        self._sequence_note if len(frames) > 1 else '',
        tuple(
            (
                f.uid,
                f.note,
                f.crop,
                # Every Marker field, so one added later cannot be missed. Not
                # dataclasses.astuple, which deep-copies every path point.
                tuple(tuple(vars(m).values()) for m in f.markers),
            )
            for f in frames
        ),
    )

  def _build_preview_text(
      self, frames: Sequence[prompt_composer.AnnotationFrame]
  ) -> str:
    """Returns the last copied text if unchanged, else a live preview."""
    if (
        self._last_clipboard_text
        and self._export_fingerprint(frames) == self._last_copied_fingerprint
    ):
      return self._last_clipboard_text
    base_dir = self._output_dir
    if base_dir is None:
      base_dir = os.path.join(
          tempfile.gettempdir(),
          f'{prompt_composer.DEFAULT_TEMP_DIR_PREFIX}<temp>',
      )
    placeholder_dir = os.path.join(base_dir, '<saved_on_copy>')
    image_paths = prompt_composer.frame_image_paths(frames, placeholder_dir)
    return prompt_composer.format_annotations(
        frames,
        image_paths,
        sequence_note='' if len(frames) == 1 else self._sequence_note,
    )

  def wait_for_save(self, timeout: float = 5.0) -> None:
    """Waits for any in-flight background save thread and applies its status."""
    thread = self._save_thread
    if thread is not None:
      thread.join(timeout=timeout)
    self._poll_save_result()

  def _poll_save_result(self) -> None:
    with self._save_lock:
      result = self._save_result
      if result is None:
        return
      self._save_result = None
    self._save_thread = None
    written, error = result
    if error is not None:
      self._last_clipboard_text = ''
      self._last_copied_fingerprint = None
      self._set_status(error, error=True)
    else:
      noun = 'image' if written == 1 else 'images'
      self._set_status(
          f'Saved {written} {noun} to {self._last_save_dir} (copied).'
      )

  # -- GUI rendering ----------------------------------------------------------

  def _build_status_text(self, *, single_line: bool = False) -> None:
    if not self._status:
      return
    color = (
        _log_level_color(mujoco.mjtLogLevel.mjLOG_ERROR)
        if self._status_is_error
        else imgui.GetStyleColorVec4(imgui.Col.TextDisabled)
    )
    truncated = False
    imgui.PushStyleColor(imgui.Col.Text, color)
    try:
      if not single_line:
        imgui.TextWrapped(self._status)
        return
      avail_w = float(imgui.GetContentRegionAvail().x)
      raw_text = self._status
      text = raw_text.replace('\r\n', ' ').replace('\r', ' ').replace('\n', ' ')
      if text != raw_text:
        truncated = True
      ellipsis = '...'
      if avail_w <= 0.0:
        truncated = True
        text = ellipsis
      elif float(imgui.CalcTextSize(text).x) > avail_w:
        truncated = True
        lo, hi = 0, len(text)
        while lo < hi:
          mid = (lo + hi + 1) // 2
          if float(imgui.CalcTextSize(text[:mid] + ellipsis).x) <= avail_w:
            lo = mid
          else:
            hi = mid - 1
        text = text[:lo] + ellipsis if lo > 0 else ellipsis
      imgui.TextUnformatted(text)
    finally:
      imgui.PopStyleColor()
    if truncated:
      imgui.SetItemTooltip(self._status)

  def _build_panel_gui(self) -> None:
    """Builds the compact, layout-stable Prompt Composer tool panel."""
    btn_h = float(imgui.GetFrameHeight())
    pad_x = 6.0

    # Record bounds so the non-modal help window opens beside the panel.
    win_pos = imgui.GetWindowPos()
    self._panel_pos = (float(win_pos.x), float(win_pos.y))
    self._panel_width = imgui.GetWindowSize().x

    if ux.title_bar_icon_button(
        '###PromptComposerHelp',
        ux.ICON_FA_QUESTION_CIRCLE,
        active=self._help_visible,
        tooltip=(
            'Hide Prompt Composer Help'
            if self._help_visible
            else 'Open Prompt Composer Help\nHow to use it and workflow ideas.'
        ),
    ):
      self._help_visible = not self._help_visible
      self._help_bring_to_front = self._help_visible

    # Capture command buttons.
    if ux.shortcut_button(
        'PromptComposerCapture',
        'Capture Scene',
        shortcut=_CAPTURE_SHORTCUT_LABEL,
        icon=ux.ICON_FA_PHOTO_CAMERA,
        pad_x=pad_x,
    ):
      self._start_capture(include_ui=False)
    imgui.SetItemTooltip('Capture the scene without UI.')

    if ux.shortcut_button(
        'PromptComposerCaptureUi',
        'Capture with UI',
        shortcut=_CAPTURE_UI_SHORTCUT_LABEL,
        icon=ux.ICON_FA_DESKTOP,
        pad_x=pad_x,
    ):
      self._start_capture(include_ui=True)
    imgui.SetItemTooltip('Capture the window including UI.')

    imgui.Spacing()
    imgui.Separator()
    imgui.Spacing()

    # Annotate Sequence button with a count pill and post-capture pulse.
    count = len(self._frames)
    elapsed = self._last_update_time - self._last_capture_at
    pulsing = (
        count > 0
        and self._last_capture_at > 0.0
        and 0.0 <= elapsed < _CAPTURE_PULSE_SEC
    )
    pos_text = imgui.Vec4(0.0, 0.0, 0.0, 1.0)
    pushed_open_colors = 0
    if count > 0:
      pos = ux.positive_button_colors()
      pos_text = imgui.Vec4(*pos.text)
      pos_hover = imgui.Vec4(*pos.hover)
      imgui.PushStyleColor(imgui.Col.Text, pos_text)
      imgui.PushStyleColor(imgui.Col.ButtonHovered, pos_hover)
      imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(*pos.active))
      pushed_open_colors = 3
      if pulsing:
        weight = 1.0 - elapsed / _CAPTURE_PULSE_SEC
        base = imgui.GetStyleColorVec4(imgui.Col.Button)
        imgui.PushStyleColor(
            imgui.Col.Button,
            imgui.Vec4(
                base.x + (pos_hover.x - base.x) * weight,
                base.y + (pos_hover.y - base.y) * weight,
                base.z + (pos_hover.z - base.z) * weight,
                base.w + (pos_hover.w - base.w) * weight,
            ),
        )
        pushed_open_colors = 4
    imgui.BeginDisabled(count == 0)
    clicked_open = imgui.Button('###PromptComposerOpen', imgui.Vec2(-1, btn_h))
    rmin = imgui.GetItemRectMin()
    rmax = imgui.GetItemRectMax()
    dl = imgui.GetWindowDrawList()
    cy = (rmin.y + rmax.y) * 0.5
    label_text = 'Annotate Sequence'
    label_sz = imgui.CalcTextSize(label_text)
    imgui.PushClipRect(rmin, rmax, True)
    text_x = rmin.x + max(pad_x, (rmax.x - rmin.x - label_sz.x) * 0.5)
    dl.AddText(
        imgui.Vec2(text_x, cy - label_sz.y * 0.5),
        imgui.GetColorU32(imgui.Col.Text),
        label_text,
    )
    if count > 0:
      badge = str(count)
      bsz = imgui.CalcTextSize(badge)
      ph = min(max(1.0, btn_h - 4.0), bsz.y + 2.0)
      pw = max(ph, bsz.x + 8.0)
      px = rmax.x - pad_x - pw
      if px > text_x + label_sz.x + 6.0:
        py = cy - ph * 0.5
        dl.AddRectFilled(
            imgui.Vec2(px, py),
            imgui.Vec2(px + pw, py + ph),
            imgui.GetColorU32(
                imgui.Vec4(pos_text.x, pos_text.y, pos_text.z, 0.14)
            ),
            ph * 0.5,
        )
        dl.AddText(
            imgui.Vec2(px + (pw - bsz.x) * 0.5, cy - bsz.y * 0.5),
            imgui.GetColorU32(imgui.Col.Text),
            badge,
        )
    imgui.PopClipRect()
    if clicked_open:
      self._open_modal()
    imgui.EndDisabled()
    if pushed_open_colors:
      imgui.PopStyleColor(pushed_open_colors)
    ux.set_item_tooltip(
        'Capture at least one screenshot first.'
        if count == 0
        else 'Open Prompt Composer\nto annotate sequence',
        immediate=count == 0,
    )

    # Discard Sequence button.
    can_discard = count > 0 or bool(self._pending_captures)
    if can_discard:
      err = ux.destructive_button_colors()
      imgui.PushStyleColor(imgui.Col.Text, imgui.Vec4(*err.text))
      imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(*err.hover))
      imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(*err.active))
    imgui.BeginDisabled(not can_discard)
    if imgui.Button(
        'Discard Sequence###PromptComposerClear', imgui.Vec2(-1, btn_h)
    ):
      self._clear_frames()
    imgui.EndDisabled()
    if can_discard:
      imgui.PopStyleColor(3)
    ux.set_item_tooltip(
        'Discard all queued and pending screenshots.'
        if can_discard
        else 'No screenshots to discard.',
        immediate=not can_discard,
    )

    # Error or slow-capture status line.
    slow_text = self._slow_capture_text()
    if self._status and self._status_is_error:
      imgui.Spacing()
      self._build_status_text()
    elif slow_text:
      imgui.Spacing()
      ux.text_disabled(slow_text, wrapped=True)

  def _build_help_gui(self) -> None:
    """Builds the non-modal Prompt Composer Help window beside the panel."""
    help_w, max_help_h = 420.0, 620.0
    panel_x, panel_y = self._panel_pos or (222.0, 36.0)
    disp_w = float(imgui.GetIO().DisplaySize.x)
    # Place Help beside the panel without covering it, whether it floats on the
    # left or is docked in the right sidebar.
    if panel_x >= help_w - 10.0:
      help_x = max(12.0, panel_x - help_w - 12.0)
    else:
      help_x = panel_x + self._panel_width + 12.0
      if disp_w > help_w + 24.0:
        help_x = min(help_x, disp_w - help_w - 12.0)
    imgui.SetNextWindowPos(
        imgui.Vec2(help_x, max(36.0, panel_y)), imgui.Cond.FirstUseEver
    )
    imgui.SetNextWindowSizeConstraints(
        imgui.Vec2(help_w, 0.0), imgui.Vec2(help_w, max_help_h)
    )
    if self._help_bring_to_front:
      imgui.SetNextWindowCollapsed(False)
      imgui.SetNextWindowFocus()
      self._help_bring_to_front = False
    expanded, self._help_visible = imgui.Begin(
        _HELP_WINDOW_TITLE,
        self._help_visible,
        int(imgui.WindowFlags.AlwaysAutoResize),
    )
    if expanded:

      def _help_row(prefix: str, text: str) -> None:
        start_x = float(imgui.GetCursorPosX())
        ux.text_disabled(prefix)
        imgui.SameLine(start_x + 18.0)
        imgui.BeginGroup()
        imgui.TextWrapped(text)
        imgui.EndGroup()
        imgui.Dummy(imgui.Vec2(0.0, 2.0))

      ux.text_disabled(_HELP_INTRO, wrapped=True)
      imgui.Spacing()
      default_open = int(imgui.TreeNodeFlags.DefaultOpen)
      if imgui.CollapsingHeader(
          'How to use###PromptComposerHelpUsage', default_open
      ):
        imgui.Dummy(imgui.Vec2(0.0, 2.0))
        for idx, step in enumerate(_HELP_STEPS, start=1):
          _help_row(f'{idx}.', step)
        imgui.Spacing()
      if imgui.CollapsingHeader(
          'Ideas###PromptComposerHelpIdeas', default_open
      ):
        for group_idx, (heading, items) in enumerate(_HELP_IDEA_GROUPS):
          imgui.Dummy(imgui.Vec2(0.0, 2.0 if group_idx == 0 else 4.0))
          ux.text_disabled(heading)
          for idea in items:
            _help_row('-', idea)
    imgui.End()

  def _build_modal_gui(self) -> None:
    """Builds the centered modal overlay for annotating 1 or N frames."""
    title = f'Prompt Composer{_MODAL_POPUP_ID}'
    flags = (
        int(imgui.WindowFlags.NoMove)
        | int(imgui.WindowFlags.NoCollapse)
        | int(imgui.WindowFlags.NoScrollbar)
        | int(imgui.WindowFlags.NoScrollWithMouse)
        | int(imgui.WindowFlags.NoSavedSettings)
    )
    frames = self._frames
    if (not self._modal_open and not self._open_modal_requested) or not frames:
      if not frames and (self._modal_open or self._open_modal_requested):
        self._close_modal()
      if imgui.IsPopupOpen(title):
        opened, _ = imgui.BeginPopupModal(title, True, flags)
        if opened:
          imgui.CloseCurrentPopup()
          imgui.EndPopup()
      return

    is_sequence = len(frames) > 1

    if self._open_modal_requested:
      self._open_modal_requested = False
      imgui.OpenPopup(title)

    # Center and constrain the modal popup.
    io = imgui.GetIO()
    disp_w = max(320.0, float(io.DisplaySize.x))
    disp_h = max(240.0, float(io.DisplaySize.y))
    modal_w = max(320.0, min(disp_w - 24.0, disp_w * 0.92))
    modal_h = max(240.0, min(disp_h - 24.0, disp_h * 0.90))
    imgui.SetNextWindowPos(
        imgui.Vec2(disp_w * 0.5, disp_h * 0.5),
        imgui.Cond.Always,
        imgui.Vec2(0.5, 0.5),
    )
    imgui.SetNextWindowSize(imgui.Vec2(modal_w, modal_h), imgui.Cond.Appearing)
    imgui.SetNextWindowSizeConstraints(
        imgui.Vec2(min(640.0, disp_w - 16.0), min(420.0, disp_h - 16.0)),
        imgui.Vec2(disp_w - 12.0, disp_h - 12.0),
    )

    opened, still_open = imgui.BeginPopupModal(title, True, flags)
    if not opened:
      self._close_modal()
      return

    try:
      imgui.SetNextFrameWantCaptureKeyboard(True)
      imgui.SetNextFrameWantCaptureMouse(True)

      # Handle close button, Escape (when idle), and frame arrow keys.
      if not still_open:
        self._close_modal()
        imgui.CloseCurrentPopup()
        return

      nested_popup = bool(
          imgui.IsPopupOpen('', int(imgui.PopupFlags.AnyPopupId))
      )
      if (
          not self._any_input_active_prev
          and not nested_popup
          and self._draft_marker is None
          and self._crop_drag is None
          and imgui.IsKeyPressed(imgui.Key.Escape, False)
      ):
        self._close_modal()
        imgui.CloseCurrentPopup()
        return

      if is_sequence and not self._any_input_active_prev and not nested_popup:
        if (
            imgui.IsKeyPressed(imgui.Key.LeftArrow, False)
            and self._active_index > 0
        ):
          self._select_frame(self._active_index - 1)
        elif (
            imgui.IsKeyPressed(imgui.Key.RightArrow, False)
            and self._active_index < len(frames) - 1
        ):
          self._select_frame(self._active_index + 1)

      line_h = imgui.GetTextLineHeight()
      line_step = imgui.GetTextLineHeightWithSpacing()
      content_origin = imgui.GetCursorScreenPos()
      # Floor outer coordinates and pane sizes to match ImGui's child truncation
      # so splitter bars sit centered between neighboring card borders.
      x0 = float(math.floor(content_origin.x))
      y0 = float(math.floor(content_origin.y))
      avail = imgui.GetContentRegionAvail()
      total_w = float(math.floor(max(240.0, float(avail.x))))
      total_h = float(math.floor(float(avail.y)))
      # Pin the footer bar at a fixed y from the bottom of the modal so toggling
      # or resizing the prompt preview never shifts the footer controls.
      footer_bar_h = float(math.floor(float(imgui.GetFrameHeight()) + 6.0))
      footer_gap = 6.0
      footer_top_y = y0 + max(0.0, total_h - footer_bar_h)
      above_footer_h = max(0.0, total_h - footer_bar_h - footer_gap)

      # Reserve space for the optional prompt preview drawer.
      splitter_sz = 12.0
      min_strip_h = float(math.ceil(max(72.0, line_h * 2.5 + 36.0)))
      min_body_h = 140.0
      min_split_h = min_strip_h + splitter_sz + min_body_h
      preview_h = 0.0
      min_preview_h = float(math.ceil(max(60.0, line_step * 3.0 + 8.0)))
      max_preview_h = max(
          min_preview_h, above_footer_h - min_split_h - splitter_sz
      )
      if self._show_copied_text:
        if self._preview_height <= 0.0:
          self._preview_height = line_step * 5.5 + 8.0
        self._preview_height = min(
            max_preview_h, max(min_preview_h, self._preview_height)
        )
        preview_h = float(math.floor(self._preview_height))
        split_h = max(min_split_h, above_footer_h - splitter_sz - preview_h)
      else:
        self._preview_drag = None
        split_h = max(min_split_h, above_footer_h)

      # Split remaining height between the frame strip and main body.
      if self._strip_height <= 0.0:
        self._strip_height = 86.0 + line_h
      max_strip_h = max(min_strip_h, split_h - splitter_sz - min_body_h)
      strip_h = float(
          math.floor(min(max_strip_h, max(min_strip_h, self._strip_height)))
      )
      body_h = max(min_body_h, split_h - splitter_sz - strip_h)

      # Split width between the image canvas (left) and notes pane (right).
      usable_w = max(1.0, total_w - splitter_sz)
      min_left_w = float(math.floor(min(220.0, usable_w * 0.4)))
      min_right_w = float(math.floor(min(200.0, usable_w * 0.4)))
      left_w = float(
          math.floor(
              min(
                  usable_w - min_right_w,
                  max(min_left_w, usable_w * self._split_ratio),
              )
          )
      )
      right_w = max(1.0, usable_w - left_w)
      right_x = x0 + left_w + splitter_sz
      row2_y = y0 + strip_h + splitter_sz

      # Row 1: unified frame strip (left) aligned with sequence note (right).
      imgui.SetCursorScreenPos(imgui.Vec2(x0, y0))
      self._build_frame_strip_gui(left_w, strip_h)
      imgui.SetCursorScreenPos(imgui.Vec2(right_x, y0))
      self._build_sequence_note_gui(len(frames) > 1, right_w, strip_h)

      # Row 2: interactive image canvas (left) and per-frame notes (right).
      if not self._frames:
        imgui.CloseCurrentPopup()
        return
      self._active_index = min(self._active_index, len(self._frames) - 1)
      active_frame = self._frames[self._active_index]
      imgui.SetCursorScreenPos(imgui.Vec2(x0, row2_y))
      canvas_hovered = self._build_image_canvas_gui(
          active_frame, left_w, body_h
      )
      imgui.SetCursorScreenPos(imgui.Vec2(right_x, row2_y))
      list_hovered = self._build_notes_pane_gui(
          active_frame, imgui.Vec2(right_w, body_h)
      )
      self._hovered_marker_uid = (
          list_hovered if list_hovered is not None else canvas_hovered
      )

      # Vertical column splitter between the image and notes panes.
      can_start_split = self._draft_marker is None and self._crop_drag is None
      col_res = imgui_widgets.drag_splitter(
          (
              imgui_widgets.SplitterSegment(
                  '##PromptComposerColSplitter',
                  x0 + left_w,
                  y0,
                  splitter_sz,
                  split_h,
              ),
          ),
          vertical=True,
          value=left_w,
          min_val=min_left_w,
          max_val=usable_w - min_right_w,
          anchor=self._col_drag,
          can_start=can_start_split,
      )
      self._col_drag = col_res.anchor
      if col_res.anchor is not None:
        self._split_ratio = col_res.value / usable_w

      # Separate coupled segments under the image and notes panes so the
      # horizontal bars do not cross the vertical column splitter.
      row_y = y0 + strip_h
      row_res = imgui_widgets.drag_splitter(
          (
              imgui_widgets.SplitterSegment(
                  '##PromptComposerRowSplitterL', x0, row_y, left_w, splitter_sz
              ),
              imgui_widgets.SplitterSegment(
                  '##PromptComposerRowSplitterR',
                  right_x,
                  row_y,
                  right_w,
                  splitter_sz,
              ),
          ),
          vertical=False,
          value=strip_h,
          min_val=min_strip_h,
          max_val=max_strip_h,
          anchor=self._row_drag,
          can_start=can_start_split,
      )
      self._row_drag = row_res.anchor
      if row_res.anchor is not None:
        self._strip_height = row_res.value

      # Optional prompt preview drawer and bottom-pinned footer bar.
      if self._show_copied_text:
        self._build_preview_drawer_gui(
            imgui.Vec2(x0, y0 + split_h),
            splitter_sz,
            preview_h,
            (min_preview_h, max_preview_h),
        )

      self._build_modal_footer_gui(imgui.Vec2(x0, footer_top_y))
      self._any_input_active_prev = imgui.IsAnyItemActive()
    finally:
      imgui.EndPopup()

  def _build_sequence_note_gui(
      self, enabled: bool, width: float, height: float
  ) -> None:
    """Builds the always-visible sequence note aligned with the frame strip."""
    with imgui_widgets.card_child(
        '##PromptComposerSequenceCard', imgui.Vec2(width, height)
    ) as ok:
      if not ok:
        return
      disabled_tip = (
          'Only included in the prompt with two or more frames.\n'
          'Any existing note is kept.'
      )
      imgui.BeginDisabled(not enabled)
      try:
        imgui.SeparatorText('Sequence Note###PromptComposerSequenceHeading')
        if enabled:
          imgui.SetItemTooltip(
              'Write a note describing the overall sequence\n'
              'across all captured frames.'
          )
        else:
          imgui.SetItemTooltip(disabled_tip)
        box_h = max(32.0, float(imgui.GetContentRegionAvail().y))
        _, self._sequence_note = imgui.InputTextMultiline(
            '##PromptComposerSequenceNote',
            self._sequence_note,
            imgui.Vec2(-1, box_h),
            int(imgui.InputTextFlags.WordWrap),
        )
        imgui_widgets.draw_multiline_hint(
            self._sequence_note,
            'Add a note about the whole sequence...'
            if enabled
            else 'Capture two or more frames to add a sequence note',
        )
        if not enabled:
          imgui.SetItemTooltip(disabled_tip)
      finally:
        imgui.EndDisabled()

  def _draw_strip_nav_button(
      self,
      pos: imgui.Vec2,
      size: imgui.Vec2,
      label: str,
      tooltip: str,
      *,
      target: int,
  ) -> None:
    enabled = 0 <= target < len(self._frames)
    imgui.SetCursorScreenPos(pos)
    imgui.PushStyleVar(imgui.StyleVar.FrameRounding, 5.0)
    imgui.PushStyleVar(imgui.StyleVar.FramePadding, imgui.Vec2(0.0, 0.0))
    imgui.BeginDisabled(not enabled)
    if imgui.Button(label, size) and enabled:
      self._select_frame(target)
    imgui.EndDisabled()
    imgui.PopStyleVar(2)
    ux.set_item_tooltip(tooltip, immediate=True)

  def _build_frame_strip_gui(self, width: float, strip_h: float) -> None:
    """Builds the bordered, scrollbar-free frame strip with pinned nav buttons."""
    frames = self._frames
    pad = 4.0
    btn_sz = 32.0
    gap = 6.0
    close_sz = 16.0
    close_rest_bg = imgui.Vec4(0.06, 0.07, 0.09, 0.65)
    close_hover_bg = imgui.Vec4(0.76, 0.22, 0.22, 0.92)
    close_rest_fg = imgui.Vec4(1.0, 1.0, 1.0, 0.85)
    close_hover_fg = imgui.Vec4(1.0, 1.0, 1.0, 1.0)

    with imgui_widgets.card_child(
        '##PromptComposerFrameBar', imgui.Vec2(width, strip_h)
    ) as ok:
      if not ok:
        return
      # Compute thumbnail card and strip dimensions.
      bar_origin = imgui.GetCursorScreenPos()
      bar_avail = imgui.GetContentRegionAvail()
      bar_w = max(96.0, float(bar_avail.x))
      card_h = max(40.0, float(bar_avail.y))
      strip_w = max(32.0, bar_w - 2.0 * (btn_sz + gap))
      slot_h = max(20.0, card_h - pad * 2.0)
      slot_w = max(56.0, float(round(slot_h * 1.4)))
      card_w = slot_w + pad * 2.0

      # Left navigation button.
      self._draw_strip_nav_button(
          bar_origin,
          imgui.Vec2(btn_sz, card_h),
          f'{ux.ICON_FA_CHEVRON_LEFT}###PromptComposerPrevFrame',
          'Previous frame (Left arrow)',
          target=self._active_index - 1,
      )

      # Scrollable thumbnail cards (scrollbar hidden; uses wheel and buttons).
      imgui.SetCursorScreenPos(
          imgui.Vec2(bar_origin.x + btn_sz + gap, bar_origin.y)
      )
      strip_win_flags = int(imgui.WindowFlags.NoScrollbar) | int(
          imgui.WindowFlags.NoScrollWithMouse
      )
      if imgui.BeginChild(
          '##PromptComposerThumbStrip',
          imgui.Vec2(strip_w, card_h),
          0,
          strip_win_flags,
      ):
        dl = imgui.GetWindowDrawList()
        accent_col = imgui.GetColorU32(imgui.Col.ButtonActive)
        hover_col = imgui.GetColorU32(imgui.Col.TextDisabled)
        border_col = imgui.GetColorU32(imgui.Col.Border)
        card_bg = imgui.GetColorU32(imgui.Col.WindowBg)
        slot_bg = imgui.GetColorU32(imgui.Col.FrameBg)
        pill_bg = imgui.GetColorU32(imgui.Vec4(0.06, 0.07, 0.09, 0.82))
        pill_fg = imgui.GetColorU32(imgui.Vec4(1.0, 1.0, 1.0, 0.96))

        remove_frame_idx: int | None = None
        card_gap = 8.0
        for idx, frame in enumerate(frames):
          if idx > 0:
            imgui.SameLine(0.0, card_gap)
          imgui.PushID(frame.uid)
          pos = imgui.GetCursorScreenPos()
          imgui.BeginGroup()
          imgui.SetNextItemAllowOverlap()
          if imgui.InvisibleButton('##thumb', imgui.Vec2(card_w, card_h)):
            self._select_frame(idx)
          thumb_hovered = imgui.IsItemHovered()
          note_count = len(frame.markers)
          tip = f'Frame {idx + 1} (t={frame.sim_time:.2f}s)'
          if note_count:
            noun = 'note' if note_count == 1 else 'notes'
            tip = f'{tip} - {note_count} {noun}'
          imgui.SetItemTooltip(tip)

          # Card border, background, and inner image slot.
          is_active = idx == self._active_index
          hovered = thumb_hovered or imgui.IsMouseHoveringRect(
              pos, imgui.Vec2(pos.x + card_w, pos.y + card_h)
          )
          bw = 2.0 if is_active else 1.0
          outer_col = (
              accent_col
              if is_active
              else (hover_col if hovered else border_col)
          )
          dl.AddRectFilled(
              pos,
              imgui.Vec2(pos.x + card_w, pos.y + card_h),
              outer_col,
              5.0,
          )
          dl.AddRectFilled(
              imgui.Vec2(pos.x + bw, pos.y + bw),
              imgui.Vec2(pos.x + card_w - bw, pos.y + card_h - bw),
              card_bg,
              4.0,
          )
          sx = pos.x + pad
          sy = pos.y + pad
          dl.AddRectFilled(
              imgui.Vec2(sx, sy),
              imgui.Vec2(sx + slot_w, sy + slot_h),
              slot_bg,
              3.0,
          )

          # Thumbnail image and optional crop scrim.
          thumb = self._thumb_textures.get(frame.uid)
          if thumb is not None and thumb[0]:
            fh, fw = frame.pixels.shape[:2]
            t_scale = min(
                slot_w / max(1.0, float(fw)), slot_h / max(1.0, float(fh))
            )
            iw = fw * t_scale
            ih = fh * t_scale
            ix = sx + (slot_w - iw) * 0.5
            iy = sy + (slot_h - ih) * 0.5
            imgui.SetCursorScreenPos(imgui.Vec2(ix, iy))
            imgui.Image(thumb[0], imgui.Vec2(iw, ih))
            thumb_crop = prompt_composer.normalize_crop(frame.crop, fw, fh)
            if thumb_crop is not None:
              thumb_rect = _ImageRect(imgui.Vec2(ix, iy), fw, fh, t_scale)
              _draw_crop_scrim(dl, thumb_rect, thumb_crop)

          # Note-count badge and corner remove button.
          if note_count > 0:
            pill_text = f'{ux.ICON_FA_COMMENT} {note_count}'
            pts = imgui.CalcTextSize(pill_text)
            pw = pts.x + 8.0
            ph = pts.y + 2.0
            px = sx + 2.0
            py = sy + 2.0
            dl.AddRectFilled(
                imgui.Vec2(px, py),
                imgui.Vec2(px + pw, py + ph),
                pill_bg,
                ph * 0.5,
            )
            dl.AddText(imgui.Vec2(px + 4.0, py + 1.0), pill_fg, pill_text)

          imgui.SetCursorScreenPos(
              imgui.Vec2(sx + slot_w - close_sz - 2.0, sy + 2.0)
          )
          if imgui_widgets.close_icon_button(
              '##remove_thumb',
              close_sz,
              rest_bg=close_rest_bg,
              hover_bg=close_hover_bg,
              rest_icon=close_rest_fg,
              hover_icon=close_hover_fg,
          ):
            remove_frame_idx = idx
          imgui.SetItemTooltip(f'Remove Frame {idx + 1}')
          imgui.EndGroup()
          imgui.PopID()

        # Keep the active thumbnail scrolled into view or follow mouse wheel.
        total_strip_w = (
            len(frames) * card_w + max(0, len(frames) - 1) * card_gap
        )
        max_scroll = max(0.0, total_strip_w - strip_w)
        if self._scroll_to_active_thumb:
          card_left = self._active_index * (card_w + card_gap)
          card_right = card_left + card_w
          cur_scroll = float(imgui.GetScrollX())
          if max_scroll <= 0.0:
            imgui.SetScrollX(0.0)
          elif card_left < cur_scroll or card_right > cur_scroll + strip_w:
            target = min(
                max_scroll, max(0.0, card_left - (strip_w - card_w) * 0.5)
            )
            imgui.SetScrollX(target)
          self._scroll_to_active_thumb = False
        elif max_scroll > 0.0 and imgui.IsWindowHovered(
            int(imgui.HoveredFlags.ChildWindows)
        ):
          wheel = float(imgui.GetIO().MouseWheel)
          if wheel != 0.0:
            step = (card_w + card_gap) * 0.75
            next_scroll = float(imgui.GetScrollX()) - wheel * step
            imgui.SetScrollX(min(max_scroll, max(0.0, next_scroll)))

        if remove_frame_idx is not None:
          self._remove_frame(remove_frame_idx)
      imgui.EndChild()

      # Right navigation button.
      self._draw_strip_nav_button(
          imgui.Vec2(bar_origin.x + bar_w - btn_sz, bar_origin.y),
          imgui.Vec2(btn_sz, card_h),
          f'{ux.ICON_FA_CHEVRON_RIGHT}###PromptComposerNextFrame',
          'Next frame (Right arrow)',
          target=self._active_index + 1,
      )

  def _draw_marker(
      self,
      dl: imgui.DrawList,
      marker: prompt_composer.Marker,
      geom: prompt_composer.MarkerGeometry,
      rect: _ImageRect,
      *,
      highlighted: bool,
      hover_pos: imgui.Vec2 | None = None,
  ) -> bool:
    """Draws one solid-color marker on ``dl`` and returns if it is hovered."""
    img_x, img_y, scale = float(rect.pos.x), float(rect.pos.y), rect.scale
    tx = img_x + geom.tx * scale
    ty = img_y + geom.ty * scale
    radius = _display_marker_radius(geom.radius * scale)
    fill_col = imgui.GetColorU32(_rgb_to_vec4(marker.color))
    text_col = imgui.GetColorU32(
        _rgb_to_vec4(prompt_composer.contrast_text_rgb(marker.color))
    )
    label = str(marker.number)

    cx = img_x + geom.cx * scale
    cy = img_y + geom.cy * scale
    if highlighted:
      radius += 1.5

    # Only paths need screen-space vertices for drawing and hit testing.
    screen_pts: list[_Point] = []
    path_thick = 0.0
    if len(geom.path) >= 2:
      path_thick = max(
          _PATH_MIN_DISPLAY_THICK,
          prompt_composer.path_thickness(geom.radius) * scale,
      ) + (1.5 if highlighted else 0.0)
      screen_pts = [
          (img_x + px * scale, img_y + py * scale) for px, py in geom.path
      ]
      dl.AddPolyline(
          [imgui.Vec2(px, py) for px, py in screen_pts],
          fill_col,
          path_thick,
          0,
      )
      dl.AddCircleFilled(
          imgui.Vec2(*screen_pts[-1]), path_thick * 0.5, fill_col, 12
      )

    # Recompute the base for the display radius, keeping the tip at the click.
    if geom.triangle is not None:
      dist = math.hypot(tx - cx, ty - cy)
      if dist > 1e-3:
        tip, left, right = prompt_composer.pointer_triangle(
            (tx, ty), (cx, cy), radius, dist
        )
        dl.AddTriangleFilled(
            imgui.Vec2(*tip), imgui.Vec2(*left), imgui.Vec2(*right), fill_col
        )

    dl.AddCircleFilled(imgui.Vec2(cx, cy), radius, fill_col, 32)
    text_size = imgui.CalcTextSize(label)
    dl.AddText(
        imgui.Vec2(cx - text_size.x * 0.5, cy - text_size.y * 0.5),
        text_col,
        label,
    )

    # Include the pointer tip and a small margin around thin strokes.
    if hover_pos is None:
      return False
    hit_badge = math.hypot(hover_pos.x - cx, hover_pos.y - cy) <= radius + 2.0
    hit_tip = (
        geom.triangle is not None
        and math.hypot(hover_pos.x - tx, hover_pos.y - ty) <= 8.0
    )
    hit_path = len(screen_pts) >= 2 and prompt_composer.point_near_polyline(
        float(hover_pos.x),
        float(hover_pos.y),
        screen_pts,
        (path_thick * 0.5 + 4.0) ** 2,
    )
    return hit_badge or hit_tip or hit_path

  def _build_image_canvas_gui(
      self, frame: prompt_composer.AnnotationFrame, width: float, height: float
  ) -> int | None:
    """Builds the interactive image pane and returns any hovered marker uid."""
    hovered_uid: int | None = None
    with imgui_widgets.card_child(
        '##PromptComposerCanvasPane', imgui.Vec2(width, height)
    ) as ok:
      if not ok:
        return None
      # Fit the image into the available canvas area.
      avail = imgui.GetContentRegionAvail()
      caption_h = imgui.GetTextLineHeight() + 4.0
      img_h, img_w = frame.pixels.shape[:2]
      area_w = max(32.0, float(avail.x))
      area_h = max(32.0, float(avail.y) - caption_h)
      pad = 24.0 if area_w > 128.0 and area_h > 128.0 else 4.0
      scale = min((area_w - 2.0 * pad) / img_w, (area_h - 2.0 * pad) / img_h)
      scale = max(1e-3, scale)
      disp_w = img_w * scale
      disp_h = img_h * scale
      origin = imgui.GetCursorScreenPos()
      img_x = origin.x + (area_w - disp_w) * 0.5
      img_y = origin.y + (area_h - disp_h) * 0.5
      img_rect = _ImageRect(imgui.Vec2(img_x, img_y), img_w, img_h, scale)
      dl = imgui.GetWindowDrawList()

      # Checkerboard backdrop and frame border.
      dl.AddRectFilled(
          origin,
          imgui.Vec2(origin.x + area_w, origin.y + area_h),
          imgui.GetColorU32(imgui.Col.Border),
      )
      vp_x = origin.x + 1.0
      vp_y = origin.y + 1.0
      vp_w = max(1.0, area_w - 2.0)
      vp_h = max(1.0, area_h - 2.0)
      if self._checker_tex_id:
        tile_sz = float(_CHECKER_TILE_SIZE)
        x_end = vp_x + vp_w
        y_end = vp_y + vp_h
        imgui.PushClipRect(
            imgui.Vec2(vp_x, vp_y), imgui.Vec2(x_end, y_end), True
        )
        ty_pos = vp_y
        while ty_pos < y_end:
          tile_h = min(tile_sz, y_end - ty_pos)
          v1 = tile_h / tile_sz
          tx_pos = vp_x
          while tx_pos < x_end:
            tile_w = min(tile_sz, x_end - tx_pos)
            imgui.SetCursorScreenPos(imgui.Vec2(tx_pos, ty_pos))
            imgui.Image(
                self._checker_tex_id,
                imgui.Vec2(tile_w, tile_h),
                imgui.Vec2(0.0, 0.0),
                imgui.Vec2(tile_w / tile_sz, v1),
            )
            tx_pos += tile_sz
          ty_pos += tile_sz
        imgui.PopClipRect()
      else:
        dl.AddRectFilled(
            imgui.Vec2(vp_x, vp_y),
            imgui.Vec2(vp_x + vp_w, vp_y + vp_h),
            imgui.GetColorU32(imgui.Col.FrameBg),
        )

      # Frame image (or placeholder while its preview texture uploads).
      muted = imgui.GetStyleColorVec4(imgui.Col.TextDisabled)
      dl.AddRectFilled(
          imgui.Vec2(img_x - 1.0, img_y - 1.0),
          imgui.Vec2(img_x + disp_w + 1.0, img_y + disp_h + 1.0),
          imgui.GetColorU32(imgui.Vec4(muted.x, muted.y, muted.z, 0.45)),
      )
      preview = self._preview_textures.get(
          frame.uid
      ) or self._thumb_textures.get(frame.uid)
      imgui.SetCursorScreenPos(img_rect.pos)
      if preview is not None and preview[0]:
        imgui.Image(preview[0], imgui.Vec2(disp_w, disp_h))
      else:
        dl.AddRectFilled(
            img_rect.pos,
            imgui.Vec2(img_x + disp_w, img_y + disp_h),
            imgui.GetColorU32(imgui.Col.FrameBg),
        )

      # Invisible canvas hit target and hover cursor (excluding floating bar).
      bar_btn_h = float(
          math.floor(max(24.0, float(imgui.GetFrameHeight()) + 2.0))
      )
      bar_btn_w = bar_btn_h + 4.0
      bar_pad_x, bar_pad_y = 6.0, 4.0
      bar_w = bar_pad_x * 2.0 + len(_MARKER_STYLE_ITEMS) * bar_btn_w
      bar_h = bar_pad_y * 2.0 + bar_btn_h
      show_toolbar = vp_w >= bar_w + 8.0 and vp_h >= bar_h + 16.0
      bar_x = float(math.floor(vp_x + (vp_w - bar_w) * 0.5))
      bar_y = float(math.floor(vp_y + 8.0))
      mouse_pos = imgui.GetMousePos()
      over_toolbar = show_toolbar and (
          bar_x - 2.0 <= mouse_pos.x <= bar_x + bar_w + 2.0
          and bar_y - 2.0 <= mouse_pos.y <= bar_y + bar_h + 2.0
      )
      imgui.SetCursorScreenPos(imgui.Vec2(vp_x, vp_y))
      imgui.SetNextItemAllowOverlap()
      imgui.InvisibleButton('##ImageCanvas', imgui.Vec2(vp_w, vp_h))
      canvas_hovered = bool(imgui.IsItemHovered()) and not over_toolbar
      active_crop = prompt_composer.normalize_crop(frame.crop, img_w, img_h)
      if self._crop_drag is not None and self._crop_drag.frame_uid != frame.uid:
        self._crop_drag = None

      in_checkered = (
          mouse_pos.x < img_x
          or mouse_pos.x > img_x + disp_w
          or mouse_pos.y < img_y
          or mouse_pos.y > img_y + disp_h
      )

      # Activation can occur even if the item is not hovered this frame.
      pressed = imgui.IsItemActivated() and not over_toolbar
      idle = self._draft_marker is None and self._crop_drag is None
      hover_crop_edges: tuple[str, ...] = ()
      if idle and (canvas_hovered or pressed):
        hover_crop_edges = _hit_test_crop_edges(
            mouse_pos, img_rect, active_crop
        )
        if canvas_hovered:
          imgui.SetMouseCursor(
              _crop_cursor(hover_crop_edges)
              if hover_crop_edges
              else imgui.MouseCursor.Hand
          )
      elif self._crop_drag is not None:
        imgui.SetMouseCursor(_crop_cursor(self._crop_drag.edges))

      # Start a crop-edge drag or a new draft marker on press.
      if pressed and idle:
        if hover_crop_edges:
          self._crop_drag = _CropDrag(
              frame_uid=frame.uid,
              edges=hover_crop_edges,
              origin_crop=active_crop,
              start_pos=(float(mouse_pos.x), float(mouse_pos.y)),
              started_in_checkered=in_checkered,
          )
        else:
          rx0, ry0, rx1, ry1 = active_crop or (0, 0, img_w, img_h)
          ix = min(rx1 - 1.0, max(float(rx0), (mouse_pos.x - img_x) / scale))
          iy = min(ry1 - 1.0, max(float(ry0), (mouse_pos.y - img_y) / scale))
          path: tuple[_Point, ...] = ()
          if self._marker_style == prompt_composer.MarkerStyle.PATH:
            path = ((ix, iy),)
          self._draft_marker = prompt_composer.Marker(
              uid=self._alloc_uid(),
              number=self._next_marker_number,
              x=ix,
              y=iy,
              color=prompt_composer.pick_marker_color(
                  [m.color for m in frame.markers]
              ),
              style=self._marker_style,
              path=path,
          )

      # A drag belongs to either a crop edge or a marker, never both.
      drag = self._crop_drag
      draft = self._draft_marker
      if drag is not None or draft is not None:
        cancel = imgui.IsMouseClicked(imgui.MouseButton.Right) or (
            imgui.IsKeyPressed(imgui.Key.Escape, False)
        )
        released = not imgui.IsMouseDown(imgui.MouseButton.Left)
        if drag is not None:
          active_crop = (
              drag.origin_crop
              if cancel
              else _drag_crop(drag, img_rect, mouse_pos, in_checkered, released)
          )
          frame.crop = active_crop
        elif draft is not None and not cancel:
          _drag_marker(draft, img_rect, mouse_pos, active_crop)
          if released:
            frame.markers.append(draft)
            # Only a committed note uses up its number; a cancelled draft
            # leaves it for the next note.
            self._next_marker_number += 1
            self._focus_marker_uid = draft.uid
            self._scroll_marker_uid = draft.uid
            self._scroll_marker_frames = 2
        if cancel or released:
          self._draft_marker = None
          self._crop_drag = None

      # Dimmed crop scrim, borders, and edge grip handles.
      highlighted_edges = (
          self._crop_drag.edges
          if self._crop_drag is not None
          else hover_crop_edges
      )
      accent_col = imgui.GetColorU32(imgui.Col.ButtonActive)
      if active_crop is not None or highlighted_edges:
        if active_crop is not None:
          rx0, ry0, rx1, ry1 = active_crop
          cx0, cy0, cx1, cy1 = _draw_crop_scrim(dl, img_rect, active_crop)
        else:
          rx0, ry0, rx1, ry1 = 0, 0, img_w, img_h
          cx0, cy0, cx1, cy1 = img_x, img_y, img_x + disp_w, img_y + disp_h
        edge_specs = (
            ('top', (cx0, cy0), (cx1, cy0), ry0 > 0, True),
            ('bottom', (cx0, cy1), (cx1, cy1), ry1 < img_h, True),
            ('left', (cx0, cy0), (cx0, cy1), rx0 > 0, False),
            ('right', (cx1, cy0), (cx1, cy1), rx1 < img_w, False),
        )
        cropped_col = imgui.GetColorU32(imgui.Vec4(1.0, 1.0, 1.0, 0.90))
        edge_soft_col = imgui.GetColorU32(imgui.Vec4(1.0, 1.0, 1.0, 0.35))
        for name, p0, p1, is_cropped, is_horiz in edge_specs:
          is_hot = name in highlighted_edges
          if active_crop is None and not is_hot:
            continue
          col = (
              accent_col
              if is_hot
              else (cropped_col if is_cropped else edge_soft_col)
          )
          thickness = (
              (2.5 if active_crop is not None else 2.0)
              if is_hot
              else (1.5 if is_cropped else 1.0)
          )
          dl.AddLine(imgui.Vec2(*p0), imgui.Vec2(*p1), col, thickness)
          if is_cropped:
            mx_e = (p0[0] + p1[0]) * 0.5
            my_e = (p0[1] + p1[1]) * 0.5
            span = min(
                24.0,
                (abs(p1[0] - p0[0]) if is_horiz else abs(p1[1] - p0[1])) * 0.5,
            )
            if span >= 6.0:
              half = span * 0.5
              dx, dy = (half, 2.0) if is_horiz else (2.0, half)
              dl.AddRectFilled(
                  imgui.Vec2(mx_e - dx, my_e - dy),
                  imgui.Vec2(mx_e + dx, my_e + dy),
                  col,
                  2.0,
              )

      # Draw committed markers and track which one is hovered.
      hover_pos = (
          mouse_pos if (canvas_hovered and self._draft_marker is None) else None
      )
      for marker in frame.markers:
        geom = prompt_composer.compute_marker_geometry(marker, img_w, img_h)
        if self._draw_marker(
            dl,
            marker,
            geom,
            img_rect,
            highlighted=marker.uid == self._hovered_marker_uid,
            hover_pos=hover_pos,
        ):
          hovered_uid = marker.uid

      # Draw any draft marker and pick the status hint below the canvas.
      if self._marker_style == prompt_composer.MarkerStyle.PATH:
        add_hint = 'Click and drag on image to draw a path'
      else:
        add_hint = 'Click image to add a note (drag away to offset)'
      if self._crop_drag is not None:
        if active_crop is not None:
          rx0, ry0, rx1, ry1 = active_crop
          hint = (
              f'Cropping {rx1 - rx0}x{ry1 - ry0} px - release to apply,'
              ' right-click to cancel.'
          )
        else:
          hint = (
              'Full image (no crop) - release to apply, right-click to cancel.'
          )
      elif self._draft_marker is not None:
        draft_geom = prompt_composer.compute_marker_geometry(
            self._draft_marker, img_w, img_h
        )
        self._draw_marker(
            dl, self._draft_marker, draft_geom, img_rect, highlighted=False
        )
        tx, ty = draft_geom.target_px
        num = self._draft_marker.number
        if self._draft_marker.style == prompt_composer.MarkerStyle.PATH:
          hint = (
              f'Drawing #{num} from ({tx}, {ty}) - drag to extend path,'
              ' release to commit.'
          )
        else:
          hint = (
              f'Placing #{num} at ({tx}, {ty}) - drag away to place badge,'
              ' release to commit.'
          )
      elif active_crop is not None:
        hint = (
            f'{add_hint}; drag crop edges to adjust or click border to reset.'
        )
      else:
        hint = f'{add_hint}; drag from the checkered border to crop.'

      # Floating tool overlay centered near the top of the checkered canvas.
      if show_toolbar:
        self._build_canvas_toolbar_gui(
            imgui.Vec2(bar_x, bar_y),
            imgui.Vec2(bar_w, bar_h),
            imgui.Vec2(bar_btn_w, bar_btn_h),
            pad=(bar_pad_x, bar_pad_y),
        )

      imgui.SetCursorScreenPos(imgui.Vec2(origin.x, origin.y + area_h + 4.0))
      ux.text_disabled(hint)
    return hovered_uid

  def _build_canvas_toolbar_gui(
      self,
      pos: imgui.Vec2,
      size: imgui.Vec2,
      btn_size: imgui.Vec2,
      *,
      pad: tuple[float, float],
  ) -> None:
    """Draws the floating top-center segmented radio toolbar over the canvas."""
    dl = imgui.GetWindowDrawList()
    bx, by = float(pos.x), float(pos.y)
    bw, bh = float(size.x), float(size.y)
    pad_x, pad_y = pad
    # Subtle drop shadow so the toolbar lifts cleanly off the checkerboard.
    shadow_alpha = 0.14 if ux.has_light_background() else 0.34
    dl.AddRectFilled(
        imgui.Vec2(bx - 1.0, by + 1.0),
        imgui.Vec2(bx + bw + 1.0, by + bh + 3.0),
        imgui.GetColorU32(imgui.Vec4(0.0, 0.0, 0.0, shadow_alpha)),
        7.0,
    )
    popup = imgui.GetStyleColorVec4(imgui.Col.PopupBg)
    bg_col = imgui.GetColorU32(imgui.Vec4(popup.x, popup.y, popup.z, 0.96))
    p_max = imgui.Vec2(bx + bw, by + bh)
    dl.AddRectFilled(pos, p_max, bg_col, 6.0)
    dl.AddRect(pos, p_max, imgui.GetColorU32(imgui.Col.Border), 6.0, 1.0)

    # The selected tool affects only new markers.
    styles = [style for style, _, _ in _MARKER_STYLE_ITEMS]
    imgui.SetCursorScreenPos(imgui.Vec2(bx + pad_x, by + pad_y))
    self._marker_style = styles[
        _icon_radio(
            '##ToolMarkerStyle',
            [ux.RadioSegment(tooltip=tip) for _, _, tip in _MARKER_STYLE_ITEMS],
            styles.index(self._marker_style),
            btn_size,
            [icon for _, icon, _ in _MARKER_STYLE_ITEMS],
        )
    ]

  def _build_notes_pane_gui(
      self, frame: prompt_composer.AnnotationFrame, size: imgui.Vec2
  ) -> int | None:
    """Builds separate Frame Note and Pixel Notes cards sized to ``size``."""
    width, height = float(size.x), float(size.y)
    hovered_uid: int | None = None
    pane_origin = imgui.GetCursorScreenPos()
    pane_x = float(pane_origin.x)
    pane_bottom_y = float(pane_origin.y) + height
    line_h = imgui.GetTextLineHeight()
    frame_pad_y = max(4.0, imgui.GetFrameHeight() - line_h)
    multiline_flags = int(imgui.InputTextFlags.WordWrap)
    frame_box_h = min(
        line_h * 5.0 + frame_pad_y,
        max(line_h * 2.0 + frame_pad_y, height * 0.45 - 38.0),
    )

    # Frame-level note card.
    with imgui_widgets.card_child(
        '##PromptComposerFrameNoteCard',
        imgui.Vec2(width, 0),
        auto_resize_y=True,
    ) as ok:
      if ok:
        imgui.SeparatorText('Frame Note###PromptComposerFrameHeading')
        imgui.SetItemTooltip(
            f'Frame {self._active_index + 1}/{len(self._frames)}'
            f' (t={frame.sim_time:.3f}s)\n'
            'Write a note about this entire frame,\n'
            'included above the pixel notes below.'
        )
        _, frame.note = imgui.InputTextMultiline(
            f'##PromptComposerFrameNote_{frame.uid}',
            frame.note,
            imgui.Vec2(-1, frame_box_h),
            multiline_flags,
        )
        imgui_widgets.draw_multiline_hint(
            frame.note, 'Add a note about this whole frame...'
        )

    # Scrollable list of per-pixel note cards.
    next_y = float(imgui.GetCursorScreenPos().y) + 4.0
    imgui.SetCursorScreenPos(imgui.Vec2(pane_x, next_y))
    pixel_h = max(60.0, pane_bottom_y - next_y)
    with imgui_widgets.card_child(
        '##PromptComposerPixelNotesCard', imgui.Vec2(width, pixel_h)
    ) as ok:
      if not ok:
        return None

      imgui.SeparatorText('Pixel Notes###PromptComposerLabelsHeading')
      imgui.PushStyleColor(imgui.Col.ChildBg, imgui.Vec4(0.0, 0.0, 0.0, 0.0))
      try:
        if not imgui.BeginChild(
            '##PromptComposerPixelNotesList', imgui.Vec2(-1, -1)
        ):
          return None

        if not frame.markers:
          if self._marker_style == prompt_composer.MarkerStyle.PATH:
            empty_msg = (
                'Click and drag on the image to draw a path and attach a note'
                ' at its starting point.'
            )
          else:
            empty_msg = (
                'Click a point on the image to attach a note to that pixel'
                ' coordinate (drag away before releasing to offset the badge).'
            )
          ux.text_disabled(empty_msg, wrapped=True)
          return None

        img_h, img_w = frame.pixels.shape[:2]
        active_crop = prompt_composer.normalize_crop(frame.crop, img_w, img_h)
        remove_idx: int | None = None
        label_box_h = line_h * 3.0 + frame_pad_y

        # Remove after the loop: popping inside it would skip the next card.
        for idx, marker in enumerate(frame.markers):
          geom = prompt_composer.compute_marker_geometry(marker, img_w, img_h)
          is_hovered = marker.uid == self._hovered_marker_uid
          wants_focus = self._focus_marker_uid == marker.uid
          wants_scroll = wants_focus or (
              self._scroll_marker_uid == marker.uid
              and self._scroll_marker_frames > 0
          )
          imgui.PushID(marker.uid)
          imgui.PushStyleColor(
              imgui.Col.Border,
              _rgb_to_vec4(marker.color, 1.0 if is_hovered else 0.78),
          )
          imgui.PushStyleColor(
              imgui.Col.ChildBg,
              _rgb_to_vec4(marker.color, 0.20 if is_hovered else 0.12),
          )
          imgui.PushStyleVar(
              imgui.StyleVar.ChildBorderSize, 2.0 if is_hovered else 1.5
          )
          try:
            with imgui_widgets.card_child(
                '##card', imgui.Vec2(-1, 0), auto_resize_y=True, rounding=6.0
            ) as visible:
              if visible:
                if _draw_note_header(marker, geom.target_px, active_crop):
                  remove_idx = idx

                # Multiline note editor and hover highlight.
                if wants_focus:
                  imgui.SetKeyboardFocusHere()
                  self._focus_marker_uid = None
                _, marker.text = imgui.InputTextMultiline(
                    '##text',
                    marker.text,
                    imgui.Vec2(-1, label_box_h),
                    multiline_flags,
                )
                if imgui.IsItemActive() or imgui.IsWindowHovered(
                    int(imgui.HoveredFlags.ChildWindows)
                ):
                  hovered_uid = marker.uid
            # Scroll the outer notes list (not the card child), even when a new
            # card starts clipped below the viewport. Keep scrolling for one
            # extra frame so auto_resize_y can finish sizing, then clear so a
            # permanently hidden card does not keep scrolling every frame.
            if wants_scroll:
              imgui.SetScrollHereY(0.8)
              if self._scroll_marker_uid == marker.uid:
                self._scroll_marker_frames -= 1
                if self._scroll_marker_frames <= 0:
                  self._clear_marker_focus()
          finally:
            imgui.PopStyleVar()
            imgui.PopStyleColor(2)
            imgui.PopID()
          imgui.Spacing()

        if remove_idx is not None:
          frame.markers.pop(remove_idx)
      finally:
        imgui.EndChild()
        imgui.PopStyleColor()
    return hovered_uid

  def _build_preview_drawer_gui(
      self,
      origin: imgui.Vec2,
      splitter_h: float,
      preview_h: float,
      height_bounds: tuple[float, float],
  ) -> None:
    """Builds the vertically resizable read-only copy preview drawer."""
    origin_x, top_y = float(origin.x), float(origin.y)
    min_h, max_h = height_bounds

    # Top resize handle and centered grip pill.
    imgui.SetCursorScreenPos(origin)
    splitter_w = max(1.0, float(imgui.GetContentRegionAvail().x))
    res = imgui_widgets.drag_splitter(
        (
            imgui_widgets.SplitterSegment(
                '##PromptComposerPreviewSplitter',
                origin_x,
                top_y,
                splitter_w,
                splitter_h,
            ),
        ),
        vertical=False,
        value=self._preview_height,
        min_val=min_h,
        max_val=max_h,
        anchor=self._preview_drag,
        check_hover_rect=False,
        invert=True,
        tooltip='Drag up or down to resize preview.',
    )
    self._preview_drag = res.anchor
    self._preview_height = res.value

    # Subtle centered grip pill so the resize handle is discoverable.
    grip_w = 40.0
    mid_x = origin_x + splitter_w * 0.5
    mid_y = top_y + splitter_h * 0.5
    imgui.GetWindowDrawList().AddRectFilled(
        imgui.Vec2(mid_x - grip_w * 0.5, mid_y - 2.0),
        imgui.Vec2(mid_x + grip_w * 0.5, mid_y + 2.0),
        imgui.GetColorU32(
            imgui.Col.SeparatorActive
            if res.active
            else (
                imgui.Col.SeparatorHovered
                if res.hovered
                else imgui.Col.TextDisabled
            )
        ),
        2.0,
    )

    # Read-only prompt preview box.
    imgui.SetCursorScreenPos(imgui.Vec2(origin_x, top_y + splitter_h))
    preview_text = self._build_preview_text(self._frames)
    ro_flags = int(imgui.InputTextFlags.ReadOnly) | int(
        imgui.InputTextFlags.WordWrap
    )
    imgui.InputTextMultiline(
        '##PromptComposerCopiedText',
        preview_text,
        imgui.Vec2(-1, max(40.0, preview_h - 4.0)),
        ro_flags,
    )

  def _build_modal_footer_gui(self, origin: imgui.Vec2) -> None:
    """Builds the bottom-pinned modal footer (status left, actions right)."""
    origin_x, top_y = float(origin.x), float(origin.y)
    imgui.SetCursorScreenPos(origin)
    imgui.Separator()
    imgui.SetCursorScreenPos(imgui.Vec2(origin_x, top_y + 6.0))

    footer_flags = int(imgui.TableFlags.SizingStretchProp) | int(
        imgui.TableFlags.NoPadOuterX
    )
    if imgui.BeginTable('##PromptComposerFooter', 2, footer_flags):
      imgui.TableSetupColumn(
          'Left', int(imgui.TableColumnFlags.WidthStretch), 1.0
      )
      imgui.TableSetupColumn('Right', int(imgui.TableColumnFlags.WidthFixed))
      imgui.TableNextRow()
      # Left column: save status or slow-capture indicator.
      imgui.TableNextColumn()
      slow_text = self._slow_capture_text()
      if self._status:
        imgui.AlignTextToFramePadding()
        self._build_status_text(single_line=True)
      elif slow_text:
        imgui.AlignTextToFramePadding()
        ux.text_disabled(slow_text)

      # Right column: preview toggle and primary copy button.
      imgui.TableNextColumn()
      pad_y = max(
          4.0, (imgui.GetFrameHeight() - imgui.GetTextLineHeight()) * 0.5
      )
      btn_pad_x = max(12.0, pad_y * 2.5)
      toggle_w = (
          max(
              imgui.CalcTextSize('Preview Prompt').x,
              imgui.CalcTextSize('Hide Preview').x,
          )
          + btn_pad_x * 2.0
      )
      toggle_label = (
          'Hide Preview###PromptComposerToggleText'
          if self._show_copied_text
          else 'Preview Prompt###PromptComposerToggleText'
      )
      imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(0.0, 0.0, 0.0, 0.0))
      imgui.PushStyleVar(imgui.StyleVar.FrameBorderSize, 1.0)
      imgui.PushStyleVar(
          imgui.StyleVar.FramePadding, imgui.Vec2(btn_pad_x, pad_y)
      )
      if imgui.Button(toggle_label, imgui.Vec2(toggle_w, 0.0)):
        self._show_copied_text = not self._show_copied_text
      imgui.PopStyleVar(2)
      imgui.PopStyleColor()
      imgui.SetItemTooltip(
          'Preview the text that will be copied\n'
          '(or select and copy it manually).'
      )
      imgui.SameLine(0.0, 8.0)
      accent = imgui.GetStyleColorVec4(imgui.Col.ButtonActive)
      accent_hover = imgui.Vec4(
          min(1.0, accent.x + 0.08),
          min(1.0, accent.y + 0.08),
          min(1.0, accent.z + 0.08),
          accent.w,
      )
      imgui.PushStyleColor(imgui.Col.Button, accent)
      imgui.PushStyleColor(imgui.Col.ButtonHovered, accent_hover)
      imgui.PushStyleColor(imgui.Col.ButtonActive, accent)
      imgui.PushStyleColor(imgui.Col.Text, _accent_text_vec4(accent))
      imgui.PushStyleVar(
          imgui.StyleVar.FramePadding, imgui.Vec2(btn_pad_x, pad_y)
      )
      saving = self._save_thread is not None
      imgui.BeginDisabled(saving)
      save_label = (
          'Saving...###PromptComposerSaveCopy'
          if saving
          else f'{_COPY_BUTTON_LABEL}###PromptComposerSaveCopy'
      )
      if imgui.Button(save_label):
        self._start_save_and_copy(self._frames)
      imgui.EndDisabled()
      imgui.PopStyleVar()
      imgui.PopStyleColor(4)
      imgui.SetItemTooltip(
          'Save PNG files to disk and copy paths,\n'
          'coordinates, and notes to the clipboard.'
      )
      imgui.EndTable()
