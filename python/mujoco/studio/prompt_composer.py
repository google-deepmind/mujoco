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
"""UI-free screenshot annotation, rasterization, PNG, and prompt helpers.

Holds the data types, marker and crop geometry, NumPy/zlib image encoding,
atomic export helpers, and prompt formatting shared by
``PromptComposerPlugin`` and non-GUI callers such as automated capture tools.
Depends only on the Python standard library and NumPy.
"""

from collections.abc import Sequence
import dataclasses
import enum
import math
import os
import random
import stat
import struct
import tempfile
import zlib

import numpy as np

DEFAULT_TEMP_DIR_PREFIX = 'mujoco_studio_prompt_composer_'
MIN_CROP_DIM = 8
_PATH_THICK_SCALE = 0.22
_PATH_MIN_EXPORT_THICK = 3.5
# Keep uploaded RGBA preview textures safely below the web UI codec's 16 MiB
# message cap while leaving room for the texture header. This only affects modal
# display; saved PNGs keep the captured (or cropped) resolution.
# TODO(matijak): Add an optional export max-resolution selector (rescaling
# saved PNGs and mapping/reporting coordinates like crop does) so multi-frame
# motion captures can trade resolution for smaller images when cropping would
# cut out needed scene context.
MAX_TEXTURE_BYTES = 12 * 1024 * 1024

Point = tuple[float, float]
Rgb = tuple[int, int, int]
Rgba = tuple[float, float, float, float]
Crop = tuple[int, int, int, int]  # Half-open (x0, y0, x1, y1), image pixels.


class MarkerStyle(enum.StrEnum):
  """Visual style used to draw numbered markers on the canvas and in exports."""

  PIN = 'pin'
  PATH = 'path'


# Pleasant, distinct RGB colors assigned randomly per marker so labels stand out
# from each other across both dark UI and light 3D scenes.
MARKER_PALETTE: tuple[Rgb, ...] = (
    (220, 58, 58),  # red
    (245, 130, 32),  # orange
    (248, 200, 42),  # gold
    (154, 210, 44),  # lime
    (40, 168, 88),  # green
    (16, 166, 156),  # teal
    (64, 206, 236),  # cyan
    (42, 138, 236),  # sky blue
    (66, 92, 232),  # cobalt
    (132, 76, 230),  # violet
    (214, 58, 144),  # magenta
    (244, 118, 152),  # rose
)
_DEFAULT_MARKER_COLOR = MARKER_PALETTE[0]


def pick_marker_color(existing: Sequence[Rgb] = ()) -> Rgb:
  """Picks a random palette color, cycling through unused colors first."""
  used = set(existing)
  candidates = [c for c in MARKER_PALETTE if c not in used]
  if not candidates:
    last = existing[-1]
    candidates = [c for c in MARKER_PALETTE if c != last] or list(
        MARKER_PALETTE
    )
  return random.choice(candidates)


def contrast_text_rgb(rgb: Rgb) -> Rgb:
  """Returns pure black or white for the best perceptual contrast on ``rgb``."""

  def _linear(channel: int) -> float:
    c = channel / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4

  lum = (
      0.2126 * _linear(rgb[0])
      + 0.7152 * _linear(rgb[1])
      + 0.0722 * _linear(rgb[2])
  )
  # Use the ~0.36 perceptual (APCA) crossover rather than 0.179 so saturated
  # reds, blues, and greens get readable white digits while bright gold, lime,
  # and cyan get black.
  return (0, 0, 0) if lum > 0.36 else (255, 255, 255)


# Crisp 5x7 bitmap glyphs for baking marker numbers into saved PNGs without
# requiring an external imaging library.
_DIGIT_BITMAPS: dict[str, tuple[str, ...]] = {
    '0': ('.###.', '#...#', '#..##', '#.#.#', '##..#', '#...#', '.###.'),
    '1': ('..#..', '.##..', '..#..', '..#..', '..#..', '..#..', '.###.'),
    '2': ('.###.', '#...#', '....#', '..##.', '.#...', '#....', '#####'),
    '3': ('.###.', '#...#', '....#', '..##.', '....#', '#...#', '.###.'),
    '4': ('...#.', '..##.', '.#.#.', '#..#.', '#####', '...#.', '...#.'),
    '5': ('#####', '#....', '####.', '....#', '....#', '#...#', '.###.'),
    '6': ('.###.', '#....', '####.', '#...#', '#...#', '#...#', '.###.'),
    '7': ('#####', '....#', '...#.', '..#..', '.#...', '.#...', '.#...'),
    '8': ('.###.', '#...#', '#...#', '.###.', '#...#', '#...#', '.###.'),
    '9': ('.###.', '#...#', '#...#', '.####', '....#', '...#.', '.##..'),
}

_PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


@dataclasses.dataclass
class Marker:
  """A numbered marker targeting ``(x, y)`` with an optional offset badge."""

  uid: int
  # The label on the badge and in the prompt. Callers keep it permanent so
  # notes can cite each other by number across deletions.
  number: int
  x: float
  y: float
  circle_x: float | None = None
  circle_y: float | None = None
  color: Rgb = _DEFAULT_MARKER_COLOR
  text: str = ''
  style: MarkerStyle = MarkerStyle.PIN
  # Freehand stroke points in image pixels for PATH markers, starting at (x, y).
  path: tuple[Point, ...] = ()
  # Exact normalized RGBA once edited in the picker (None means color + 1.0).
  # Only the prompt reports it; drawing uses the opaque `color` so that a low
  # or zero alpha never hides a marker.
  rgba: Rgba | None = None


def marker_rgba(marker: Marker) -> Rgba:
  """Returns the marker's normalized ``(r, g, b, a)`` color in ``[0, 1]``."""
  if marker.rgba is not None:
    return marker.rgba
  return (
      marker.color[0] / 255.0,
      marker.color[1] / 255.0,
      marker.color[2] / 255.0,
      1.0,
  )


def _format_rgba(rgba: Rgba) -> str:
  return f'rgba({rgba[0]:.3f}, {rgba[1]:.3f}, {rgba[2]:.3f}, {rgba[3]:.3f})'


@dataclasses.dataclass
class AnnotationFrame:
  """One captured frame and its annotations."""

  uid: int
  pixels: np.ndarray
  sim_time: float = 0.0
  include_ui: bool = False
  note: str = ''
  markers: list[Marker] = dataclasses.field(default_factory=list)
  crop: Crop | None = None


@dataclasses.dataclass(frozen=True)
class MarkerGeometry:
  """Resolved label geometry, style-specific shape data, and target pixel."""

  cx: float
  cy: float
  tx: float
  ty: float
  radius: float
  triangle: tuple[Point, Point, Point] | None
  target_px: tuple[int, int]
  path: tuple[Point, ...] = ()


@dataclasses.dataclass(frozen=True)
class FrameSaveTask:
  """Immutable snapshot of one frame queued for background PNG export."""

  pixels: np.ndarray
  markers: tuple[Marker, ...]
  crop: Crop | None
  unmodified_path: str
  annotated_path: str | None


def normalize_crop(
    crop: Crop | None,
    width: int,
    height: int,
    *,
    min_dim: int = MIN_CROP_DIM,
) -> Crop | None:
  """Normalizes a half-open ``(x0, y0, x1, y1)`` crop to ``width`` x ``height``.

  Swaps inverted bounds, clamps to ``[0, width]`` and ``[0, height]``, and
  expands any side shorter than ``min(min_dim, extent)`` so interactive drag
  handles stay usable. A crop lying completely outside the image therefore
  clamps to a ``min_dim``-sized region along the nearest edge or corner;
  programmatic callers that want to reject disjoint crops should check bounds
  before calling.

  Args:
    crop: Half-open ``(x0, y0, x1, y1)`` pixel rectangle, or ``None``.
    width: Full image width in pixels.
    height: Full image height in pixels.
    min_dim: Minimum width and height of the returned crop (at least 1).

  Returns:
    The normalized crop tuple, or ``None`` if ``crop`` is ``None``, the image
    is empty, or the normalized crop covers the full image.

  Raises:
    ValueError: If ``min_dim`` is less than 1.
  """
  if min_dim < 1:
    raise ValueError(f'min_dim must be at least 1, got {min_dim}.')
  if crop is None or width <= 0 or height <= 0:
    return None
  x0, y0, x1, y1 = (int(v) for v in crop)
  if x0 > x1:
    x0, x1 = x1, x0
  if y0 > y1:
    y0, y1 = y1, y0
  x0 = min(width, max(0, x0))
  x1 = min(width, max(0, x1))
  y0 = min(height, max(0, y0))
  y1 = min(height, max(0, y1))
  min_w = min(min_dim, width)
  min_h = min(min_dim, height)
  if x1 - x0 < min_w:
    x1 = min(width, x0 + min_w)
    x0 = max(0, x1 - min_w)
  if y1 - y0 < min_h:
    y1 = min(height, y0 + min_h)
    y0 = max(0, y1 - min_h)
  if (x0, y0, x1, y1) == (0, 0, width, height):
    return None
  return (x0, y0, x1, y1)


def in_crop(x: int, y: int, crop: Crop) -> bool:
  """Returns whether integer pixel ``(x, y)`` lies in half-open ``crop``."""
  return crop[0] <= x < crop[2] and crop[1] <= y < crop[3]


def _segment_intersects_crop(p0: Point, p1: Point, crop: Crop) -> bool:
  """Returns whether segment ``p0``-``p1`` meets the inclusive crop pixels."""
  x0, y0, x1, y1 = (
      float(crop[0]),
      float(crop[1]),
      float(crop[2] - 1),
      float(crop[3] - 1),
  )
  dx, dy = p1[0] - p0[0], p1[1] - p0[1]
  t0, t1 = 0.0, 1.0
  for p, q in (
      (-dx, p0[0] - x0),
      (dx, x1 - p0[0]),
      (-dy, p0[1] - y0),
      (dy, y1 - p0[1]),
  ):
    if p == 0.0:
      if q < 0.0:
        return False
    else:
      r = q / p
      if p < 0.0:
        t0 = max(t0, r)
      else:
        t1 = min(t1, r)
      if t0 > t1:
        return False
  return True


def _marker_visible_in_crop(
    marker: Marker, geom: MarkerGeometry, crop: Crop
) -> bool:
  if in_crop(*geom.target_px, crop):
    return True
  if marker.style == MarkerStyle.PATH and len(marker.path) >= 2:
    return any(
        _segment_intersects_crop(a, b, crop)
        for a, b in zip(marker.path, marker.path[1:])
    )
  return False


def _shift_geometry(geom: MarkerGeometry, dx: int, dy: int) -> MarkerGeometry:
  """Translates full-frame geometry into crop space without clamping."""
  triangle = None
  if geom.triangle is not None:
    p0, p1, p2 = geom.triangle
    triangle = (
        (p0[0] - dx, p0[1] - dy),
        (p1[0] - dx, p1[1] - dy),
        (p2[0] - dx, p2[1] - dy),
    )
  return MarkerGeometry(
      cx=geom.cx - dx,
      cy=geom.cy - dy,
      tx=geom.tx - dx,
      ty=geom.ty - dy,
      radius=geom.radius,
      triangle=triangle,
      target_px=(geom.target_px[0] - dx, geom.target_px[1] - dy),
      path=tuple((px - dx, py - dy) for px, py in geom.path),
  )


def has_visible_markers(frame: AnnotationFrame) -> bool:
  """Returns whether any marker on ``frame`` is visible inside its crop."""
  if not frame.markers:
    return False
  height, width = frame.pixels.shape[:2]
  crop = normalize_crop(frame.crop, width, height)
  if crop is None:
    return True
  return any(
      _marker_visible_in_crop(
          marker, compute_marker_geometry(marker, width, height), crop
      )
      for marker in frame.markers
  )


def prepare_export_pixels_and_markers(
    pixels: np.ndarray, markers: Sequence[Marker], crop: Crop | None
) -> tuple[np.ndarray, list[tuple[Marker, MarkerGeometry]]]:
  """Returns cropped pixels and visible markers shifted into crop space."""
  height, width = pixels.shape[:2]
  norm = normalize_crop(crop, width, height)
  if norm is None:
    return pixels, [
        (m, compute_marker_geometry(m, width, height)) for m in markers
    ]
  x0, y0, x1, y1 = norm
  cropped = pixels[y0:y1, x0:x1]
  shifted: list[tuple[Marker, MarkerGeometry]] = []
  for marker in markers:
    geom = compute_marker_geometry(marker, width, height)
    if _marker_visible_in_crop(marker, geom, norm):
      shifted.append((marker, _shift_geometry(geom, x0, y0)))
  return cropped, shifted


def marker_radius(width: int, height: int) -> float:
  """Returns the marker circle radius in image pixels for an image size."""
  if width <= 0 or height <= 0:
    return 14.0
  return max(14.0, min(28.0, min(width, height) * 0.02))


def pointer_triangle(
    tip: Point, center: Point, radius: float, distance: float
) -> tuple[Point, Point, Point]:
  """Narrows the pointer at longer distances, in image or screen pixels."""
  ratio = max(1.0, distance / radius)
  half_base = min(radius * 0.58, max(radius * 0.30, radius * 1.15 / ratio))
  cx, cy = center
  dx = (cy - tip[1]) / distance * half_base
  dy = (tip[0] - cx) / distance * half_base
  return tip, (cx + dx, cy + dy), (cx - dx, cy - dy)


def path_thickness(radius: float) -> float:
  """Returns the fixed freehand stroke width in image pixels."""
  return max(_PATH_MIN_EXPORT_THICK, radius * _PATH_THICK_SCALE)


def point_near_polyline(
    px: float, py: float, points: Sequence[Point], tol_sq: float
) -> bool:
  """Returns whether ``(px, py)`` lies within ``sqrt(tol_sq)`` of ``points``."""
  for (ax, ay), (bx, by) in zip(points, points[1:]):
    ex, ey = bx - ax, by - ay
    denom = ex * ex + ey * ey
    if denom <= 1e-12:
      dx, dy = px - ax, py - ay
    else:
      t = min(1.0, max(0.0, ((px - ax) * ex + (py - ay) * ey) / denom))
      dx, dy = px - (ax + ex * t), py - (ay + ey * t)
    if dx * dx + dy * dy <= tol_sq:
      return True
  return False


def compute_marker_geometry(
    marker: Marker, width: int, height: int
) -> MarkerGeometry:
  """Computes label center, shape data, and clamped target pixel."""
  max_x = max(0, width - 1)
  max_y = max(0, height - 1)
  tx = min(float(max_x), max(0.0, float(marker.x)))
  ty = min(float(max_y), max(0.0, float(marker.y)))
  radius = marker_radius(width, height)

  # Badge centered on the target; each style replaces only what differs.
  centered = MarkerGeometry(
      cx=tx,
      cy=ty,
      tx=tx,
      ty=ty,
      radius=radius,
      triangle=None,
      target_px=(int(round(tx)), int(round(ty))),
  )
  if marker.style == MarkerStyle.PATH:
    # Keep shifted path vertices unclamped so cropped strokes clip at edges.
    return dataclasses.replace(centered, path=marker.path)
  if marker.circle_x is None or marker.circle_y is None:
    return centered

  cx = min(float(max_x), max(0.0, float(marker.circle_x)))
  cy = min(float(max_y), max(0.0, float(marker.circle_y)))
  # A short drag keeps the badge centered on the clicked pixel.
  dist = math.hypot(tx - cx, ty - cy)
  if dist <= radius * 0.99:
    return centered
  triangle = pointer_triangle((tx, ty), (cx, cy), radius, dist)
  return dataclasses.replace(centered, cx=cx, cy=cy, triangle=triangle)


def _validate_image_array(pixels: np.ndarray) -> np.ndarray:
  """Validates and returns a positive-sized ``(H, W, 3|4)`` uint8 array."""
  arr = np.asarray(pixels, dtype=np.uint8)
  if arr.ndim != 3 or arr.shape[2] not in (3, 4):
    raise ValueError(
        f'Expected (H, W, 3) or (H, W, 4) image, got shape {arr.shape}.'
    )
  if arr.shape[0] <= 0 or arr.shape[1] <= 0:
    raise ValueError(f'Image dimensions must be positive, got {arr.shape[:2]}.')
  return arr


def _resize_rgb(rgb: np.ndarray, out_w: int, out_h: int) -> np.ndarray:
  """Resizes an ``(H, W, 3)`` uint8 image with bilinear interpolation."""
  in_h, in_w, _ = rgb.shape
  if out_w == in_w and out_h == in_h:
    return rgb

  # Map destination pixel centers to their two neighbors on each axis.
  ys = (np.arange(out_h, dtype=np.float32) + 0.5) * (in_h / out_h) - 0.5
  xs = (np.arange(out_w, dtype=np.float32) + 0.5) * (in_w / out_w) - 0.5
  ys = np.clip(ys, 0.0, in_h - 1.0)
  xs = np.clip(xs, 0.0, in_w - 1.0)
  y0 = np.floor(ys).astype(np.int32)
  x0 = np.floor(xs).astype(np.int32)
  y1 = np.minimum(y0 + 1, in_h - 1)
  x1 = np.minimum(x0 + 1, in_w - 1)

  # Interpolate horizontally, then vertically, without copying full rows.
  wy = (ys - y0)[:, None, None]
  wx = (xs - x0)[None, :, None]
  y0_col, y1_col = y0[:, None], y1[:, None]
  x0_row, x1_row = x0[None, :], x1[None, :]
  top = rgb[y0_col, x0_row] * (1.0 - wx) + rgb[y0_col, x1_row] * wx
  bot = rgb[y1_col, x0_row] * (1.0 - wx) + rgb[y1_col, x1_row] * wx
  return np.clip(top * (1.0 - wy) + bot * wy + 0.5, 0, 255).astype(np.uint8)


def downsample_rgba(
    pixels: np.ndarray,
    max_dim: int,
    max_bytes: int = MAX_TEXTURE_BYTES,
) -> tuple[bytes, int, int]:
  """Returns aspect-preserving RGBA8 bytes fitting max_dim and max_bytes."""
  if max_dim < 1:
    raise ValueError(f'max_dim must be >= 1, got {max_dim}.')
  if max_bytes < 4:
    raise ValueError(f'max_bytes must be >= 4, got {max_bytes}.')
  rgb = _validate_image_array(pixels)[..., :3]
  in_h, in_w, _ = rgb.shape
  scale = min(1.0, max_dim / float(max(in_w, in_h)))
  out_w = max(1, int(round(in_w * scale)))
  out_h = max(1, int(round(in_h * scale)))
  if out_w * out_h * 4 > max_bytes:
    byte_scale = math.sqrt(max_bytes / float(out_w * out_h * 4))
    out_w = max(1, int(math.floor(out_w * byte_scale)))
    out_h = max(1, int(math.floor(out_h * byte_scale)))
    # Clamping the shorter axis to 1 can leave the product above max_bytes.
    max_pixels = max(1, max_bytes // 4)
    if out_w * out_h > max_pixels:
      if out_w >= out_h:
        out_w = max(1, max_pixels // out_h)
      else:
        out_h = max(1, max_pixels // out_w)
  resized = _resize_rgb(rgb, out_w, out_h)
  rgba = np.empty((out_h, out_w, 4), dtype=np.uint8)
  rgba[..., :3] = resized
  rgba[..., 3] = 255
  return rgba.tobytes(), out_w, out_h


def _blend_alpha(
    canvas: np.ndarray, alpha: np.ndarray, color: np.ndarray
) -> None:
  """Alpha-composites ``color`` onto a float32 ``(h, w, 3)`` canvas in place."""
  a = np.clip(alpha, 0.0, 1.0)[..., None]
  canvas *= 1.0 - a
  canvas += color[None, None, :] * a


def _edge_dist_sq(
    vx: np.ndarray, vy: np.ndarray, ex: float, ey: float
) -> np.ndarray:
  """Returns squared distance from ``(vx, vy)`` to ``(0, 0)-(ex, ey)``."""
  denom = ex * ex + ey * ey
  if denom <= 1e-12:
    return vx * vx + vy * vy
  t = np.clip((vx * ex + vy * ey) / denom, 0.0, 1.0)
  dx = vx - ex * t
  dy = vy - ey * t
  return dx * dx + dy * dy


def _triangle_sdf(
    xx: np.ndarray,
    yy: np.ndarray,
    p0: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
) -> np.ndarray:
  """Computes signed distance to a 2D triangle (negative inside)."""
  e0x, e0y = p1[0] - p0[0], p1[1] - p0[1]
  e1x, e1y = p2[0] - p1[0], p2[1] - p1[1]
  e2x, e2y = p0[0] - p2[0], p0[1] - p2[1]
  v0x, v0y = xx - p0[0], yy - p0[1]
  v1x, v1y = xx - p1[0], yy - p1[1]
  v2x, v2y = xx - p2[0], yy - p2[1]
  d_sq = np.minimum(
      np.minimum(
          _edge_dist_sq(v0x, v0y, e0x, e0y), _edge_dist_sq(v1x, v1y, e1x, e1y)
      ),
      _edge_dist_sq(v2x, v2y, e2x, e2y),
  )
  orient = 1.0 if (e0x * e2y - e0y * e2x) >= 0.0 else -1.0
  c0 = orient * (v0x * e0y - v0y * e0x)
  c1 = orient * (v1x * e1y - v1y * e1x)
  c2 = orient * (v2x * e2y - v2y * e2x)
  inside = (c0 >= 0.0) & (c1 >= 0.0) & (c2 >= 0.0)
  distance = np.sqrt(d_sq)
  return np.where(inside, -distance, distance)


def _rasterize_digits(
    canvas: np.ndarray,
    origin: tuple[int, int],
    center: tuple[float, float],
    radius: float,
    label: str,
    text_rgb: np.ndarray,
) -> None:
  """Draws anti-aliased centered digits onto ``canvas``."""
  if not label:
    return
  x0, y0 = origin
  cx, cy = center
  # Pack the digit glyphs into a single binary bitmap mask.
  cols = 5
  rows = 7
  gap = 1
  total_cols = len(label) * cols + max(0, len(label) - 1) * gap
  # Fit the label's diagonal inside the badge circle so 4+ digits do not spill.
  cell = min(radius * 0.165, radius * 1.65 / math.hypot(total_cols, rows))
  mask = np.zeros((rows, total_cols), dtype=np.float32)
  for idx, ch in enumerate(label):
    glyph = _DIGIT_BITMAPS.get(ch)
    if glyph is None:
      continue
    col_off = idx * (cols + gap)
    for r, row_str in enumerate(glyph):
      for c, bit in enumerate(row_str):
        if bit == '#':
          mask[r, col_off + c] = 1.0

  text_w = total_cols * cell
  text_h = rows * cell
  left = cx - text_w * 0.5
  top = cy - text_h * 0.5
  h, w, _ = canvas.shape
  bx0 = max(0, int(math.floor(left - 1.0)) - x0)
  by0 = max(0, int(math.floor(top - 1.0)) - y0)
  bx1 = min(w, int(math.ceil(left + text_w + 1.0)) - x0)
  by1 = min(h, int(math.ceil(top + text_h + 1.0)) - y0)
  if bx1 <= bx0 or by1 <= by0:
    return
  yy, xx = np.mgrid[y0 + by0 : y0 + by1, x0 + bx0 : x0 + bx1].astype(np.float32)
  # 3x3 supersampling keeps thin bitmap strokes crisp across marker sizes.
  acc = np.zeros_like(xx)
  offsets = (-0.33, 0.0, 0.33)
  for sy in offsets:
    gy = np.floor((yy + sy - top) / cell).astype(np.int32)
    valid_y = (gy >= 0) & (gy < rows)
    gy_c = np.clip(gy, 0, rows - 1)
    for sx in offsets:
      gx = np.floor((xx + sx - left) / cell).astype(np.int32)
      valid = valid_y & (gx >= 0) & (gx < total_cols)
      acc += np.where(valid, mask[gy_c, np.clip(gx, 0, total_cols - 1)], 0.0)
  _blend_alpha(canvas[by0:by1, bx0:bx1], acc / 9.0, text_rgb)


def _accumulate_polyline_alpha(
    alpha: np.ndarray,
    origin: tuple[int, int],
    points: Sequence[Point],
    half_width: float,
) -> None:
  """Rasters round-capped segments into ``alpha`` using per-segment bounds."""
  ox, oy = origin
  roi_h, roi_w = alpha.shape
  pad = int(math.ceil(half_width + 1.0))
  for (ax, ay), (bx, by) in zip(points, points[1:]):
    sx0 = max(0, int(math.floor(min(ax, bx))) - pad - ox)
    sy0 = max(0, int(math.floor(min(ay, by))) - pad - oy)
    sx1 = min(roi_w, int(math.ceil(max(ax, bx))) + pad + 1 - ox)
    sy1 = min(roi_h, int(math.ceil(max(ay, by))) + pad + 1 - oy)
    if sx1 <= sx0 or sy1 <= sy0:
      continue
    yy, xx = np.mgrid[oy + sy0 : oy + sy1, ox + sx0 : ox + sx1].astype(
        np.float32
    )
    d_sq = _edge_dist_sq(xx - ax, yy - ay, bx - ax, by - ay)
    seg_alpha = np.clip(0.5 + half_width - np.sqrt(d_sq), 0.0, 1.0)
    np.maximum(alpha[sy0:sy1, sx0:sx1], seg_alpha, out=alpha[sy0:sy1, sx0:sx1])


def render_annotated_geometries(
    pixels: np.ndarray, items: Sequence[tuple[Marker, MarkerGeometry]]
) -> np.ndarray:
  """Returns an RGB copy of ``pixels`` with precomputed marker geometries."""
  out = _validate_image_array(pixels)[..., :3].copy()
  height, width, _ = out.shape
  for marker, geom in items:

    # The badge radius exceeds the stroke half-width, so one pad covers both.
    pad = int(math.ceil(geom.radius + 2.0))
    xs = [geom.cx, geom.tx, *(px for px, _ in geom.path)]
    ys = [geom.cy, geom.ty, *(py for _, py in geom.path)]
    x0 = max(0, int(math.floor(min(xs))) - pad)
    y0 = max(0, int(math.floor(min(ys))) - pad)
    x1 = min(width, int(math.ceil(max(xs))) + pad + 1)
    y1 = min(height, int(math.ceil(max(ys))) + pad + 1)
    if x1 <= x0 or y1 <= y0:
      continue
    roi = out[y0:y1, x0:x1].astype(np.float32)
    fill_rgb = np.array(marker.color, dtype=np.float32)
    text_rgb = np.array(contrast_text_rgb(marker.color), dtype=np.float32)

    # Blend the stroke and badge together so their overlap stays opaque.
    if len(geom.path) >= 2:
      alpha = np.zeros((y1 - y0, x1 - x0), dtype=np.float32)
      _accumulate_polyline_alpha(
          alpha, (x0, y0), geom.path, path_thickness(geom.radius) * 0.5
      )
      # A zero-length round-capped segment is a disc: the badge at the start.
      center = (geom.cx, geom.cy)
      _accumulate_polyline_alpha(alpha, (x0, y0), (center, center), geom.radius)
      _blend_alpha(roi, alpha, fill_rgb)
    else:
      yy, xx = np.mgrid[y0:y1, x0:x1].astype(np.float32)
      sdf = np.hypot(xx - geom.cx, yy - geom.cy) - geom.radius
      if geom.triangle is not None:
        sdf = np.minimum(sdf, _triangle_sdf(xx, yy, *geom.triangle))
      _blend_alpha(roi, 0.5 - sdf, fill_rgb)

    # Paint the label last so it stays legible over the stroke.
    label = str(marker.number)
    _rasterize_digits(
        roi, (x0, y0), (geom.cx, geom.cy), geom.radius, label, text_rgb
    )
    out[y0:y1, x0:x1] = np.clip(roi + 0.5, 0, 255).astype(np.uint8)
  return out


def render_annotated_image(
    pixels: np.ndarray, markers: Sequence[Marker]
) -> np.ndarray:
  """Returns an RGB copy of ``pixels`` with numbered markers baked in."""
  arr = _validate_image_array(pixels)
  height, width, _ = arr.shape
  return render_annotated_geometries(
      arr, [(m, compute_marker_geometry(m, width, height)) for m in markers]
  )


def encode_png(pixels: np.ndarray) -> bytes:
  """Encodes an ``(H, W, 3)`` or ``(H, W, 4)`` uint8 array into PNG bytes."""
  arr = np.ascontiguousarray(_validate_image_array(pixels))
  height, width, channels = arr.shape
  raw = np.empty((height, width * channels + 1), dtype=np.uint8)
  raw[:, 0] = 0  # Filter type 0 (None).
  raw[:, 1:] = arr.reshape(height, width * channels)
  compressed = zlib.compress(memoryview(raw), level=1)

  def _chunk(chunk_type: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(data, zlib.crc32(chunk_type)) & 0xFFFFFFFF
    return (
        struct.pack('>I', len(data))
        + chunk_type
        + data
        + struct.pack('>I', crc)
    )

  color_type = 2 if channels == 3 else 6
  ihdr = struct.pack('>IIBBBBB', width, height, 8, color_type, 0, 0, 0)
  return (
      _PNG_SIGNATURE
      + _chunk(b'IHDR', ihdr)
      + _chunk(b'IDAT', compressed)
      + _chunk(b'IEND', b'')
  )


def _format_frame_lines(
    frame: AnnotationFrame,
    unmodified_path: str | None,
    annotated_path: str | None,
) -> list[str]:
  """Formats image paths, general note, and numbered labels for one frame."""
  lines: list[str] = []
  if annotated_path is not None:
    lines.append(f'Annotated image: {annotated_path}')
  if unmodified_path is not None:
    label = 'Unmodified image' if annotated_path is not None else 'Image'
    lines.append(f'{label}: {unmodified_path}')
  note = frame.note.strip()
  if note:
    lines.append('')
    lines.append(note)

  # Keep full-frame coordinates for notes whose targets were cropped out.
  height, width = frame.pixels.shape[:2]
  crop = normalize_crop(frame.crop, width, height)
  if frame.markers:
    lines.append('')
    for marker in frame.markers:
      geom = compute_marker_geometry(marker, width, height)
      x, y = geom.target_px
      if marker.style == MarkerStyle.PATH and len(marker.path) >= 2:
        kind = 'path start'
      else:
        kind = 'pin tip' if geom.triangle is not None else 'circle center'
      text = marker.text.strip() or '(no text)'
      meta = [kind]
      if crop is None:
        coord = f'({x}, {y})'
      elif in_crop(x, y, crop):
        coord = f'({x - crop[0]}, {y - crop[1]})'
        meta.append(f'full ({x}, {y})')
      else:
        coord = f'({x}, {y})'
        meta.extend(('outside crop', 'full-frame'))
      meta.append(_format_rgba(marker_rgba(marker)))
      # A bullet, not "N.": Markdown renumbers an ordered list from its first
      # item, which would change the numbers notes use to cite each other.
      lines.append(
          f'- Note {marker.number} {coord} [{", ".join(meta)}]: {text}'
      )
  return lines


def _format_frame_dims(frame: AnnotationFrame) -> str:
  height, width = frame.pixels.shape[:2]
  crop = normalize_crop(frame.crop, width, height)
  if crop is None:
    return f'{width}x{height} px'
  x0, y0, x1, y1 = crop
  return (
      f'{x1 - x0}x{y1 - y0} px, cropped from ({x0}, {y0})-({x1}, {y1}) of'
      f' {width}x{height} px'
  )


def format_annotations(
    frames: Sequence[AnnotationFrame],
    image_paths: Sequence[tuple[str | None, str | None]],
    *,
    sequence_note: str = '',
) -> str:
  """Formats one or more annotated frames into plain text for the clipboard."""
  if not frames:
    return ''
  if len(frames) != len(image_paths):
    raise ValueError('frames and image_paths must have the same length.')
  if len(frames) == 1 and not sequence_note.strip():
    frame = frames[0]
    ui_label = 'UI included' if frame.include_ui else 'UI hidden'
    header = (
        f'# Screenshot annotation ({_format_frame_dims(frame)}, origin'
        f' top-left, t={frame.sim_time:.3f}s, {ui_label})'
    )
    lines = [header, *_format_frame_lines(frame, *image_paths[0])]
    return '\n'.join(lines) + '\n'

  lines = [
      f'# Annotation sequence ({len(frames)} frame'
      f'{"s" if len(frames) != 1 else ""}, coordinates in px from top-left)'
  ]
  seq_note = sequence_note.strip()
  if seq_note:
    lines.append('')
    lines.append(seq_note)
  for idx, (frame, paths) in enumerate(zip(frames, image_paths), start=1):
    ui_label = 'UI included' if frame.include_ui else 'UI hidden'
    lines.append('')
    lines.append(
        f'## Frame {idx}/{len(frames)} ({_format_frame_dims(frame)},'
        f' t={frame.sim_time:.3f}s, {ui_label})'
    )
    lines.extend(_format_frame_lines(frame, *paths))
  return '\n'.join(lines) + '\n'


def write_png_atomic(path: str, pixels: np.ndarray) -> None:
  """Writes PNG bytes to ``path`` via an exclusive sibling temp file."""
  data = encode_png(pixels)
  parent = os.path.dirname(path) or '.'
  prefix = f'.{os.path.basename(path)}.'
  tmp_path: str | None = None
  try:
    with tempfile.NamedTemporaryFile(
        mode='wb', dir=parent, prefix=prefix, suffix='.tmp', delete=False
    ) as handle:
      tmp_path = handle.name
      handle.write(data)
    os.replace(tmp_path, path)
  except BaseException:
    if tmp_path is not None:
      try:
        os.unlink(tmp_path)
      except OSError:
        pass
    raise


def frame_image_paths(
    frames: Sequence[AnnotationFrame],
    base_dir: str,
) -> list[tuple[str, str | None]]:
  """Returns ``(raw_path, annotated_path)`` for each frame to export."""
  single_mode = len(frames) == 1
  result: list[tuple[str, str | None]] = []
  for idx, frame in enumerate(frames, start=1):
    stem = 'screenshot' if single_mode else f'frame_{idx:02d}'
    raw_path = os.path.join(base_dir, f'{stem}.png')
    ann_path = (
        os.path.join(base_dir, f'{stem}_annotated.png')
        if has_visible_markers(frame)
        else None
    )
    result.append((raw_path, ann_path))
  return result


def ensure_private_output_dir(
    base_dir: str | None, *, prefix: str = DEFAULT_TEMP_DIR_PREFIX
) -> str:
  """Returns ``base_dir`` if it is a private dir, else creates a 0700 one."""
  if base_dir is not None:
    # Strip trailing separators so os.lstat does not follow a terminal symlink
    # on POSIX, while preserving a bare filesystem root such as '/'.
    seps = os.sep + (os.altsep or '')
    probe = base_dir.rstrip(seps) or base_dir
    try:
      st = os.lstat(probe)
    except OSError:
      st = None
    if st is not None and stat.S_ISDIR(st.st_mode):
      # Windows lacks getuid() and does not enforce POSIX 0700 directory bits.
      if os.name != 'posix' or (
          st.st_uid == os.getuid() and (stat.S_IMODE(st.st_mode) & 0o077) == 0
      ):
        return base_dir
  return tempfile.mkdtemp(prefix=prefix)


def write_frame_tasks(
    out_dir: str,
    tasks: Sequence[FrameSaveTask],
    *,
    private: bool = False,
) -> int:
  """Creates ``out_dir``, writes each task's PNGs atomically, returns count."""
  if private:
    os.mkdir(out_dir, 0o700)
  else:
    os.makedirs(out_dir, exist_ok=True)
  written = 0
  for task in tasks:
    out_pixels, out_markers = prepare_export_pixels_and_markers(
        task.pixels, task.markers, task.crop
    )
    write_png_atomic(task.unmodified_path, out_pixels)
    written += 1
    if task.annotated_path is not None:
      annotated = render_annotated_geometries(out_pixels, out_markers)
      write_png_atomic(task.annotated_path, annotated)
      written += 1
  return written
