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
"""Styling, color palette, and visibility-card helpers for ShowcaseApp."""

from collections.abc import Callable, Iterator
import contextlib

from mujoco.studio import plugin

from mujoco.studio.dear_imgui import dear_imgui as imgui

# Curated accent palette (sRGB 0..1) applied to each panel's entire window,
# title bar, tab, or header; dynamic panels share a warm-orange family.
_PANEL_COLORS: dict[str, tuple[float, float, float]] = {
    'Simple Panel': (0.23, 0.51, 0.96),  # Cobalt blue
    'Tall Panel': (0.06, 0.73, 0.51),  # Emerald
    'WidePanel': (0.92, 0.62, 0.08),  # Golden amber
    'Square Panel A': (0.93, 0.28, 0.45),  # Rose pink
    'Square Panel B': (0.55, 0.36, 0.96),  # Violet
    'HiddenPanel': (0.40, 0.49, 0.60),  # Cool slate
    'Cooperating Suite': (0.08, 0.72, 0.65),  # Teal
    'CoopChildA': (0.05, 0.65, 0.85),  # Sky cyan
    'CoopChildB': (0.13, 0.78, 0.68),  # Mint teal
    'DynamicControls': (0.90, 0.40, 0.12),  # Burnt orange
}
_DYNAMIC_COLORS: tuple[tuple[float, float, float], ...] = (
    (0.96, 0.48, 0.16),  # Tangerine
    (0.93, 0.38, 0.20),  # Terracotta
    (0.97, 0.57, 0.22),  # Warm apricot
    (0.88, 0.44, 0.15),  # Rust orange
)
_FALLBACK_COLORS: tuple[tuple[float, float, float], ...] = (
    (0.23, 0.51, 0.96),
    (0.06, 0.73, 0.51),
    (0.92, 0.62, 0.08),
    (0.93, 0.28, 0.45),
    (0.55, 0.36, 0.96),
    (0.08, 0.72, 0.65),
)


def panel_rgb(gui_id: str) -> tuple[float, float, float]:
  """Returns the showcase accent color for `gui_id`."""
  if gui_id in _PANEL_COLORS:
    return _PANEL_COLORS[gui_id]
  if gui_id.startswith('dynamic_'):
    suffix = gui_id.split('_', 1)[-1]
    idx = int(suffix) - 1 if suffix.isdigit() else 0
    return _DYNAMIC_COLORS[idx % len(_DYNAMIC_COLORS)]
  return _FALLBACK_COLORS[sum(ord(ch) for ch in gui_id) % len(_FALLBACK_COLORS)]


def is_dark_bg(base: imgui.Vec4) -> bool:
  """Returns True when `base` has dark perceived luminance."""
  return (0.299 * base.x + 0.587 * base.y + 0.114 * base.z) < 0.5


def blend(
    base: imgui.Vec4, rgb: tuple[float, float, float], weight: float
) -> imgui.Vec4:
  """Blends `rgb` into `base` so text stays readable in light and dark mode."""
  inv = 1.0 - weight
  return imgui.Vec4(
      base.x * inv + rgb[0] * weight,
      base.y * inv + rgb[1] * weight,
      base.z * inv + rgb[2] * weight,
      1.0,
  )


def shift_bg(base: imgui.Vec4, delta: float) -> imgui.Vec4:
  """Shifts `base` uniformly for subtle framed group cards and header bars."""
  return imgui.Vec4(
      min(1.0, max(0.0, float(base.x) + delta)),
      min(1.0, max(0.0, float(base.y) + delta)),
      min(1.0, max(0.0, float(base.z) + delta)),
      1.0,
  )


@contextlib.contextmanager
def panel_style(gui_id: str) -> Iterator[None]:
  """Tints a panel's entire window, tab, header, and controls."""
  rgb = panel_rgb(gui_id)
  base = imgui.GetStyleColorVec4(imgui.Col.WindowBg)
  is_dark = is_dark_bg(base)

  bg_col = blend(base, rgb, 0.22 if is_dark else 0.14)
  dim_col = blend(base, rgb, 0.34 if is_dark else 0.26)
  tab_col = blend(base, rgb, 0.38 if is_dark else 0.30)
  active_col = blend(base, rgb, 0.54 if is_dark else 0.44)
  hover_col = blend(base, rgb, 0.64 if is_dark else 0.54)
  press_col = blend(base, rgb, 0.74 if is_dark else 0.64)
  btn_col = blend(base, rgb, 0.42 if is_dark else 0.32)
  accent = imgui.Vec4(rgb[0], rgb[1], rgb[2], 1.0)
  border = imgui.Vec4(rgb[0], rgb[1], rgb[2], 0.65)

  colors = (
      (imgui.Col.WindowBg, bg_col),
      (imgui.Col.ChildBg, bg_col),
      (imgui.Col.PopupBg, bg_col),
      (imgui.Col.Border, border),
      (imgui.Col.TitleBg, dim_col),
      (imgui.Col.TitleBgCollapsed, dim_col),
      (imgui.Col.TitleBgActive, active_col),
      (imgui.Col.Tab, tab_col),
      (imgui.Col.TabHovered, hover_col),
      (imgui.Col.TabSelected, active_col),
      (imgui.Col.TabSelectedOverline, accent),
      (imgui.Col.TabDimmed, dim_col),
      (imgui.Col.TabDimmedSelected, tab_col),
      (imgui.Col.TabDimmedSelectedOverline, border),
      (imgui.Col.Header, active_col),
      (imgui.Col.HeaderHovered, hover_col),
      (imgui.Col.HeaderActive, press_col),
      (imgui.Col.Button, btn_col),
      (imgui.Col.ButtonHovered, hover_col),
      (imgui.Col.ButtonActive, press_col),
      (imgui.Col.CheckMark, accent),
      (imgui.Col.SliderGrab, accent),
      (imgui.Col.SliderGrabActive, accent),
      (imgui.Col.PlotHistogram, accent),
  )
  for col_id, col_val in colors:
    imgui.PushStyleColor(col_id, col_val)
  # Omit try/finally so hot-reload frame unwinding never double-pops.
  yield
  imgui.PopStyleColor(len(colors))


def colored_checkbox(
    label: str,
    value: bool,
    gui_id: str,
    base: imgui.Vec4,
    is_dark: bool,
) -> tuple[bool, bool]:
  """Draws a checkbox tinted with `gui_id`'s accent using bound colors."""
  rgb = panel_rgb(gui_id)
  lum = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
  scale = 0.86 if lum > 0.58 else 1.0
  solid = imgui.Vec4(rgb[0] * scale, rgb[1] * scale, rgb[2] * scale, 1.0)
  bg_weight = (0.36 if is_dark else 0.24) if value else (
      0.20 if is_dark else 0.14
  )
  bg = blend(base, rgb, bg_weight)
  hovered_bg = blend(base, rgb, 0.48 if is_dark else 0.36)
  active_bg = blend(base, rgb, 0.64 if is_dark else 0.52)
  border = imgui.Vec4(solid.x, solid.y, solid.z, 0.95)

  colors = (
      (imgui.Col.Border, border),
      (imgui.Col.FrameBg, bg),
      (imgui.Col.FrameBgHovered, hovered_bg),
      (imgui.Col.FrameBgActive, active_bg),
      (imgui.Col.CheckMark, solid),
  )
  imgui.PushStyleVar(imgui.StyleVar.FrameBorderSize, 1.5)
  for col_id, col_val in colors:
    imgui.PushStyleColor(col_id, col_val)
  changed, new_value = imgui.Checkbox(label, value)
  imgui.PopStyleColor(len(colors))
  imgui.PopStyleVar()
  return changed, new_value


def toggle_button(
    label: str,
    value: bool,
    gui_id: str | None,
    base: imgui.Vec4,
    is_dark: bool,
    size: imgui.Vec2,
) -> tuple[bool, bool]:
  """Draws a touch-friendly toggle button (colored when `gui_id` is set)."""
  if gui_id is None:
    colors: list[tuple[imgui.Col, imgui.Vec4]] = []
    if value:
      active = imgui.GetStyleColorVec4(imgui.Col.ButtonActive)
      colors = [
          (imgui.Col.Button, active),
          (imgui.Col.ButtonHovered, active),
          (imgui.Col.Text, imgui.Vec4(1.0, 1.0, 1.0, 1.0)),
      ]
    imgui.PushStyleVar(imgui.StyleVar.FrameBorderSize, 1.0)
    for col_id, col_val in colors:
      imgui.PushStyleColor(col_id, col_val)
    clicked = bool(imgui.Button(label, size))
    if colors:
      imgui.PopStyleColor(len(colors))
    imgui.PopStyleVar()
    return clicked, (not value if clicked else value)

  rgb = panel_rgb(gui_id)
  lum = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
  scale = 0.86 if lum > 0.58 else 1.0
  solid_rgb = (rgb[0] * scale, rgb[1] * scale, rgb[2] * scale)
  solid = imgui.Vec4(solid_rgb[0], solid_rgb[1], solid_rgb[2], 1.0)
  if value:
    hover_base = imgui.Vec4(1.0, 1.0, 1.0, 1.0) if is_dark else base
    active_base = imgui.Vec4(0.0, 0.0, 0.0, 1.0)
    colors = [
        (imgui.Col.Button, solid),
        (imgui.Col.ButtonHovered, blend(hover_base, solid_rgb, 0.84)),
        (imgui.Col.ButtonActive, blend(active_base, solid_rgb, 0.80)),
        (imgui.Col.Border, solid),
        (imgui.Col.Text, imgui.Vec4(1.0, 1.0, 1.0, 1.0)),
    ]
  else:
    colors = [
        (imgui.Col.Button, blend(base, rgb, 0.16 if is_dark else 0.12)),
        (imgui.Col.ButtonHovered, blend(base, rgb, 0.34 if is_dark else 0.26)),
        (imgui.Col.ButtonActive, blend(base, rgb, 0.52 if is_dark else 0.44)),
        (imgui.Col.Border, imgui.Vec4(solid.x, solid.y, solid.z, 0.85)),
    ]
  imgui.PushStyleVar(imgui.StyleVar.FrameBorderSize, 1.5)
  for col_id, col_val in colors:
    imgui.PushStyleColor(col_id, col_val)
  clicked = bool(imgui.Button(label, size))
  imgui.PopStyleColor(len(colors))
  imgui.PopStyleVar()
  return clicked, (not value if clicked else value)


def build_plugin_group_cards(
    groups: list[tuple[plugin.ViewerPlugin, list[plugin.HostedGui]]],
    *,
    is_mobile: bool,
    is_plugin_visible: Callable[[plugin.ViewerPlugin], bool],
    set_plugin_visible: Callable[[plugin.ViewerPlugin, bool], None],
    on_panel_opened: Callable[[plugin.HostedGui], None],
) -> None:
  """Builds framed per-plugin visibility cards (toggle buttons on mobile)."""
  base = imgui.GetStyleColorVec4(imgui.Col.WindowBg)
  is_dark = is_dark_bg(base)
  card_bg = shift_bg(base, 0.055 if is_dark else -0.055)
  header_bg = shift_bg(base, 0.095 if is_dark else -0.095)
  child_flags = int(imgui.ChildFlags.Borders) | int(
      imgui.ChildFlags.AutoResizeY
  )
  style = imgui.GetStyle()
  fp_x = float(style.FramePadding.x)
  fp_y = float(style.FramePadding.y)
  cb_pad_y = max(1.0, fp_y - 2.0)
  cb_side = float(imgui.GetTextLineHeight()) + 2.0 * cb_pad_y
  btn_pad_x = max(fp_x * 2.0, 8.0)
  right_margin = float(style.WindowPadding.x)
  item_spacing_x = float(style.ItemSpacing.x)

  for idx, (owner, items) in enumerate(groups):
    owner_name = type(owner).__name__
    group_visible = is_plugin_visible(owner)
    card_w = max(float(imgui.GetContentRegionAvail().x), 120.0)

    imgui.PushStyleColor(imgui.Col.ChildBg, card_bg)
    imgui.PushStyleColor(imgui.Col.MenuBarBg, header_bg)
    if imgui.BeginChild(
        f'##plugin_group_{idx}',
        imgui.Vec2(card_w, 0.0),
        child_flags,
        int(imgui.WindowFlags.MenuBar),
    ):
      if imgui.BeginMenuBar():
        # Position the group toggle right-aligned beside the plugin name.
        pad_delta = fp_y - cb_pad_y
        if is_mobile:
          show_w = float(imgui.CalcTextSize('Show').x) + 2.0 * btn_pad_x
          toggle_x = card_w - right_margin - show_w
          imgui.TextUnformatted(owner_name)
          imgui.SetCursorPosX(max(float(imgui.GetCursorPosX()), toggle_x))
          if pad_delta > 0.0:
            imgui.SetCursorPosY(float(imgui.GetCursorPosY()) + pad_delta)
          imgui.PushStyleVar(
              imgui.StyleVar.FramePadding, imgui.Vec2(btn_pad_x, cb_pad_y)
          )
          changed, new_visible = toggle_button(
              f'Show###group_vis_{idx}',
              group_visible,
              None,
              header_bg,
              is_dark,
              imgui.Vec2(show_w, 0.0),
          )
          imgui.PopStyleVar()
        else:
          show_text = 'Show'
          show_w = cb_side + fp_x + float(imgui.CalcTextSize(show_text).x)
          avail_w = (
              card_w
              - float(imgui.GetCursorPosX())
              - right_margin
              - item_spacing_x
          )
          if float(imgui.CalcTextSize(owner_name).x) + show_w > avail_w:
            show_text = ''
            show_w = cb_side
          cb_x = card_w - right_margin - show_w
          imgui.TextUnformatted(owner_name)
          imgui.SetCursorPosX(max(float(imgui.GetCursorPosX()), cb_x))
          if pad_delta > 0.0:
            imgui.SetCursorPosY(float(imgui.GetCursorPosY()) + pad_delta)
          imgui.PushStyleVar(
              imgui.StyleVar.FramePadding, imgui.Vec2(fp_x, cb_pad_y)
          )
          changed, new_visible = imgui.Checkbox(
              f'{show_text}###group_vis_{idx}', group_visible
          )
          imgui.PopStyleVar()
        if changed:
          set_plugin_visible(owner, new_visible)
        imgui.SetItemTooltip(
            f'Show or hide all {owner_name} panels without changing'
            ' individual panel visibility.'
        )
        imgui.EndMenuBar()

      imgui.BeginDisabled(not group_visible)
      if is_mobile:
        imgui.PushStyleVar(
            imgui.StyleVar.FramePadding, imgui.Vec2(fp_x, max(fp_y, 6.0))
        )
      for item in items:
        if is_mobile:
          changed, item.open = toggle_button(
              f'{item.label}###vis_{item.id}',
              item.open,
              item.id,
              card_bg,
              is_dark,
              imgui.Vec2(-1.0, 0.0),
          )
        else:
          changed, item.open = colored_checkbox(
              f'{item.label}###vis_{item.id}',
              item.open,
              item.id,
              card_bg,
              is_dark,
          )
        if item.description:
          imgui.SetItemTooltip(item.description)
        if changed and item.open:
          on_panel_opened(item)
      if is_mobile:
        imgui.PopStyleVar()
      imgui.EndDisabled()
    imgui.EndChild()
    imgui.PopStyleColor(2)
    imgui.Spacing()
