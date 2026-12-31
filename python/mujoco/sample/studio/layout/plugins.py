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
"""Concept-named demo plugins for the Studio hosted-GUI layout showcase.

Each plugin isolates one hosted-GUI framework concept without coupling to a
specific application or physics scene, so the exact same plugins run unchanged
in `studio_app.App`, `ShowcaseApp`, or a standalone viewer with no host app:

- `SimplePanelPlugin`: Minimal single-panel plugin with default placement.
- `ShapedPanelsPlugin`: Multi-panel plugin using `GuiShapeHint` (`TALL`,
  `WIDE`, `SQUARE`), dynamic `Title###Id` titles, and `default_open=False`.
- `DynamicPanelsPlugin`: Runtime panel add/remove with selectable
  `GuiShapeHint`s.
- `CooperatingHostPlugin` + `CooperatingChildA` + `CooperatingChildB`:
  Cooperating plugin suite where one plugin claims its sibling panels at
  `Priority.USER` and groups them as tabs inside one dockable parent panel.
"""

import functools

from mujoco.studio import messages
from mujoco.studio import plugin

from mujoco.studio.dear_imgui import dear_imgui as imgui

_ICON_TIMES = '\uf00d'  # FontAwesome "times" (cross) icon.


class SimplePanelPlugin(plugin.ViewerPlugin):
  """Minimal single-panel plugin using default host placement."""

  def __init__(self) -> None:
    self.clicks: int = 0
    self.slider_value: float = 0.5
    self.frames_built: int = 0
    self.last_dock_id: int = 0

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    self.submit_hosted_gui(
        'Simple Panel',
        self.build_panel_gui,
        description='Single hosted panel using the host default placement.',
    )

  def build_panel_gui(self) -> None:
    self.frames_built += 1
    self.last_dock_id = imgui.GetWindowDockID()
    imgui.TextUnformatted(f'Button clicks: {self.clicks}')
    if imgui.Button('Increment'):
      self.clicks += 1
    _, self.slider_value = imgui.SliderFloat(
        'Value', self.slider_value, 0.0, 1.0
    )


class ShapedPanelsPlugin(plugin.ViewerPlugin):
  """Shows GuiShapeHint, dynamic Title###Id titles, and default_open=False."""

  def __init__(self) -> None:
    self.toggles: list[bool] = [True, False, True]
    self.wide_updates: int = 0
    self.square_grid: list[bool] = [True, False, False, True]
    self.square_color: list[float] = [0.25, 0.55, 0.85]
    self.notes: str = 'Started closed via default_open=False.'
    self.build_counts: dict[str, int] = {
        'Tall Panel': 0,
        'WidePanel': 0,
        'Square Panel A': 0,
        'Square Panel B': 0,
        'HiddenPanel': 0,
    }
    self.last_dock_ids: dict[str, int] = {}

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    self.submit_hosted_gui(
        'Tall Panel',
        self.build_tall_gui,
        description='TALL shape hint: docks on the right pane in Studio.',
        shape_hint=plugin.GuiShapeHint.TALL,
    )
    # ###WidePanel keeps a stable ID and .ini entry as the title updates.
    self.submit_hosted_gui(
        f'Wide Panel ({self.wide_updates})###WidePanel',
        self.build_wide_gui,
        description='WIDE shape hint: docks on the console pane in Studio.',
        shape_hint=plugin.GuiShapeHint.WIDE,
    )
    self.submit_hosted_gui(
        'Square Panel A',
        self.build_square_a_gui,
        description=(
            'First SQUARE panel: docks right-top (or right pane in Studio).'
        ),
        shape_hint=plugin.GuiShapeHint.SQUARE,
    )
    self.submit_hosted_gui(
        'Square Panel B',
        self.build_square_b_gui,
        description=(
            'Second SQUARE panel: docks right-bottom (or right pane in Studio).'
        ),
        shape_hint=plugin.GuiShapeHint.SQUARE,
    )
    self.submit_hosted_gui(
        'Hidden Panel###HiddenPanel',
        self.build_hidden_gui,
        default_open=False,
        description='Starts closed (default_open=False); toggle from the menu.',
    )

  def build_tall_gui(self) -> None:
    self.build_counts['Tall Panel'] += 1
    self.last_dock_ids['Tall Panel'] = imgui.GetWindowDockID()
    for idx, enabled in enumerate(self.toggles):
      _, self.toggles[idx] = imgui.Checkbox(f'Option {idx + 1}', enabled)

  def build_wide_gui(self) -> None:
    self.build_counts['WidePanel'] += 1
    self.last_dock_ids['WidePanel'] = imgui.GetWindowDockID()
    if imgui.Button('Update Title'):
      self.wide_updates += 1
    imgui.SameLine()
    progress = (self.wide_updates % 10) / 10.0
    imgui.ProgressBar(progress, imgui.Vec2(-1.0, 0.0))

  def build_square_a_gui(self) -> None:
    self.build_counts['Square Panel A'] += 1
    self.last_dock_ids['Square Panel A'] = imgui.GetWindowDockID()
    for idx, active in enumerate(self.square_grid):
      if idx % 2 == 1:
        imgui.SameLine()
      label = f'Cell {idx + 1}: {"On" if active else "Off"}###sq_{idx}'
      if imgui.Button(label, imgui.Vec2(90.0, 48.0)):
        self.square_grid[idx] = not active

  def build_square_b_gui(self) -> None:
    self.build_counts['Square Panel B'] += 1
    self.last_dock_ids['Square Panel B'] = imgui.GetWindowDockID()
    imgui.TextUnformatted('Compact square preview')
    _, color = imgui.ColorEdit3('Tint', self.square_color)
    self.square_color = list(color)

  def build_hidden_gui(self) -> None:
    self.build_counts['HiddenPanel'] += 1
    self.last_dock_ids['HiddenPanel'] = imgui.GetWindowDockID()
    changed, text = imgui.InputTextMultiline(
        '##hidden_notes', self.notes, imgui.Vec2(-1.0, 80.0)
    )
    if changed:
      self.notes = text


class DynamicPanelsPlugin(plugin.ViewerPlugin):
  """Demonstrates adding and removing hosted GUIs at runtime."""

  def __init__(self) -> None:
    self._next_id: int = 1
    self._panel_ids: list[str] = []
    self._panel_shapes: dict[str, plugin.GuiShapeHint | None] = {}
    self.build_counts: dict[str, int] = {}
    self.last_dock_ids: dict[str, int] = {}

  def add_panel(
      self, shape_hint: plugin.GuiShapeHint | None = plugin.GuiShapeHint.SQUARE
  ) -> str:
    """Adds a new dynamic hosted panel with `shape_hint` starting next frame."""
    panel_id = f'dynamic_{self._next_id}'
    self._next_id += 1
    self._panel_ids.append(panel_id)
    self._panel_shapes[panel_id] = shape_hint
    self.build_counts[panel_id] = 0
    return panel_id

  def remove_panel(self, panel_id: str) -> None:
    """Stops submitting `panel_id` so the viewer prunes it on the next frame."""
    if panel_id in self._panel_ids:
      self._panel_ids.remove(panel_id)
    self._panel_shapes.pop(panel_id, None)

  def _shape_label(self, panel_id: str) -> str:
    shape = self._panel_shapes.get(panel_id)
    return shape.value if shape is not None else 'default'

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    count = len(self._panel_ids)
    suffix = f' ({count})' if count else ''
    self.submit_hosted_gui(
        f'Dynamic Panels{suffix}###DynamicControls',
        self.build_controls_gui,
        description='Add or remove dynamic hosted panels at runtime.',
        shape_hint=plugin.GuiShapeHint.TALL,
    )
    for panel_id in list(self._panel_ids):
      index = panel_id.split('_', 1)[-1]
      shape = self._panel_shapes.get(panel_id)
      shape_label = self._shape_label(panel_id)
      self.submit_hosted_gui(
          f'Dynamic #{index} ({shape_label})###{panel_id}',
          functools.partial(self.build_item_gui, panel_id),
          description=f'Dynamically spawned {shape_label} panel #{index}.',
          shape_hint=shape,
      )

  def build_controls_gui(self) -> None:
    # Offer one button per GuiShapeHint (plus unset default) in a 2x2 grid.
    avail_w = imgui.GetContentRegionAvail().x
    spacing = imgui.GetStyle().ItemSpacing.x
    btn_w = max((avail_w - spacing) * 0.5, 60.0)
    if imgui.Button('Add Tall', imgui.Vec2(btn_w, 0.0)):
      self.add_panel(plugin.GuiShapeHint.TALL)
    imgui.SameLine()
    if imgui.Button('Add Wide', imgui.Vec2(btn_w, 0.0)):
      self.add_panel(plugin.GuiShapeHint.WIDE)
    if imgui.Button('Add Square', imgui.Vec2(btn_w, 0.0)):
      self.add_panel(plugin.GuiShapeHint.SQUARE)
    imgui.SameLine()
    if imgui.Button('Add Default', imgui.Vec2(btn_w, 0.0)):
      self.add_panel(None)

    if self._panel_ids:
      imgui.Separator()
      for panel_id in list(self._panel_ids):
        index = panel_id.split('_', 1)[-1]
        shape_label = self._shape_label(panel_id)
        label = f'Dynamic #{index} ({shape_label})'
        if imgui.SmallButton(f'{_ICON_TIMES}##rm_{panel_id}'):
          self.remove_panel(panel_id)
        imgui.SetItemTooltip(f'Remove {label}')
        imgui.SameLine()
        imgui.TextUnformatted(label)

  def build_item_gui(self, panel_id: str) -> None:
    self.build_counts[panel_id] = self.build_counts.get(panel_id, 0) + 1
    self.last_dock_ids[panel_id] = imgui.GetWindowDockID()
    shape_label = self._shape_label(panel_id)
    imgui.TextUnformatted(f'Active dynamic panel: {panel_id} ({shape_label})')
    if imgui.SmallButton(f'Remove##item_{panel_id}'):
      self.remove_panel(panel_id)


class CooperatingChildA(plugin.ViewerPlugin):
  """First sibling in the cooperating plugin suite (also works standalone)."""

  def __init__(self) -> None:
    self.gain: float = 1.0
    self.frames_built: int = 0
    self.last_dock_id: int = 0

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    self.submit_hosted_gui(
        'Child A###CoopChildA',
        self.build_child_gui,
        description='First sibling panel in the cooperating plugin suite.',
    )

  def build_child_gui(self) -> None:
    self.frames_built += 1
    self.last_dock_id = imgui.GetWindowDockID()
    imgui.TextUnformatted('Owned by CooperatingChildA')
    _, self.gain = imgui.SliderFloat('Gain', self.gain, 0.0, 5.0)


class CooperatingChildB(plugin.ViewerPlugin):
  """Second sibling in the cooperating plugin suite (also works standalone)."""

  def __init__(self) -> None:
    self.enabled: bool = True
    self.frames_built: int = 0
    self.last_dock_id: int = 0

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    self.submit_hosted_gui(
        'Child B###CoopChildB',
        self.build_child_gui,
        description='Second sibling panel in the cooperating plugin suite.',
    )

  def build_child_gui(self) -> None:
    self.frames_built += 1
    self.last_dock_id = imgui.GetWindowDockID()
    imgui.TextUnformatted('Owned by CooperatingChildB')
    _, self.enabled = imgui.Checkbox('Enabled', self.enabled)


class CooperatingHostPlugin(plugin.ViewerPlugin):
  """Cooperating plugin that groups sibling panels into one tabbed panel.

  Unlike a designated host application, this plugin never sets
  `viewer.gui_host`. It handles `HostGuiEvent` at default `Priority.USER`
  (before the designated host's `Priority.LOWEST`), claims its sibling entries,
  and renders them inside a single hosted GUI so the designated host docks the
  combined suite as one window.
  """

  CHILD_IDS: frozenset[str] = frozenset({'CoopChildA', 'CoopChildB'})

  def __init__(self) -> None:
    self.selected_tab: str = ''
    self.frames_built: int = 0
    self.last_dock_id: int = 0
    self._children: list[plugin.HostedGui] = []

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    self.submit_hosted_gui(
        'Cooperating Suite',
        self.build_suite_gui,
        description=(
            'Cooperating plugin suite combining Child A and Child B as tabs.'
        ),
        shape_hint=plugin.GuiShapeHint.TALL,
    )

  @messages.handler
  def on_host_gui(self, event: messages.HostGuiEvent) -> None:
    # Claim sibling GUIs at Priority.USER so the designated host only places
    # and lists the combined 'Cooperating Suite' panel.
    self._children = [
        gui
        for gui in event.guis
        if gui.id in self.CHILD_IDS and event.claim(gui)
    ]

  def build_suite_gui(self) -> None:
    self.frames_built += 1
    self.last_dock_id = imgui.GetWindowDockID()
    if not self._children:
      imgui.TextDisabled('No cooperating child plugins loaded.')
      return
    if not imgui.BeginTabBar('##CooperatingSuiteTabs'):
      return
    for child in self._children:
      flags = 0
      if self.selected_tab and child.id == self.selected_tab:
        flags = int(imgui.TabItemFlags.SetSelected)
        self.selected_tab = ''
      if imgui.BeginTabItem(child.name, flags=flags):
        self.viewer.build_hosted_gui(child)
        imgui.EndTabItem()
    imgui.EndTabBar()


def default_demo_plugins() -> list[plugin.ViewerPlugin]:
  """Returns fresh instances of the shared concept demo plugins."""
  return [
      SimplePanelPlugin(),
      ShapedPanelsPlugin(),
      DynamicPanelsPlugin(),
      CooperatingHostPlugin(),
      CooperatingChildA(),
      CooperatingChildB(),
  ]
