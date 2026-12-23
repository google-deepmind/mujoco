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
"""Reference designated host plugin switching live between ten GUI layouts."""

from collections.abc import Iterator
import contextlib
import dataclasses

from mujoco.sample.studio.layout import chrome
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import ux

from mujoco.studio.dear_imgui import dear_imgui as imgui


@dataclasses.dataclass(frozen=True)
class _LayoutSpec:
  key: str
  label: str
  description: str


_LAYOUTS: tuple[_LayoutSpec, ...] = (
    _LayoutSpec(
        'dockspace',
        'Dockspace (shape hints)',
        'Full-height left dock (tall/default), bottom center dock (wide), and'
        ' alternating right top/bottom docks (square) around the 3D viewport.',
    ),
    _LayoutSpec(
        'tiled',
        'Tiled windows',
        'Stacks open panels vertically along the right edge.',
    ),
    _LayoutSpec(
        'tabs',
        'Sidebar with tabs',
        'Hosts open panels in a single right-edge tab bar.',
    ),
    _LayoutSpec(
        'sections',
        'Sidebar with sections',
        'Hosts open panels inside collapsible headers.',
    ),
    _LayoutSpec(
        'dashboard',
        'Dashboard grid',
        'Arranges open panels in a grid of bordered child panes.',
    ),
    _LayoutSpec(
        'floating',
        'Floating (viewer fallback)',
        'Leaves panels unclaimed so the viewer draws floating windows.',
    ),
    _LayoutSpec(
        'hybrid',
        'Hybrid containers',
        'Routes Simple Panel to the menu bar, Hidden Panel to a modal, and the'
        ' rest to a tabbed sidebar.',
    ),
    _LayoutSpec(
        'mobile_tabs',
        'Mobile: Bottom drawer (tabs)',
        'Bottom tabbed drawer sized for narrow screens, keeping the 3D scene'
        ' on top. On desktop, open browser DevTools (F12) and toggle device'
        ' emulation to switch to mobile view.',
    ),
    _LayoutSpec(
        'mobile_sections',
        'Mobile: Bottom drawer (sections)',
        'Bottom scrollable drawer with collapsible sections for narrow'
        ' screens. On desktop, open browser DevTools (F12) and toggle device'
        ' emulation to switch to mobile view.',
    ),
    _LayoutSpec(
        'mobile_tiled',
        'Mobile: Bottom tiled grid',
        'Two-column tiled panel grid along the bottom for narrow screens. On'
        ' desktop, open browser DevTools (F12) and toggle device emulation to'
        ' switch to mobile view.',
    ),
)

LAYOUT_KEYS: tuple[str, ...] = tuple(spec.key for spec in _LAYOUTS)
_LAYOUT_LABELS: list[str] = [spec.label for spec in _LAYOUTS]
_LAYOUT_INDEX: dict[str, int] = {
    spec.key: idx for idx, spec in enumerate(_LAYOUTS)
}

_SHOWCASE_WINDOW = 'Layout Showcase###LayoutShowcase'
_DASHBOARD_WINDOW = 'Dashboard###ShowcaseDashboard'
_DOCKSPACE_HOST_WINDOW = '##ShowcaseDockspaceHost'
_DOCKSPACE_ROOT_NAME = 'ShowcaseDockspaceRoot'
_MOBILE_SCROLLBAR_SIZE = 24.0


class ShowcaseApp(plugin.ViewerPlugin):
  """Designated host plugin demonstrating desktop and mobile GUI layouts.

  Follows the standard three-handler designated host pattern:

  1. `ViewerInitEvent` (`Priority.CRITICAL`): sets `self.viewer.gui_host`.
  2. `BuildGuiEvent` (`Priority.CRITICAL`): applies the ImGui theme before
     normal-priority plugins run.
  3. `HostGuiEvent` (`Priority.LOWEST`): claims everything left unclaimed by
     cooperating plugins and hosts them in the selected Dear ImGui container.
  """

  # Class-level defaults keep live hot-reloaded instances safe across edits.
  theme: ux.GuiTheme = ux.GuiTheme.LIGHT
  _initial_open: dict[str, bool] | None = None
  _pending_resets: set[str] | None = None
  _dock_reset_gen: int = 0
  _panel_dock_gen: dict[str, int] | None = None
  _recenter_controls_frames: int = 0
  _last_layout: str = ''
  _dock_nodes: dict[str, int] | None = None
  _square_slots: dict[str, str] | None = None
  _hidden_plugins: set[int] | None = None

  def __init__(
      self,
      layout: str = 'dockspace',
      *,
      dashboard_columns: int = 2,
      menu_ids: tuple[str, ...] = ('Simple Panel',),
      modal_ids: tuple[str, ...] = ('HiddenPanel',),
  ) -> None:
    if layout not in _LAYOUT_INDEX:
      raise ValueError(
          f'Unknown layout {layout!r}; expected one of {LAYOUT_KEYS}.'
      )
    self.layout = layout
    self.theme = ux.GuiTheme.LIGHT
    self.dashboard_columns = max(dashboard_columns, 1)
    self.selected_tab: str = ''
    self._menu_ids = frozenset(menu_ids)
    self._modal_ids = frozenset(modal_ids)
    self._hosted_guis: tuple[plugin.HostedGui, ...] = ()
    self._initial_open = {}
    self._pending_resets = set()
    self._dock_reset_gen = 0
    self._panel_dock_gen = {}
    self._recenter_controls_frames = 0
    self._last_layout = ''
    self._last_tiled_key: tuple[tuple[str, ...], int, int] | None = None
    self._dock_nodes = {}
    self._square_slots = {}
    self._hidden_plugins = set()

  # ---------------------------------------------------------------------------
  # Designated host lifecycle handlers.
  # ---------------------------------------------------------------------------

  @messages.handler(priority=messages.Priority.CRITICAL)
  def on_viewer_init(self, _: plugin.ViewerInitEvent) -> None:
    self.viewer.gui_host = self

  @messages.handler(priority=messages.Priority.INTERNAL)
  def on_theme(self, event: plugin.ThemeEvent) -> None:
    self.theme = event.theme
    ux.setup_theme(self.theme)

  @messages.handler(priority=messages.Priority.CRITICAL)
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    ux.setup_theme(self.theme)

  @messages.handler(priority=messages.Priority.LOWEST)
  def on_host_gui(self, event: messages.HostGuiEvent) -> None:
    # In Floating fallback mode, leave visible unclaimed panels unclaimed so
    # the viewer draws plain floating windows, while claiming hidden plugin
    # groups without building them so group visibility still works without
    # mutating item.open.
    if self.layout == 'floating':
      hosted = ()
      unclaimed = event.unclaimed
      self._hosted_guis = unclaimed
      for item in unclaimed:
        if not self._is_item_visible(item):
          event.claim(item)
    else:
      hosted = event.claim_all()
      self._hosted_guis = hosted

    if self._initial_open is None:
      self._initial_open = {}
    if self._pending_resets is None:
      self._pending_resets = set()
    if self._panel_dock_gen is None:
      self._panel_dock_gen = {}

    for item in self._hosted_guis:
      self._initial_open.setdefault(item.id, item.open)

    layout_changed = self.layout != self._last_layout
    self._last_layout = self.layout
    controls_reset = 'controls' in self._pending_resets
    if controls_reset:
      self._pending_resets.discard('controls')
      imgui.SetWindowCollapsed(_SHOWCASE_WINDOW, False)
    if controls_reset or layout_changed:
      self._recenter_controls_frames = 2

    io = imgui.GetIO()
    self._build_menu_bar_gui(event, hosted)
    menu_h = imgui.GetFrameHeight()

    open_hosted = [g for g in hosted if g.open and self._is_item_visible(g)]
    if self.layout == 'floating':
      if 'floating' in self._pending_resets:
        self._pending_resets.discard('floating')
        self._reset_floating_windows(io, menu_h, self._hosted_guis)
    elif self.layout == 'dockspace':
      dock_reset = 'dockspace' in self._pending_resets
      self._pending_resets.discard('dockspace')
      self._build_dockspace(event, io, menu_h, open_hosted, dock_reset)
    elif self.layout == 'tiled':
      tiled_reset = 'tiled' in self._pending_resets
      self._pending_resets.discard('tiled')
      self._build_tiled(event, io, menu_h, open_hosted, tiled_reset)
    elif self.layout == 'tabs':
      self._build_tabs(
          event, io, menu_h, open_hosted, 'Sidebar (Tabs)###ShowcaseTabs'
      )
    elif self.layout == 'sections':
      self._build_sections(event, io, menu_h, open_hosted)
    elif self.layout == 'dashboard':
      dash_reset = 'dashboard' in self._pending_resets
      self._pending_resets.discard('dashboard')
      self._build_dashboard(event, io, menu_h, open_hosted, dash_reset)
    elif self.layout == 'hybrid':
      self._build_hybrid(event, io, menu_h, open_hosted)
    elif self.layout == 'mobile_tabs':
      self._build_mobile_tabs(event, io, menu_h, open_hosted)
    elif self.layout == 'mobile_sections':
      self._build_mobile_sections(event, io, menu_h, open_hosted)
    elif self.layout == 'mobile_tiled':
      self._build_mobile_tiled(event, io, menu_h, open_hosted)

    self._build_controls_gui(io, menu_h)

  # ---------------------------------------------------------------------------
  # Public helpers.
  # ---------------------------------------------------------------------------

  def set_layout(self, layout: str) -> None:
    """Switches the active layout without modifying any plugin state."""
    if layout not in _LAYOUT_INDEX:
      raise ValueError(
          f'Unknown layout {layout!r}; expected one of {LAYOUT_KEYS}.'
      )
    self.layout = layout

  def restore_initial_configuration(self) -> None:
    """Restores initial panel visibility, dockspace splits, and geometry."""
    self.selected_tab = ''
    if self._square_slots is not None:
      self._square_slots.clear()
    if self._hidden_plugins is not None:
      self._hidden_plugins.clear()
    initial_open = self._initial_open or {}
    for item in self._hosted_guis:
      item.open = initial_open.get(item.id, True)
    self._pending_resets = {
        'dockspace',
        'tiled',
        'dashboard',
        'floating',
        'controls',
    }

  @property
  def dock_nodes(self) -> dict[str, int]:
    """Current dockspace slot IDs (`left`, `bottom`, `right_top`/`bottom`)."""
    return dict(self._dock_nodes or {})

  def dockspace_slot_for(self, gui: plugin.HostedGui) -> str:
    """Returns the initial dockspace slot for `gui` based on `shape_hint`."""
    if gui.shape_hint == plugin.GuiShapeHint.WIDE:
      return 'bottom'
    if gui.shape_hint == plugin.GuiShapeHint.SQUARE:
      if self._square_slots is None:
        self._square_slots = {}
      if gui.id not in self._square_slots:
        # Alternate square panels between right_top and right_bottom.
        slot = (
            'right_top' if len(self._square_slots) % 2 == 0 else 'right_bottom'
        )
        self._square_slots[gui.id] = slot
      return self._square_slots[gui.id]
    # TALL or unspecified (None) panels dock on the full-height left side.
    return 'left'

  def hybrid_container_for(self, gui: plugin.HostedGui) -> str:
    """Returns `'menu'`, `'modal'`, or `'sidebar'` for Hybrid layout."""
    if gui.id in self._menu_ids:
      return 'menu'
    if gui.id in self._modal_ids:
      return 'modal'
    return 'sidebar'

  def is_plugin_visible(self, owner: plugin.ViewerPlugin) -> bool:
    """Returns whether `owner`'s plugin group is currently shown."""
    if self._hidden_plugins is None:
      return True
    return id(owner) not in self._hidden_plugins

  def set_plugin_visible(
      self, owner: plugin.ViewerPlugin, visible: bool
  ) -> None:
    """Shows or hides `owner`'s group without modifying individual `open`s."""
    if self._hidden_plugins is None:
      self._hidden_plugins = set()
    if visible:
      self._hidden_plugins.discard(id(owner))
    else:
      self._hidden_plugins.add(id(owner))

  def toggle_plugin(self, owner: plugin.ViewerPlugin) -> bool:
    """Toggles `owner`'s group visibility without perturbing panel states."""
    new_visible = not self.is_plugin_visible(owner)
    self.set_plugin_visible(owner, new_visible)
    return new_visible

  def _is_item_visible(self, item: plugin.HostedGui) -> bool:
    owner = self.viewer.hosted_gui_owner(item)
    return True if owner is None else self.is_plugin_visible(owner)

  def _plugin_groups(
      self,
  ) -> list[tuple[plugin.ViewerPlugin, list[plugin.HostedGui]]]:
    """Groups active hosted GUIs by owning plugin in submission order."""
    by_owner: dict[int, tuple[plugin.ViewerPlugin, list[plugin.HostedGui]]] = {}
    for item in self._hosted_guis:
      owner = self.viewer.hosted_gui_owner(item)
      if owner is None:
        continue
      key = id(owner)
      if key not in by_owner:
        by_owner[key] = (owner, [])
      by_owner[key][1].append(item)
    return list(by_owner.values())

  # ---------------------------------------------------------------------------
  # Straight-line layout renderers (no try/finally around event.build).
  # ---------------------------------------------------------------------------

  def _is_mobile_layout(self) -> bool:
    return self.layout.startswith('mobile_')

  @contextlib.contextmanager
  def _mobile_scrollbar(self) -> Iterator[None]:
    """Widens scrollbars for touch dragging in mobile layouts."""
    # Cache before yield so switching desktop <-> mobile inside the block never
    # mismatches PushStyleVar and PopStyleVar.
    is_mobile = self._is_mobile_layout()
    if is_mobile:
      imgui.PushStyleVar(imgui.StyleVar.ScrollbarSize, _MOBILE_SCROLLBAR_SIZE)
    # Omit try/finally so hot-reload frame unwinding never double-pops.
    yield
    if is_mobile:
      imgui.PopStyleVar()

  def _mobile_bands(
      self, io: imgui.IO, menu_h: float
  ) -> tuple[float, float, float, float]:
    """Returns `(controls_y, controls_h, content_y, content_h)` for mobile."""
    avail_h = max(io.DisplaySize.y - menu_h, 160.0)
    controls_h = min(220.0, max(avail_h * 0.27, 130.0), avail_h * 0.42)
    controls_y = float(int(max(io.DisplaySize.y - controls_h, menu_h)))
    content_h = min(280.0, max(avail_h * 0.33, 140.0), controls_y - menu_h)
    content_y = float(int(max(controls_y - content_h, menu_h)))
    return controls_y, controls_h, content_y, max(controls_y - content_y, 60.0)

  def _begin_mobile_drawer(
      self, io: imgui.IO, menu_h: float, title: str
  ) -> bool:
    """Opens a full-width bottom drawer above the mobile controls strip."""
    _, _, content_y, content_h = self._mobile_bands(io, menu_h)
    imgui.SetNextWindowPos(imgui.Vec2(0.0, content_y), imgui.Cond.Always)
    imgui.SetNextWindowSize(
        imgui.Vec2(max(io.DisplaySize.x, 160.0), content_h), imgui.Cond.Always
    )
    flags = (
        int(imgui.WindowFlags.NoMove)
        | int(imgui.WindowFlags.NoResize)
        | int(imgui.WindowFlags.NoDocking)
        | int(imgui.WindowFlags.NoCollapse)
    )
    expanded, _ = imgui.Begin(title, flags=flags)
    return expanded

  def _build_mobile_tabs(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
  ) -> None:
    if not open_items:
      return
    with self._mobile_scrollbar():
      if self._begin_mobile_drawer(
          io, menu_h, 'Mobile Drawer (Tabs)###ShowcaseMobileTabs'
      ):
        if imgui.BeginTabBar('##ShowcaseMobileTabBar'):
          for item in open_items:
            flags = 0
            if self.selected_tab and item.id == self.selected_tab:
              flags = int(imgui.TabItemFlags.SetSelected)
              self.selected_tab = ''
            with chrome.panel_style(item.id):
              selected, item.open = imgui.BeginTabItem(
                  item.name, item.open, flags
              )
              if selected:
                if imgui.BeginChild(
                    f'##mtab_{item.id}',
                    imgui.Vec2(0.0, 0.0),
                    int(imgui.ChildFlags.AlwaysUseWindowPadding),
                ):
                  event.build(item)
                imgui.EndChild()
                imgui.EndTabItem()
          imgui.EndTabBar()
      imgui.End()

  def _build_mobile_sections(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
  ) -> None:
    if not open_items:
      return
    with self._mobile_scrollbar():
      if self._begin_mobile_drawer(
          io, menu_h, 'Mobile Drawer (Sections)###ShowcaseMobileSections'
      ):
        flags = int(imgui.TreeNodeFlags.DefaultOpen)
        for item in open_items:
          with chrome.panel_style(item.id):
            opened, item.open = imgui.CollapsingHeader2(
                item.name, item.open, flags
            )
            if opened:
              imgui.PushID(item.id)
              event.build(item)
              imgui.PopID()
      imgui.End()

  def _build_mobile_tiled(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
  ) -> None:
    if not open_items:
      return
    _, _, content_y, content_h = self._mobile_bands(io, menu_h)
    cols = min(2, len(open_items))
    rows = (len(open_items) + cols - 1) // cols
    tile_w = max(io.DisplaySize.x, 160.0) / cols
    tile_h = max(content_h / rows, 60.0)
    flags = (
        int(imgui.WindowFlags.NoMove)
        | int(imgui.WindowFlags.NoResize)
        | int(imgui.WindowFlags.NoDocking)
        | int(imgui.WindowFlags.NoCollapse)
    )
    with self._mobile_scrollbar():
      for idx, item in enumerate(open_items):
        row, col = divmod(idx, cols)
        imgui.SetNextWindowPos(
            imgui.Vec2(col * tile_w, content_y + row * tile_h),
            imgui.Cond.Always,
        )
        imgui.SetNextWindowSize(imgui.Vec2(tile_w, tile_h), imgui.Cond.Always)
        with chrome.panel_style(item.id):
          expanded, item.open = imgui.Begin(
              f'{item.label}###mobile_tiled_{item.id}', item.open, flags
          )
          if expanded:
            event.build(item)
          imgui.End()

  def _reset_floating_windows(
      self,
      io: imgui.IO,
      menu_h: float,
      guis: tuple[plugin.HostedGui, ...],
  ) -> None:
    """Resets floating fallback window positions, sizes, and collapsed state."""
    base_x = min(360.0, max(io.DisplaySize.x * 0.3, 60.0))
    base_y, step = menu_h + 42.0, 32.0
    for idx, item in enumerate(guis):
      imgui.SetWindowPos(
          item.name, imgui.Vec2(base_x + idx * step, base_y + idx * step)
      )
      imgui.SetWindowSize(item.name, imgui.Vec2(0.0, 0.0))
      imgui.SetWindowCollapsed(item.name, False)

  def _build_dockspace(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
      force_reset: bool,
  ) -> None:
    """Builds a custom dockspace routing panels by `GuiShapeHint`."""
    dock_size = imgui.Vec2(
        max(io.DisplaySize.x, 160.0), max(io.DisplaySize.y - menu_h, 120.0)
    )
    host_flags = (
        int(imgui.WindowFlags.NoTitleBar)
        | int(imgui.WindowFlags.NoCollapse)
        | int(imgui.WindowFlags.NoResize)
        | int(imgui.WindowFlags.NoMove)
        | int(imgui.WindowFlags.NoDocking)
        | int(imgui.WindowFlags.NoBringToFrontOnFocus)
        | int(imgui.WindowFlags.NoNavFocus)
        | int(imgui.WindowFlags.NoBackground)
        | int(imgui.WindowFlags.NoSavedSettings)
    )
    dock_flags = (
        int(imgui.DockNodeFlags.PassthruCentralNode)
        | int(imgui.DockNodeFlags.NoDockingOverCentralNode)
    )

    imgui.SetNextWindowPos(imgui.Vec2(0.0, menu_h), imgui.Cond.Always)
    imgui.SetNextWindowSize(dock_size, imgui.Cond.Always)
    imgui.PushStyleVar(imgui.StyleVar.WindowRounding, 0.0)
    imgui.PushStyleVar(imgui.StyleVar.WindowBorderSize, 0.0)
    imgui.PushStyleVar(imgui.StyleVar.WindowPadding, imgui.Vec2(0.0, 0.0))
    imgui.Begin(_DOCKSPACE_HOST_WINDOW, flags=host_flags)
    imgui.PopStyleVar(3)

    root_id = imgui.GetID(_DOCKSPACE_ROOT_NAME)
    need_build = (
        force_reset
        or not self._dock_nodes
        or not imgui.DockBuilderGetNode(root_id)
    )
    if need_build:
      if force_reset:
        self._dock_reset_gen += 1
      imgui.DockBuilderRemoveNode(root_id)
      # Initialize root_id with DockSpace + CentralNode flags before splitting.
      imgui.DockSpace(
          root_id,
          imgui.Vec2(0.0, 0.0),
          dock_flags | int(imgui.DockNodeFlags.KeepAliveOnly),
      )
      imgui.DockBuilderSetNodeSize(root_id, dock_size)
      # Left full side; center top (viewport) + bottom; right top + bottom.
      left_id, center_id = imgui.DockBuilderSplitNode(
          root_id, imgui.Dir.Left, 0.22
      )
      right_id, center_id = imgui.DockBuilderSplitNode(
          center_id, imgui.Dir.Right, 0.28
      )
      right_bottom_id, right_top_id = imgui.DockBuilderSplitNode(
          right_id, imgui.Dir.Down, 0.50
      )
      bottom_id, center_id = imgui.DockBuilderSplitNode(
          center_id, imgui.Dir.Down, 0.26
      )
      imgui.DockBuilderFinish(root_id)
      self._dock_nodes = {
          'root': root_id,
          'center': center_id,
          'left': left_id,
          'bottom': bottom_id,
          'right_top': right_top_id,
          'right_bottom': right_bottom_id,
      }

    imgui.DockSpace(root_id, imgui.Vec2(0.0, 0.0), dock_flags)
    imgui.End()

    # Dock open panels into their shape-hint slots; use a dockspace-specific
    # ###id so Floating fallback keeps independent positions.
    nodes = self._dock_nodes or {}
    panel_dock_gen = self._panel_dock_gen
    if panel_dock_gen is None:
      panel_dock_gen = {}
      self._panel_dock_gen = panel_dock_gen
    for item in open_items:
      force_dock = need_build or (
          panel_dock_gen.get(item.id, 0) < self._dock_reset_gen
      )
      dock_cond = imgui.Cond.Always if force_dock else imgui.Cond.FirstUseEver
      if self._dock_reset_gen:
        panel_dock_gen[item.id] = self._dock_reset_gen
      dock_id = nodes.get(self.dockspace_slot_for(item), 0)
      if dock_id:
        imgui.SetNextWindowDockID(dock_id, dock_cond)
      if force_dock:
        imgui.SetNextWindowCollapsed(False, imgui.Cond.Always)
      with chrome.panel_style(item.id):
        expanded, item.open = imgui.Begin(
            f'{item.label}###dock_{item.id}', item.open
        )
        if expanded:
          event.build(item)
        imgui.End()

  def _begin_sidebar(self, io: imgui.IO, menu_h: float, title: str) -> bool:
    """Opens a fixed right-edge sidebar window."""
    width = min(340.0, max(io.DisplaySize.x * 0.35, 180.0))
    height = max(io.DisplaySize.y - menu_h, 120.0)
    imgui.SetNextWindowPos(
        imgui.Vec2(io.DisplaySize.x - width, menu_h), imgui.Cond.Always
    )
    imgui.SetNextWindowSize(imgui.Vec2(width, height), imgui.Cond.Always)
    flags = (
        int(imgui.WindowFlags.NoMove)
        | int(imgui.WindowFlags.NoResize)
        | int(imgui.WindowFlags.NoDocking)
    )
    expanded, _ = imgui.Begin(title, flags=flags)
    return expanded

  def _build_tiled(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
      force_reapply: bool,
  ) -> None:
    if not open_items:
      return
    tiled_key = (
        tuple(g.id for g in open_items),
        int(io.DisplaySize.x),
        int(io.DisplaySize.y),
    )
    reapply = force_reapply or tiled_key != self._last_tiled_key
    self._last_tiled_key = tiled_key
    cond = imgui.Cond.Always if reapply else imgui.Cond.FirstUseEver

    width = min(320.0, max(io.DisplaySize.x * 0.35, 180.0))
    height = max(io.DisplaySize.y - menu_h, 120.0) / len(open_items)
    flags = int(imgui.WindowFlags.NoDocking)
    for idx, item in enumerate(open_items):
      imgui.SetNextWindowPos(
          imgui.Vec2(io.DisplaySize.x - width, menu_h + idx * height), cond
      )
      imgui.SetNextWindowSize(imgui.Vec2(width, height), cond)
      if reapply:
        imgui.SetNextWindowCollapsed(False, imgui.Cond.Always)
      with chrome.panel_style(item.id):
        expanded, item.open = imgui.Begin(
            f'{item.label}###tiled_{item.id}', item.open, flags
        )
        if expanded:
          event.build(item)
        imgui.End()

  def _build_tabs(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
      window_title: str,
  ) -> None:
    if not open_items:
      return
    if self._begin_sidebar(io, menu_h, window_title):
      if imgui.BeginTabBar('##ShowcaseTabBar'):
        for item in open_items:
          flags = 0
          if self.selected_tab and item.id == self.selected_tab:
            flags = int(imgui.TabItemFlags.SetSelected)
            self.selected_tab = ''
          with chrome.panel_style(item.id):
            selected, item.open = imgui.BeginTabItem(
                item.name, item.open, flags
            )
            if selected:
              if imgui.BeginChild(
                  f'##tab_{item.id}',
                  imgui.Vec2(0.0, 0.0),
                  int(imgui.ChildFlags.AlwaysUseWindowPadding),
              ):
                event.build(item)
              imgui.EndChild()
              imgui.EndTabItem()
        imgui.EndTabBar()
    imgui.End()

  def _build_sections(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
  ) -> None:
    if not open_items:
      return
    if self._begin_sidebar(io, menu_h, 'Sidebar (Sections)###ShowcaseSections'):
      flags = int(imgui.TreeNodeFlags.DefaultOpen)
      for item in open_items:
        with chrome.panel_style(item.id):
          opened, item.open = imgui.CollapsingHeader2(
              item.name, item.open, flags
          )
          if opened:
            # Scope IDs per item so duplicate widget labels stay isolated.
            imgui.PushID(item.id)
            event.build(item)
            imgui.PopID()
    imgui.End()

  def _build_dashboard(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
      force_reset: bool,
  ) -> None:
    if not open_items:
      return
    dash_w = min(640.0, max(io.DisplaySize.x - 360.0, 260.0))
    dash_h = min(440.0, max(io.DisplaySize.y - menu_h - 80.0, 180.0))
    cond = imgui.Cond.Always if force_reset else imgui.Cond.FirstUseEver
    imgui.SetNextWindowPos(
        imgui.Vec2(io.DisplaySize.x - dash_w - 16.0, menu_h + 24.0), cond
    )
    imgui.SetNextWindowSize(imgui.Vec2(dash_w, dash_h), cond)
    if force_reset:
      imgui.SetNextWindowCollapsed(False, imgui.Cond.Always)
    expanded, _ = imgui.Begin(_DASHBOARD_WINDOW)
    if expanded:
      origin = imgui.GetCursorPos()
      avail = imgui.GetContentRegionAvail()
      gap = 8.0
      cols = min(self.dashboard_columns, len(open_items))
      rows = (len(open_items) + cols - 1) // cols
      cell_w = max((avail.x - gap * (cols - 1)) / cols, 80.0)
      cell_h = max((avail.y - gap * (rows - 1)) / rows, 80.0)
      for idx, item in enumerate(open_items):
        row, col = divmod(idx, cols)
        imgui.SetCursorPos(
            imgui.Vec2(
                origin.x + col * (cell_w + gap),
                origin.y + row * (cell_h + gap),
            )
        )
        with chrome.panel_style(item.id):
          if imgui.BeginChild(
              item.name,
              imgui.Vec2(cell_w, cell_h),
              int(imgui.ChildFlags.Borders),
          ):
            imgui.SeparatorText(item.label)
            event.build(item)
          imgui.EndChild()
    imgui.End()

  def _build_hybrid(
      self,
      event: messages.HostGuiEvent,
      io: imgui.IO,
      menu_h: float,
      open_items: list[plugin.HostedGui],
  ) -> None:
    sidebar_items = [
        g for g in open_items if self.hybrid_container_for(g) == 'sidebar'
    ]
    self._build_tabs(
        event, io, menu_h, sidebar_items, 'Sidebar (Hybrid)###ShowcaseHybrid'
    )
    for item in open_items:
      if self.hybrid_container_for(item) != 'modal':
        continue
      if not imgui.IsPopupOpen(item.name):
        imgui.OpenPopup(item.name)
      imgui.SetNextWindowPos(
          imgui.Vec2(io.DisplaySize.x * 0.5, io.DisplaySize.y * 0.5),
          imgui.Cond.Appearing,
          imgui.Vec2(0.5, 0.5),
      )
      imgui.SetNextWindowSize(imgui.Vec2(380.0, 200.0), imgui.Cond.Appearing)
      with chrome.panel_style(item.id):
        opened, item.open = imgui.BeginPopupModal(
            item.name, item.open, int(imgui.WindowFlags.NoSavedSettings)
        )
        if opened:
          event.build(item)
          imgui.EndPopup()
      # Show at most one modal popup per frame so multiple open modals do not
      # replace each other on Dear ImGui's popup stack.
      break

  # ---------------------------------------------------------------------------
  # Showcase menu bar and control panel.
  # ---------------------------------------------------------------------------

  def _build_menu_bar_gui(
      self,
      event: messages.HostGuiEvent,
      hosted: tuple[plugin.HostedGui, ...],
  ) -> None:
    if not imgui.BeginMainMenuBar():
      return
    if imgui.BeginMenu('View'):
      base = imgui.GetStyleColorVec4(imgui.Col.PopupBg)
      is_dark = chrome.is_dark_bg(base)
      for idx, (owner, items) in enumerate(self._plugin_groups()):
        owner_name = type(owner).__name__
        if imgui.BeginMenu(f'{owner_name}###view_plugin_{idx}'):
          group_visible = self.is_plugin_visible(owner)
          changed, new_visible = imgui.Checkbox(
              f'Show All###view_group_{idx}', group_visible
          )
          if changed:
            self.set_plugin_visible(owner, new_visible)
          imgui.Separator()
          imgui.BeginDisabled(not group_visible)
          for item in items:
            changed, item.open = chrome.colored_checkbox(
                f'{item.label}###view_vis_{item.id}',
                item.open,
                item.id,
                base,
                is_dark,
            )
            if item.description:
              imgui.SetItemTooltip(item.description)
            if changed and item.open:
              self._select_tab_if_tabbed(item)
          imgui.EndDisabled()
          imgui.EndMenu()
      imgui.EndMenu()
    if self.layout == 'hybrid':
      for item in hosted:
        kind = self.hybrid_container_for(item)
        if kind == 'modal' and self._is_item_visible(item):
          if imgui.MenuItem(item.name, '', item.open):
            item.open = not item.open
        elif kind == 'menu' and item.open and self._is_item_visible(item):
          with chrome.panel_style(item.id):
            if imgui.BeginMenu(item.name):
              event.build(item)
              imgui.EndMenu()
    imgui.EndMainMenuBar()

  def _select_tab_if_tabbed(self, item: plugin.HostedGui) -> None:
    if self.layout in ('tabs', 'hybrid', 'mobile_tabs'):
      self.selected_tab = item.id

  def _build_controls_gui(self, io: imgui.IO, menu_h: float) -> None:
    """Builds the layout selector, restore button, and visibility toggles."""
    if self._is_mobile_layout():
      controls_y, controls_h, _, _ = self._mobile_bands(io, menu_h)
      imgui.SetNextWindowPos(imgui.Vec2(0.0, controls_y), imgui.Cond.Always)
      imgui.SetNextWindowSize(
          imgui.Vec2(max(io.DisplaySize.x, 160.0), controls_h),
          imgui.Cond.Always,
      )
      flags = (
          int(imgui.WindowFlags.NoMove)
          | int(imgui.WindowFlags.NoResize)
          | int(imgui.WindowFlags.NoDocking)
          | int(imgui.WindowFlags.NoCollapse)
      )
    else:
      if self._recenter_controls_frames > 0:
        pos_cond = imgui.Cond.Always
        self._recenter_controls_frames -= 1
      else:
        pos_cond = imgui.Cond.FirstUseEver
      if self.layout == 'dockspace':
        # Keep the control window clear of the left dock pane in dockspace mode.
        imgui.SetNextWindowPos(
            imgui.Vec2(io.DisplaySize.x * 0.5, menu_h + 16.0),
            pos_cond,
            imgui.Vec2(0.5, 0.0),
        )
      else:
        imgui.SetNextWindowPos(imgui.Vec2(16.0, menu_h + 24.0), pos_cond)
      imgui.SetNextWindowSize(imgui.Vec2(320.0, 0.0), imgui.Cond.Always)
      max_h = max(io.DisplaySize.y - menu_h - 32.0, 220.0)
      imgui.SetNextWindowSizeConstraints(
          imgui.Vec2(320.0, 0.0), imgui.Vec2(320.0, max_h)
      )
      flags = int(imgui.WindowFlags.NoDocking) | int(imgui.WindowFlags.NoResize)
    with self._mobile_scrollbar():
      expanded, _ = imgui.Begin(_SHOWCASE_WINDOW, flags=flags)
      if expanded:
        imgui.TextWrapped(
            'Switch layouts to see how a designated host arranges the same'
            ' plugins without changing any plugin code.'
        )
        imgui.Spacing()
        if imgui.Button('Restore Initial Configuration', imgui.Vec2(-1.0, 0.0)):
          self.restore_initial_configuration()

        imgui.SeparatorText('Layout')
        imgui.SetNextItemWidth(-1.0)
        current_idx = _LAYOUT_INDEX[self.layout]
        changed, new_idx = imgui.Combo(
            '##LayoutCombo', current_idx, _LAYOUT_LABELS
        )
        if changed:
          self.set_layout(_LAYOUTS[new_idx].key)
        imgui.TextWrapped(_LAYOUTS[_LAYOUT_INDEX[self.layout]].description)

        imgui.SeparatorText('Plugins')
        chrome.build_plugin_group_cards(
            self._plugin_groups(),
            is_mobile=self._is_mobile_layout(),
            is_plugin_visible=self.is_plugin_visible,
            set_plugin_visible=self.set_plugin_visible,
            on_panel_opened=self._select_tab_if_tabbed,
        )
      imgui.End()
