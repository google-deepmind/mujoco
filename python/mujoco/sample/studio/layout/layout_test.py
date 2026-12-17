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
"""Headless Dear ImGui tests for the layout showcase sample and demo plugins."""

from collections.abc import Callable
import pickle
from unittest import mock

from absl.testing import absltest
from absl.testing import parameterized
from mujoco.sample.studio.layout import layout_app
from mujoco.sample.studio.layout import plugins as layout_plugins
from mujoco.studio import app as studio_app
from mujoco.studio import launch_thread
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import ux
from mujoco.studio import viewer_protocol

from mujoco.studio.dear_imgui import dear_imgui as imgui

_LAYOUT_APPS: dict[str, Callable[[], list[plugin.ViewerPlugin]]] = {
    'studio': lambda: [studio_app.App()],
    **{
        key: lambda k=key: [layout_app.ShowcaseApp(layout=k)]
        for key in layout_app.LAYOUT_KEYS
    },
}


class _HeadlessImGuiViewer(viewer_protocol.Viewer):
  """Windowless Viewer driving real Dear ImGui frames in tests."""

  def prepare_next_frame(self) -> bool:
    return True

  def sync(self) -> None:
    pass

  def get_drop_file(self) -> str:
    return ''

  def upload_image(
      self, tex_id: int, img: str | bytes, width: int, height: int, bpp: int
  ) -> int:
    del img, width, height, bpp
    return tex_id or 1

  def step_imgui_frame(self) -> None:
    imgui.NewFrame()
    self.dispatch(messages.UpdateEvent())
    self.dispatch_gui()
    imgui.Render()


class LayoutShowcaseTest(parameterized.TestCase):

  def setUp(self):
    super().setUp()
    # Real headless Dear ImGui context with docking and assertions enabled.
    self._ctx = imgui.CreateContext()
    self.addCleanup(imgui.DestroyContext, self._ctx)
    ux.set_imgui_context(self._ctx)
    self.addCleanup(ux.set_imgui_context, 0)

    imgui_io = imgui.GetIO()
    imgui_io.DisplaySize = imgui.Vec2(1280.0, 800.0)
    imgui_io.ConfigFlags |= int(imgui.ConfigFlags.DockingEnable)
    imgui_io.BackendFlags |= int(imgui.BackendFlags.RendererHasTextures)
    self.assertTrue(imgui_io.ConfigErrorRecoveryEnableAssert)
    self.assertTrue(imgui_io.ConfigErrorRecoveryEnableDebugLog)

    # Avoid reading/writing ~/.mujoco.ini during tests while keeping real
    # ux.setup_theme, ux.configure_docking_layout, and ux.get_dock_nodes live.
    self.enter_context(
        mock.patch.object(ux, 'load_theme', return_value=ux.GuiTheme.LIGHT)
    )
    self.enter_context(
        mock.patch.object(ux, 'load_settings', return_value=ux.GuiTheme.LIGHT)
    )
    self.enter_context(mock.patch.object(ux, 'save_settings'))

  def _make_viewer(
      self,
      viewer_plugins: list[plugin.ViewerPlugin],
      *,
      title: str = '',
  ) -> _HeadlessImGuiViewer:
    viewer_ep, sim_ep = launch_thread.make_thread_endpoints()
    viewer = _HeadlessImGuiViewer(
        viewer_protocol.ViewerConfig(title=title),
        viewer_ep,
        plugins=viewer_plugins,
    )
    self._last_sim_ep = sim_ep
    viewer.dispatch(plugin.ViewerInitEvent(viewer=viewer))
    return viewer

  def _demo_plugins(
      self,
  ) -> tuple[
      layout_plugins.SimplePanelPlugin,
      layout_plugins.ShapedPanelsPlugin,
      layout_plugins.DynamicPanelsPlugin,
      layout_plugins.CooperatingHostPlugin,
      layout_plugins.CooperatingChildA,
      layout_plugins.CooperatingChildB,
  ]:
    simple, shaped, dynamic, suite, child_a, child_b = (
        layout_plugins.default_demo_plugins()
    )
    assert isinstance(simple, layout_plugins.SimplePanelPlugin)
    assert isinstance(shaped, layout_plugins.ShapedPanelsPlugin)
    assert isinstance(dynamic, layout_plugins.DynamicPanelsPlugin)
    assert isinstance(suite, layout_plugins.CooperatingHostPlugin)
    assert isinstance(child_a, layout_plugins.CooperatingChildA)
    assert isinstance(child_b, layout_plugins.CooperatingChildB)
    return simple, shaped, dynamic, suite, child_a, child_b

  @parameterized.parameters(*_LAYOUT_APPS)
  def test_all_layout_modes_build_shared_plugins_cleanly(self, mode: str):
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer([
        *_LAYOUT_APPS[mode](),
        simple,
        shaped,
        dynamic,
        suite,
        child_a,
        child_b,
    ])

    for _ in range(3):
      viewer.step_imgui_frame()

    # HiddenPanel starts open=False across all layouts.
    self.assertEqual(shaped.build_counts['HiddenPanel'], 0)
    if mode in ('studio', 'dockspace', 'tabs', 'hybrid', 'mobile_tabs'):
      # In tabbed layouts, only the active tab builds on steady frames.
      self.assertGreaterEqual(
          simple.frames_built
          + shaped.build_counts['Tall Panel']
          + shaped.build_counts['WidePanel']
          + shaped.build_counts['Square Panel A']
          + shaped.build_counts['Square Panel B']
          + suite.frames_built,
          1,
      )
    else:
      self.assertGreaterEqual(simple.frames_built, 3)
      self.assertGreaterEqual(shaped.build_counts['Tall Panel'], 3)
      self.assertGreaterEqual(shaped.build_counts['WidePanel'], 3)
      self.assertGreaterEqual(shaped.build_counts['Square Panel A'], 3)
      self.assertGreaterEqual(shaped.build_counts['Square Panel B'], 3)
      self.assertGreaterEqual(suite.frames_built, 3)
      self.assertGreaterEqual(child_a.frames_built, 3)

  @parameterized.parameters(*_LAYOUT_APPS)
  def test_dynamic_panels_add_reopen_and_remove_across_all_layouts(
      self, mode: str
  ):
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    app_plugins = _LAYOUT_APPS[mode]()
    viewer = self._make_viewer(
        [*app_plugins, simple, shaped, dynamic, suite, child_a, child_b]
    )
    viewer.step_imgui_frame()

    # Add two dynamic panels mid-run.
    p1 = dynamic.add_panel()
    viewer.step_imgui_frame()
    p1_gui = viewer.hosted_gui(p1)
    assert p1_gui is not None
    self.assertIs(viewer.hosted_gui_owner(p1_gui), dynamic)

    # Close p1, then add p2: p1 stays closed while p2 builds.
    p1_gui.open = False
    p2 = dynamic.add_panel()
    if mode in ('tabs', 'hybrid', 'mobile_tabs'):
      showcase = app_plugins[0]
      assert isinstance(showcase, layout_app.ShowcaseApp)
      showcase.selected_tab = p2
      viewer.step_imgui_frame()
      viewer.step_imgui_frame()
    else:
      viewer.step_imgui_frame()
    p2_gui = viewer.hosted_gui(p2)
    assert p2_gui is not None
    self.assertFalse(p1_gui.open)
    self.assertTrue(p2_gui.open)
    self.assertGreaterEqual(dynamic.build_counts[p2], 1)

    # Removing p1 drops it from viewer.hosted_guis on the next frame.
    dynamic.remove_panel(p1)
    viewer.step_imgui_frame()
    self.assertIsNone(viewer.hosted_gui(p1))
    self.assertIsNotNone(viewer.hosted_gui(p2))

  def test_studio_app_shape_hints_and_config_overrides(self):
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    config = studio_app.Config(
        hosted_guis={
            'Tall Panel': studio_app.HostedGuiConfig(dock='left'),
            'HiddenPanel': studio_app.HostedGuiConfig(open=True),
        },
    )
    app = studio_app.App(config)
    viewer = self._make_viewer(
        [app, simple, shaped, dynamic, suite, child_a, child_b]
    )
    self.assertIs(viewer.gui_host, app)

    p1 = dynamic.add_panel()
    viewer.step_imgui_frame()
    p1_gui = viewer.hosted_gui(p1)
    assert p1_gui is not None
    for name in (
        'Simple Panel',
        'Square Panel A',
        'Square Panel B',
        p1_gui.name,
        'Cooperating Suite',
        'Hidden Panel###HiddenPanel',
    ):
      imgui.SetWindowFocus(name)
      viewer.step_imgui_frame()

    nodes = ux.get_dock_nodes()
    self.assertNotEqual(nodes.get('options', 0), 0)
    self.assertNotEqual(nodes.get('inspector', 0), 0)
    self.assertNotEqual(nodes.get('console', 0), 0)

    # None / SQUARE -> right, WIDE -> console, Config override -> left,
    # Cooperating Suite -> right (with children inside the same dock).
    self.assertEqual(simple.last_dock_id, nodes['inspector'])
    self.assertEqual(shaped.last_dock_ids['WidePanel'], nodes['console'])
    self.assertEqual(shaped.last_dock_ids['Square Panel A'], nodes['inspector'])
    self.assertEqual(shaped.last_dock_ids['Square Panel B'], nodes['inspector'])
    self.assertEqual(dynamic.last_dock_ids[p1], nodes['inspector'])
    self.assertEqual(shaped.last_dock_ids['Tall Panel'], nodes['options'])
    self.assertEqual(suite.last_dock_id, nodes['inspector'])
    self.assertEqual(child_a.last_dock_id, nodes['inspector'])

    hidden = viewer.hosted_gui('HiddenPanel')
    assert hidden is not None
    self.assertTrue(hidden.open)
    self.assertGreaterEqual(shaped.build_counts['HiddenPanel'], 1)

    # Closing HiddenPanel afterwards is not reverted by startup config.
    before_close = shaped.build_counts['HiddenPanel']
    hidden.open = False
    viewer.step_imgui_frame()
    self.assertFalse(hidden.open)
    self.assertEqual(shaped.build_counts['HiddenPanel'], before_close)

  def test_cooperating_suite_tabs_and_standalone_children(self):
    suite = layout_plugins.CooperatingHostPlugin()
    child_a = layout_plugins.CooperatingChildA()
    child_b = layout_plugins.CooperatingChildB()
    viewer = self._make_viewer([studio_app.App(), suite, child_a, child_b])
    viewer.step_imgui_frame()
    imgui.SetWindowFocus('Cooperating Suite')
    viewer.step_imgui_frame()
    nodes = ux.get_dock_nodes()
    self.assertEqual(suite.last_dock_id, nodes['inspector'])
    self.assertEqual(child_a.last_dock_id, nodes['inspector'])

    # Selecting Child B tab builds Child B inside the same docked suite window.
    suite.selected_tab = 'CoopChildB'
    viewer.step_imgui_frame()
    viewer.step_imgui_frame()
    self.assertEqual(child_b.last_dock_id, nodes['inspector'])

    # Without CooperatingHostPlugin, both children act as ordinary panels.
    standalone_a = layout_plugins.CooperatingChildA()
    standalone_b = layout_plugins.CooperatingChildB()
    standalone_viewer = self._make_viewer([standalone_a, standalone_b])
    standalone_viewer.step_imgui_frame()
    self.assertEqual(standalone_a.frames_built, 1)
    self.assertEqual(standalone_b.frames_built, 1)

  def test_duplicate_gui_host_raises_runtime_error(self):
    with self.assertRaisesRegex(
        RuntimeError, 'App.*ShowcaseApp|ShowcaseApp.*App'
    ):
      self._make_viewer([studio_app.App(), layout_app.ShowcaseApp()])

  def test_sections_layout_isolates_duplicate_widget_labels(self):
    class DuplicateLabelPlugin(plugin.ViewerPlugin):

      def __init__(self, panel_name: str) -> None:
        self._panel_name = panel_name
        self.item_ids: list[int] = []

      @messages.handler
      def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
        self.submit_hosted_gui(self._panel_name, self._build)

      def _build(self) -> None:
        imgui.Button('Same Label')
        self.item_ids.append(imgui.GetItemID())

    p1 = DuplicateLabelPlugin('First Panel')
    p2 = DuplicateLabelPlugin('Second Panel')
    viewer = self._make_viewer(
        [layout_app.ShowcaseApp(layout='sections'), p1, p2]
    )
    viewer.step_imgui_frame()
    self.assertLen(p1.item_ids, 1)
    self.assertLen(p2.item_ids, 1)
    self.assertNotEqual(p1.item_ids[0], p2.item_ids[0])

  def test_showcase_dockspace_routes_by_shape_hint_and_restores_config(self):
    showcase = layout_app.ShowcaseApp(layout='dockspace')
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer(
        [showcase, simple, shaped, dynamic, suite, child_a, child_b]
    )

    # Spawn dynamic panels of each shape hint to verify shape-based routing and
    # right top/bottom alternation across all four square panels.
    p1 = dynamic.add_panel(plugin.GuiShapeHint.SQUARE)
    p2 = dynamic.add_panel(plugin.GuiShapeHint.SQUARE)
    p_tall = dynamic.add_panel(plugin.GuiShapeHint.TALL)
    p_wide = dynamic.add_panel(plugin.GuiShapeHint.WIDE)
    p_default = dynamic.add_panel(None)
    viewer.step_imgui_frame()
    for name in (
        '###dock_Simple Panel',
        '###dock_Tall Panel',
        '###dock_Cooperating Suite',
        '###dock_Square Panel A',
        '###dock_Square Panel B',
        f'###dock_{p1}',
        f'###dock_{p2}',
        f'###dock_{p_tall}',
        f'###dock_{p_wide}',
        f'###dock_{p_default}',
    ):
      imgui.SetWindowFocus(name)
      viewer.step_imgui_frame()

    nodes = showcase.dock_nodes
    for key in ('left', 'bottom', 'right_top', 'right_bottom', 'center'):
      self.assertNotEqual(nodes.get(key, 0), 0)
    self.assertLen(
        {
            nodes['left'],
            nodes['bottom'],
            nodes['right_top'],
            nodes['right_bottom'],
            nodes['center'],
        },
        5,
    )

    # Tall/default -> left, wide -> bottom, squares alternate right top/bottom.
    self.assertEqual(simple.last_dock_id, nodes['left'])
    self.assertEqual(shaped.last_dock_ids['Tall Panel'], nodes['left'])
    self.assertEqual(suite.last_dock_id, nodes['left'])
    self.assertEqual(shaped.last_dock_ids['WidePanel'], nodes['bottom'])
    self.assertEqual(shaped.last_dock_ids['Square Panel A'], nodes['right_top'])
    self.assertEqual(
        shaped.last_dock_ids['Square Panel B'], nodes['right_bottom']
    )
    self.assertEqual(dynamic.last_dock_ids[p1], nodes['right_top'])
    self.assertEqual(dynamic.last_dock_ids[p2], nodes['right_bottom'])
    self.assertEqual(dynamic.last_dock_ids[p_tall], nodes['left'])
    self.assertEqual(dynamic.last_dock_ids[p_wide], nodes['bottom'])
    self.assertEqual(dynamic.last_dock_ids[p_default], nodes['left'])

    # Mutate open flags, move WidePanel to the left dock, and hide a plugin
    # group, then verify restore_initial_configuration() resets everything.
    simple_gui = viewer.hosted_gui('Simple Panel')
    hidden_gui = viewer.hosted_gui('HiddenPanel')
    assert simple_gui is not None and hidden_gui is not None
    simple_gui.open = False
    hidden_gui.open = True
    imgui.NewFrame()
    imgui.SetNextWindowDockID(nodes['left'], imgui.Cond.Always)
    imgui.Begin('Wide Panel (0)###dock_WidePanel')
    imgui.End()
    viewer.dispatch(messages.UpdateEvent())
    viewer.dispatch_gui()
    imgui.Render()
    viewer.step_imgui_frame()
    showcase.set_plugin_visible(shaped, False)
    viewer.step_imgui_frame()

    showcase.restore_initial_configuration()
    viewer.step_imgui_frame()
    viewer.step_imgui_frame()
    self.assertTrue(showcase.is_plugin_visible(shaped))
    self.assertTrue(simple_gui.open)
    self.assertFalse(hidden_gui.open)
    restored_nodes = showcase.dock_nodes
    self.assertEqual(
        shaped.last_dock_ids['WidePanel'], restored_nodes['bottom']
    )

    # Reopening a panel that was closed during Restore re-docks it cleanly.
    hidden_gui.open = True
    viewer.step_imgui_frame()
    imgui.SetWindowFocus('###dock_HiddenPanel')
    viewer.step_imgui_frame()
    self.assertEqual(
        shaped.last_dock_ids['HiddenPanel'], restored_nodes['left']
    )

    # A dynamic panel spawned after frame 1 stays open across Restore, and
    # restoring while in another layout still resets dockspace on switch-back.
    p_late = dynamic.add_panel(plugin.GuiShapeHint.TALL)
    viewer.step_imgui_frame()
    p_late_gui = viewer.hosted_gui(p_late)
    assert p_late_gui is not None
    self.assertTrue(p_late_gui.open)

    imgui.NewFrame()
    imgui.SetNextWindowDockID(restored_nodes['left'], imgui.Cond.Always)
    imgui.Begin('Wide Panel (0)###dock_WidePanel')
    imgui.End()
    viewer.dispatch(messages.UpdateEvent())
    viewer.dispatch_gui()
    imgui.Render()
    viewer.step_imgui_frame()

    showcase.set_layout('tabs')
    viewer.step_imgui_frame()
    showcase.restore_initial_configuration()
    viewer.step_imgui_frame()
    self.assertTrue(p_late_gui.open)

    showcase.set_layout('dockspace')
    viewer.step_imgui_frame()
    viewer.step_imgui_frame()
    self.assertEqual(
        shaped.last_dock_ids['WidePanel'], showcase.dock_nodes['bottom']
    )

  @parameterized.parameters('mobile_tabs', 'mobile_sections', 'mobile_tiled')
  def test_mobile_layouts_render_cleanly_at_phone_viewport(self, mode: str):
    imgui.GetIO().DisplaySize = imgui.Vec2(390.0, 844.0)
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer([
        layout_app.ShowcaseApp(layout=mode),
        simple,
        shaped,
        dynamic,
        suite,
        child_a,
        child_b,
    ])
    for _ in range(3):
      viewer.step_imgui_frame()
    self.assertGreaterEqual(
        simple.frames_built + shaped.build_counts['Tall Panel'], 1
    )

  def test_switching_desktop_and_mobile_via_combo_keeps_style_stack_balanced(
      self,
  ):
    showcase = layout_app.ShowcaseApp(layout='dockspace')
    viewer = self._make_viewer([showcase, *self._demo_plugins()])
    viewer.step_imgui_frame()

    # Switch desktop -> mobile from the Layout combo inside _mobile_scrollbar().
    mobile_idx = layout_app._LAYOUT_INDEX['mobile_tabs']
    with mock.patch.object(
        layout_app.imgui, 'Combo', return_value=(True, mobile_idx)
    ):
      viewer.step_imgui_frame()
    self.assertEqual(showcase.layout, 'mobile_tabs')

    # Switch mobile -> desktop from the Layout combo inside _mobile_scrollbar().
    desktop_idx = layout_app._LAYOUT_INDEX['dockspace']
    with mock.patch.object(
        layout_app.imgui, 'Combo', return_value=(True, desktop_idx)
    ):
      viewer.step_imgui_frame()
    self.assertEqual(showcase.layout, 'dockspace')

  def test_hybrid_layout_routes_menu_modal_and_sidebar(self):
    showcase = layout_app.ShowcaseApp(layout='hybrid')
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer(
        [showcase, simple, shaped, dynamic, suite, child_a, child_b]
    )
    viewer.step_imgui_frame()
    self.assertEqual(
        showcase.hybrid_container_for(viewer.hosted_gui('Simple Panel')), 'menu'
    )
    self.assertEqual(
        showcase.hybrid_container_for(viewer.hosted_gui('HiddenPanel')), 'modal'
    )
    self.assertEqual(
        showcase.hybrid_container_for(viewer.hosted_gui('Tall Panel')),
        'sidebar',
    )

    # Modal MenuItem respects its owning plugin group's visibility toggle.
    seen_menu_items: list[str] = []
    real_menu_item = imgui.MenuItem

    def record_menu_item(label, *args, **kwargs):
      seen_menu_items.append(label)
      return real_menu_item(label, *args, **kwargs)

    with mock.patch.object(
        layout_app.imgui, 'MenuItem', side_effect=record_menu_item
    ):
      viewer.step_imgui_frame()
      self.assertIn('Hidden Panel###HiddenPanel', seen_menu_items)

      seen_menu_items.clear()
      showcase.set_plugin_visible(shaped, False)
      viewer.step_imgui_frame()
      self.assertNotIn('Hidden Panel###HiddenPanel', seen_menu_items)

    showcase.set_plugin_visible(shaped, True)
    hidden = viewer.hosted_gui('HiddenPanel')
    assert hidden is not None
    hidden.open = True
    viewer.step_imgui_frame()
    self.assertGreaterEqual(shaped.build_counts['HiddenPanel'], 1)

  def test_hybrid_layout_shows_one_open_modal_at_a_time(self):
    showcase = layout_app.ShowcaseApp(
        layout='hybrid', modal_ids=('Tall Panel', 'HiddenPanel')
    )
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer(
        [showcase, simple, shaped, dynamic, suite, child_a, child_b]
    )
    viewer.step_imgui_frame()
    tall = viewer.hosted_gui('Tall Panel')
    hidden = viewer.hosted_gui('HiddenPanel')
    assert tall is not None and hidden is not None
    tall.open = True
    hidden.open = True

    tall_before = shaped.build_counts['Tall Panel']
    hidden_before = shaped.build_counts['HiddenPanel']
    viewer.step_imgui_frame()
    viewer.step_imgui_frame()
    # Only the first open modal builds while open; the second waits its turn.
    self.assertGreaterEqual(shaped.build_counts['Tall Panel'], tall_before + 2)
    self.assertEqual(shaped.build_counts['HiddenPanel'], hidden_before)

    # Closing the active modal lets the second open modal appear cleanly.
    tall.open = False
    viewer.step_imgui_frame()
    viewer.step_imgui_frame()
    self.assertGreaterEqual(
        shaped.build_counts['HiddenPanel'], hidden_before + 1
    )

  def test_showcase_switches_layouts_preserving_state_and_handles_theme(self):
    showcase = layout_app.ShowcaseApp(layout='tiled')
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer(
        [showcase, simple, shaped, dynamic, suite, child_a, child_b]
    )
    viewer.step_imgui_frame()
    simple.clicks = 7
    p1 = dynamic.add_panel()

    for mode in layout_app.LAYOUT_KEYS:
      showcase.set_layout(mode)
      viewer.step_imgui_frame()

    self.assertEqual(simple.clicks, 7)
    self.assertIsNotNone(viewer.hosted_gui(p1))

    # Per-plugin visibility toggles hide/show all panels owned by a plugin
    # without perturbing individual HostedGui.open flags.
    showcase.set_layout('tiled')
    viewer.step_imgui_frame()
    shaped_guis = [
        g for g in viewer.hosted_guis if viewer.hosted_gui_owner(g) is shaped
    ]
    self.assertLen(shaped_guis, 5)
    open_before = {g.id: g.open for g in shaped_guis}
    self.assertTrue(open_before['Tall Panel'])
    self.assertFalse(open_before['HiddenPanel'])

    self.assertFalse(showcase.toggle_plugin(shaped))
    self.assertFalse(showcase.is_plugin_visible(shaped))
    self.assertEqual({g.id: g.open for g in shaped_guis}, open_before)
    tall_before = shaped.build_counts['Tall Panel']
    simple_before = simple.frames_built
    viewer.step_imgui_frame()
    self.assertEqual(shaped.build_counts['Tall Panel'], tall_before)
    self.assertEqual(simple.frames_built, simple_before + 1)

    # Floating mode omits already-claimed cooperating children and still honors
    # hidden plugin groups.
    showcase.set_layout('floating')
    viewer.step_imgui_frame()
    self.assertEqual(shaped.build_counts['Tall Panel'], tall_before)
    self.assertEqual({g.id: g.open for g in shaped_guis}, open_before)
    floating_ids = [g.id for g in showcase._hosted_guis]
    self.assertIn('Cooperating Suite', floating_ids)
    self.assertNotIn('CoopChildA', floating_ids)
    self.assertNotIn('CoopChildB', floating_ids)
    group_owners = [owner for owner, _ in showcase._plugin_groups()]
    self.assertNotIn(child_a, group_owners)
    self.assertNotIn(child_b, group_owners)

    # Re-enabling the group resumes building with individual open flags intact.
    showcase.set_layout('tiled')
    self.assertTrue(showcase.toggle_plugin(shaped))
    self.assertTrue(showcase.is_plugin_visible(shaped))
    viewer.step_imgui_frame()
    self.assertEqual(shaped.build_counts['Tall Panel'], tall_before + 1)
    self.assertEqual(shaped.build_counts['HiddenPanel'], 0)
    self.assertEqual({g.id: g.open for g in shaped_guis}, open_before)

    # ThemeEvent updates ShowcaseApp theme cleanly.
    viewer.dispatch(plugin.ThemeEvent(theme=ux.GuiTheme.DARK))
    self.assertEqual(showcase.theme, ux.GuiTheme.DARK)
    viewer.step_imgui_frame()

  def test_showcase_and_demo_plugins_are_picklable_before_and_after_stepping(
      self,
  ):
    fresh_items = [
        layout_app.ShowcaseApp(),
        *layout_plugins.default_demo_plugins(),
    ]
    for item in fresh_items:
      # pylint: disable-next=g-unsafe-pickle-load
      roundtripped = pickle.loads(pickle.dumps(item))
      self.assertIs(type(roundtripped), type(item))

    # CooperatingHostPlugin must not stash HostGuiEvent closures across frames.
    showcase = layout_app.ShowcaseApp()
    simple, shaped, dynamic, suite, child_a, child_b = self._demo_plugins()
    viewer = self._make_viewer(
        [showcase, simple, shaped, dynamic, suite, child_a, child_b]
    )
    viewer.step_imgui_frame()
    self.assertGreaterEqual(suite.frames_built, 1)
    for plug in (showcase, simple, shaped, dynamic, suite, child_a, child_b):
      plug.viewer = None
      # pylint: disable-next=g-unsafe-pickle-load
      roundtripped = pickle.loads(pickle.dumps(plug))
      self.assertIs(type(roundtripped), type(plug))


if __name__ == '__main__':
  absltest.main()
