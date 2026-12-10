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

from collections.abc import Iterator
import contextlib

from absl.testing import absltest

from mujoco.studio.dear_imgui import dear_imgui as imgui


class DearImguiTest(absltest.TestCase):

  def setUp(self):
    super().setUp()
    self._ctx = imgui.CreateContext()
    self.addCleanup(imgui.DestroyContext, self._ctx)
    io = imgui.GetIO()
    io.DisplaySize = imgui.Vec2(800, 600)
    io.BackendFlags |= int(imgui.BackendFlags.RendererHasTextures)
    io.WantSaveIniSettings = False

  @contextlib.contextmanager
  def _frame(self, window_name: str = 'TestWindow') -> Iterator[None]:
    imgui.NewFrame()
    opened, _ = imgui.Begin(window_name)
    try:
      self.assertTrue(opened)
      yield
    finally:
      imgui.End()
      imgui.Render()

  @contextlib.contextmanager
  def _tab_bar(self, name: str) -> Iterator[None]:
    self.assertTrue(imgui.BeginTabBar(name))
    try:
      yield
    finally:
      imgui.EndTabBar()

  def test_begin_p_open_none_and_bool(self):
    imgui.NewFrame()
    opened_default, open_default = imgui.Begin('DefaultWindow')
    imgui.End()
    opened_none, open_none = imgui.Begin('NoneWindow', None)
    imgui.End()
    opened_true, open_true = imgui.Begin('OpenWindow', True)
    imgui.End()
    opened_false, open_false = imgui.Begin('ClosedWindow', False)
    imgui.End()
    imgui.Render()

    self.assertTrue(opened_default)
    self.assertTrue(open_default)
    self.assertTrue(opened_none)
    self.assertTrue(open_none)
    self.assertTrue(opened_true)
    self.assertTrue(open_true)
    self.assertTrue(opened_false)
    self.assertFalse(open_false)

  def test_begin_popup_modal_p_open_none_and_bool(self):
    with self._frame():
      imgui.OpenPopup('ModalDefault')
      opened_default, open_default = imgui.BeginPopupModal('ModalDefault')
      self.assertTrue(opened_default)
      self.assertTrue(open_default)
      imgui.EndPopup()

      imgui.OpenPopup('ModalNone')
      opened_none, open_none = imgui.BeginPopupModal('ModalNone', None)
      self.assertTrue(opened_none)
      self.assertTrue(open_none)
      imgui.EndPopup()

      imgui.OpenPopup('ModalOpen')
      opened_true, open_true = imgui.BeginPopupModal('ModalOpen', True)
      self.assertTrue(opened_true)
      self.assertTrue(open_true)
      imgui.EndPopup()

      imgui.OpenPopup('ModalClosed')
      opened_false, open_false = imgui.BeginPopupModal('ModalClosed', False)
      self.assertFalse(opened_false)
      self.assertFalse(open_false)

  def test_color_picker4_default_and_ref_col(self):
    with self._frame():
      changed, col = imgui.ColorPicker4('PickerDefault', [0.2, 0.4, 0.6, 0.8])
      self.assertFalse(changed)
      self.assertLen(col, 4)
      self.assertAlmostEqual(col[0], 0.2, places=5)
      self.assertAlmostEqual(col[3], 0.8, places=5)

      changed_none, col_none = imgui.ColorPicker4(
          'PickerNone', [0.1, 0.2, 0.3, 1.0], 0, None
      )
      self.assertFalse(changed_none)
      self.assertLen(col_none, 4)

      changed_ref, col_ref = imgui.ColorPicker4(
          'PickerRef', [0.1, 0.2, 0.3, 1.0], 0, [0.9, 0.8, 0.7, 0.5]
      )
      self.assertFalse(changed_ref)
      self.assertLen(col_ref, 4)

      changed_no_alpha, col_no_alpha = imgui.ColorPicker4(
          'PickerNoAlpha',
          [0.1, 0.2, 0.3],
          int(imgui.ColorEditFlags.NoAlpha),
          [0.4, 0.5, 0.6],
      )
      self.assertFalse(changed_no_alpha)
      self.assertLen(col_no_alpha, 3)

  def test_color_widgets_validate_buffer_lengths(self):
    no_alpha = int(imgui.ColorEditFlags.NoAlpha)
    with self._frame():
      self.assertLen(imgui.ColorEdit3('Edit3', [0.1, 0.2, 0.3])[1], 3)
      self.assertLen(imgui.ColorEdit4('Edit4', [0.1, 0.2, 0.3, 0.4])[1], 4)
      self.assertLen(
          imgui.ColorEdit4('Edit4NoAlpha', [0.1, 0.2, 0.3], no_alpha)[1], 3
      )
      self.assertLen(imgui.ColorPicker3('Picker3', [0.1, 0.2, 0.3])[1], 3)

      bad_cases = [
          ('ColorEdit3', lambda: imgui.ColorEdit3('E3', [0.1, 0.2])),
          ('ColorEdit4', lambda: imgui.ColorEdit4('E4', [0.1, 0.2, 0.3])),
          (
              'ColorEdit4 NoAlpha',
              lambda: imgui.ColorEdit4('E4N', [0.1, 0.2], no_alpha),
          ),
          ('ColorPicker3', lambda: imgui.ColorPicker3('P3', [0.1, 0.2])),
          ('ColorPicker4', lambda: imgui.ColorPicker4('P4', [0.1, 0.2, 0.3])),
          (
              'ColorPicker4 ref_col',
              lambda: imgui.ColorPicker4(
                  'PR', [0.1, 0.2, 0.3, 1.0], 0, [0.5, 0.6, 0.7]
              ),
          ),
          (
              'ColorPicker4 NoAlpha ref_col',
              lambda: imgui.ColorPicker4(
                  'PRN', [0.1, 0.2, 0.3], no_alpha, [0.5, 0.6]
              ),
          ),
      ]
      for name, call in bad_cases:
        with self.subTest(name), self.assertRaisesRegex(ValueError, 'got '):
          call()
      with self.assertRaises(TypeError):
        imgui.ColorPicker4('FloatRefCol', [0.1, 0.2, 0.3, 1.0], 0, 1.0)

  def test_begin_tab_item_overloads(self):
    no_tooltip = imgui.TabItemFlags.NoTooltip
    non_closable_cases = [
        ('Tab1', lambda: imgui.BeginTabItem('Tab1')),
        (
            'TabFlagsInt',
            lambda: imgui.BeginTabItem('TabFlagsInt', int(no_tooltip)),
        ),
        (
            'TabFlagsEnum',
            lambda: imgui.BeginTabItem('TabFlagsEnum', no_tooltip),
        ),
        (
            'TabFlagsKw',
            lambda: imgui.BeginTabItem('TabFlagsKw', flags=no_tooltip),
        ),
    ]
    closable_cases = [
        ('TabTrue', lambda: imgui.BeginTabItem('TabTrue', True)),
        (
            'TabTrueFlags',
            lambda: imgui.BeginTabItem('TabTrueFlags', True, int(no_tooltip)),
        ),
    ]
    with self._frame(), self._tab_bar('TabBar'):
      for name, call in non_closable_cases:
        with self.subTest(name):
          res = call()
          try:
            self.assertIsInstance(res, bool)
          finally:
            if res:
              imgui.EndTabItem()

      for name, call in closable_cases:
        with self.subTest(name):
          res = call()
          try:
            self.assertIsInstance(res, tuple)
            self.assertTrue(res[1])
          finally:
            if isinstance(res, tuple) and res[0]:
              imgui.EndTabItem()

      self.assertEqual(imgui.BeginTabItem('TabFalse', False), (False, False))

  def test_begin_tab_item_p_open_none(self):
    no_tooltip = int(imgui.TabItemFlags.NoTooltip)
    # Dedicated tab bars verify that p_open=None passes nullptr (visible and
    # selected as the sole tab) rather than converting None to False.
    cases = [
        ('NoneTabBar', lambda: imgui.BeginTabItem('TabNone', None)),
        (
            'NoneFlagsTabBar',
            lambda: imgui.BeginTabItem('TabNoneFlags', None, no_tooltip),
        ),
        (
            'KwNoneTabBar',
            lambda: imgui.BeginTabItem(
                'TabKwNone', p_open=None, flags=no_tooltip
            ),
        ),
    ]
    with self._frame():
      for bar_name, call in cases:
        with self.subTest(bar_name), self._tab_bar(bar_name):
          self.assertEqual(call(), (True, True))
          imgui.EndTabItem()

  def test_menu_item_and_menu_item2(self):
    with self._frame():
      activated = imgui.MenuItem('SimpleItem', 'Ctrl+S', True, True)
      self.assertIsInstance(activated, bool)
      self.assertFalse(activated)

      res_true = imgui.MenuItem2('ToggleTrue', 'Ctrl+T', True, True)
      self.assertEqual(res_true, (False, True))

      res_false = imgui.MenuItem2('ToggleFalse', None, False)
      self.assertEqual(res_false, (False, False))

      with self.assertRaises(TypeError):
        imgui.MenuItem2('ToggleNone', None, None)

  def test_scalar_output_widgets_and_none_rejection(self):
    with self._frame():
      self.assertEqual(imgui.Checkbox('ChkT', True), (False, True))
      self.assertEqual(imgui.Checkbox('ChkF', False), (False, False))

      default_open = int(imgui.TreeNodeFlags.DefaultOpen)
      self.assertEqual(
          imgui.CollapsingHeader2('HdrTrue', True, default_open), (True, True)
      )
      self.assertEqual(
          imgui.CollapsingHeader2('HdrFalse', False, default_open),
          (False, False),
      )
      self.assertEqual(
          imgui.CollapsingHeader2('HdrNone', None, default_open), (True, True)
      )

      self.assertEqual(imgui.Selectable2('SelT', True), (False, True))
      self.assertEqual(imgui.Selectable2('SelF', False), (False, False))
      self.assertEqual(imgui.DragInt('DI', 7), (False, 7))
      self.assertEqual(imgui.SliderInt('SI', 3, 0, 10), (False, 3))
      self.assertEqual(imgui.InputInt('II', 42), (False, 42))

      float_widgets = [
          ('DragFloat', imgui.DragFloat('DF', 1.5), 1.5, 5),
          ('SliderFloat', imgui.SliderFloat('SF', 0.25, 0.0, 1.0), 0.25, 5),
          ('SliderAngle', imgui.SliderAngle('SA', 0.5), 0.5, 5),
          ('InputFloat', imgui.InputFloat('IF', 2.5), 2.5, 5),
          ('InputDouble', imgui.InputDouble('ID', 3.14159265), 3.14159265, 7),
      ]
      for name, (changed, val), expected, places in float_widgets:
        with self.subTest(name):
          self.assertFalse(changed)
          self.assertAlmostEqual(val, expected, places=places)

      for name, call in [
          ('Checkbox', lambda: imgui.Checkbox('ChkNone', None)),
          ('Selectable2', lambda: imgui.Selectable2('SelNone', None)),
          ('DragFloat', lambda: imgui.DragFloat('DFNone', None)),
          ('DragInt', lambda: imgui.DragInt('DINone', None)),
      ]:
        with self.subTest(name), self.assertRaises(TypeError):
          call()

  def test_vector_scalar_widgets_validate_non_empty(self):
    with self._frame():
      self.assertEqual(imgui.DragIntN('DIN', [1, 2]), (False, [1, 2]))
      self.assertEqual(imgui.SliderIntN('SIN', [1, 2], 0, 10), (False, [1, 2]))
      self.assertEqual(imgui.InputIntN('IIN', [1, 2]), (False, [1, 2]))
      for name, (changed, vals) in [
          ('DragFloatN', imgui.DragFloatN('DFN', [1.0, 2.0])),
          ('SliderFloatN', imgui.SliderFloatN('SFN', [0.25, 0.75], 0.0, 1.0)),
          ('InputFloatN', imgui.InputFloatN('IFN', [1.5, 2.5])),
      ]:
        with self.subTest(name):
          self.assertFalse(changed)
          self.assertLen(vals, 2)

      for name, call in [
          ('DragFloatN', lambda: imgui.DragFloatN('EmptyDFN', [])),
          ('DragIntN', lambda: imgui.DragIntN('EmptyDIN', [])),
          (
              'SliderFloatN',
              lambda: imgui.SliderFloatN('EmptySFN', [], 0.0, 1.0),
          ),
          ('SliderIntN', lambda: imgui.SliderIntN('EmptySIN', [], 0, 10)),
          ('InputFloatN', lambda: imgui.InputFloatN('EmptyIFN', [])),
          ('InputIntN', lambda: imgui.InputIntN('EmptyIIN', [])),
      ]:
        with self.subTest(name), self.assertRaisesRegex(ValueError, 'got 0'):
          call()

  def test_color_convert_rgb_hsv_roundtrip(self):
    h, s, v = imgui.ColorConvertRGBtoHSV(1.0, 0.0, 0.0)
    self.assertAlmostEqual(h, 0.0, places=5)
    self.assertAlmostEqual(s, 1.0, places=5)
    self.assertAlmostEqual(v, 1.0, places=5)

    h, s, v = imgui.ColorConvertRGBtoHSV(0.2, 0.6, 0.8)
    r, g, b = imgui.ColorConvertHSVtoRGB(h, s, v)
    self.assertAlmostEqual(r, 0.2, places=5)
    self.assertAlmostEqual(g, 0.6, places=5)
    self.assertAlmostEqual(b, 0.8, places=5)

  def test_push_id_get_id_and_calc_text_size_safety(self):
    with self._frame():
      imgui.PushID('scope')
      imgui.PushID(123)
      id_val = imgui.GetID('widget')
      self.assertIsInstance(id_val, int)
      imgui.PopID()
      imgui.PopID()

      with self.assertRaises(TypeError):
        imgui.PushID('begin', 'end')
      with self.assertRaises(TypeError):
        imgui.GetID('begin', 'end')

      size_1 = imgui.CalcTextSize('Hello##hidden')
      size_none = imgui.CalcTextSize('Hello##hidden', None, True, 200.0)
      self.assertGreater(size_1.x, 0.0)
      self.assertGreater(size_none.x, 0.0)
      self.assertLess(size_none.x, size_1.x)

      with self.assertRaises(TypeError):
        imgui.CalcTextSize('Hello', 'lo')

  def test_required_strings_reject_none_while_nullable_strings_allow_none(self):
    with self._frame():
      with self.assertRaises(TypeError):
        imgui.Button(None)
      with self.assertRaises(TypeError):
        imgui.OpenPopup(None)
      with self.assertRaises(TypeError):
        imgui.Text(None)
      with self.assertRaises(TypeError):
        imgui.Combo(None, 0, ['A', 'B'])
      with self.assertRaises(TypeError):
        imgui.ComboStr('c', 0, None)
      with self.assertRaises(TypeError):
        imgui.GetWindowDrawList().AddText(imgui.Vec2(0, 0), 0xFFFFFFFF, None)

      # Nullable C-string parameters still accept None.
      imgui.ProgressBar(0.5, imgui.Vec2(0, 0), None)
      imgui.MenuItem('M', None)
      imgui.SetWindowFocus(None)

  def test_get_color_u32_overloads_do_not_shadow_packed_colors(self):
    with self._frame():
      col_enum = imgui.GetColorU32(imgui.Col.Text)
      self.assertGreater(col_enum, 0)
      col_vec4 = imgui.GetColorU32(imgui.Vec4(1.0, 0.0, 0.0, 1.0))
      self.assertEqual(col_vec4, 0xFF0000FF)
      # Packed color with alpha < 128 (< 0x80000000) must dispatch to the
      # ImU32 overload rather than indexing style.Colors[idx].
      packed_low_alpha = 0x40112233
      self.assertEqual(imgui.GetColorU32(packed_low_alpha), packed_low_alpha)

  def test_font_atlas_doc_uses_bound_font_type(self):
    doc = imgui.FontAtlas.__getitem__.__doc__ or ''
    self.assertIn('Font', doc)
    self.assertNotIn('ImFont', doc)

  def test_io_fonts_doc_uses_bound_font_atlas_type(self):
    doc = imgui.IO.Fonts.fget.__doc__ or ''
    self.assertIn('FontAtlas', doc)
    self.assertNotIn('ImFontAtlas', doc)

  def test_combo_str_handles_single_and_nul_separated_strings(self):
    with self._frame():
      self.assertEqual(imgui.ComboStr('Single', 0, 'Alpha'), (False, 0))
      self.assertEqual(
          imgui.ComboStr('Multi', 1, 'Alpha\x00Beta\x00'), (False, 1)
      )


if __name__ == '__main__':
  absltest.main()
