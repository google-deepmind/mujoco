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
from mujoco.studio.implot import implot


class ImplotTest(absltest.TestCase):

  def setUp(self):
    super().setUp()
    self._imgui_ctx = imgui.CreateContext()
    self.addCleanup(imgui.DestroyContext, self._imgui_ctx)
    implot.set_imgui_context(self._imgui_ctx)
    self.addCleanup(implot.set_imgui_context, 0)
    self._implot_ctx = implot.CreateContext()
    self.addCleanup(implot.DestroyContext, self._implot_ctx)
    io = imgui.GetIO()
    io.DisplaySize = imgui.Vec2(800, 600)
    io.BackendFlags |= int(imgui.BackendFlags.RendererHasTextures)
    io.WantSaveIniSettings = False

  @contextlib.contextmanager
  def _window_frame(self, title: str = 'PlotWindow') -> Iterator[None]:
    imgui.NewFrame()
    imgui.SetNextWindowSize(imgui.Vec2(600, 400))
    opened, _ = imgui.Begin(title)
    try:
      self.assertTrue(opened)
      yield
    finally:
      imgui.End()
      imgui.Render()

  @contextlib.contextmanager
  def _plot_frame(self, title: str = 'TestPlot') -> Iterator[None]:
    with self._window_frame('PlotWindow'):
      self.assertTrue(implot.BeginPlot(title, imgui.Vec2(400, 300)))
      try:
        yield
      finally:
        implot.EndPlot()

  def test_begin_subplots_defaults_ratios_and_validation(self):
    def _draw_2x2(prefix: str) -> None:
      for i in range(4):
        if implot.BeginPlot(f'{prefix}{i}'):
          implot.PlotLine('s', [0.0, 1.0], [0.0, float(i)])
          implot.EndPlot()

    with self._window_frame('SubplotsWindow'):
      self.assertTrue(
          implot.BeginSubplots('DefaultSubplots', 2, 2, imgui.Vec2(400, 200))
      )
      _draw_2x2('P')
      implot.EndSubplots()

      self.assertTrue(
          implot.BeginSubplots(
              'RatioSubplots',
              2,
              2,
              imgui.Vec2(400, 200),
              int(implot.SubplotFlags.LinkAllX),
              [1.0, 2.0],
              [1.0, 3.0],
          )
      )
      _draw_2x2('R')
      implot.EndSubplots()

      size = imgui.Vec2(200, 200)
      self.assertRaisesRegex(
          ValueError, 'rows=0', implot.BeginSubplots, 'Z', 0, 2, size
      )
      self.assertRaisesRegex(
          ValueError, 'cols=-1', implot.BeginSubplots, 'N', 2, -1, size
      )
      self.assertRaisesRegex(
          ValueError,
          'overflows int',
          implot.BeginSubplots,
          'OV',
          50000,
          50000,
          size,
      )
      self.assertRaisesRegex(
          ValueError,
          'got 1',
          implot.BeginSubplots,
          'SR',
          2,
          2,
          size,
          0,
          [1.0],
          None,
      )
      self.assertRaisesRegex(
          ValueError,
          'got 1',
          implot.BeginSubplots,
          'SC',
          2,
          2,
          size,
          0,
          None,
          [1.0],
      )
      # Longer lists are rejected too, so stale ratios are caught when the
      # row or column count changes.
      self.assertRaisesRegex(
          ValueError,
          'exactly 2 elements, got 3',
          implot.BeginSubplots,
          'LR',
          2,
          2,
          size,
          0,
          [1.0, 2.0, 3.0],
          None,
      )
      self.assertRaisesRegex(
          ValueError,
          'exactly 2 elements, got 3',
          implot.BeginSubplots,
          'LC',
          2,
          2,
          size,
          0,
          None,
          [1.0, 2.0, 3.0],
      )

      # Zero entry is allowed when the sum is positive.
      self.assertTrue(
          implot.BeginSubplots(
              'ZeroAllowed', 2, 2, size, 0, [0.0, 1.0], [1.0, 0.0]
          )
      )
      _draw_2x2('ZA')
      implot.EndSubplots()

      bad_ratios = (
          ('zero_sum', [0.0, 0.0]),
          ('negative', [-1.0, 2.0]),
          ('nan', [float('nan'), 1.0]),
          ('inf', [float('inf'), 1.0]),
          ('overflow_sum', [3e38, 3e38]),
      )
      for label, bad in bad_ratios:
        with self.subTest(row=label), self.assertRaises(ValueError):
          implot.BeginSubplots(f'BR_{label}', 2, 2, size, 0, bad, None)
        with self.subTest(col=label), self.assertRaises(ValueError):
          implot.BeginSubplots(f'BC_{label}', 2, 2, size, 0, None, bad)

  def test_unsafe_axis_links_are_not_exposed(self):
    self.assertFalse(hasattr(implot, 'SetupAxisLinks'))
    self.assertFalse(hasattr(implot, 'SetNextAxisLinks'))

  def test_drag_tools_return_updated_coords_and_interaction_flags(self):
    col = imgui.Vec4(1.0, 0.0, 0.0, 1.0)
    with self._plot_frame('DragPlot'):
      implot.SetupAxesLimits(0.0, 10.0, 0.0, 10.0, implot.Cond.Always)

      mod, x, y, clicked, hovered, held = implot.DragPoint(1, 2.5, 3.5, col)
      self.assertFalse(mod)
      self.assertAlmostEqual(x, 2.5)
      self.assertAlmostEqual(y, 3.5)
      self.assertEqual((clicked, hovered, held), (False, False, False))

      mod, lx, clicked, hovered, held = implot.DragLineX(2, 4.0, col)
      self.assertFalse(mod)
      self.assertAlmostEqual(lx, 4.0)
      self.assertEqual((clicked, hovered, held), (False, False, False))

      mod, ly, clicked, hovered, held = implot.DragLineY(3, 6.0, col)
      self.assertFalse(mod)
      self.assertAlmostEqual(ly, 6.0)
      self.assertEqual((clicked, hovered, held), (False, False, False))

      mod, x1, y1, x2, y2, clicked, hovered, held = implot.DragRect(
          4, 1.0, 2.0, 5.0, 6.0, col
      )
      self.assertFalse(mod)
      self.assertAlmostEqual(x1, 1.0)
      self.assertAlmostEqual(y1, 2.0)
      self.assertAlmostEqual(x2, 5.0)
      self.assertAlmostEqual(y2, 6.0)
      self.assertEqual((clicked, hovered, held), (False, False, False))

  def test_setup_axis_ticks_validation(self):
    with self._plot_frame('TicksPlot'):
      implot.SetupAxisTicks(implot.Axis.X1, [0.0, 1.0, 2.0], ['a', 'b', 'c'])
      implot.SetupAxisTicks(implot.Axis.Y1, [0.0, 1.0], [])
      implot.SetupAxisTicks(implot.Axis.Y1, [])
      with self.assertRaisesRegex(ValueError, 'got 1'):
        implot.SetupAxisTicks(implot.Axis.X1, [0.0, 1.0, 2.0], ['only_one'])

  def test_plot_functions_accept_valid_and_empty_arrays(self):
    xs = [0.0, 1.0, 2.0]
    ys = [1.0, 2.0, 3.0]
    with self._plot_frame('ValidPlot'):
      # Includes empty arrays, cyclic offsets, and auto (-1) / zero stride.
      implot.PlotLine('line', xs, ys)
      implot.PlotLine('line_empty', [], [])
      implot.PlotLine('line_offset', xs, ys, 0, -1, -1)
      implot.PlotLine('line_zero_stride', xs, ys, 0, 0, 0)
      implot.PlotScatter('scatter', xs, ys)
      implot.PlotScatter('scatter_empty', [], [])
      implot.PlotStairs('stairs', xs, ys)
      implot.PlotStairs('stairs_empty', [], [])
      implot.PlotShaded('shaded1', xs, ys, 0.0)
      implot.PlotShaded('shaded1_empty', [], [], 0.0)
      implot.PlotShaded('shaded2', xs, ys, [2.0, 3.0, 4.0])
      implot.PlotShaded('shaded2_empty', [], [], [])
      implot.PlotBars('bars', xs, ys, 0.5)
      implot.PlotBars('bars_empty', [], [], 0.5)
      implot.PlotErrorBars('err1', xs, ys, [0.1, 0.2, 0.3])
      implot.PlotErrorBars('err1_empty', [], [], [])
      implot.PlotErrorBars('err2', xs, ys, [0.1, 0.1, 0.1], [0.2, 0.2, 0.2])
      implot.PlotErrorBars('err2_empty', [], [], [], [])
      implot.PlotStems('stems', xs, ys)
      implot.PlotStems('stems_empty', [], [])
      implot.PlotDigital('digital', xs, ys)
      implot.PlotDigital('digital_empty', [], [])

  def test_plot_functions_reject_short_arrays_and_bad_strides(self):
    xs = [0.0, 1.0, 2.0]
    ys = [1.0, 2.0, 3.0]
    short = [1.0, 2.0]
    with self._plot_frame('BadPlot'):
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotLine, 'l', xs, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotScatter, 'sc', xs, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotStairs, 'st', xs, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotShaded, 'sh1', xs, short, 0.0
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotShaded, 'sh2', xs, ys, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotBars, 'b', xs, short, 0.5
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotErrorBars, 'e1', xs, ys, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotErrorBars, 'e2n', xs, ys, short, ys
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotErrorBars, 'e2p', xs, ys, ys, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotStems, 'stm', xs, short
      )
      self.assertRaisesRegex(
          ValueError, 'has 2', implot.PlotDigital, 'd', xs, short
      )
      self.assertRaisesRegex(
          ValueError, 'got -8', implot.PlotLine, 'sn', xs, ys, 0, 0, -8
      )
      self.assertRaisesRegex(
          ValueError, 'got 4', implot.PlotLine, 'su', xs, ys, 0, 0, 4
      )
      self.assertRaisesRegex(
          ValueError, 'need at least 5', implot.PlotLine, 'so', xs, ys, 0, 0, 16
      )

  def test_required_strings_reject_none_and_nullable_strings_allow_none(self):
    with self._window_frame('StringTestWindow'):
      with self.assertRaises(TypeError):
        implot.BeginPlot(None)
      with self.assertRaises(TypeError):
        implot.BeginSubplots(None, 1, 1, imgui.Vec2(200, 200))

      self.assertTrue(implot.BeginPlot('ValidPlot', imgui.Vec2(300, 200)))
      try:
        # Nullable setup strings accept None.
        implot.SetupAxes(None, None)
        implot.SetupAxis(implot.Axis.X1, None)
        implot.SetupAxisFormat(implot.Axis.X1, None)

        with self.assertRaises(TypeError):
          implot.PlotLine(None, [0.0, 1.0], [0.0, 1.0])
        with self.assertRaises(TypeError):
          implot.PlotText(None, 0.5, 0.5)
      finally:
        implot.EndPlot()

  def test_setup_axis_format_validates_format_spec(self):
    valid_specs = (
        None,
        '',
        'units',
        '100%%',
        '%.2f',
        '%g ms',
        '$%.0f',
        '%+06.1e%%',
        '123456789012345',
    )
    for fmt in valid_specs:
      with self.subTest(valid=fmt), self._plot_frame(f'FmtOk_{fmt}'):
        implot.SetupAxisFormat(implot.Axis.X1, fmt)

    invalid_specs = (
        '1234567890123456',
        '%',
        '100%%%',
        '%.',
        '%s',
        '%n',
        '%d',
        '%p',
        '%Lf',
        '%*f',
        '%.*f',
        '%f %f',
        '%1$f',
    )
    with self._plot_frame('FmtBad'):
      for fmt in invalid_specs:
        with self.subTest(invalid=fmt), self.assertRaises(ValueError):
          implot.SetupAxisFormat(implot.Axis.X1, fmt)


if __name__ == '__main__':
  absltest.main()
