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
