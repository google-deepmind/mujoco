# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================
"""Tests for the Filament renderer's window-size handling."""

from unittest import mock

from absl.testing import absltest

try:
  from mujoco.rendering.filament import renderer
except ImportError:  # mujoco-studio is not installed.
  renderer = None  # pylint: disable=invalid-name


@absltest.skipIf(renderer is None, 'Filament bindings are not installed')
class RendererWindowSizeTest(absltest.TestCase):
  """Tests the bookkeeping for views that render directly to the window."""

  def setUp(self):
    super().setUp()
    self._ctx = mock.MagicMock()
    self._renderer = renderer.Renderer(self._ctx)
    self._renderer.scene('scn')

  def test_set_window_size_rejects_non_positive(self):
    for width, height in ((0, 0), (640, 0), (0, 480), (-1, 480), (640, -1)):
      with self.subTest(width=width, height=height):
        with self.assertRaisesRegex(ValueError, 'must be positive'):
          self._renderer.set_window_size(width, height)

  def test_render_window_before_set_window_size(self):
    with self.assertRaisesRegex(ValueError, 'set_window_size'):
      self._renderer.render([renderer.View(scene='scn', target=None)])

  def test_window_viewport_uses_window_size(self):
    class _FakeRenderRequest:

      def __init__(self):
        self.viewport = mock.MagicMock()

    self._renderer.set_window_size(640, 480)
    with mock.patch.object(renderer.mjrf, 'RenderRequest', _FakeRenderRequest):
      self._renderer.render([
          renderer.View(scene='scn', target=None, viewport=(0.5, 0.5, 0.5, 0.5))
      ])

    request = self._ctx.render.call_args.args[0][0]
    self.assertIsNone(request.target)
    self.assertEqual(request.viewport.left, 320)
    self.assertEqual(request.viewport.bottom, 240)
    self.assertEqual(request.viewport.width, 320)
    self.assertEqual(request.viewport.height, 240)


if __name__ == '__main__':
  absltest.main()
