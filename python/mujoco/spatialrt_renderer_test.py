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
"""Tests for mujoco.spatialrt_renderer."""

import pathlib
import types
from unittest import mock

from absl.testing import absltest
from mujoco import spatialrt_renderer
import numpy as np


def _make_stub_module(recorded: dict[str, object]) -> types.SimpleNamespace:
  mod = types.SimpleNamespace()

  def _build_demo(
      path: pathlib.Path, device: str = 'cpu', face_res: int = 160
  ) -> None:
    del face_res
    recorded['baked_device'] = device
    path.write_bytes(b'stub')

  class _Bridge:

    def __init__(self, num_envs: int, height: int, width: int) -> None:
      self._buf = np.empty((num_envs, height, width, 4), dtype=np.float16)
      self._buf[..., 0] = 0.25
      self._buf[..., 1] = 0.50
      self._buf[..., 2] = 0.75
      self._buf[..., 3] = 2.25

    def render_mjdata_batch(self, datas: list[object]) -> np.ndarray:
      del datas
      return self._buf

  def _attach(model: object, **kwargs: object) -> _Bridge:
    del model
    recorded['attach_device'] = kwargs['device']
    return _Bridge(
        int(kwargs['num_envs']), int(kwargs['height']), int(kwargs['width'])
    )

  mod.build_demo_arena_capsule = _build_demo
  mod.attach_spatialrt_to_mujoco = _attach
  return mod


class SpatialRTRendererTest(absltest.TestCase):

  def test_missing_package_error(self) -> None:
    with mock.patch('importlib.import_module', side_effect=ModuleNotFoundError):
      with self.assertRaisesRegex(ModuleNotFoundError, 'spatialrt'):
        spatialrt_renderer.SpatialRTRenderer(
            model=object(), num_envs=2, device='cpu'
        )

  def test_batched_rgb_and_rgbd_channels_and_auto_device(self) -> None:
    recorded: dict[str, object] = {}
    stub = _make_stub_module(recorded)
    with spatialrt_renderer.SpatialRTRenderer(
        model=object(),
        height=32,
        width=48,
        num_envs=4,
        device='auto',
        spatialrt_module=stub,
    ) as renderer:
      self.assertNotEqual(recorded['baked_device'], 'auto')
      self.assertEqual(recorded['baked_device'], recorded['attach_device'])
      renderer.update_scene_batch([object() for _ in range(4)])
      rgb = renderer.render(rgbd=False)
      rgbd = renderer.render(rgbd=True)
      self.assertEqual(rgb.shape, (4, 32, 48, 3))
      self.assertEqual(rgbd.shape, (4, 32, 48, 4))
      np.testing.assert_allclose(rgb[0, 0, 0], [0.25, 0.50, 0.75], atol=1e-3)
      np.testing.assert_allclose(rgbd[0, 0, 0, 3], 2.25, atol=1e-3)


if __name__ == '__main__':
  absltest.main()
