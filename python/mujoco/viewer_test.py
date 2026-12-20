# Copyright 2022 DeepMind Technologies Limited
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
"""Tests for mujoco.viewer."""

from unittest import mock

from absl.testing import absltest
from mujoco import viewer
import numpy as np


class ViewerTest(absltest.TestCase):

  def test_launch_function_exists(self):
    self.assertIsNotNone(viewer.launch)

  def test_point_cloud(self):
    sim = mock.Mock(exitrequest=0)
    handle = viewer.Handle(sim, None, None, None, None)
    points = np.arange(12).reshape(2, 6)[:, ::2]
    handle.set_point_cloud(points)
    xyz, rgb, size = sim.set_point_cloud.call_args.args
    np.testing.assert_array_equal(xyz, points)
    self.assertTrue(xyz.flags.c_contiguous)
    self.assertEqual(xyz.dtype, np.float32)
    self.assertEqual(rgb.size, 0)
    self.assertEqual(size, 2)
    handle.set_point_cloud(np.empty((0, 3)))
    self.assertEqual(sim.set_point_cloud.call_args.args[0].size, 0)

  def test_invalid_point_cloud(self):
    sim = mock.Mock(exitrequest=0)
    handle = viewer.Handle(sim, None, None, None, None)
    for points in ([[1, 2]], [[0, np.nan, 1]], [1, 2, 3]):
      with self.assertRaises(ValueError):
        handle.set_point_cloud(points)
    for colors in ([], [[0, 1, 2]], [[1, np.nan, 0]]):
      with self.assertRaises(ValueError):
        handle.set_point_cloud([[1, 2, 3]], colors)
    for size in (0, -1, 1e-99, np.inf, np.nan):
      with self.assertRaises(ValueError):
        handle.set_point_cloud([[1, 2, 3]], point_size=size)
    sim.set_point_cloud.assert_not_called()


if __name__ == '__main__':
  absltest.main()
