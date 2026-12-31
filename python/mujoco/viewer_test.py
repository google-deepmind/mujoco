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


class ViewerTest(absltest.TestCase):

  def test_launch_function_exists(self):
    self.assertIsNotNone(viewer.launch)

  def test_set_window_title(self):
    sim = mock.Mock(exitrequest=0)
    handle = viewer.Handle(sim, None, None, None, None)
    handle.set_window_title('Episode 12')
    sim.set_window_title.assert_called_once_with('Episode 12')
    with self.assertRaisesRegex(ValueError, 'null character'):
      handle.set_window_title('Episode\x00 13')
    sim.exitrequest = 1
    handle.set_window_title('Episode 14')
    sim.set_window_title.assert_called_once_with('Episode 12')


if __name__ == '__main__':
  absltest.main()
