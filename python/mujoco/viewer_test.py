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
"""Extremely minimal test of mujoco.viewer that just tries to import it."""

from absl.testing import absltest
import glfw
from mujoco import viewer


class ViewerTest(absltest.TestCase):

  def test_launch_function_exists(self):
    self.assertIsNotNone(viewer.launch)

  def test_key_callback_only_receives_presses(self):
    keys = []
    callback = viewer._key_event_callback(keys.append, None)
    for action in (glfw.PRESS, glfw.REPEAT, glfw.RELEASE):
      callback(glfw.KEY_A, 38, action, glfw.MOD_SHIFT)
    self.assertEqual(keys, [glfw.KEY_A])

  def test_key_event_callback(self):
    events = []
    callback = viewer._key_event_callback(
        None, lambda *args: events.append(args)
    )
    args = (glfw.KEY_A, 38, glfw.RELEASE, glfw.MOD_CONTROL | glfw.MOD_ALT)
    callback(*args)
    self.assertEqual(events, [args])

  def test_invalid_key_callbacks(self):
    with self.assertRaisesRegex(ValueError, 'only one'):
      viewer._key_event_callback(print, print)
    with self.assertRaisesRegex(ValueError, 'callable'):
      viewer._key_event_callback(None, 42)


if __name__ == '__main__':
  absltest.main()
