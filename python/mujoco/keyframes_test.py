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
"""Tests for merging keyframes on spec attachment."""

from absl.testing import absltest
import numpy as np

import mujoco
from mujoco import keyframes


def _spec(value, unique):
  return mujoco.MjSpec.from_string(f"""
    <mujoco>
      <worldbody>
        <frame name="mount"/>
        <body><joint name="j" ref="15"/><geom size=".1"/></body>
        <body mocap="true" name="target" pos="4 5 6"/>
      </worldbody>
      <actuator><general name="motor" joint="j" dyntype="filter"/></actuator>
      <keyframe>
        <key name="home" time="1" qpos="{value}" qvel="{value}"
             ctrl="{value}" act="{value}" mpos="{value} 2 3" mquat="0 1 0 0"/>
        <key name="{unique}"/>
      </keyframe>
    </mujoco>
  """)


class KeyframesTest(absltest.TestCase):

  def test_merge_and_round_trip(self):
    parent, child = _spec(1, 'left'), _spec(2, 'right')
    merged = keyframes.attach_and_merge(
        parent, child, frame='mount', prefix='arm_'
    )
    self.assertEqual(parent.compile().nkey, 2)
    self.assertEqual(child.compile().nkey, 2)
    for spec in [merged, mujoco.MjSpec.from_string(merged.to_xml())]:
      model = spec.compile()
      self.assertEqual(model.nkey, 3)
      self.assertIsNotNone(spec.key('left'))
      self.assertIsNotNone(spec.key('arm_right'))
      home = model.key('home')
      self.assertEqual(home.time[0], 1)
      for field in ('qpos', 'qvel', 'ctrl', 'act'):
        np.testing.assert_allclose(getattr(home, field), [1, 2])
      np.testing.assert_allclose(home.mpos, [1, 2, 3, 2, 2, 3])
      np.testing.assert_allclose(home.mquat, [0, 1, 0, 0] * 2)

  def test_nested_and_free_joint(self):
    parent = mujoco.MjSpec.from_string("""
      <mujoco>
        <worldbody>
          <site name="base"/>
          <body><freejoint/><geom size=".1"/></body>
        </worldbody>
        <keyframe><key name="home" time="1" qpos="1 2 3 0 1 0 0"/></keyframe>
      </mujoco>
    """)
    child = keyframes.attach_and_merge(
        _spec(2, 'a'), _spec(3, 'b'), frame='mount', prefix='sub_'
    )
    merged = keyframes.attach_and_merge(
        parent, child, site='base', prefix='arm_'
    )
    np.testing.assert_allclose(
        merged.compile().key('home').qpos, [1, 2, 3, 0, 1, 0, 0, 2, 3]
    )

  def test_requires_unambiguous_target_and_prefix(self):
    parent, child = _spec(1, 'left'), _spec(2, 'right')
    with self.assertRaisesRegex(ValueError, 'frame or site'):
      keyframes.attach_and_merge(parent, child, prefix='arm_')
    with self.assertRaisesRegex(ValueError, 'prefix'):
      keyframes.attach_and_merge(parent, child, frame='mount', prefix='')

  def test_time_conflict_leaves_inputs_untouched(self):
    parent, child = _spec(1, 'left'), _spec(2, 'right')
    child.key('home').time = 2
    with self.assertRaisesRegex(ValueError, 'home'):
      keyframes.attach_and_merge(parent, child, frame='mount', prefix='arm_')
    self.assertEqual(parent.compile().nkey, 2)
    self.assertEqual(child.compile().nkey, 2)


if __name__ == '__main__':
  absltest.main()
