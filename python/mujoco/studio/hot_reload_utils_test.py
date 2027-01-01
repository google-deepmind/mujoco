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
"""Tests for hot_reload_utils."""

from absl.testing import absltest
from absl.testing import parameterized
from mujoco.studio import hot_reload_utils
import numpy as np


class SameDefaultTest(parameterized.TestCase):

  def test_equal_arrays_are_the_same(self):
    self.assertTrue(hot_reload_utils.same_default(np.zeros(3), np.zeros(3)))

  def test_arrays_with_different_values_differ(self):
    self.assertFalse(hot_reload_utils.same_default(np.zeros(3), np.ones(3)))

  @parameterized.named_parameters(
      ('longer', np.zeros(2), np.zeros(3)),
      ('broadcast_length', np.ones(1), np.ones(2)),
      ('broadcast_dimension', np.zeros(3), np.zeros((2, 3))),
  )
  def test_arrays_with_different_shapes_differ(self, old, new):
    self.assertFalse(hot_reload_utils.same_default(old, new))
    self.assertFalse(hot_reload_utils.same_default(new, old))


if __name__ == '__main__':
  absltest.main()
