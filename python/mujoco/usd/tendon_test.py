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
"""Tests for tendon transforms in exported USD scenes."""

import os

from absl.testing import absltest
from absl.testing import parameterized
import numpy as np

import mujoco

try:
  from mujoco.usd import exporter as exporter_module
except ModuleNotFoundError:
  exporter_module = None


@absltest.skipIf(exporter_module is None, 'USD library is not available.')
class TendonTest(parameterized.TestCase):

  @parameterized.parameters(1.0, 1234.5, 70000.0)
  def test_cap_translation_precision(self, half_length):
    model = mujoco.MjModel.from_xml_string(f"""
<mujoco>
  <worldbody>
    <site name="start" pos="0 0 {-half_length}"/>
    <site name="end" pos="0 0 {half_length}"/>
  </worldbody>
  <tendon>
    <spatial name="cable" width="0.2">
      <site site="start"/>
      <site site="end"/>
    </spatial>
  </tendon>
</mujoco>
""")
    data = mujoco.MjData(model)
    output_root = self.create_tempdir().full_path
    exporter = exporter_module.USDExporter(
        model,
        output_directory='tendon',
        output_directory_root=output_root,
    )
    mujoco.mj_forward(model, data)
    exporter.update_scene(data)
    exporter.save_scene('usda')
    stage = exporter_module.Usd.Stage.Open(
        os.path.join(output_root, 'tendon', 'frames', 'frame_1.usda')
    )
    offsets = [
        prim.GetAttribute('xformOp:translate').Get(0)
        for prim in stage.Traverse()
        if 'hemisphere' in str(prim.GetPath())
        and prim.HasAttribute('xformOp:translate')
    ]
    self.assertLen(offsets, 2)
    self.assertTrue(np.all(np.isfinite(offsets)))
    expected = float(np.float32(half_length + 0.2 / 2))
    np.testing.assert_array_equal(
        sorted(offset[2] for offset in offsets), [-expected, expected]
    )


if __name__ == '__main__':
  absltest.main()
