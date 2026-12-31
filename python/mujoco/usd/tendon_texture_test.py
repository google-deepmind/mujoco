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
"""Tests for texture coordinates on exported tendon parts."""

import os

from absl.testing import absltest
from absl.testing import parameterized
import numpy as np

import mujoco

try:
  from pxr import UsdGeom

  from mujoco.usd import exporter as exporter_module
except ModuleNotFoundError:
  exporter_module = None


@absltest.skipIf(exporter_module is None, "USD library is not available.")
class TendonTextureTest(parameterized.TestCase):

  @parameterized.named_parameters(
      ("2d_texture", "2d"),
      ("cube_texture", "cube"),
      ("untextured", None),
  )
  def test_each_tendon_part_has_matching_face_varying_coordinates(
      self, texture
  ):
    asset = ""
    material = ""
    if texture is not None:
      asset = f"""
<asset>
  <texture name="checker" type="{texture}" builtin="checker" width="8" height="8"/>
  <material name="checker" texture="checker"/>
</asset>"""
      material = 'material="checker"'
    model = mujoco.MjModel.from_xml_string(f"""
<mujoco>
  {asset}
  <worldbody>
    <site name="start" pos="0 0 0"/>
    <site name="end" pos="0 0 2"/>
  </worldbody>
  <tendon>
    <spatial name="cable" width="0.1" {material}>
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
        output_directory="tendon",
        output_directory_root=output_root,
        verbose=False,
    )
    mujoco.mj_forward(model, data)
    exporter.update_scene(data)
    exporter.save_scene("usda")
    stage = exporter_module.Usd.Stage.Open(
        os.path.join(output_root, "tendon", "frames", "frame_1.usda")
    )
    parts = [
        prim
        for prim in stage.Traverse()
        if prim.GetTypeName() == "Mesh"
        and "tendon_segid" in str(prim.GetPath())
    ]
    self.assertLen(parts, 3)
    corner_counts = set()
    for prim in parts:
      uv = UsdGeom.PrimvarsAPI(prim).GetPrimvar("UVMap")
      corners = len(prim.GetAttribute("faceVertexIndices").Get())
      corner_counts.add(corners)
      if texture is None:
        self.assertFalse(uv.IsDefined())
        continue

      self.assertEqual(uv.GetInterpolation(), UsdGeom.Tokens.faceVarying)
      self.assertEqual(len(uv.Get()), corners)
      self.assertEqual(len(uv.GetIndices()), corners)
      np.testing.assert_array_equal(uv.GetIndices(), np.arange(corners))
      np.testing.assert_array_equal(uv.ComputeFlattened(), uv.Get())
      self.assertTrue(np.isfinite(uv.ComputeFlattened()).all())
    # The cylinder and its hemisphere caps have different tessellation sizes.
    self.assertLen(corner_counts, 2)


if __name__ == "__main__":
  absltest.main()
