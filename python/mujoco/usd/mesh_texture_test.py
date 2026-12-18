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
"""Tests for mesh texture coordinates in exported USD scenes."""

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
class MeshTextureTest(parameterized.TestCase):

  @parameterized.named_parameters(
      ("untextured_next", (True, False)),
      ("untextured_first", (False, True)),
      ("interleaved", (True, False, True)),
      ("all_textured", (True, True)),
  )
  def test_mixed_mesh_texture_coordinates(self, textured):
    meshes, geoms = [], []
    for index, has_texcoords in enumerate(textured):
      texcoord = 'texcoord="0 0 1 0 0 1 .5 .5"' if has_texcoords else ""
      material = 'material="checker"' if has_texcoords else ""
      meshes.append(
          f'<mesh name="mesh{index}" '
          f'vertex="0 0 0 1 0 0 0 1 0 0 0 1" {texcoord}/>'
      )
      geoms.append(
          f'<geom name="geom{index}" type="mesh" mesh="mesh{index}" '
          f'pos="{index * 2} 0 0" {material}/>'
      )
    model = mujoco.MjModel.from_xml_string(f"""
<mujoco>
  <asset>
    <texture name="checker" type="2d" builtin="checker" width="8" height="8"/>
    <material name="checker" texture="checker"/>
    {''.join(meshes)}
  </asset>
  <worldbody>{''.join(geoms)}</worldbody>
</mujoco>
""")
    data = mujoco.MjData(model)
    output_root = self.create_tempdir().full_path
    exporter = exporter_module.USDExporter(
        model,
        output_directory="meshes",
        output_directory_root=output_root,
        verbose=False,
    )
    mujoco.mj_forward(model, data)
    exporter.update_scene(data)
    exporter.save_scene("usda")
    stage = exporter_module.Usd.Stage.Open(
        os.path.join(output_root, "meshes", "frames", "frame_1.usda")
    )
    for index, has_texcoords in enumerate(textured):
      prim = stage.GetPrimAtPath(
          f"/World/Mesh_Xform_geom{index}_id{index}_geom/"
          f"Mesh_geom{index}_id{index}_geom"
      )
      self.assertTrue(prim.IsValid())
      uv = UsdGeom.PrimvarsAPI(prim).GetPrimvar("UVMap")
      if not has_texcoords:
        self.assertFalse(uv.IsDefined())
        continue

      uv_start = model.mesh_texcoordadr[index]
      uv_count = model.mesh_texcoordnum[index]
      expected_uv = model.mesh_texcoord[uv_start : uv_start + uv_count]
      face_start = model.mesh_faceadr[index]
      face_count = model.mesh_facenum[index]
      expected_indices = model.mesh_facetexcoord[
          face_start : face_start + face_count
      ].ravel()
      np.testing.assert_array_equal(uv.Get(), expected_uv)
      np.testing.assert_array_equal(uv.GetIndices(), expected_indices)
      np.testing.assert_array_equal(
          uv.ComputeFlattened(), expected_uv[expected_indices]
      )


if __name__ == "__main__":
  absltest.main()
