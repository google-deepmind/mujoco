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
"""Tests for preserving compiled mesh surfaces in USD exports."""

import os

from absl.testing import absltest
import numpy as np

import mujoco

try:
  from pxr import UsdGeom

  from mujoco.usd import exporter as exporter_module
except ModuleNotFoundError:
  exporter_module = None


@absltest.skipIf(exporter_module is None, "USD library is not available.")
class MeshSurfaceTest(absltest.TestCase):

  def test_compiled_triangles_are_polygonal_surfaces(self):
    model = mujoco.MjModel.from_xml_string("""
<mujoco>
  <asset>
    <mesh name="tetrahedron" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/>
  </asset>
  <worldbody>
    <geom name="mesh" type="mesh" mesh="tetrahedron"/>
    <geom name="primitive" type="box" size="0.5 0.5 0.5" pos="2 0 0"/>
  </worldbody>
</mujoco>
""")
    data = mujoco.MjData(model)
    output_root = self.create_tempdir().full_path
    exporter = exporter_module.USDExporter(
        model,
        output_directory="surfaces",
        output_directory_root=output_root,
        verbose=False,
    )
    mujoco.mj_forward(model, data)
    exporter.update_scene(data)
    exporter.save_scene("usda")
    stage = exporter_module.Usd.Stage.Open(
        os.path.join(output_root, "surfaces", "frames", "frame_1.usda")
    )
    prim = stage.GetPrimAtPath(
        "/World/Mesh_Xform_mesh_id0_geom/Mesh_mesh_id0_geom"
    )
    mesh = UsdGeom.Mesh(prim)
    np.testing.assert_array_equal(mesh.GetPointsAttr().Get(), model.mesh_vert)
    np.testing.assert_array_equal(
        mesh.GetFaceVertexIndicesAttr().Get(), model.mesh_face.ravel()
    )
    np.testing.assert_array_equal(mesh.GetFaceVertexCountsAttr().Get(), 3)
    # The compiled triangles are the surface, not a subdivision control cage.
    self.assertEqual(mesh.GetSubdivisionSchemeAttr().Get(), UsdGeom.Tokens.none)

    primitive = UsdGeom.Mesh(
        stage.GetPrimAtPath(
            "/World/Mesh_Xform_primitive_id1_geom/Mesh_primitive_id1_geom"
        )
    )
    self.assertEqual(
        primitive.GetSubdivisionSchemeAttr().Get(), UsdGeom.Tokens.none
    )


if __name__ == "__main__":
  absltest.main()
