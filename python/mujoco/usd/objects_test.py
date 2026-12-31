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
"""Tests for the geometry of exported USD objects."""

from absl.testing import absltest
from absl.testing import parameterized
import numpy as np

import mujoco
from mujoco.usd import shapes

try:
  from mujoco.usd import exporter as exporter_module
except ModuleNotFoundError:
  exporter_module = None


@absltest.skipIf(exporter_module is None, 'USD library is not available.')
class ObjectsTest(parameterized.TestCase):

  def test_vertex_center_preserves_odd_resolution_sampling(self):
    mesh = shapes.TriangleMesh.create_cylinder(1.0, 2.0, None, 3)
    # The vertex mean is distinct from the bounds center for this triangle.
    np.testing.assert_allclose(mesh.get_center(), [0.2, 0.0, 1.0], atol=1e-14)

  def _export(self, xml):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    exporter = exporter_module.USDExporter(
        model,
        output_directory='geometry',
        output_directory_root=self.create_tempdir().full_path,
    )
    mujoco.mj_forward(model, data)
    exporter.update_scene(data)
    return exporter

  def _world_points(self, prim):
    points = np.array(prim.GetAttribute('points').Get())
    transform = np.array(
        exporter_module.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    )
    return points @ transform[:3, :3] + transform[3, :3]

  @parameterized.named_parameters(
      ('box', 'box', '0.2 0.3 0.4', [0.2, 0.3, 0.4]),
      ('plane', 'plane', '0.2 0.3 1.0', [0.2, 0.3, 0.0005]),
      ('sphere', 'sphere', '0.4', [0.4, 0.4, 0.4]),
      ('ellipsoid', 'ellipsoid', '0.2 0.4 0.6', [0.2, 0.4, 0.6]),
      ('cylinder', 'cylinder', '0.4 0.6', [0.4, 0.4, 0.6]),
      ('capsule', 'capsule', '0.4 0.6', [0.4, 0.4, 1.0]),
  )
  def test_primitive_bounds(self, geom_type, size, half_extent):
    exporter = self._export(f"""
<mujoco>
  <worldbody>
    <geom type="{geom_type}" size="{size}" pos="1 2 3"/>
  </worldbody>
</mujoco>
""")
    meshes = [
        prim
        for prim in exporter.stage.Traverse()
        if prim.GetTypeName() == 'Mesh'
    ]
    self.assertLen(meshes, 1)
    points = self._world_points(meshes[0])
    center = np.array([1.0, 2.0, 3.0])
    np.testing.assert_allclose(points.min(axis=0), center - half_extent)
    np.testing.assert_allclose(points.max(axis=0), center + half_extent)

  def test_tendon_bounds(self):
    exporter = self._export("""
<mujoco>
  <worldbody>
    <site name="start" pos="1 2 2"/>
    <site name="end" pos="1 2 4"/>
  </worldbody>
  <tendon>
    <spatial name="cable" width="0.25">
      <site site="start"/>
      <site site="end"/>
    </spatial>
  </tendon>
</mujoco>
""")
    parts = [
        prim
        for prim in exporter.stage.Traverse()
        if prim.GetTypeName() == 'Mesh' and 'tendon' in str(prim.GetPath())
    ]
    self.assertLen(parts, 3)
    points = np.concatenate([self._world_points(prim) for prim in parts])
    np.testing.assert_allclose(points.min(axis=0), [0.75, 1.75, 1.75])
    np.testing.assert_allclose(points.max(axis=0), [1.25, 2.25, 4.25])


if __name__ == '__main__':
  absltest.main()
