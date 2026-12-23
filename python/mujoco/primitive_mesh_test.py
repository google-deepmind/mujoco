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
"""Tests for local-space primitive meshes."""

from absl.testing import absltest
import numpy as np

import mujoco
from mujoco import primitive_mesh

_G = mujoco.mjtGeom


class PrimitiveMeshTest(absltest.TestCase):

  def test_bounds_normals_and_winding(self):
    for kind, size, extent in (
        (_G.mjGEOM_BOX, [1, 2, 3], [1, 2, 3]),
        (_G.mjGEOM_SPHERE, [2, 0, 0], [2, 2, 2]),
        (_G.mjGEOM_CAPSULE, [1, 2, 0], [1, 1, 3]),
        (_G.mjGEOM_CAPSULE, [1, 0, 0], [1, 1, 1]),
        (_G.mjGEOM_PLANE, [2, 3, 0.1], [2, 3, 0]),
    ):
      for dtype in (np.float32, np.float64):
        with self.subTest(kind=kind, size=size, dtype=dtype):
          v, f, n = primitive_mesh.triangulate(kind, np.array(size, dtype))
          np.testing.assert_allclose(v.max(axis=0), extent)
          np.testing.assert_allclose(v.min(axis=0), np.negative(extent))
          np.testing.assert_allclose(np.linalg.norm(n, axis=1), 1, atol=1e-6)
          a, b, c = v[f].transpose(1, 0, 2)
          cross = np.cross(b - a, c - a)
          self.assertTrue(np.all(np.sum(cross * n[f[:, 0]], axis=1) > 0))
          if kind != _G.mjGEOM_PLANE:
            self.assertTrue(np.all(np.sum(cross * a, axis=1) > 0))

  def test_reuse_and_resolution(self):
    model = mujoco.MjModel.from_xml_string("""
      <mujoco><worldbody>
        <geom type="capsule" size=".1 .5" pos="1 2 3"/>
      </worldbody></mujoco>
    """)
    geom = model.geom(0)

    def mesh(segments):
      return primitive_mesh.triangulate(
          geom.type[0], geom.size, segments=segments
      )

    low = mesh(8)
    self.assertIs(low, mesh(8))
    self.assertGreater(len(mesh(16).faces), len(low.faces))
    for array in low:
      self.assertFalse(array.flags.writeable)
    np.testing.assert_allclose(geom.size, [0.1, 0.5, 0])
    np.testing.assert_allclose(geom.pos, [1, 2, 3])

  def test_invalid_arguments(self):
    with self.assertRaises(ValueError):
      primitive_mesh.triangulate(_G.mjGEOM_PLANE, [0, 0, 0.1])
    for segments in (0, 7, 48):
      with self.assertRaises(ValueError):
        primitive_mesh.triangulate(
            _G.mjGEOM_SPHERE, [1, 0, 0], segments=segments
        )
    with self.assertRaises(ValueError):
      primitive_mesh.triangulate(_G.mjGEOM_BOX, [1, -1, 1])
    with self.assertRaises(ValueError):
      primitive_mesh.triangulate(_G.mjGEOM_MESH, [1, 1, 1])


if __name__ == '__main__':
  absltest.main()
