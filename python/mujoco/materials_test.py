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
"""Tests for solid material conversion."""

from absl.testing import absltest
import numpy as np

import mujoco
from mujoco import materials


class MaterialsTest(absltest.TestCase):

  def test_reuse_preserves_alpha_and_existing_textures(self):
    spec = mujoco.MjSpec.from_string("""
      <mujoco><asset>
        <texture name="solid_0" type="2d" builtin="flat" width="2" height="2"/>
        <material name="existing" texture="solid_0" rgba=".1 .2 .3 .4"/>
        <material name="a" rgba=".2 .4 .8 .5"/>
        <material name="b" rgba=".2 .4 .8 1"/>
        <material name="c" rgba="1 0 0 1"/>
      </asset></mujoco>
    """)
    materials.use_solid_textures(spec)
    materials.use_solid_textures(spec)
    model = mujoco.MjSpec.from_string(spec.to_xml()).compile()
    self.assertEqual(model.ntex, 3)
    rgb = mujoco.mjtTextureRole.mjTEXROLE_RGB
    np.testing.assert_array_equal(model.mat_texid[:, rgb], [0, 1, 1, 2])
    np.testing.assert_allclose(model.mat_rgba[0], [0.1, 0.2, 0.3, 0.4])
    np.testing.assert_allclose(model.mat_rgba[1], [1, 1, 1, 0.5])
    np.testing.assert_array_equal(
        model.tex_data[-6:], [51, 102, 204, 255, 0, 0]
    )

  def test_matches_flat_texture_under_lighting(self):
    for space in ('linear', 'sRGB'):
      with self.subTest(space=space):
        spec = mujoco.MjSpec.from_string(f"""
          <mujoco>
            <visual><headlight active="0"/></visual>
            <asset>
              <texture name="flat" type="2d" builtin="flat" width="8"
                       height="8" rgb1=".2 .4 .8" colorspace="{space}"/>
              <material name="a" texture="flat" rgba="1 1 1 .8"/>
              <material name="b" rgba=".2 .4 .8 .8"/>
            </asset>
            <worldbody>
              <light type="directional" ambient=".8 0 0" specular="1 1 1"/>
              <camera pos="0 0 1"/>
              <geom type="box" pos="-.2 0 0" size=".18 .18 .01" material="a"/>
              <geom type="box" pos=".2 0 0" size=".18 .18 .01" material="b"/>
            </worldbody>
          </mujoco>
        """)
        materials.use_solid_textures(
            spec, colorspace=spec.texture('flat').colorspace
        )
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, height=64, width=64) as renderer:
          renderer.update_scene(data, camera=0)
          pixels = renderer.render()
          self.assertGreater(int(pixels[32, 16].max()), 0)
          np.testing.assert_allclose(pixels[32, 16], pixels[32, 47], atol=1)


if __name__ == '__main__':
  absltest.main()
