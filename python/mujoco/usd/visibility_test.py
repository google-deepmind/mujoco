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
"""Tests for visible interval boundaries in exported USD animations."""

import os

from absl.testing import absltest
from absl.testing import parameterized

import mujoco

try:
  from pxr import Usd
  from pxr import UsdGeom

  from mujoco.usd import exporter as exporter_module
except ModuleNotFoundError:
  exporter_module = None


@absltest.skipIf(exporter_module is None, "USD library is not available.")
class VisibilityTest(parameterized.TestCase):
  @parameterized.named_parameters(
    ("single_visible_frame", (True, False, True)),
    ("several_visible_frames", (True, True, False, True)),
    ("multiple_gaps", (True, True, False, False, True, False, True)),
    ("initially_hidden_with_gap", (False, False, True, True, False, True)),
    ("continuous", (True, True, True)),
    ("hidden_tail", (True, True, False, False)),
    ("initially_hidden", (False, False, True)),
  )
  def test_exported_visibility_matches_recorded_frames(self, visible_frames):
    model = mujoco.MjModel.from_xml_string("""
<mujoco>
  <worldbody>
    <geom name="target" type="box" size=".1 .2 .3" group="1"/>
    <geom name="control" type="box" size=".1 .1 .1" pos="1 0 0"/>
  </worldbody>
</mujoco>
""")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    output_dir = self.create_tempdir().full_path
    exporter = exporter_module.USDExporter(
      model,
      output_directory_root=output_dir,
      output_directory="visibility",
      verbose=False,
    )
    option = mujoco.MjvOption()
    for visible in visible_frames:
      option.geomgroup[1] = visible
      exporter.update_scene(data, scene_option=option)
      target_present = any(
        geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and geom.objid == 0
        for geom in exporter.scene.geoms[: exporter.scene.ngeom]
      )
      self.assertEqual(target_present, visible)
    exporter.save_scene("usda")

    stage = Usd.Stage.Open(
      os.path.join(
        output_dir,
        "visibility",
        "frames",
        f"frame_{len(visible_frames)}.usda",
      )
    )
    target = UsdGeom.Imageable(
      stage.GetPrimAtPath("/World/Mesh_Xform_target_id0_geom")
    )
    control = UsdGeom.Imageable(
      stage.GetPrimAtPath("/World/Mesh_Xform_control_id1_geom")
    )
    self.assertTrue(target)
    self.assertTrue(control)
    for frame, visible in enumerate(visible_frames):
      expected = (
        UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible
      )
      self.assertEqual(
        target.ComputeVisibility(Usd.TimeCode(frame)),
        expected,
        msg=f"Incorrect visibility at recorded frame {frame}",
      )
      self.assertEqual(
        control.ComputeVisibility(Usd.TimeCode(frame)),
        UsdGeom.Tokens.inherited,
      )


if __name__ == "__main__":
  absltest.main()
