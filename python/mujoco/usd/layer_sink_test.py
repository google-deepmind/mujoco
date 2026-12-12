# Copyright 2025 DeepMind Technologies Limited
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

from absl.testing import absltest
from absl.testing import parameterized
import mujoco
from mujoco.usd import layer_sink
from mujoco.usd import test_utils
from mujoco.usd import writer

from pxr import Gf
from pxr import Sdf
from pxr import UsdGeom
from pxr import UsdPhysics


_LAYER_SINK_XFORM_ATTRS = (
    "xformOp:translate:mujoco",
    "xformOp:orient:mujoco",
)


class MujocoUsdLayerSinkTest(parameterized.TestCase):

  @parameterized.named_parameters(
      dict(
          testcase_name="simple_cube",
          test_data_fn=test_utils.simple_falling_cube,
      ),
      dict(
          testcase_name="nested_hierarchy",
          test_data_fn=test_utils.simple_nested_hierarchy,
      ),
  )
  def test_layer_sink(self, test_data_fn):
    test_data = test_data_fn()

    physics_layer = Sdf.Layer.CreateAnonymous()
    physics_layer.startTimeCode = 0
    physics_layer.timeCodesPerSecond = 1.0 / test_data.model.opt.timestep
    test_data.stage.GetRootLayer().subLayerPaths.append(
        physics_layer.identifier
    )
    test_data.stage.SetEditTarget(physics_layer)

    usd_writer = writer.UsdWriter(
        test_data.stage, test_data.spec, test_data.model
    )
    sink = layer_sink.LayerSink(test_data.stage)
    usd_writer.add_sink(sink.update)

    n_steps = 100
    for _ in range(n_steps):
      mujoco.mj_step(test_data.model, test_data.data)
      usd_writer.update(test_data.data)

    for prim in test_data.stage.Traverse():
      if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        for attr_name in _LAYER_SINK_XFORM_ATTRS:
          attr_path = prim.GetPath().AppendProperty(attr_name)
          attr_spec = physics_layer.GetPropertyAtPath(attr_path)
          self.assertIsNotNone(attr_spec)
          n_samples = physics_layer.GetNumTimeSamplesForPath(attr_path)
          self.assertEqual(n_samples, n_steps)

  def test_write_to_layer_preserves_body_scale(self):
    test_data = test_utils.simple_falling_cube()
    cube_path = Sdf.Path("/World/Cube")
    UsdGeom.XformCommonAPI(test_data.stage.GetPrimAtPath(cube_path)).SetScale(
        Gf.Vec3f(2.0, 0.5, 1.5)
    )
    sink = layer_sink.LayerSink(
        test_data.stage, body_paths=[Sdf.Path.emptyPath, cube_path]
    )

    mujoco.mj_step(test_data.model, test_data.data, nstep=10)
    mujoco.mj_kinematics(test_data.model, test_data.data)
    out_layer = Sdf.Layer.CreateAnonymous()
    sink.write_to_layer(test_data.data, out_layer, time_code=2.5)

    translate_path = cube_path.AppendProperty("xformOp:translate:mujoco")
    self.assertEqual(out_layer.ListTimeSamplesForPath(translate_path), [2.5])
    self.assertTrue(
        Gf.IsClose(
            out_layer.QueryTimeSample(translate_path, 2.5),
            Gf.Vec3d(test_data.data.xpos[1].tolist()),
            1e-9,
        )
    )
    self.assertEqual(
        out_layer.GetAttributeAtPath(
            cube_path.AppendProperty("xformOp:scale:mujoco")
        ).default,
        Gf.Vec3d(2.0, 0.5, 1.5),
    )

  def test_body_paths_out_of_bounds_raises(self):
    test_data = test_utils.simple_falling_cube()
    cube_path = Sdf.Path("/World/Cube")
    out_of_bounds = [Sdf.Path.emptyPath] * test_data.model.nbody + [cube_path]
    out_layer = Sdf.Layer.CreateAnonymous()

    sink = layer_sink.LayerSink(test_data.stage, body_paths=out_of_bounds)
    with self.assertRaises(ValueError):
      sink.write_to_layer(test_data.data, out_layer, time_code=0.0)

    valid_sink = layer_sink.LayerSink(
        test_data.stage,
        body_paths=[Sdf.Path.emptyPath, cube_path, Sdf.Path.emptyPath],
    )
    with self.assertRaises(ValueError):
      valid_sink.update(test_data.data, out_of_bounds)
    valid_sink.write_to_layer(test_data.data, out_layer, time_code=0.0)
    self.assertEqual(
        out_layer.ListTimeSamplesForPath(
            cube_path.AppendProperty("xformOp:translate:mujoco")
        ),
        [0.0],
    )

  @parameterized.named_parameters(
      dict(testcase_name="relative", invalid_path="Cube"),
      dict(testcase_name="root", invalid_path="/"),
      dict(testcase_name="property", invalid_path="/World/Cube.attr"),
      dict(testcase_name="empty_variant", invalid_path="/World{v=}Cube"),
      dict(testcase_name="variant", invalid_path="/World{v=a}Cube"),
  )
  def test_invalid_body_path_raises(self, invalid_path):
    test_data = test_utils.simple_falling_cube()
    paths = [Sdf.Path.emptyPath, Sdf.Path(invalid_path)]

    with self.assertRaises(ValueError):
      layer_sink.LayerSink(test_data.stage, body_paths=paths)

    sink = layer_sink.LayerSink(test_data.stage)
    with self.assertRaises(ValueError):
      sink.update(test_data.data, paths)

  def test_read_only_layer_raises(self):
    test_data = test_utils.simple_falling_cube()
    cube_path = Sdf.Path("/World/Cube")
    sink = layer_sink.LayerSink(
        test_data.stage, body_paths=[Sdf.Path.emptyPath, cube_path]
    )

    read_only_layer = Sdf.Layer.CreateAnonymous()
    read_only_layer.SetPermissionToEdit(False)
    with self.assertRaises(ValueError):
      sink.write_to_layer(test_data.data, read_only_layer, time_code=0.0)

    test_data.stage.GetRootLayer().SetPermissionToEdit(False)
    with self.assertRaises(ValueError):
      sink.update(test_data.data, [Sdf.Path.emptyPath, cube_path])

  def test_spoofed_or_subclassed_mjdata_raises(self):
    test_data = test_utils.simple_falling_cube()
    cube_path = Sdf.Path("/World/Cube")
    paths = [Sdf.Path.emptyPath, cube_path]
    sink = layer_sink.LayerSink(test_data.stage, body_paths=paths)
    out_layer = Sdf.Layer.CreateAnonymous()

    class SpoofedData:
      _address = 1

      @property
      def __class__(self):
        return mujoco.MjData

    class SubclassedData(mujoco.MjData):
      pass

    for bad_data in (SpoofedData(), SubclassedData(test_data.model)):
      with self.assertRaises(TypeError):
        sink.write_to_layer(bad_data, out_layer, time_code=0.0)
      with self.assertRaises(TypeError):
        sink.update(bad_data, paths)

  @parameterized.named_parameters(
      dict(testcase_name="nan", bad_time=float("nan")),
      dict(testcase_name="inf", bad_time=float("inf")),
      dict(testcase_name="neg_inf", bad_time=float("-inf")),
  )
  def test_non_finite_time_code_raises(self, bad_time):
    test_data = test_utils.simple_falling_cube()
    cube_path = Sdf.Path("/World/Cube")
    paths = [Sdf.Path.emptyPath, cube_path]
    sink = layer_sink.LayerSink(test_data.stage, body_paths=paths)
    out_layer = Sdf.Layer.CreateAnonymous()

    with self.assertRaises(ValueError):
      sink.write_to_layer(test_data.data, out_layer, time_code=bad_time)

    test_data.data.time = bad_time
    with self.assertRaises(ValueError):
      sink.write_to_layer(test_data.data, out_layer)
    with self.assertRaises(ValueError):
      sink.update(test_data.data, paths)


if __name__ == "__main__":
  absltest.main()
