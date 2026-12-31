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
"""Point cloud delivery from the simulation to native Studio."""

import struct

from absl.testing import absltest
from mujoco import mjrf
from mujoco.rendering.filament import renderer
from mujoco.studio import launch_thread
from mujoco.studio import messages
from mujoco.studio import native_viewer_cc
from mujoco.studio import viewer_handle
import numpy as np


class PointCloudTest(absltest.TestCase):

  def setUp(self):
    super().setUp()
    self.viewer, self.sim = launch_thread.make_thread_endpoints()
    self.handle = viewer_handle.ViewerHandle(self.sim, supports_point_cloud=True)
    self.addCleanup(self.handle.close)

  def test_latest_snapshot_owns_interleaved_data(self):
    points = np.array([[1., 2., 3.]])
    colors = np.array([[1., 0.5, 0.]])
    self.handle.set_point_cloud(points)
    self.handle.set_point_cloud(points, colors, 4)
    points[:] = colors[:] = 0
    snapshot, = self.viewer.get_sim_snapshots()
    self.assertIsInstance(snapshot, messages.PointCloudSnapshot)
    self.assertEqual(
        struct.unpack('=3f4B2f', snapshot.vertices),
        (1, 2, 3, 255, 128, 0, 255, 4, 0),
    )

  def test_white_and_clear(self):
    self.handle.set_point_cloud(np.zeros((1, 3)))
    snapshot, = self.viewer.get_sim_snapshots()
    self.assertEqual(snapshot.vertices[12:16], bytes([255] * 4))
    self.handle.set_point_cloud(np.empty((0, 3)))
    snapshot, = self.viewer.get_sim_snapshots()
    self.assertEmpty(snapshot.vertices)

  def test_invalid_update_preserves_previous_cloud(self):
    points = np.zeros((1, 3))
    self.handle.set_point_cloud(points)
    for args in [
        (np.zeros(3),), (np.full((1, 3), np.nan),),
        (points, np.zeros((2, 3))), (points, [[0, 1, 2]]),
        (points, None, 0), (points, None, np.inf),
    ]:
      with self.assertRaises(ValueError):
        self.handle.set_point_cloud(*args)
    snapshot, = self.viewer.get_sim_snapshots()
    self.assertLen(snapshot.vertices, 24)

  def test_depth_tested_points(self):
    ctx = mjrf.Context(mjrf.ContextConfig())
    render = renderer.Renderer(ctx)
    scene = render.scene('cloud')
    pixels = np.empty((32, 32, 3), dtype=np.uint8)
    render.target('out', pixels)
    camera = mjrf.Camera(
        pos=np.array([0, 0, 1], dtype=np.float32),
        forward=np.array([0, 0, -1], dtype=np.float32),
        up=np.array([0, 1, 0], dtype=np.float32),
        orthographic=True, frustum_center=16, frustum_width=16,
        frustum_bottom=32, frustum_top=0, frustum_near=0, frustum_far=1,
    )
    view = renderer.View(scene='cloud', target='out', camera=camera)
    view.render_opts.post_processing = False

    # The green point is behind red. Blue is a separate, visible control.
    self.handle.set_point_cloud(
        np.array([[8, 16, .6], [8, 16, .2], [24, 16, .4]]), np.eye(3), 5
    )
    snapshot, = self.viewer.get_sim_snapshots()
    mesh = native_viewer_cc.create_point_cloud(ctx, snapshot.vertices)
    cloud = ctx.create_renderable(
        mjrf.RenderableParams(cast_shadow=False, receive_shadow=False)
    )
    cloud.set_mesh(mesh, 0, 0)
    cloud.set_material(mjrf.Material(decor=True))
    scene.add_renderable(cloud)
    try:
      render.render([view])
      red, green, blue = np.sum(pixels > 180, axis=(0, 1))
      self.assertGreater(red, 0)
      self.assertEqual(green, 0)
      self.assertGreater(blue, 0)
    finally:
      scene.remove_renderable(cloud)

  def test_unsupported_viewer(self):
    with viewer_handle.ViewerHandle(self.sim) as handle:
      with self.assertRaises(NotImplementedError):
        handle.set_point_cloud(np.zeros((1, 3)))


if __name__ == '__main__':
  absltest.main()
