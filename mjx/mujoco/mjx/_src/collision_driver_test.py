# Copyright 2023 DeepMind Technologies Limited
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
"""Tests the collision driver."""

import dataclasses
from typing import Dict, Optional, Tuple
import warnings

from absl.testing import absltest
from absl.testing import parameterized
from etils import epath
import jax
import jax.numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import collision_driver
from mujoco.mjx._src import test_util
# pylint: disable=g-importing-member
from mujoco.mjx._src.types import Contact
from mujoco.mjx._src.types import Data
from mujoco.mjx._src.types import DisableBit
from mujoco.mjx._src.types import Model
# pylint: enable=g-importing-member
import numpy as np


def _assert_attr_eq(mjx_d, mj_d, attr, name, atol):
  if attr == 'efc_address':
    # we do not test efc_address since it gets set in constraint logic
    return
  err_msg = f'mismatch: {attr} in run: {name}'
  mjx_d, mj_d = getattr(mjx_d, attr), getattr(mj_d, attr)
  if attr == 'frame':
    mj_d = mj_d.reshape((-1, 3, 3))
  if mjx_d.shape != mj_d.shape:
    raise AssertionError(f'{attr} shape mismatch: {mjx_d.shape}, {mj_d.shape}')
  np.testing.assert_allclose(mjx_d, mj_d, err_msg=err_msg, atol=atol)


def _collide(
    mjcf: str,
    assets: Optional[Dict[str, str]] = None,
    keyframe: Optional[int] = None,
) -> Tuple[mujoco.MjModel, mujoco.MjData, Model, Data]:
  m = mujoco.MjModel.from_xml_string(mjcf, assets or {})
  mx = mjx.put_model(m)
  d = mujoco.MjData(m)
  if keyframe is not None:
    mujoco.mj_resetDataKeyframe(m, d, keyframe)
  dx = mjx.put_data(m, d)

  mujoco.mj_step(m, d)
  collision_jit_fn = jax.jit(mjx.collision)
  kinematics_jit_fn = jax.jit(mjx.kinematics)
  dx = kinematics_jit_fn(mx, dx)
  dx = collision_jit_fn(mx, dx)
  return d, dx


class SphereCollisionTest(parameterized.TestCase):
  _SPHERE_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 0.4">
          <joint type="free"/>
          <geom size="0.5" type="sphere"/>
        </body>
      </worldbody>
    </mujoco>
  """

  _SPHERE_SPHERE = """
    <mujoco>
      <worldbody>
        <body>
          <joint type="free"/>
          <geom pos="0 0 0" size="0.2" type="sphere"/>
        </body>
        <body >
          <joint type="free"/>
          <geom pos="0 0.3 0" size="0.11" type="sphere"/>
        </body>
      </worldbody>
    </mujoco>
  """

  _SPHERE_CAP = """
    <mujoco>
      <worldbody>
        <body>
          <joint type="free"/>
          <geom pos="0 0.3 0" size="0.05" type="sphere"/>
        </body>
        <body>
          <joint axis="1 0 0" type="free"/>
          <geom fromto="0.0 -0.5 0.14 0.0 0.5 0.14" size="0.1" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  @parameterized.parameters(
      ('sphere_plane', _SPHERE_PLANE),
      ('sphere_sphere', _SPHERE_SPHERE),
      ('sphere_cap', _SPHERE_CAP),
  )
  def test_sphere(self, name, mjcf):
    d, dx = _collide(mjcf)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(dx._impl.contact, d.contact, field.name, name, 1e-5)

  _SPHERE_CONVEX = """
    <mujoco>
      <worldbody>
        <body pos="0.52 0 0.52">
          <joint axis="1 0 0" type="free"/>
          <geom size="0.05" type="sphere"/>
        </body>
        <body>
          <joint axis="1 0 0" type="free"/>
          <geom size="0.5 0.5 0.5" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_sphere_convex_face(self):
    # no contact
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.55 0 0.5">'
    )
    d, dx = _collide(xml)
    self.assertEmpty(d.contact.dist)
    self.assertGreater(dx._impl.contact.dist, 0)

    # face contact
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.51 0 0.25">'
    )
    d, dx = _collide(xml)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(dx._impl.contact, d.contact, field.name, 'face', 1e-4)

    # deep face contact
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.48 0 0.47">'
    )
    d, dx = _collide(xml)
    self.assertTrue((dx._impl.contact.dist < 0).all())
    self.assertTrue((d.contact.dist < 0).all())
    np.testing.assert_allclose(dx._impl.contact.dist, [-0.07], atol=1e-5)
    np.testing.assert_array_almost_equal(dx._impl.contact.pos, d.contact.pos)
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame, d.contact.frame.reshape((-1, 3, 3))
    )

  def test_sphere_convex_edge(self):
    # edge contact
    d, dx = _collide(self._SPHERE_CONVEX)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(dx._impl.contact, d.contact, field.name, 'edge', 1e-4)

    # deep edge penetration
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.49 0 0.49">'
    )
    d, dx = _collide(xml)
    self.assertTrue((dx._impl.contact.dist < 0).all())
    self.assertTrue((d.contact.dist < 0).all())
    np.testing.assert_allclose(dx._impl.contact.dist, [-0.06], atol=1e-5)
    np.testing.assert_array_almost_equal(dx._impl.contact.pos, d.contact.pos)
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame, d.contact.frame.reshape((-1, 3, 3))
    )

    # vertex contact
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.5 0.52 0.51">'
    )
    d, dx = _collide(xml)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(dx._impl.contact, d.contact, field.name, 'vertex', 1e-4)

    # sphere center on vertex
    xml = self._SPHERE_CONVEX.replace(
        '<body pos="0.52 0 0.52">', '<body pos="0.5 0 0.5">'
    )
    d, dx = _collide(xml)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'vertex_center', 1e-4
      )


class EllipsoidCollisionTest(parameterized.TestCase):

  _ELLIPSOID_PLANE = """
    <mujoco>
      <worldbody>
        <geom name="floor" size="0 0 .05" type="plane"/>
        <body pos="0 0 0.03" euler="45 0 0">
          <freejoint/>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_plane_ellipsoid(self):
    """Tests ellipsoid plane contact."""
    d, dx = _collide(self._ELLIPSOID_PLANE)
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'ellipsoid-plane', 1e-5
      )

  _ELLIPSOID_ELLIPSOID = """
    <mujoco>
      <option ccd_iterations="50"/>
      <worldbody>
        <body>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
        <body pos="0 0 0.09">
          <freejoint/>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_ellipsoid_ellipsoid(self):
    """Tests ellipsoid ellipsoid contact."""
    d, dx = _collide(self._ELLIPSOID_ELLIPSOID)
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'ellipsoid-ellipsoid', 1e-2
      )

  _ELLIPSOID_SPHERE = """
    <mujoco>
      <worldbody>
        <body>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
        <body pos="0 0 0.08">
          <freejoint/>
          <geom size=".05" type="sphere"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_sphere_ellipsoid(self):
    """Tests ellipsoid capsule contact."""
    d, dx = _collide(self._ELLIPSOID_SPHERE)
    d.contact.pos[0][2] = 0.03  # MJX finds the point on the surface
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'ellipsoid-sphere', 1e-4
      )

  _ELLIPSOID_CAPSULE = """
    <mujoco>
      <worldbody>
        <body>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
        <body pos="0 0 0.0999">
          <freejoint/>
          <geom size=".05" fromto="-.1 0 0 .1 0 0" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_capsule_ellipsoid(self):
    """Tests ellipsoid capsule contact."""
    d, dx = _collide(self._ELLIPSOID_CAPSULE)
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'ellipsoid-capsule', 1e-5
      )

  _ELLIPSOID_CYLINDER = """
    <mujoco>
      <worldbody>
        <body>
          <geom size=".15 .05" type="cylinder"/>
        </body>
        <body pos="0 0 0.09">
          <freejoint/>
          <geom size=".15 .03 .05" type="ellipsoid"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_ellipsoid_cylinder(self):
    """Tests ellipsoid cylinder contact."""
    d, dx = _collide(self._ELLIPSOID_CYLINDER)
    d.contact.pos[0][2] = 0.04  # MJX finds the deepest point on the surface
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'ellipsoid-cylinder', 1e-4
      )


class CapsuleCollisionTest(parameterized.TestCase):
  _CAP_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 0.4">
          <joint type="free"/>
          <geom fromto="-1 0 0 1 0 0" size="0.5" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  _CAP_CAP = """
    <mujoco model="two_capsules">
      <worldbody>
        <body>
          <joint type="free"/>
          <geom fromto="0.62235904  0.58846647 0.651046 1.5330081 0.33564585 0.977849"
           size="0.05" type="capsule"/>
        </body>
        <body>
          <joint type="free"/>
          <geom fromto="0.5505271 0.60345304 0.476661 1.3900293 0.30709633 0.932082"
           size="0.05" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  @parameterized.parameters(
      ('capsule_plane', _CAP_PLANE),
      ('capsule_capsule', _CAP_CAP),
  )
  def test_capsule(self, name, mjcf):
    d, dx = _collide(mjcf)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(dx._impl.contact, d.contact, field.name, name, 1e-4)

  _PARALLEL_CAP = """
    <mujoco>
      <worldbody>
        <body>
          <joint type="free"/>
          <geom fromto="-0.5 0.1 0.25 0.5 0.1 0.25" size="0.1" type="capsule"/>
        </body>
        <body>
          <joint type="free"/>
          <geom fromto="-0.5 0.1 0.1 0.5 0.1 0.1" size="0.1" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_parallel_capsules(self):
    """Tests that two parallel capsules are colliding at the midpoint."""
    _, dx = _collide(self._PARALLEL_CAP)

    np.testing.assert_allclose(dx._impl.contact.dist, -0.05)
    np.testing.assert_allclose(
        dx._impl.contact.pos[0],
        np.array([0.0, 0.1, (0.15 + 0.2) / 2.0]),
        atol=1e-5,
    )
    np.testing.assert_allclose(
        dx._impl.contact.frame[0, 0, :], np.array([0, 0.0, -1.0]), atol=1e-5
    )

  _CAP_BOX = """
    <mujoco>
      <worldbody>
        <body pos="0 0 0.54">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 1.0 0 0" size="0.05" type="capsule"/>
        </body>
        <body>
          <joint axis="1 0 0" type="free"/>
          <geom size="0.5 0.5 0.5" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_capsule_convex_face(self):
    """Tests face contact."""
    d, dx = _collide(self._CAP_BOX)

    # sort positions for comparison
    idx = np.lexsort((dx._impl.contact.pos[:, 0], dx._impl.contact.pos[:, 1]))
    dx = dx.tree_replace({'_impl.contact.pos': dx._impl.contact.pos[idx]})
    idx = np.lexsort((d.contact.pos[:, 0], d.contact.pos[:, 1]))
    d.contact.pos[:] = d.contact.pos[idx]
    d.contact.frame[:] = d.contact.frame[idx]
    d.contact.dist[:] = d.contact.dist[idx]

    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'capsule_convex', 1e-4
      )

  def test_capsule_convex_face_deep(self):
    """Tests deep face penetration."""
    xml = self._CAP_BOX.replace('<body pos="0 0 0.54">', '<body pos="0 0 0.4">')

    _, dx = _collide(xml)
    self.assertTrue((dx._impl.contact.dist < 0).all())
    np.testing.assert_array_almost_equal(
        dx._impl.contact.pos, np.array([[0.5, 0, 0.425], [-0.4, 0, 0.425]])
    )
    np.testing.assert_array_almost_equal(
        dx._impl.contact.dist, np.array([-0.15, -0.15])
    )
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame[:, 0], np.array([[0, 0, -1]] * 2)
    )

  _CAP_EDGE_BOX = """
    <mujoco>
      <worldbody>
        <body pos="0.5 0 0.55" euler="0 30 0">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.6 0 0 0.6 0 0" size="0.05" type="capsule"/>
        </body>
        <body>
          <joint axis="1 0 0" type="free"/>
          <geom size="0.5 0.5 0.5" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_capsule_convex_edge(self):
    """Tests edge contact."""
    d, dx = _collide(self._CAP_EDGE_BOX)

    c = dx._impl.contact
    self.assertEqual(c.pos.shape[0], 2)
    self.assertGreater(c.dist[1], 0)
    # extract the contact point with penetration
    c = jax.tree_util.tree_map(lambda x: x[:1], dx._impl.contact)
    c = c.replace(dim=c.dim[:1], efc_address=c.efc_address[:1])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'capsule_convex_edge', 1e-4)

  def test_capsule_convex_edge_deep(self):
    """Tests deep edge penetration."""
    xml = self._CAP_EDGE_BOX.replace(
        '<body pos="0.5 0 0.55"', '<body pos="0.5 0 0.42"'
    )
    _, dx = _collide(xml)

    np.testing.assert_array_equal(
        dx._impl.contact.dist < 0, np.array([True, False])
    )
    np.testing.assert_array_almost_equal(
        dx._impl.contact.dist[0], np.array([-0.13])
    )
    np.testing.assert_array_almost_equal(
        dx._impl.contact.pos[0], np.array([0.5, 0, 0.435]), decimal=3
    )
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame[0, 0], np.array([0, 0, -1]), decimal=3
    )

  def test_capsule_convex_edge_shallow_tip(self):
    """Tests shallow edge penetration on the tip of the capsule."""
    # the capsule sphere is inside the edge voronoi region, so there is an
    # edge contact
    xml = self._CAP_EDGE_BOX.replace(
        '<geom fromto="-0.6 0 0 0.6 0 0" size="0.05"',
        '<geom fromto="0.6 0 0.6 -0.05 0 0" size="0.1"',
    )
    xml = xml.replace('<body pos="0.5 0 0.55"', '<body pos="0.58 0 0.55"')
    d, dx = _collide(xml)

    c = dx._impl.contact
    self.assertEqual(c.pos.shape[0], 2)
    self.assertGreater(c.dist[1], 0)
    # extract the contact point with penetration
    c = jax.tree_util.tree_map(lambda x: x[:1], dx._impl.contact)
    c = c.replace(dim=c.dim[:1], efc_address=c.efc_address[:1])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'edge_shallow_tip1', 1e-4)
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame[0][0, :3], np.array([-0.43952, 0.0, -0.898233])
    )

    # the capsule sphere is outside the edge voronoi region, so there is a
    # face contact
    xml = self._CAP_EDGE_BOX.replace(
        '<geom fromto="-0.6 0 0 0.6 0 0" size="0.05"',
        '<geom fromto="-0.6 0 0.6 -0.05 0 0" size="0.1"',
    )
    xml = xml.replace('<body pos="0.5 0 0.55"', '<body pos="0.5 0 0.52"')
    d, dx = _collide(xml)

    c = dx._impl.contact
    self.assertEqual(c.pos.shape[0], 2)
    self.assertGreater(c.dist[1], 0)
    # extract the contact point with penetration
    c = jax.tree_util.tree_map(lambda x: x[:1], dx._impl.contact)
    c = c.replace(dim=c.dim[:1], efc_address=c.efc_address[:1])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'edge_shallow_tip2', 1e-4)
    np.testing.assert_array_almost_equal(
        dx._impl.contact.frame[0][0, :3], np.array([0.0, 0.0, -1.0])
    )


class CylinderTest(absltest.TestCase):
  """Tests the cylinder contact functions."""

  _CYLINDER_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 0.04">
          <joint type="free"/>
          <geom fromto="-0.1 0 0 0.1 0 0" size="0.05" type="cylinder"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_cylinder_plane(self):
    d, dx = _collide(self._CYLINDER_PLANE)

    # cylinder is lying flat
    np.testing.assert_array_less(dx._impl.contact.dist[:2], 0)
    np.testing.assert_array_less(-dx._impl.contact.dist[2:], 0)

    # sort position for comparison
    idx = np.lexsort((dx._impl.contact.pos[:, 0], dx._impl.contact.pos[:, 1]))
    dx = dx.tree_replace({'_impl.contact.pos': dx._impl.contact.pos[idx]})
    idx = np.lexsort((d.contact.pos[:, 0], d.contact.pos[:, 1]))
    d.contact.pos[:] = d.contact.pos[idx]

    # extract the contact points with penetration
    c = jax.tree_util.tree_map(lambda x: x[:2], dx._impl.contact)
    c = c.replace(dim=c.dim[:2], efc_address=c.efc_address[:2])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'cylinder_plane', 1e-5)

    # cylinder is vertical
    xml = self._CYLINDER_PLANE.replace(
        '<geom fromto="-0.1 0 0 0.1 0 0"', '<geom fromto="0 0 -0.1 0 0 0.1"'
    )
    xml = xml.replace('pos="0 0 0.04"', 'pos="0 0 0.095"')
    d, dx = _collide(xml)

    np.testing.assert_array_less(dx._impl.contact.dist, 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'cylinder_plane', 1e-5
      )

  _SPHERE_CYLINDER = """
    <mujoco>
      <worldbody>
        <body>
          <geom size=".15 .05" type="cylinder"/>
        </body>
        <body pos="0 0 0.12">
          <freejoint/>
          <geom size=".15" type="sphere"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_sphere_cylinder(self):
    """Tests sphere cylinder contact."""
    d, dx = _collide(self._SPHERE_CYLINDER)
    d.contact.pos[0][2] = 0.05  # MJX finds the deepest point on the surface
    self.assertLess(dx._impl.contact.dist[0], 0)
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'sphere-cylinder', 1e-4
      )


class ConeTest(parameterized.TestCase):
  """Tests the cone contact functions."""

  _CONE_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 {z}" euler="{euler}">
          <joint type="free"/>
          <geom size="{size}" type="cone"/>
        </body>
      </worldbody>
    </mujoco>
  """

  @parameterized.parameters(
      # frustum standing on its larger base
      ('.1 .1 .05', '0 0 0', 0.099),
      # frustum standing on its smaller base
      ('.05 .1 .1', '0 0 0', 0.099),
      # cone standing on its base
      ('.1 .1', '0 0 0', 0.099),
      # cone standing on its apex
      ('.1 .1', '180 0 0', 0.099),
      # tilted frustum touching with a rim point
      ('.1 .1 .05', '30 0 0', 0.13),
      # cone lying on its side
      ('.1 .2', '90 0 0', 0.044),
  )
  def test_cone_plane(self, size, euler, z):
    """Tests cone plane contacts match MuJoCo."""
    xml = self._CONE_PLANE.format(size=size, euler=euler, z=z)
    d, dx = _collide(xml)
    c = dx._impl.contact
    active = np.array(c.dist) < 0
    self.assertEqual(active.sum(), d.ncon)
    self.assertGreater(d.ncon, 0)
    mjx_pos = np.array(c.pos)[active]
    mjx_dist = np.array(c.dist)[active]
    # match contacts by position
    for i in range(d.ncon):
      j = np.argmin(np.linalg.norm(mjx_pos - d.contact.pos[i], axis=1))
      np.testing.assert_allclose(mjx_pos[j], d.contact.pos[i], atol=1e-6)
      np.testing.assert_allclose(mjx_dist[j], d.contact.dist[i], atol=1e-6)
      np.testing.assert_allclose(
          np.array(c.frame)[active][j][0], d.contact.frame[i][:3], atol=1e-6
      )

  _CONE_PAIR = """
    <mujoco>
      <worldbody>
        <body>
          <geom size=".15 .1 .05" type="cone"/>
        </body>
        <body pos="{pos}" euler="{euler}">
          <freejoint/>
          <geom size="{size}" type="{type}"/>
        </body>
      </worldbody>
    </mujoco>
  """

  @parameterized.parameters(
      # resting on the top face
      ('sphere', '.05', '0 0 .145', '0 0 0'),
      ('capsule', '.05 .05', '0 0 .145', '0 90 0'),
      ('ellipsoid', '.08 .06 .05', '0 0 .145', '0 0 0'),
      ('cylinder', '.04 .05', '0 0 .145', '0 0 0'),
      ('cone', '.04 .05 .02', '0 0 .145', '0 0 0'),
      # touching the slanted side
      ('sphere', '.05', '.155 0 0', '0 0 0'),
      ('capsule', '.03 .05', '.135 0 0', '0 0 0'),
  )
  def test_cone_sdf(self, type_, size, pos, euler):
    """Tests SDF contacts with a cone match MuJoCo."""
    xml = self._CONE_PAIR.format(type=type_, size=size, pos=pos, euler=euler)
    d, dx = _collide(xml)
    self.assertGreater(d.ncon, 0)
    c = dx._impl.contact
    dist = np.array(c.dist)
    i = np.argmin(dist)
    # MJX finds the deepest penetration and its normal, compare against the
    # deepest MuJoCo contact
    j = np.argmin(d.contact.dist)
    np.testing.assert_allclose(dist[i], d.contact.dist[j], atol=2e-3)
    np.testing.assert_allclose(
        np.array(c.frame)[i][0], d.contact.frame[j][:3], atol=2e-2
    )


class ConvexTest(absltest.TestCase):
  """Tests the convex contact functions."""

  _BOX_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 0.7" euler="45 0 0">
          <freejoint/>
          <geom size="0.5 0.5 0.5" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_box_plane(self):
    """Tests box collision with a plane."""
    d, dx = _collide(self._BOX_PLANE)

    np.testing.assert_array_less(dx._impl.contact.dist[:2], 0)
    np.testing.assert_array_less(-dx._impl.contact.dist[2:], 0)
    # extract the contact points with penetration
    c = jax.tree_util.tree_map(
        lambda x: jp.take(x, jp.array([0, 1]), axis=0), dx._impl.contact
    )
    c = c.replace(dim=c.dim[[0, 1]], efc_address=c.efc_address[[0, 1]])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'box_plane', 1e-5)

  _FLAT_BOX_PLANE = """
    <mujoco>
      <worldbody>
        <geom size="40 40 40" type="plane"/>
        <body pos="0 0 0.45">
          <freejoint/>
          <geom size="0.5 0.5 0.5" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_flat_box_plane(self):
    """Tests box collision with a plane."""
    d, dx = _collide(self._FLAT_BOX_PLANE)

    np.testing.assert_array_less(dx._impl.contact.dist, 0)

    # sort positions for comparison
    idx = np.lexsort((dx._impl.contact.pos[:, 0], dx._impl.contact.pos[:, 1]))
    dx = dx.tree_replace({'_impl.contact.pos': dx._impl.contact.pos[idx]})
    idx = np.lexsort((d.contact.pos[:, 0], d.contact.pos[:, 1]))
    d.contact.pos[:] = d.contact.pos[idx]

    for field in dataclasses.fields(Contact):
      _assert_attr_eq(
          dx._impl.contact, d.contact, field.name, 'flat_box_plane', 1e-5
      )

  _BOX_BOX = """
    <mujoco>
      <worldbody>
          <light name="top" pos="0 0 1"/>
          <geom type="box" size="0.025 0.025 0.025" pos="0 0 0.025"/>
          <body name="peg" pos="0 0 0.06">
            <freejoint/>
            <geom name="peg" size="0.048 0.01 0.01" type="box"/>
          </body>
      </worldbody>
      <keyframe>
        <!-- Boxes are penetrating with a slightly off-axis face contact -->
        <key qpos='-0.00234853 0.0112999 0.0533649 0.474162 0.472141 0.524886 0.526069'/>
      </keyframe>
    </mujoco>
  """

  def test_box_box(self):
    """Tests a face contact for a box-box collision."""
    d, dx = _collide(self._BOX_BOX, keyframe=0)
    c = dx._impl.contact

    self.assertEqual(c.pos.shape[0], 4)
    np.testing.assert_array_less(c.dist, 0)
    np.testing.assert_array_almost_equal(c.pos[:, 2], np.array([0.05] * 4), 2)
    np.testing.assert_array_almost_equal(
        c.frame[:, 0, :], np.array([[0.0, 0.0, 1.0]] * 4), decimal=2
    )
    np.testing.assert_array_almost_equal(
        c.frame.reshape((-1, 9)), d.contact.frame[:4, :], decimal=2
    )

  _BOX_BOX_EDGE = """
    <mujoco>
      <worldbody>
        <body pos="-1.0 -1.0 0.2">
          <joint axis="1 0 0" type="free"/>
          <geom size="0.2 0.2 0.2" type="box"/>
        </body>
        <body pos="-1.0 -1.2 0.55" euler="0 45 30">
          <joint axis="1 0 0" type="free"/>
          <geom size="0.1 0.1 0.1" type="box"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_box_box_edge(self):
    """Tests an edge contact for a box-box collision."""
    d, dx = _collide(self._BOX_BOX_EDGE)

    # Only one contact point.
    np.testing.assert_array_less(dx._impl.contact.dist[:1], 0)
    np.testing.assert_array_less(-dx._impl.contact.dist[1:], 0)
    # extract the contact point with penetration
    c = jax.tree_util.tree_map(lambda x: x[:1], dx._impl.contact)
    c = c.replace(dim=c.dim[:1], efc_address=c.efc_address[:1])
    for field in dataclasses.fields(Contact):
      _assert_attr_eq(c, d.contact, field.name, 'box_box_edge', 1e-2)

  _CONVEX_CONVEX = """
    <mujoco>
      <asset>
        <mesh name="dodecahedron" file="meshes/dodecahedron.stl" scale="0.01 0.01 0.01" />
      </asset>
      <worldbody>
        <body pos="0.0 2.0 0.096">
          <joint axis="1 0 0" type="free"/>
          <geom size="0.2 0.2 0.2" type="mesh" mesh="dodecahedron"/>
        </body>
        <body pos="0.0 2.0 0.281" euler="0.1 -0.1 45">
          <joint axis="1 0 0" type="free"/>
          <geom size="0.1 0.1 0.1" type="mesh" mesh="dodecahedron"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_convex_convex(self):
    """Tests generic convex-convex collision via _sat_gaussmap."""
    directory = epath.resource_path('mujoco.mjx')
    assets = {
        'meshes/dodecahedron.stl': (
            directory / 'test_data' / 'meshes/dodecahedron.stl'
        ).read_bytes(),
    }
    _, dx = _collide(self._CONVEX_CONVEX, assets=assets)
    c = dx._impl.contact

    # Only one contact point for an edge contact.
    self.assertLess(c.dist[0], 0)
    np.testing.assert_array_less(0, c.dist[1:])
    np.testing.assert_array_almost_equal(c.frame[0, 0], np.array([0, 0, 1]))

  _CONVEX_CONVEX_THIN = """
    <mujoco>
      <asset>
        <mesh name="poly"
         vertex="0.3 0 0  0 0.5 0  -0.3 0 0  0 -0.5 0  0 -1 1  0 1 1"
         face="0 1 5  0 5 4  0 4 3  3 4 2  2 4 5  1 2 5  0 2 1  0 3 2"/>
      </asset>
      <worldbody>
        <body pos="0.0 2.0 0.35" euler="0 0 90">
          <freejoint/>
          <geom size="0.2 0.2 0.2" type="mesh" mesh="poly"/>
        </body>
        <body pos="0.0 2.0 2.281" euler="180 0 0">
          <freejoint/>
          <geom size="0.2 0.2 0.2" type="mesh" mesh="poly"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_convex_convex_edge(self):
    """Tests convex-convex collisions with edge contact via _sat_gaussmap."""
    _, dx = _collide(self._CONVEX_CONVEX_THIN)
    c = dx._impl.contact

    # Only one contact point for an edge contact.
    self.assertLess(c.dist[0], 0)
    np.testing.assert_array_less(0, c.dist[1:])
    np.testing.assert_array_almost_equal(c.frame[0, 0], np.array([0, 0, 1]))
    np.testing.assert_array_almost_equal(
        c.pos[0], np.array([0, 2, 1.3155]), decimal=5
    )

    _, dx = _collide(
        self._CONVEX_CONVEX_THIN.replace(
            'pos="0.0 2.0 0.35"', 'pos="0.0 2.0 0"'
        )
    )
    c = dx._impl.contact
    self.assertTrue((c.dist > 0).all())

  def test_no_overflow_warning_f32(self):
    """Tests box-box and convex-convex don't overflow finfo.max in float32."""
    directory = epath.resource_path('mujoco.mjx')
    assets = {
        'meshes/dodecahedron.stl': (
            directory / 'test_data' / 'meshes/dodecahedron.stl'
        ).read_bytes(),
    }
    with warnings.catch_warnings():  # Regression test for #3368
      warnings.simplefilter('error', RuntimeWarning)
      jax.clear_caches()  # force a re-trace so the cast (and warning) re-runs
      _collide(self._BOX_BOX, keyframe=0)
      _collide(self._CONVEX_CONVEX, assets=assets)


class HFieldTest(absltest.TestCase):
  _HFIELD = """
    <mujoco>
      <asset>
        <hfield name="J" size="0.9 1.1 .2 .1" nrow="8" ncol="10" elevation="
                0 0 0 0 0 0 1 1 0 0
                0 0 0 0 0 0 1 1 0 0
                0 0 0 0 1 1 1 1 0 0
                0 0 1 1 0 0 1 1 0 0
                0 0 1 1 1 1 1 1 0 0
                0 0 1 1 1 1 1 0 0 0
                0 0 0 0 0 0 0 0 0 0
                0 0 0 0 0 0 0 0 0 0"/>
      </asset>
      <worldbody>
        <light pos="0 0 0.32"/>
        <geom type="hfield" hfield="J"/>
        <body pos="0 0 1">
          <freejoint/>
          <geom size="0.1" contype="0"/>
        </body>
        <body pos="0 0 0.2">
          <freejoint/>
          <geom type="capsule" size="0.01 0.1" contype="0"/>
        </body>
        <body pos="0 0 0.55">
          <freejoint/>
          <geom type="box" size="0.05 0.05 0.025" contype="0"/>
        </body>
      </worldbody>
      <keyframe>
        <key name="qpos1" qpos='-0.0127496 0.156995 0.118336 0.336325 -0.810241 0.442853 -0.185139 -0.19614 -0.000912274 0.112334 -0.455846 0.852431 -0.0871208 0.24078 0.124334 0.23346 0.100627 0.293376 -0.27087 0.855587 0.32944'/>
        <key name="qpos2" qpos='0.0815885 -3.18397 -9.4802 0.57036 0.695092 -0.403995 -0.168298 -0.0156545 0.157173 -0.00734406 0.606091 -0.185052 0.759332 -0.147728 0.100088 -0.234066 0.224884 0.999906 0.000384 -9.62645e-05 -0.013677'/>
      </keyframe>
    </mujoco>
  """

  def test_sphere_hfield(self):
    m = mujoco.MjModel.from_xml_string(self._HFIELD)
    mx = mjx.put_model(m)

    d = mujoco.MjData(m)
    d.qpos[:] = m.keyframe('qpos1').qpos
    dx = mjx.put_data(m, d)

    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx, dx)
    dx = collision_jit_fn(mx, dx)

    # check that all geoms are colliding with the hfield
    for geom_id in [1, 2, 3]:
      mask = (dx._impl.contact.geom == np.array([0, geom_id])).all(axis=1)
      c = jax.tree_util.tree_map(lambda x, m=mask: x[m], dx._impl.contact)
      self.assertTrue((c.dist < 0).any())
      self.assertTrue((c.dist > -1e-3).any())
      # all contact normals are roughly pointing in the right direction
      self.assertTrue((c.frame[:, 0].dot(np.array([0, 0, 1])) > 0.7).all())

  def test_hfield_outside(self):
    """Tests that objects outside of the hfield do not collide."""
    positions = [
        '2.0 0', '-2.0 0', '0 -2.0', '0 2.0',
        '1e10 0', '-1e10 0', '0 -1e10', '0 1e10',
    ]
    for p in positions:
      xml = self._HFIELD.replace('<body pos="0 0', f'<body pos="{p}')
      _, dx = _collide(xml)
      self.assertTrue((dx._impl.contact.dist >= 0).all())

  def test_hfield_deep(self):
    """Tests that objects with deep penetration do not get stuck."""
    m = mujoco.MjModel.from_xml_string(self._HFIELD)
    mx = mjx.put_model(m)

    d = mujoco.MjData(m)
    d.qpos[:] = m.keyframe('qpos2').qpos
    dx = mjx.put_data(m, d)

    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx, dx)
    dx = collision_jit_fn(mx, dx)

    # check that all geoms are colliding with the hfield
    for geom_id in [1, 2, 3]:
      mask = (dx._impl.contact.geom == np.array([0, geom_id])).all(axis=1)
      c = jax.tree_util.tree_map(lambda x, m=mask: x[m], dx._impl.contact)
      # all contact normals are in the top half-face of the hfield
      self.assertTrue((c.frame[:, 0].dot(np.array([0, 0, 1])) > 0.7).all())

  def test_hfield_rotated_normal(self):
    """Tests that hfield half-space normal check uses the hfield-local frame."""
    cases = [
        # 180 deg around X: hfield +Z is world -Z; sphere hits prism bottom face.
        ('180 0 0', '0.08 0.18 0.12'),
        # 90 deg around X: hfield +Z is world -Y; sphere hits prism +Y side face.
        ('90 0 0', '0 0.05 0.52'),
    ]
    for euler, pos in cases:
      xml = f"""
        <mujoco>
          <asset>
            <hfield name="hf" size="0.5 0.5 0.1 0.1" nrow="3" ncol="3"/>
          </asset>
          <worldbody>
            <geom type="hfield" hfield="hf" euler="{euler}"/>
            <body pos="{pos}">
              <freejoint/>
              <geom size="0.05"/>
            </body>
          </worldbody>
        </mujoco>
      """
      m = mujoco.MjModel.from_xml_string(xml)
      mx = mjx.put_model(m)
      dx = mjx.make_data(m)
      dx = jax.jit(mjx.collision)(mx, jax.jit(mjx.kinematics)(mx, dx))
      c = dx._impl.contact
      hf_up = np.asarray(dx.geom_xmat[0, :, 2])
      self.assertTrue((c.dist < 0).any(), msg=f'euler={euler}')
      self.assertTrue(
          (np.asarray(c.frame[:, 0]).dot(hf_up) > 0.7).all(),
          msg=f'euler={euler}, normals={c.frame[:, 0]}, hf_up={hf_up}',
      )

  def test_hfield_convex_rbound(self):
    """Tests that hfield_convex covers corners beyond max(size) along -X."""
    geom_xmls = [
        '<geom type="box" size="0.2 0.2 0.2"/>',
        '<geom type="mesh" mesh="cube"/>',
    ]
    for geom_xml in geom_xmls:
      xml = f"""
        <mujoco>
          <asset>
            <hfield name="hf" size="0.5 0.5 0.2 0.1" nrow="3" ncol="11"
                    elevation="0 0 1 0 0 0 0 0 0 0 0
                               0 0 1 0 0 0 0 0 0 0 0
                               0 0 1 0 0 0 0 0 0 0 0"/>
            <mesh name="cube" vertex="-.2 -.2 -.2  .2 -.2 -.2  .2 .2 -.2
                                      -.2 .2 -.2  -.2 -.2 .2   .2 -.2 .2
                                       .2 .2 .2   -.2 .2 .2"/>
          </asset>
          <worldbody>
            <geom type="hfield" hfield="hf"/>
            <body pos="0.01 0 0.30" euler="0 0 45">
              <freejoint/>
              {geom_xml}
            </body>
          </worldbody>
        </mujoco>
      """
      m = mujoco.MjModel.from_xml_string(xml)
      mx = mjx.put_model(m)
      d = mujoco.MjData(m)
      mujoco.mj_forward(m, d)
      dx = mjx.make_data(m)
      dx = jax.jit(mjx.collision)(mx, jax.jit(mjx.kinematics)(mx, dx))
      self.assertGreater(d.ncon, 0, msg=geom_xml)
      self.assertTrue((dx._impl.contact.dist < 0).any(), msg=geom_xml)


class BodyPairFilterTest(absltest.TestCase):
  """Tests that certain body pairs get filtered."""

  _SELF_COLLISION = """
    <mujoco>
      <worldbody>
        <body>
          <joint type="free"/>
          <geom size="0.2"/>
          <geom size="0.2"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_filter_self_collision(self):
    """Tests that self collisions get filtered."""
    d, dx = _collide(self._SELF_COLLISION)
    self.assertEqual(dx._impl.contact.pos.shape[0], d.contact.pos.shape[0])
    self.assertEqual(dx._impl.contact.pos.shape[0], 0)

  _PARENT_CHILD = """
    <mujoco>
      <worldbody>
        <body>
          <joint type="free"/>
          <geom size="0.2"/>
          <body pos="0.0 0.0 0.1">
            <joint type="hinge"/>
            <geom size="0.2"/>
          </body>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_filter_parent_child(self):
    """Tests that parent-child collisions get filtered."""
    m = mujoco.MjModel.from_xml_string(self._PARENT_CHILD)
    mx = mjx.put_model(m)
    d = mujoco.MjData(m)
    dx = mjx.put_data(m, d)

    mujoco.mj_step(m, d)
    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx, dx)
    dx = collision_jit_fn(mx, dx)

    self.assertEqual(dx._impl.contact.pos.shape[0], d.contact.pos.shape[0])
    self.assertEqual(dx._impl.contact.pos.shape[0], 0)

  def test_disable_filter_parent_child(self):
    """Tests that filterparent flag disables parent-child filtering."""
    m = mujoco.MjModel.from_xml_string(self._PARENT_CHILD)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_FILTERPARENT
    mx = mjx.put_model(m)
    d = mujoco.MjData(m)
    dx = mjx.put_data(m, d)

    mujoco.mj_step(m, d)
    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx, dx)
    dx = collision_jit_fn(mx, dx)

    # one collision between parent-child spheres
    self.assertEqual(dx._impl.contact.pos.shape[0], d.contact.pos.shape[0])
    self.assertEqual(dx._impl.contact.pos.shape[0], 1)


class DimTest(parameterized.TestCase):
  """Tests contact dim."""

  def test_ncon(self):
    m = test_util.load_test_file('constraints.xml')
    dim = collision_driver.make_condim(m)
    expected = [1] * 4 + [3] * 28 + [4] * 4 + [6] * 4
    np.testing.assert_array_equal(dim, np.array(expected))

  def test_disable_contact(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.disableflags |= DisableBit.CONTACT
    dim = collision_driver.make_condim(m)
    self.assertEqual(dim.size, 0)

  def test_ncon_meshes(self):
    m = test_util.load_test_file('shadow_hand/scene_right.xml')

    ncon = collision_driver.make_condim(m).size
    self.assertEqual(ncon, 15)

    mx = mjx.put_model(m)
    ncon = collision_driver.make_condim(mx).size
    self.assertEqual(ncon, 15)

    # get rid of max_contact_points, test only max_geom_pairs
    for i in range(m.nnumeric):
      name_ = (
          m.names[m.name_numericadr[i] :].decode('utf-8').split('\x00', 1)[0]
      )
      if name_ == 'max_contact_points':
        m.numeric_data[m.numeric_adr[i]] = -1

    ncon = collision_driver.make_condim(m).size
    self.assertEqual(ncon, 98)

    mx = mjx.put_model(m)
    ncon = collision_driver.make_condim(mx).size
    self.assertEqual(ncon, 98)


class TopKContactTest(absltest.TestCase):
  """Tests top-k contacts."""

  _CAPSULES = """
    <mujoco>
      <custom>
        <numeric data="2" name="max_contact_points"/>
      </custom>
      <worldbody>
        <body pos="0 0 0.54">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
        <body pos="0 0 0.54">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
        <body pos="0 0 0.54">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_top_k_contacts(self):
    m = mujoco.MjModel.from_xml_string(self._CAPSULES)
    mx_top_k = mjx.put_model(m)
    mx_all = mx_top_k.replace(
        nnumeric=0, name_numericadr=np.array([]), numeric_data=np.array([])
    )
    d = mujoco.MjData(m)
    dx = mjx.put_data(m, d)

    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx_all, dx)

    dx_all = collision_jit_fn(mx_all, dx)
    dx_top_k = collision_jit_fn(mx_top_k, dx)

    self.assertEqual(dx_all._impl.contact.dist.shape, (3,))
    self.assertEqual(dx_top_k._impl.contact.dist.shape, (2,))

  _CAPSULES_MAX_PAIR = """
    <mujoco>
      <custom>
        <numeric data="2" name="max_geom_pairs"/>
      </custom>
      <worldbody>
        <body pos="0 0 0.54">
          <freejoint/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
        <body pos="0 0 0.54">
          <freejoint/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
        <body pos="0 0 0.54">
          <freejoint/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
        <body pos="0 0 1.0">
          <freejoint/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_max_pair(self):
    """Tests contact culling before the collision functions were dispatched."""
    m = mujoco.MjModel.from_xml_string(self._CAPSULES_MAX_PAIR)
    mx_top_k = mjx.put_model(m)
    mx_all = mx_top_k.replace(
        nnumeric=0, name_numericadr=np.array([]), numeric_data=np.array([])
    )
    d = mujoco.MjData(m)
    dx = mjx.put_data(m, d)

    collision_jit_fn = jax.jit(mjx.collision)
    kinematics_jit_fn = jax.jit(mjx.kinematics)
    dx = kinematics_jit_fn(mx_all, dx)

    dx_all = collision_jit_fn(mx_all, dx)
    dx_top_k = collision_jit_fn(mx_top_k, dx)

    self.assertEqual(dx_all._impl.contact.dist.shape, (6,))
    self.assertEqual(dx_top_k._impl.contact.dist.shape, (2,))
    self.assertTrue((dx_top_k._impl.contact.dist < 0).all())

  def test_solmix(self):
    """Tests that MJX-JAX contact solref/solimp match MuJoCo under solmix."""
    for solmix in ('average', 'series'):
      xml = f"""
        <mujoco>
          <option solmix="{solmix}"/>
          <worldbody>
            <geom name="floor" type="plane" size="5 5 0.1"
                  solref="0.02 1" solimp="0.9 0.95 0.0 0.5 2"/>
            <body pos="0 0 0.09">
              <freejoint/>
              <geom name="std" type="sphere" size="0.1"
                    solref="0.004 0.5" solimp="0.0 0.8 0.01 0.3 3"/>
            </body>
            <body pos="0.5 0 0.09">
              <freejoint/>
              <geom name="dir" type="sphere" size="0.1"
                    solref="-1000 0" solimp="0.5 0.85 0.004 0.7 2"/>
            </body>
            <body pos="1.0 0 0.09">
              <freejoint/>
              <geom name="damper" type="sphere" size="0.1"
                    solref="0 -15" solimp="0.6 0.9 0.002 0.5 2"/>
            </body>
            <body pos="1.5 0 0.09">
              <freejoint/>
              <geom name="pri" type="sphere" size="0.1" priority="1"
                    solref="0.01 0.8" solimp="0.4 0.7 0.003 0.4 2"/>
            </body>
            <body pos="2.0 0 0.09">
              <freejoint/>
              <geom name="paired" type="sphere" size="0.1"
                    solref="0.004 1" solimp="0.0 0.8 0.01 0.5 2"/>
            </body>
          </worldbody>
          <contact>
            <pair geom1="floor" geom2="paired"/>
          </contact>
        </mujoco>
      """
      d, dx = _collide(xml)
      self.assertEqual(d.ncon, 5)
      for i in range(d.ncon):
        g_pair = tuple(sorted(d.contact.geom[i]))
        matches = [
            j
            for j in range(dx._impl.contact.geom.shape[0])
            if tuple(sorted(np.asarray(dx._impl.contact.geom[j]))) == g_pair
        ]
        self.assertLen(matches, 1)
        j = matches[0]
        np.testing.assert_allclose(
            dx._impl.contact.solref[j],
            d.contact.solref[i],
            rtol=1e-5,
            atol=1e-5,
        )
        np.testing.assert_allclose(
            dx._impl.contact.solimp[j],
            d.contact.solimp[i],
            rtol=1e-5,
            atol=1e-5,
        )

  def test_solmix_grad_finite(self):
    """Tests that jax.grad through series solref/solimp mixing is finite at 0."""
    xml = """
      <mujoco>
        <option solmix="series"/>
        <worldbody>
          <geom type="plane" size="5 5 0.1"
                solref="0.02 1" solimp="0.9 0.95 0 0.5 2"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom type="sphere" size="0.1"
                  solref="-1000 0" solimp="0 0.8 0.01 0.5 2"/>
          </body>
          <body pos="0.5 0 0.09">
            <freejoint/>
            <geom type="sphere" size="0.1"
                  solref="0 -10" solimp="0 0 0.01 0.5 2"/>
          </body>
        </worldbody>
      </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    mx = mjx.put_model(m, impl='jax')
    dx = mjx.make_data(m, impl='jax')

    def loss(geom_solref, geom_solimp):
      m_mod = mx.replace(geom_solref=geom_solref, geom_solimp=geom_solimp)
      d_mod = mjx.collision(m_mod, mjx.kinematics(m_mod, dx))
      return jp.sum(d_mod._impl.contact.solref) + jp.sum(
          d_mod._impl.contact.solimp
      )

    g_ref, g_imp = jax.grad(loss, argnums=(0, 1))(
        mx.geom_solref, mx.geom_solimp
    )
    self.assertTrue(np.all(np.isfinite(np.asarray(g_ref))))
    self.assertTrue(np.all(np.isfinite(np.asarray(g_imp))))


class FricMixCollisionTest(parameterized.TestCase):
  """Tests global option.fricmix for the MJX-JAX collision driver."""

  @parameterized.parameters('max', 'geometric', 'min')
  def test_collision_fricmix(self, fricmix):
    xml = f"""
      <mujoco>
        <option fricmix="{fricmix}"/>
        <worldbody>
          <geom name="ground" type="plane" size="10 10 .01" friction="0.16 0.04 0.01"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom name="eq" size="0.1" friction="0.64 0.16 0.09"/>
          </body>
          <body pos="5 0 0.09">
            <freejoint/>
            <geom name="prio" size="0.1" priority="1" friction="0.64 0.16 0.09"/>
          </body>
          <body pos="10 0 0.09">
            <freejoint/>
            <geom name="pair_sph" size="0.1" friction="0.64 0.16 0.09"/>
          </body>
        </worldbody>
        <contact>
          <pair geom1="ground" geom2="pair_sph" friction="0.9 0.9 0.3 0.2 0.2"/>
        </contact>
      </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = jax.jit(mjx.kinematics)(mx, dx)
    dx = jax.jit(mjx.collision)(mx, dx)

    c_mj = {
        tuple(sorted(d.contact.geom[i])): d.contact.friction[i]
        for i in range(d.ncon)
    }
    c_mjx = {
        tuple(sorted(np.asarray(dx._impl.contact.geom[i]))): np.asarray(
            dx._impl.contact.friction[i]
        )
        for i in range(len(dx._impl.contact.dist))
    }
    for key, f_mj in c_mj.items():
      np.testing.assert_allclose(c_mjx[key], f_mj, rtol=1e-5, atol=1e-5)

  def test_geometric_zero_friction_grad(self):
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option fricmix="geometric"/>
        <worldbody>
          <geom name="g1" type="plane" size="2 2 .01" friction="0.16 0.0 0.01"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom name="g2" size="0.1" friction="0.64 0.16 0.0"/>
          </body>
        </worldbody>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = jax.jit(mjx.kinematics)(mx, mjx.put_data(m, d))

    def friction_sum(geom_friction):
      c = mjx.collision(
          mx.replace(geom_friction=geom_friction), dx
      )._impl.contact
      return jp.sum(c.friction[0, :3])

    grad = np.asarray(jax.grad(friction_sum)(mx.geom_friction))
    self.assertTrue(np.all(np.isfinite(grad)))
    # Sliding friction appears twice in 5D contact friction:
    # 2 * d/df sqrt(f1 * f2).
    np.testing.assert_allclose(grad[0, 0], 2.0, rtol=1e-5, atol=1e-5)
    np.testing.assert_allclose(grad[1, 0], 0.5, rtol=1e-5, atol=1e-5)
    # zero torsional component (f1[1] == 0) has finite zero gradient
    np.testing.assert_allclose(grad[:, 1], 0.0, atol=1e-6)
    # zero rolling component (not included in :3 sum) is finite 0
    np.testing.assert_allclose(grad[:, 2], 0.0, atol=1e-6)


if __name__ == '__main__':
  absltest.main()
