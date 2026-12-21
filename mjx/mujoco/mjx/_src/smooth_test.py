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
"""Tests for smooth dynamics functions."""

from absl.testing import absltest
from absl.testing import parameterized
import jax
from jax import numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import test_util
from mujoco.mjx._src.types import ConeType  # pylint: disable=g-importing-member
from mujoco.mjx._src.types import JacobianType  # pylint: disable=g-importing-member
import numpy as np

# tolerance for difference between MuJoCo and MJX smooth calculations - mostly
# due to float precision
_TOLERANCE = 5e-5


def _assert_eq(a, b, name):
  tol = _TOLERANCE * 10  # avoid test noise
  err_msg = f'mismatch: {name}'
  np.testing.assert_allclose(a, b, err_msg=err_msg, atol=tol, rtol=tol)


def _assert_attr_eq(a, b, attr):
  _assert_eq(getattr(a, attr), getattr(b, attr), attr)


def _sidesite_wrap_xml(geomtype: str) -> str:
  """Returns a model with wrapping tendons, with and without sidesites."""
  # wrap geom in a rotated frame with radius 0.5, and unrotated geoms with
  # radius 0.5 and 1
  pos = np.array([0.1, -0.2, 0.3])
  quat = np.array([0.8, 0.2, -0.3, 0.4])
  quat /= np.linalg.norm(quat)
  mat = np.zeros(9)
  mujoco.mju_quat2Mat(mat, quat)
  mat = mat.reshape(3, 3)

  # local endpoints and sidesite, geom name, tendon name
  cases = []

  # wraps constructed from their arcs (start angle a, wrap angle th,
  # direction), including arcs longer than pi, with the sidesite at the arc
  # midpoint and the segment cutting the circle
  r = 0.5
  for a in (0.1, 1.3, 2.9, 4.4, 5.8):
    for th in (0.4, 1.5, 2.8, 3.5, 4.5, 5.5):
      for direction in (1, -1):
        for len0, len1 in ((0.1, 0.15), (0.6, 0.8), (2.0, 1.7), (0.6, 1.7)):
          b = a + direction * th
          t0 = r * np.array([np.cos(a), np.sin(a)])
          t1 = r * np.array([np.cos(b), np.sin(b)])
          p0 = t0 + len0 * direction * np.array([np.sin(a), -np.cos(a)])
          p1 = t1 - len1 * direction * np.array([np.sin(b), -np.cos(b)])

          # keep segments that cut the circle with a margin
          dif = p1 - p0
          s = np.clip(-np.dot(dif, p0) / np.dot(dif, dif), 0, 1)
          if np.linalg.norm(p0 + s * dif) > 0.9 * r:
            continue

          m = a + direction * th / 2
          side = [2 * r * np.cos(m), 2 * r * np.sin(m), 0]
          cases.append(([*p0, 0], [*p1, 0], side, 'rotated', ''))

  # sidesite more than 90 degrees from the segment: no wrap
  cases.append((
      [-4.17, -0.44, 0], [-1.13, -1.53, 0], [-0.79 * 1.5, 0.61 * 1.5, 0],
      'r1', 'nowrap',
  ))

  # segment through the center wraps on the side of the sidesite
  cases.append(([0, 2, 0], [0, -1, 0], [1.5, 0, 0], 'r05', ''))
  cases.append(([0, 2, 0], [0, -1, 0], [-1.5, 0, 0], 'r05', ''))

  # wraps close to 2*pi
  cases.append(([1.001, -1e-2, 0], [1.001, 1e-2, 0], [-2, 0, 0], 'r1', ''))
  cases.append(([1, -1e-7, 0], [1, 1e-7, 0], [-2, 0, 0], 'r1', 'fullwrap'))

  sites, tendons = [], []
  for i, (p0, p1, side, geom, name) in enumerate(cases):
    p0, p1, side = (np.array(p, dtype=float) for p in (p0, p1, side))

    # cylinder: endpoints at different heights
    if geomtype == 'cylinder':
      p0[2], p1[2] = 0.3, -0.2

    if geom == 'rotated':
      p0, p1, side = (mat @ p + pos for p in (p0, p1, side))

    for site, p in (('a', p0), ('b', p1), ('side', side)):
      p_str = ' '.join(f'{x:.17g}' for x in p)
      sites.append(f'<site name="{site}{i}" pos="{p_str}"/>')
    # no sidesite: skip endpoints on the circle, whose wrap is below float32
    # resolution
    sidesites = [f'sidesite="side{i}"'] + ([] if name == 'fullwrap' else [''])
    for sidesite in sidesites:
      tendon_name = f'name="{name}"' if name and sidesite else ''
      path = (
          f'<site site="a{i}"/><geom geom="{geom}" {sidesite}/>'
          f'<site site="b{i}"/>'
      )
      tendons.append(f'<spatial {tendon_name}>{path}</spatial>')

  pos_str = ' '.join(f'{x:.17g}' for x in pos)
  quat_str = ' '.join(f'{x:.17g}' for x in quat)
  sites_str = '\n'.join(sites)
  tendons_str = '\n'.join(tendons)
  return f"""
    <mujoco>
      <worldbody>
        <geom name="rotated" type="{geomtype}" size="0.5 1" pos="{pos_str}"
              quat="{quat_str}"/>
        <geom name="r05" type="{geomtype}" size="0.5 1"/>
        <geom name="r1" type="{geomtype}" size="1 1"/>
        {sites_str}
        <body>
          <joint type="slide"/>
          <geom size="0.1" contype="0" conaffinity="0"/>
        </body>
      </worldbody>
      <tendon>
        {tendons_str}
      </tendon>
    </mujoco>
  """


# spools: a cylinder on a hinge with a tendon anchored to it and wound around it;
# drum1 has the hinge pointing against the cylinder axis and off its center, the
# anchor of rope2 is outside its cylinder, rope3 is wound on drum0 the other
# way, and ordinary wraps around the post are in between
_SPOOL_XML = """
<mujoco>
  <worldbody>
    <geom name="post" type="cylinder" size=".03 .1" pos=".6 1 .1" zaxis="0 1 0"/>
    <site name="side" pos=".6 1 .3"/>
    <site name="end" pos=".9 1 .1"/>
    <site name="fixed" pos="-.3 0 -.1"/>
    <body name="drum0">
      <joint axis="0 1 0"/>
      <geom name="drum0" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
      <site name="anchor0" pos="0 0 .04"/>
      <site name="anchor3" pos="0 .01 -.04"/>
    </body>
    <body name="drum1" pos="0 1 0">
      <joint axis="0 -1 0"/>
      <geom name="drum1" type="cylinder" size=".04 .03" pos=".01 0 .005"
        zaxis="0 1 0"/>
      <site name="anchor1" pos=".01 0 .045"/>
    </body>
    <body name="drum2" pos="0 2 0">
      <joint axis="0 1 0"/>
      <geom name="drum2" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
      <site name="anchor2" pos=".02 .01 .06"/>
    </body>
    <body pos=".3 0 .1">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom size=".02"/>
      <site name="load0"/>
    </body>
    <body pos=".3 1 .1">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom size=".02"/>
      <site name="load1"/>
    </body>
    <body pos=".3 2 .1">
      <joint type="slide" axis="0 1 0"/>
      <geom size=".02"/>
      <site name="load2"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="rope0">
      <site site="anchor0"/>
      <geom geom="drum0" turns="0"/>
      <site site="load0"/>
    </spatial>
    <spatial name="wrap">
      <site site="load1"/>
      <geom geom="post" sidesite="side"/>
      <site site="end"/>
    </spatial>
    <spatial name="rope1">
      <site site="anchor1"/>
      <geom geom="drum1" turns="2"/>
      <site site="load1"/>
      <geom geom="post" sidesite="side"/>
      <site site="end"/>
    </spatial>
    <spatial name="rope2">
      <site site="anchor2"/>
      <geom geom="drum2" turns="-3"/>
      <site site="load2"/>
    </spatial>
    <spatial name="rope3">
      <site site="anchor3"/>
      <geom geom="drum0" turns="-1.5"/>
      <site site="fixed"/>
    </spatial>
  </tendon>
</mujoco>
"""

# configurations of the spool model: the three drum angles, over many turns in
# both directions and through payout, and the positions of the loads
_SPOOL_QPOS = np.array([
    [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.0, 3.0, -4.0, 0.05, 0.02, -0.03, 0.04, 0.02, 0.03],
    [2.2, -5.0, 6.0, -0.04, -0.03, 0.05, -0.05, 0.04, -0.02],
    [5.0, -13.8, 19.8, 0.03, 0.01, 0.02, 0.02, -0.03, 0.01],
    [-5.0, -20.0, 26.0, -0.02, 0.03, -0.04, 0.03, 0.05, -0.03],
    [30.0, 25.0, -25.0, 0.05, -0.02, 0.04, -0.04, -0.02, 0.02],
    [-30.0, -30.0, 35.0, 0.01, 0.04, -0.01, 0.05, 0.01, -0.01],
    [12.0, 8.0, 15.0, -0.05, -0.01, 0.03, -0.02, 0.03, 0.03],
    [7.5, 1.0, 3.0, 0.02, 0.02, -0.05, 0.01, -0.05, -0.02],
])


# a chain whose idlers are out of order along the path, found by random testing
_CHAIN_OUT_OF_ORDER_XML = """
<mujoco>
  <option>
    <flag gravity="disable" contact="disable"/>
  </option>
  <worldbody>
    <body name="frame" pos="0.131747 0.533146 0.264571"
          quat="-0.770477 0.247464 -0.222424 -0.543740">
      <freejoint name="root"/>
      <geom type="sphere" size=".01" mass="1"/>
      <body name="b0" pos="0.512794 -0.112931 0">
        <joint name="x0" type="slide" axis="1 0 0"/>
        <joint name="y0" type="slide" axis="0 1 0"/>
        <geom name="g0" type="cylinder" size="0.063056 .05" mass=".1"/>
        <site name="side0" pos="0.089217 -0.072144 0"/>
      </body>
      <body name="b1" pos="0.939215 -0.189728 0">
        <joint name="x1" type="slide" axis="1 0 0"/>
        <joint name="y1" type="slide" axis="0 1 0"/>
        <geom name="g1" type="cylinder" size="0.075788 .05" mass=".1"/>
        <site name="side1" pos="-0.073000 0.104690 0"/>
      </body>
      <body name="ob" pos="-0.612987 -0.097088 0">
        <joint name="ox" type="slide" axis="1 0 0"/>
        <joint name="oy" type="slide" axis="0 1 0"/>
        <geom type="sphere" size=".01" mass=".1"/>
        <site name="origin"/>
      </body>
      <body name="ib" pos="1.267398 -0.005036 0">
        <joint name="ix" type="slide" axis="1 0 0"/>
        <joint name="iy" type="slide" axis="0 1 0"/>
        <geom type="sphere" size=".01" mass=".1"/>
        <site name="insertion"/>
      </body>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t">
      <site site="origin"/>
      <geom geom="g0" sidesite="side0"/>
      <geom geom="g1" sidesite="side1"/>
      <site site="insertion"/>
    </spatial>
  </tendon>
  <keyframe>
    <key qpos="0.864391 0.371005 -0.759842 0.024081 0.525930 -0.383882 0.758585
               0.364836 0.285669 -0.326605 0.400209 0.300055 0.509420 0.111499
               0.010231"/>
  </keyframe>
</mujoco>
"""


# a spool followed by two idlers, as in the C test model SpoolIdlerModel: the
# drum is on a hinge in a floating housing, idler1 is on a slide, idler2 is
# fixed to the housing, and the load moves on three slides, along the drum axis
# too; rope1 is anchored outside the drum and wound the other way
_SPOOL_IDLER_XML = """
<mujoco>
  <worldbody>
    <body name="housing">
      <freejoint/>
      <geom type="box" size=".05 .02 .05" pos="0 .1 0"/>
      <body name="drum">
        <joint name="drum" axis="0 1 0"/>
        <geom name="drum" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
        <site name="anchor0" pos="0 0 .04"/>
        <site name="anchor1" pos=".02 0 .06"/>
      </body>
      <body name="idler1" pos=".15 0 .08">
        <joint name="idler1" type="slide" axis="0 0 1"/>
        <geom name="idler1" type="cylinder" size=".02 .02" zaxis="0 1 0"/>
        <site name="side1" pos="0 0 .03"/>
      </body>
      <geom name="idler2" type="cylinder" size=".015 .02" pos=".24 0 .12"
        zaxis="0 1 0"/>
      <site name="side2" pos=".24 0 .16"/>
    </body>
    <body name="load" pos=".3 0 .05">
      <joint name="x" type="slide" axis="1 0 0"/>
      <joint name="y" type="slide" axis="0 1 0"/>
      <joint name="z" type="slide" axis="0 0 1"/>
      <geom size=".02"/>
      <site name="load"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="rope0">
      <site site="anchor0"/>
      <geom geom="drum" turns="2"/>
      <geom geom="idler1" sidesite="side1"/>
      <geom geom="idler2" sidesite="side2"/>
      <site site="load"/>
    </spatial>
    <spatial name="rope1">
      <site site="anchor1"/>
      <geom geom="drum" turns="-1"/>
      <geom geom="idler1" sidesite="side1"/>
      <geom geom="idler2" sidesite="side2"/>
      <site site="load"/>
    </spatial>
  </tendon>
</mujoco>
"""


def _spool_idler_qpos(n: int) -> np.ndarray:
  """Configurations of the spool and idler model over many turns of the drum."""
  qpos = []
  for t in np.linspace(0, 1, n):
    axis = np.array([np.sin(5 * t), 1.0, np.cos(3 * t)])
    angle = 0.3 * np.sin(7 * t)
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, axis / np.linalg.norm(axis), angle)
    qpos.append(np.concatenate([
        0.05 * np.sin([2 * t, 3 * t, 4 * t]),
        quat,
        [
            26 * np.sin(2 * np.pi * 1.3 * t),
            0.02 * np.sin(17 * t),
            0.05 * np.sin(13 * t),
            0.03 * np.sin(9 * t),
            0.2 * np.sin(23 * t),
        ],
    ]))
  return np.array(qpos)


class SmoothTest(absltest.TestCase):

  def setUp(self):
    super().setUp()
    # although we already have generous padding of thresholds, it doesn't hurt
    # to also fix the seed to reduce test flakiness
    np.random.seed(0)

  def test_smooth(self):
    """Tests MJX smooth functions match MuJoCo smooth functions."""

    m = test_util.load_test_file('pendula.xml')
    # tell MJX to use sparse mass matrices:
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    # randomize mocap
    d.mocap_pos = np.random.random(d.mocap_pos.shape)
    d.mocap_quat = np.random.random(d.mocap_quat.shape)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)

    # kinematics
    dx = jax.jit(mjx.kinematics)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'xanchor')
    _assert_attr_eq(d, dx, 'xaxis')
    _assert_attr_eq(d, dx, 'xpos')
    _assert_attr_eq(d, dx, 'xquat')
    _assert_eq(d.xmat.reshape((-1, 3, 3)), dx.xmat, 'xmat')
    _assert_attr_eq(d, dx, 'xipos')
    _assert_eq(d.ximat.reshape((-1, 3, 3)), dx.ximat, 'ximat')
    _assert_attr_eq(d, dx, 'geom_xpos')
    _assert_eq(d.geom_xmat.reshape((-1, 3, 3)), dx.geom_xmat, 'geom_xmat')
    _assert_attr_eq(d, dx, 'site_xpos')
    _assert_eq(d.site_xmat.reshape((-1, 3, 3)), dx.site_xmat, 'site_xmat')
    # com_pos
    dx = jax.jit(mjx.com_pos)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'subtree_com')
    _assert_attr_eq(d, dx._impl, 'cinert')
    _assert_attr_eq(d, dx, 'cdof')
    # camlight
    dx = jax.jit(mjx.camlight)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'cam_xpos')
    _assert_eq(d.cam_xmat.reshape((-1, 3, 3)), dx.cam_xmat, 'cam_xmat')
    # crb
    dx = jax.jit(mjx.crb)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx._impl, 'crb')
    _assert_attr_eq(d, dx._impl, 'M')
    # factor_m
    dx = jax.jit(mjx.factor_m)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx._impl, 'qLD')
    _assert_attr_eq(d, dx._impl, 'qLDiagInv')
    # com_vel
    dx = jax.jit(mjx.com_vel)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'cvel')
    _assert_attr_eq(d, dx, 'cdof_dot')
    # rne
    dx = jax.jit(mjx.rne)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qfrc_bias')
    # rne (flg_acc=True)
    qfrc_bias = np.zeros(m.nv)
    mujoco.mj_rne(m, d, 1, qfrc_bias)
    dx = jax.jit(mjx.rne, static_argnums=(2,))(
        mx, mjx.put_data(m, d), flg_acc=True
    )
    _assert_eq(dx.qfrc_bias, qfrc_bias, 'qfrc_bias')

    # set dense jacobian for tendon:
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mujoco.mj_forward(m, d)
    # tendon
    dx = jax.jit(mjx.tendon)(mx, mjx.put_data(m, d))
    ten_J = np.zeros((m.ntendon, m.nv))
    mujoco.mju_sparse2dense(
        ten_J,
        d.ten_J,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
    )
    _assert_eq(ten_J, dx._impl.ten_J, 'ten_J')
    _assert_attr_eq(d, dx, 'ten_length')
    # transmission
    dx = jax.jit(mjx.transmission)(mx, dx)
    _assert_attr_eq(d, dx, 'actuator_length')

    # convert sparse actuator_moment to dense representation
    moment = np.zeros((m.nu, m.nv))
    mujoco.mju_sparse2dense(
        moment,
        d.actuator_moment,
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
    )
    _assert_eq(moment, dx._impl.actuator_moment, 'actuator_moment')

  def test_mocap_children(self):
    """Tests that bodies attached below a mocap body follow the mocap pose."""
    m = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <worldbody>
            <body mocap="true" pos="0 1 0">
              <geom size=".05"/>
            </body>
            <body mocap="true" pos="0 0 1">
              <geom size=".05"/>
              <site/>
              <body pos="0 0 -.2">
                <joint type="hinge" axis="0 1 0"/>
                <geom size=".05"/>
                <site pos=".1 0 0"/>
                <body pos=".2 0 0">
                  <joint type="ball"/>
                  <geom type="capsule" size=".05" fromto="0 0 0 .1 0 0"/>
                </body>
              </body>
            </body>
          </worldbody>
        </mujoco>
    """)
    d = mujoco.MjData(m)
    d.qpos = np.random.random(m.nq)
    # moved and rotated away from the default pose, with unnormalized quats
    d.mocap_pos = np.random.random(d.mocap_pos.shape)
    d.mocap_quat = np.random.random(d.mocap_quat.shape)
    mujoco.mj_kinematics(m, d)

    dx = jax.jit(mjx.kinematics)(mjx.put_model(m), mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'xanchor')
    _assert_attr_eq(d, dx, 'xaxis')
    _assert_attr_eq(d, dx, 'xpos')
    _assert_attr_eq(d, dx, 'xquat')
    _assert_eq(d.xmat.reshape((-1, 3, 3)), dx.xmat, 'xmat')
    _assert_attr_eq(d, dx, 'geom_xpos')
    _assert_eq(d.geom_xmat.reshape((-1, 3, 3)), dx.geom_xmat, 'geom_xmat')
    _assert_attr_eq(d, dx, 'site_xpos')
    _assert_eq(d.site_xmat.reshape((-1, 3, 3)), dx.site_xmat, 'site_xmat')

  def test_disable_gravity(self):
    m = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <option>
            <flag gravity="disable"/>
          </option>
          <worldbody>
            <body>
              <joint type="free"/>
              <geom size="0.1"/>
            </body>
          </worldbody>
        </mujoco>
        """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    dx = jax.jit(mjx.rne)(mx, dx)
    np.testing.assert_allclose(dx.qfrc_bias, 0)

  def test_site_transmission(self):
    m = mujoco.MjModel.from_xml_string("""
        <mujoco>
        <compiler autolimits="true"/>
        <worldbody>
          <body quat="1 1 0 0">
            <joint type="free"/>
            <geom type="box" size=".05 .05 .05" mass="1"/>
            <site name="site1" quat="1 0 1 0"/>
            <body quat="1 0 0 1">
              <joint type="hinge"/>
              <geom size="0.1" mass="1"/>
              <site name="site2" pos="0.1 0.2 0.3" quat="0 1 1 0"/>
            </body>
          </body>
          <body pos="1 0 0">
            <joint name="slide" type="hinge"/>
            <geom type="box" size=".05 .05 .05" mass="1"/>
          </body>
        </worldbody>
        <actuator>
          <position site="site1" kv="0.1" gear="1 2 3 0 0 0"/>
          <position site="site1" kv="0.2" gear="0 0 0 1 2 3"/>
          <position site="site2" kv="0.3" gear="0 3 0 0 0 1"/>
          <position joint="slide" kv="0.05" />
          <position site="site2" refsite="site1" gear="1 2 3 0.5 0.4 0.6"/>
        </actuator>
        </mujoco>
      """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    mujoco.mj_transmission(m, d)
    dx = jax.jit(mjx.transmission)(mx, dx)
    _assert_attr_eq(d, dx, 'actuator_length')

    # convert sparse actuator_moment to dense representation
    moment = np.zeros((m.nu, m.nv))
    mujoco.mju_sparse2dense(
        moment,
        d.actuator_moment,
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
    )
    _assert_eq(moment, dx._impl.actuator_moment, 'actuator_moment')

  def test_subtree_vel(self):
    """Tests MJX subtree_vel function matches MuJoCo mj_subtreeVel."""

    m = test_util.load_test_file('humanoid/humanoid.xml')
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    # subtree velocity
    mujoco.mj_subtreeVel(m, d)
    dx = jax.jit(mjx.subtree_vel)(mx, dx)

    _assert_attr_eq(d, dx._impl, 'subtree_linvel')
    _assert_attr_eq(d, dx._impl, 'subtree_angmom')


class RnePostConstraintTest(parameterized.TestCase):
  _CONNECT_SITE = """
    <equality>
      <connect site1="site1" site2="site2"/>
    </equality>
    """
  _CONNECT_BODY = """
    <equality>
      <connect body1="body1" body2="body2" anchor="1 2 3"/>
    </equality>
    """
  _WELD_SITE = """
    <equality>
      <weld site1="site1" site2="site2"/>
    </equality>
    """
  _WELD_BODY = """
    <equality>
      <weld body1="body1" body2="body2"/>
    </equality>
    """
  _CONNECT_SITE_WELD_SITE = """
    <equality>
      <connect site1="site1" site2="site2"/>
      <weld site1="site1" site2="site2"/>
    </equality>
    """
  _WELD_SITE_CONNECT_SITE = """
    <equality>
      <weld site1="site1" site2="site2"/>
      <connect site1="site1" site2="site2"/>
    </equality>
    """
  _WELD_SITE_CONNECT_SITE_WELD_BODY = """
    <equality>
      <weld site1="site1" site2="site2"/>
      <connect site1="site1" site2="site2"/>
      <weld body1="body1" body2="body2"/>
    </equality>
    """
  _CONNECT_SITE_WELD_SITE_WELD_BODY = """
    <equality>
      <connect site1="site1" site2="site2"/>
      <weld site1="site1" site2="site2"/>
      <weld body1="body1" body2="body2"/>
    </equality>
    """
  _CONNECT_SITE_CONNECT_BODY_CONNECT_WELD = """
    <equality>
      <connect site1="site1" site2="site2"/>
      <connect body1="body1" body2="body2" anchor="1 2 3"/>
      <weld body1="body1" body2="body2"/>
    </equality>
    """

  @parameterized.parameters(
      ('', ConeType.PYRAMIDAL, None),
      ('', ConeType.ELLIPTIC, None),
      (_CONNECT_SITE, ConeType.PYRAMIDAL, None),
      (_CONNECT_BODY, ConeType.PYRAMIDAL, None),
      (_WELD_SITE, ConeType.PYRAMIDAL, None),
      (_WELD_BODY, ConeType.PYRAMIDAL, None),
      (_CONNECT_SITE_WELD_SITE, ConeType.PYRAMIDAL, None),
      (
          _WELD_SITE_CONNECT_SITE,
          ConeType.PYRAMIDAL,
          np.array([6, 7, 8, 0, 1, 2, 3, 4, 5]),
      ),
      (
          _WELD_SITE_CONNECT_SITE_WELD_BODY,
          ConeType.PYRAMIDAL,
          np.array([6, 7, 8, 0, 1, 2, 3, 4, 5]),
      ),
      (_CONNECT_SITE_WELD_SITE_WELD_BODY, ConeType.PYRAMIDAL, None),
      (_CONNECT_SITE_CONNECT_BODY_CONNECT_WELD, ConeType.PYRAMIDAL, None),
  )
  def test_rnepostconstraint(self, equality, cone_type, efc_map):
    """Tests MJX rne_postconstraint function to match MuJoCo mj_rnePostConstraint."""

    m = mujoco.MjModel.from_xml_string(f"""
        <mujoco>
          <worldbody>
            <geom name="floor" size="10 10 .05" type="plane"/>
            <site name="site1"/>
            <body name="body1">
            </body>
            <body pos="0 0 1" name="body2">
              <joint type="ball" damping="1"/>
              <geom type="capsule" size="0.1 0.5" fromto="0 0 0 0.5 0 0" condim="1"/>
              <body pos="0.5 0 0">
                <joint type="ball" damping="1"/>
                <geom type="capsule" size="0.1 0.5" fromto="0 0 0 0.5 0 0"  condim="3"/>
                <site name="site2"/>
              </body>
            </body>
            <body pos="0 1 1">
              <joint type="ball" damping="1"/>
              <geom type="capsule" size="0.1 0.5" fromto="0 0 0 0.5 0 0" condim="6"/>
              <body pos="0.5 0 0">
                <joint type="ball" damping="1"/>
                <geom type="capsule" size="0.1 0.5" fromto="0 0 0 0.5 0 0"  condim="3"/>
              </body>
            </body>
          </worldbody>
          {equality}
          <keyframe>
            <key qpos='0.424577 0.450592 0.451703 -0.642391 0.729379 0.545151 0.407756 0.0674697 0.424577 1.450592 0.451703 -0.642391 0.729379 0.545151 0.407756 0.0674697'/>
          </keyframe>
        </mujoco>
    """)
    # set cone type
    m.opt.cone = cone_type
    # create data and set to keyframe
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    # apply external forces
    d.xfrc_applied = 0.001 * np.ones(d.xfrc_applied.shape)
    mujoco.mj_step(m, d, 2)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    if efc_map is not None:
      efc_force = d.efc_force.copy()
      efc_force[: len(efc_map)] = d.efc_force[efc_map]
      dx = dx.tree_replace({'_impl.efc_force': jp.array(efc_force)})

    # rne postconstraint
    mujoco.mj_rnePostConstraint(m, d)
    dx = jax.jit(mjx.rne_postconstraint)(mx, dx)

    _assert_eq(d.cacc, dx._impl.cacc, 'cacc')
    _assert_eq(d.cfrc_ext, dx._impl.cfrc_ext, 'cfrc_ext')
    _assert_eq(d.cfrc_int, dx._impl.cfrc_int, 'cfrc_int')


class TendonTest(parameterized.TestCase):

  @parameterized.parameters(
      'tendon/fixed.xml',
      'tendon/fixed_site.xml',
      'tendon/fixed_site_wrap.xml',
      'tendon/pulley_fixed_site_wrap.xml',
      'tendon/pulley_site.xml',
      'tendon/pulley_site_wrap.xml',
      'tendon/pulley_wrap.xml',
      'tendon/no_tendon.xml',
      'tendon/site.xml',
      'tendon/site_wrap.xml',
      'tendon/tendon.xml',
      'tendon/wrap_sidesite.xml',
  )
  def test_tendon(self, filename):
    """Tests MJX tendon function matches MuJoCo mj_tendon."""
    m = test_util.load_test_file(filename)
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    mujoco.mj_forward(m, d)
    dx = jax.jit(mjx.forward)(mx, dx)

    _assert_eq(d.ten_length, dx.ten_length, 'ten_length')
    ten_J = np.zeros((m.ntendon, m.nv))
    mujoco.mju_sparse2dense(
        ten_J,
        d.ten_J,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
    )
    _assert_eq(ten_J, dx._impl.ten_J, 'ten_J')
    _assert_eq(d.ten_wrapnum, dx._impl.ten_wrapnum, 'ten_wrapnum')
    _assert_eq(d.ten_wrapadr, dx._impl.ten_wrapadr, 'ten_wrapadr')
    _assert_eq(d.wrap_obj, dx._impl.wrap_obj, 'wrap_obj')
    _assert_eq(d.wrap_xpos, dx._impl.wrap_xpos, 'wrap_xpos')

  @parameterized.parameters(JacobianType.DENSE, JacobianType.SPARSE)
  def test_tendon_armature(self, jacobian):
    """Tests MJX tendon armature matches MuJoCo."""
    m = test_util.load_test_file('tendon/armature.xml')
    m.opt.jacobian = jacobian
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    dx = dx.tree_replace(
        {'_impl.M': jp.zeros((m.nv, m.nv)), 'qfrc_bias': jp.zeros(m.nv)}
    )

    dx = mjx.crb(mx, dx)
    dx = mjx.tendon_armature(mx, dx)

    if jacobian == JacobianType.DENSE:
      M = np.zeros((m.nv, m.nv))  # pylint: disable=invalid-name
      mujoco.mju_sym2dense(M, d.M, m.M_rownnz, m.M_rowadr, m.M_colind)
    else:
      M = d.M  # pylint: disable=invalid-name
    _assert_eq(dx._impl.M, M, 'M')

    dx = mjx.rne(mx, dx)
    dx = mjx.tendon_bias(mx, dx)
    _assert_eq(dx.qfrc_bias, d.qfrc_bias, 'qfrc_bias')

  def test_tendon_dot_zero_length_segment(self):
    """Tests MJX tendon_dot / tendon_bias matches MuJoCo sparse at zero length."""
    xml = """
    <mujoco>
      <option jacobian="sparse"/>
      <worldbody>
        <site name="s0" pos="0.1 0.2 1.0"/>
        <body name="c1" pos="0 0 0.5">
          <joint name="h1"/>
          <geom type="capsule" fromto="0 0 0 0.25 0 0" size="0.02" mass="0.3"
                contype="0" conaffinity="0"/>
          <site name="s1" pos="0.25 0.125 0"/>
          <body name="c2" pos="0.5 0 0">
            <joint name="h2" axis="0 1 1"/>
            <geom type="capsule" fromto="0 0 0 -0.25 0 0" size="0.02" mass="0.3"
                  contype="0" conaffinity="0"/>
            <site name="s2" pos="-0.25 0.125 0"/>
          </body>
        </body>
      </worldbody>
      <tendon>
        <spatial name="t" armature="0.5">
          <site site="s0"/>
          <site site="s1"/>
          <site site="s2"/>
        </spatial>
        <spatial name="t_rev" armature="0.5">
          <site site="s2"/>
          <site site="s1"/>
          <site site="s0"/>
        </spatial>
      </tendon>
    </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)

    for h2 in (0.0, 1e-3, -1e-3, 0.4):
      mujoco.mj_resetData(m, d)
      d.qpos[:] = [0.3, h2]
      d.qvel[:] = [0.7, -0.5]
      mujoco.mj_forward(m, d)
      dx = mjx.put_data(m, d)
      dx = dx.tree_replace({'qfrc_bias': jp.zeros(m.nv)})
      dx = mjx.rne(mx, dx)
      dx = mjx.tendon_bias(mx, dx)
      _assert_eq(dx.qfrc_bias, d.qfrc_bias, f'qfrc_bias (h2={h2})')

  @parameterized.parameters('sphere', 'cylinder')
  def test_tendon_wrap_sidesite(self, geomtype):
    """Tests that the sidesite selects the wrap homotopy class as in MuJoCo."""
    m = mujoco.MjModel.from_xml_string(_sidesite_wrap_xml(geomtype))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = dx.tree_replace({
        'ten_length': jp.zeros_like(dx.ten_length),
        '_impl.wrap_xpos': jp.zeros_like(dx._impl.wrap_xpos),
    })

    dx = jax.jit(mjx.tendon)(mx, dx)

    _assert_eq(d.ten_length, dx.ten_length, 'ten_length')
    _assert_eq(d.ten_wrapnum, dx._impl.ten_wrapnum, 'ten_wrapnum')
    _assert_eq(d.ten_wrapadr, dx._impl.ten_wrapadr, 'ten_wrapadr')
    _assert_eq(d.wrap_obj, dx._impl.wrap_obj, 'wrap_obj')
    _assert_eq(d.wrap_xpos, dx._impl.wrap_xpos, 'wrap_xpos')

    # most tendons wrap, including wraps longer than pi
    self.assertGreater(np.sum(d.ten_wrapnum == 4), m.ntendon // 2)

    # sidesite more than 90 degrees from the segment: no wrap
    nowrap = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, 'nowrap')
    self.assertEqual(d.ten_wrapnum[nowrap], 2)

    # sidesite on the far side: wrap close to 2*pi
    fullwrap = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, 'fullwrap')
    self.assertGreater(dx.ten_length[fullwrap], 2 * np.pi - 1e-3)

  def test_tendon_spool(self):
    """Tests tendons wound around spools, and the derivative of their length."""
    m = mujoco.MjModel.from_xml_string(_SPOOL_XML)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    def tendon_fn(qpos):
      dxq = dx.replace(qpos=qpos)
      dxq = mjx.kinematics(mx, dxq)
      dxq = mjx.com_pos(mx, dxq)
      dxq = mjx.tendon(mx, dxq)
      return dxq.ten_length, (
          dxq.ten_length,
          dxq._impl.ten_J,
          dxq._impl.ten_wrapnum,
          dxq._impl.ten_wrapadr,
          dxq._impl.wrap_obj,
          dxq._impl.wrap_xpos,
      )

    # all configurations at once: tendon quantities, and the derivative of the
    # lengths with respect to qpos (all joints are hinges or slides)
    jac, out = jax.jit(jax.vmap(jax.jacfwd(tendon_fn, has_aux=True)))(
        jp.array(_SPOOL_QPOS)
    )
    ten_length, ten_J, ten_wrapnum, ten_wrapadr, wrap_obj, wrap_xpos = out
    jac_rev = jax.jit(jax.vmap(jax.jacrev(lambda q: tendon_fn(q)[0])))(
        jp.array(_SPOOL_QPOS)
    )

    wrapnum = []
    for i, qpos in enumerate(_SPOOL_QPOS):
      mujoco.mj_resetData(m, d)
      d.qpos[:] = qpos
      mujoco.mj_kinematics(m, d)
      mujoco.mj_comPos(m, d)
      mujoco.mj_tendon(m, d)
      wrapnum.append(d.ten_wrapnum.copy())

      mj_ten_J = np.zeros((m.ntendon, m.nv))
      mujoco.mju_sparse2dense(
          mj_ten_J, d.ten_J, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind
      )
      _assert_eq(d.ten_length, ten_length[i], f'ten_length {i}')
      _assert_eq(mj_ten_J, ten_J[i], f'ten_J {i}')
      _assert_eq(d.ten_wrapnum, ten_wrapnum[i], f'ten_wrapnum {i}')
      _assert_eq(d.ten_wrapadr, ten_wrapadr[i], f'ten_wrapadr {i}')
      _assert_eq(d.wrap_obj, wrap_obj[i], f'wrap_obj {i}')
      _assert_eq(d.wrap_xpos, wrap_xpos[i], f'wrap_xpos {i}')

      # the Jacobian is the derivative of the length, in forward and reverse
      # mode
      _assert_eq(mj_ten_J, jac[i], f'jacobian of ten_length {i}')
      _assert_eq(mj_ten_J, jac_rev[i], f'reverse jacobian of ten_length {i}')

    # every spool is wound in some configurations and paid out in others; a
    # wound spool adds two points to the path
    wrapnum = np.array(wrapnum)
    for name, straight in (
        ('rope0', 2),
        ('rope1', 5),
        ('rope2', 2),
        ('rope3', 2),
    ):
      num = wrapnum[:, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, name)]
      self.assertGreater(np.sum(num == straight), 0, name)
      self.assertGreater(np.sum(num == straight + 2), 2, name)

    # more than 4 turns in either direction
    self.assertGreater(ten_length[5, 0], 4 * 2 * np.pi * 0.04)
    self.assertGreater(ten_length[6, 0], 4 * 2 * np.pi * 0.04)

  def _spool_idler_configs(self):
    """Spool and idler model, and the first configuration of each regime."""
    m = mujoco.MjModel.from_xml_string(_SPOOL_IDLER_XML)
    d = mujoco.MjData(m)
    drum = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'drum')
    idler1 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'idler1')
    idler2 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'idler2')
    dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'drum')]

    def regime(r):
      """Drum wound either way or paid out, and idlers touched, of rope r."""
      adr = d.ten_wrapadr[r]
      obj = d.wrap_obj.reshape(-1)[adr : adr + d.ten_wrapnum[r]]
      wound = 'paid out'
      if drum in obj:
        jac = np.zeros((m.ntendon, m.nv))
        mujoco.mju_sparse2dense(
            jac, d.ten_J, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind
        )
        wound = 'wound+' if jac[r, dof] > 0 else 'wound-'
      return wound, idler1 in obj, idler2 in obj

    regimes = [{}, {}]
    for qpos in _spool_idler_qpos(400):
      d.qpos[:] = qpos
      mujoco.mj_fwdPosition(m, d)
      for r in range(2):
        regimes[r].setdefault(regime(r), qpos)

    # rope0: wound either way and paid out, each pattern of touched idlers while
    # wound; rope1: wound either way and paid out, its first idler touched and
    # lifted off
    self.assertEqual(
        {w for w, _, _ in regimes[0]}, {'wound+', 'wound-', 'paid out'}
    )
    self.assertEqual(
        {(i1, i2) for w, i1, i2 in regimes[0] if w != 'paid out'},
        {(i1, i2) for i1 in (True, False) for i2 in (True, False)},
    )
    self.assertEqual(
        {(w, i1) for w, i1, _ in regimes[1]},
        {
            (w, i1)
            for w in ('wound+', 'wound-', 'paid out')
            for i1 in (True, False)
        },
    )
    qpos_all = np.array(list(regimes[0].values()) + list(regimes[1].values()))
    return m, qpos_all

  def _spool_idler_fn(self, m):
    """Tendon quantities of the spool and idler model as a function of qpos."""
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, mujoco.MjData(m))

    def tendon_fn(qpos):
      dxq = dx.replace(qpos=qpos)
      dxq = mjx.kinematics(mx, dxq)
      dxq = mjx.com_pos(mx, dxq)
      return mjx.tendon(mx, dxq)

    return tendon_fn

  def _assert_spool_idler_jac(self, m, d, qpos, jac, msg):
    """Compares a derivative of the lengths with respect to qpos with ten_J."""
    mj_ten_J = np.zeros((m.ntendon, m.nv))
    mujoco.mju_sparse2dense(
        mj_ten_J, d.ten_J, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind
    )

    # the free joint's quaternion rate is half the quaternion times the angular
    # velocity in the local frame
    w, x, y, z = qpos[3:7]
    qdot = np.zeros((m.nq, m.nv))
    qdot[:3, :3] = np.eye(3)
    qdot[3:7, 3:6] = 0.5 * np.array(
        [[-x, -y, -z], [w, -z, y], [z, w, -x], [-y, x, w]]
    )
    qdot[7:, 6:] = np.eye(m.nv - 6)
    jac = np.asarray(jac)
    self.assertTrue(np.all(np.isfinite(jac)), msg)
    _assert_eq(mj_ten_J, jac @ qdot, msg)

  def test_tendon_spool_idler(self):
    """Tests a spool followed by idlers: parity with MuJoCo, and jacfwd."""
    m, qpos_all = self._spool_idler_configs()
    d = mujoco.MjData(m)
    tendon_fn = self._spool_idler_fn(m)

    def length_aux(qpos):
      dxq = tendon_fn(qpos)
      return dxq.ten_length, (
          dxq.ten_length,
          dxq._impl.ten_J,
          dxq._impl.ten_wrapnum,
          dxq._impl.ten_wrapadr,
          dxq._impl.wrap_obj,
          dxq._impl.wrap_xpos,
      )

    jac, out = jax.jit(jax.vmap(jax.jacfwd(length_aux, has_aux=True)))(
        jp.array(qpos_all)
    )
    ten_length, ten_J, ten_wrapnum, ten_wrapadr, wrap_obj, wrap_xpos = out

    for i, qpos in enumerate(qpos_all):
      mujoco.mj_resetData(m, d)
      d.qpos[:] = qpos
      mujoco.mj_fwdPosition(m, d)
      mj_ten_J = np.zeros((m.ntendon, m.nv))
      mujoco.mju_sparse2dense(
          mj_ten_J, d.ten_J, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind
      )
      _assert_eq(d.ten_length, ten_length[i], f'ten_length {i}')
      _assert_eq(mj_ten_J, ten_J[i], f'ten_J {i}')
      _assert_eq(d.ten_wrapnum, ten_wrapnum[i], f'ten_wrapnum {i}')
      _assert_eq(d.ten_wrapadr, ten_wrapadr[i], f'ten_wrapadr {i}')
      nwrap = d.ten_wrapadr[-1] + d.ten_wrapnum[-1]
      _assert_eq(
          d.wrap_obj.reshape(-1)[:nwrap],
          np.asarray(wrap_obj[i]).reshape(-1)[:nwrap],
          f'wrap_obj {i}',
      )
      _assert_eq(
          d.wrap_xpos.reshape((-1, 3))[:nwrap],
          np.asarray(wrap_xpos[i]).reshape((-1, 3))[:nwrap],
          f'wrap_xpos {i}',
      )
      self._assert_spool_idler_jac(m, d, qpos, jac[i], f'jacfwd {i}')

  def test_tendon_spool_idler_grad(self):
    """Tests reverse-mode gradients of a spool followed by idlers."""
    m, qpos_all = self._spool_idler_configs()
    d = mujoco.MjData(m)
    tendon_fn = self._spool_idler_fn(m)
    grad = jax.jit(
        jax.vmap(
            jax.vmap(
                jax.grad(lambda q, i: tendon_fn(q).ten_length[i]),
                in_axes=(None, 0),
            ),
            in_axes=(0, None),
        )
    )(jp.array(qpos_all), jp.arange(m.ntendon))

    for i, qpos in enumerate(qpos_all):
      mujoco.mj_resetData(m, d)
      d.qpos[:] = qpos
      mujoco.mj_fwdPosition(m, d)
      self._assert_spool_idler_jac(m, d, qpos, grad[i], f'grad {i}')

  def test_tendon_spool_idler_pinch(self):
    """Tests spool + idlers with pinched idlers and an interior anchor."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="drum">
            <joint name="drum" axis="0 1 0"/>
            <geom name="drum" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
            <site name="anchor" pos="0 0 .02"/>
          </body>
          <geom name="idler1" type="cylinder" size=".02 .02" pos=".15 0 .06"
            zaxis="0 1 0"/>
          <site name="side1" pos=".15 0 .10"/>
          <body name="idler2" pos=".19 0 .06">
            <joint name="slide" type="slide" axis="1 0 0"/>
            <geom name="idler2" type="cylinder" size=".02 .02" zaxis="0 1 0"/>
            <site name="side2" pos="0 0 -.04"/>
          </body>
          <body name="load" pos=".32 0 .12">
            <joint name="z" type="slide" axis="0 0 1"/>
            <geom size=".02"/>
            <site name="load"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="rope">
            <site site="anchor"/>
            <geom geom="drum" turns="2"/>
            <geom geom="idler1" sidesite="side1"/>
            <geom geom="idler2" sidesite="side2"/>
            <site site="load"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    fn = jax.jit(mjx.tendon)

    def length(q):
      dq = mjx.kinematics(mx, dx.replace(qpos=q))
      return mjx.tendon(mx, dq).ten_length[0]

    grad_fn = jax.jit(jax.grad(length))
    jacfwd_fn = jax.jit(jax.jacfwd(length))

    # touching while wound, pinched while wound, pinched while paid out, and
    # separated while wound
    for qpos, expect_drum in (
        ([0.0, 0.0, 0.0], True),
        ([0.0, -0.01, 0.0], True),
        ([-12.5, -0.01, 0.0], False),
        ([0.0, 0.05, 0.0], True),
    ):
      d.qpos[:] = qpos
      dxq = self._assert_tendon_chain(m, d, mx, fn)
      drum = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'drum')
      obj = d.wrap_obj.reshape(-1)[: d.ten_wrapnum[0]]
      self.assertEqual(drum in obj, expect_drum, f'drum {qpos}')
      g = grad_fn(dxq.qpos)
      jf = jacfwd_fn(dxq.qpos)
      self.assertTrue(np.all(np.isfinite(g)), f'grad {qpos}')
      self.assertTrue(np.all(np.isfinite(jf)), f'jacfwd {qpos}')
      if qpos[1] >= 0:
        _assert_eq(g, dxq._impl.ten_J[0], f'grad {qpos}')
        _assert_eq(jf, dxq._impl.ten_J[0], f'jacfwd {qpos}')

  def _assert_tendon_chain(self, m, d, mx, fn):
    """Compares MJX tendon outputs with MuJoCo at the current state."""
    mujoco.mj_forward(m, d)
    dx = mjx.put_data(m, d)
    dx = dx.tree_replace({
        'ten_length': jp.zeros_like(dx.ten_length),
        '_impl.ten_J': jp.zeros_like(dx._impl.ten_J),
        '_impl.wrap_xpos': jp.zeros_like(dx._impl.wrap_xpos),
        '_impl.wrap_obj': jp.zeros_like(dx._impl.wrap_obj),
    })
    dx = fn(mx, dx)

    _assert_eq(d.ten_length, dx.ten_length, 'ten_length')
    ten_J = np.zeros((m.ntendon, m.nv))
    mujoco.mju_sparse2dense(
        ten_J, d.ten_J, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind
    )
    _assert_eq(ten_J, dx._impl.ten_J, 'ten_J')
    _assert_eq(d.ten_wrapnum, dx._impl.ten_wrapnum, 'ten_wrapnum')
    _assert_eq(d.ten_wrapadr, dx._impl.ten_wrapadr, 'ten_wrapadr')
    nwrap = d.ten_wrapadr[-1] + d.ten_wrapnum[-1]
    wrap_obj = np.asarray(dx._impl.wrap_obj).reshape(-1)[:nwrap]
    wrap_xpos = np.asarray(dx._impl.wrap_xpos).reshape((-1, 3))[:nwrap]
    _assert_eq(d.wrap_obj.reshape(-1)[:nwrap], wrap_obj, 'wrap_obj')
    _assert_eq(d.wrap_xpos.reshape((-1, 3))[:nwrap], wrap_xpos, 'wrap_xpos')
    return dx

  def _assert_tendon_grad(self, mx, dx, msg):
    """Compares the reverse-mode gradient of each tendon length with ten_J."""

    def length(qpos, i):
      dq = mjx.kinematics(mx, dx.replace(qpos=qpos))
      return mjx.tendon(mx, dq).ten_length[i]

    for i in range(mx.ntendon):
      grad = jax.grad(length)(dx.qpos, i)
      self.assertTrue(np.all(np.isfinite(grad)), msg)
      _assert_eq(grad, dx._impl.ten_J[i], f'grad of tendon {i}, {msg}')

  def test_tendon_chain_slide(self):
    """Tests a chain of two cylinders, one on a slide joint."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <site name="p0" pos="-1 .05 0"/>
          <geom name="c1" type="cylinder" size=".2 .1"/>
          <site name="s1" pos="0 1 0"/>
          <body pos="1 0 0">
            <joint name="slide" type="slide" axis="0 1 0"/>
            <geom name="c2" type="cylinder" size=".2 .1"/>
            <site name="s2" pos="0 1 0"/>
          </body>
          <site name="p1" pos="2 .05 0"/>
        </worldbody>
        <tendon>
          <spatial>
            <site site="p0"/>
            <geom geom="c1" sidesite="s1"/>
            <geom geom="c2" sidesite="s2"/>
            <site site="p1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    fn = jax.jit(mjx.tendon)

    # both touched, first lifted, second lifted; the gradient of the length is
    # finite and equal to the moment in each contact pattern
    for qpos, wrapnum in ((0.0, 6), (0.4, 4), (-0.5, 4)):
      d.qpos[0] = qpos
      dx = self._assert_tendon_chain(m, d, mx, fn)
      self.assertEqual(d.ten_wrapnum[0], wrapnum)
      self._assert_tendon_grad(mx, dx, f'slide {qpos}')

  def test_tendon_chain_idlers(self):
    """Tests a cable over two idlers across an elbow, with lift-offs."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <site name="p0" pos=".2 .05 0"/>
          <geom name="idler1" type="cylinder" pos="1 0 0" size=".15 .05"/>
          <site name="s1" pos="1 1 0"/>
          <body name="link2" pos="1 0 0">
            <joint name="elbow" axis="0 0 1"/>
            <geom name="idler2" type="cylinder" pos=".45 0 0" size=".15 .05"/>
            <site name="s2" pos=".45 1 0"/>
            <site name="p1" pos=".9 -.1 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial>
            <site site="p0"/>
            <geom geom="idler1" sidesite="s1"/>
            <geom geom="idler2" sidesite="s2"/>
            <site site="p1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    fn = jax.jit(mjx.tendon)

    angles = (-80, -60, -30, 0, 5, 7, 8, 10, 30, 50, 56, 58, 70, 80)
    wrapnums = set()
    for angle in angles:
      d.qpos[0] = np.deg2rad(angle)
      dx = self._assert_tendon_chain(m, d, mx, fn)
      wrapnums.add(int(d.ten_wrapnum[0]))
    self.assertEqual(wrapnums, {2, 4, 6})

    # reference lengths
    for angle, length, wrapnum in (
        (-60, 1.93175905828621, 6),
        (0, 1.77467942560672, 6),
        (30, 1.67365293528029, 4),
        (70, 1.42274653093137, 2),
    ):
      d.qpos[0] = np.deg2rad(angle)
      dx = self._assert_tendon_chain(m, d, mx, fn)
      np.testing.assert_allclose(dx.ten_length[0], length, rtol=1e-5)
      self.assertEqual(dx._impl.ten_wrapnum[0], wrapnum)
      self._assert_tendon_grad(mx, dx, f'elbow {angle}')

  def test_tendon_chain_out_of_order(self):
    """Tests a chain whose idlers are out of order along the path."""
    m = mujoco.MjModel.from_xml_string(_CHAIN_OUT_OF_ORDER_XML)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mx = mjx.put_model(m)
    self._assert_tendon_chain(m, d, mx, jax.jit(mjx.tendon))

  def test_tendon_chain_moving(self):
    """Tests a chain of three cylinders on moving bodies, unrolled in z."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body quat="1 .3 -.2 .4">
            <site name="p0" pos="-.5 .1 .2"/>
            <body>
              <joint name="h1" axis="0 0 1"/>
              <geom name="g1" type="cylinder" pos=".5 0 0" size=".15 .1"/>
              <site name="s1" pos=".5 1 0"/>
              <body pos="1 0 0">
                <joint name="h2" axis="0 0 1"/>
                <joint name="sl" type="slide" axis="0 1 0"/>
                <geom name="g2" type="cylinder" size=".2 .1"/>
                <site name="s2" pos="0 -1 0"/>
                <body pos=".8 0 0">
                  <joint name="sz" type="slide" axis="0 0 1"/>
                  <geom name="g3" type="cylinder" size=".1 .1"/>
                  <site name="s3" pos="0 1 0"/>
                  <site name="p1" pos=".5 0 -.3"/>
                </body>
              </body>
            </body>
          </body>
        </worldbody>
        <tendon>
          <spatial>
            <site site="p0"/>
            <geom geom="g1" sidesite="s1"/>
            <geom geom="g2" sidesite="s2"/>
            <geom geom="g3" sidesite="s3"/>
            <site site="p1"/>
          </spatial>
          <spatial>
            <site site="p0"/>
            <geom geom="g1" sidesite="s1"/>
            <geom geom="g2" sidesite="s2"/>
            <site site="p1"/>
            <pulley divisor="2"/>
            <site site="p0"/>
            <geom geom="g3" sidesite="s3"/>
            <site site="p1"/>
            <site site="p0"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    fn = jax.jit(mjx.tendon)

    rng = np.random.default_rng(0)
    wrapnums = set()
    for _ in range(8):
      d.qpos = rng.uniform(-0.4, 0.4, m.nq)
      dx = self._assert_tendon_chain(m, d, mx, fn)
      wrapnums.add(int(d.ten_wrapnum[0]))
    self.assertGreater(len(wrapnums), 1)
    self.assertGreater(max(wrapnums), 2)

    # the gradient of the length is the moment
    def length(qpos):
      dq = mjx.kinematics(mx, dx.replace(qpos=qpos))
      return mjx.tendon(mx, dq).ten_length[0]

    grad = jax.jit(jax.grad(length))(dx.qpos)
    self.assertTrue(np.all(np.isfinite(grad)))
    np.testing.assert_allclose(grad, dx._impl.ten_J[0], atol=1e-3)

  def test_tendon_chain_degenerate_grad(self):
    """Tests finite gradients of mjx.tendon on concentric pinched cylinders."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="b0" pos="0 0 0">
            <joint name="x0" type="slide" axis="1 0 0"/>
            <geom type="sphere" size=".01"/>
            <site name="p0" pos="0 0 0"/>
          </body>
          <geom name="c1" type="cylinder" pos="0 0 0" size=".2 .1"/>
          <site name="s1" pos="0 1 0"/>
          <body name="b2" pos="0 0 0">
            <joint name="x2" type="slide" axis="1 0 0"/>
            <joint name="y2" type="slide" axis="0 1 0"/>
            <geom name="c2" type="cylinder" size=".3 .1"/>
            <site name="s2" pos="0 -1 0"/>
          </body>
          <site name="p1" pos="1 0 0"/>
        </worldbody>
        <tendon>
          <spatial>
            <site site="p0"/>
            <geom geom="c1" sidesite="s1"/>
            <geom geom="c2" sidesite="s2"/>
            <site site="p1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    mx = mjx.put_model(m)
    dx = mjx.make_data(m)

    def length(qpos):
      dq = mjx.kinematics(mx, dx.replace(qpos=qpos))
      return mjx.tendon(mx, dq).ten_length[0]

    # p0 coincides with c1 center, c1 and c2 are concentric on opposite sides
    grad = jax.jit(jax.grad(length))(dx.qpos)
    self.assertTrue(np.all(np.isfinite(grad)))

  def test_tendon_spool_degenerate_grad(self):
    """Tests finite gradients of mjx.tendon when fairlead lies on drum axis."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="drum">
            <joint name="drum" axis="0 0 1"/>
            <geom name="drum" type="cylinder" size=".04 .05"/>
            <site name="anchor" pos=".04 0 0"/>
          </body>
          <body name="fairlead" pos="0 0 .1">
            <joint name="fx" type="slide" axis="1 0 0"/>
            <joint name="fy" type="slide" axis="0 1 0"/>
            <joint name="fz" type="slide" axis="0 0 1"/>
            <geom type="sphere" size=".01"/>
            <site name="fairlead"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="rope">
            <site site="anchor"/>
            <geom geom="drum" turns="2"/>
            <site site="fairlead"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    mx = mjx.put_model(m)
    dx = mjx.make_data(m)

    def length(qpos, rad):
      mx_r = mx.replace(geom_size=mx.geom_size.at[0, 0].set(rad))
      dq = mjx.kinematics(mx_r, dx.replace(qpos=qpos))
      return mjx.tendon(mx_r, dq).ten_length[0]

    dx_fwd = mjx.tendon(mx, mjx.com_pos(mx, mjx.kinematics(mx, dx)))
    g_q, g_r = jax.jit(jax.grad(length, argnums=(0, 1)))(
        dx.qpos, mx.geom_size[0, 0]
    )
    self.assertTrue(np.all(np.isfinite(g_q)))
    self.assertTrue(np.isfinite(g_r))
    _assert_eq(g_q, dx_fwd._impl.ten_J[0], 'grad fairlead on axis')

    g_q0, g_r0 = jax.jit(jax.grad(length, argnums=(0, 1)))(
        dx.qpos, jp.array(0.0)
    )
    self.assertTrue(np.all(np.isfinite(g_q0)))
    self.assertTrue(np.isfinite(g_r0))

  def test_tendon_spool_idler_end_inside_drum(self):
    """Tests spool + idlers when the end site moves inside the drum radius."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="drum">
            <joint name="drum" type="hinge" axis="0 0 1"/>
            <geom name="drum" type="cylinder" size=".1 .05"/>
            <site name="anchor" pos=".1 0 0"/>
          </body>
          <geom name="idler" type="cylinder" pos=".3 .2 0" size=".05 .05"/>
          <site name="side" pos=".3 .28 0"/>
          <body name="end" pos=".5 0 0">
            <joint name="sx" type="slide" axis="1 0 0"/>
            <joint name="sy" type="slide" axis="0 1 0"/>
            <joint name="sz" type="slide" axis="0 0 1"/>
            <geom type="sphere" size=".01" contype="0" conaffinity="0"/>
            <site name="end"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="rope">
            <site site="anchor"/>
            <geom geom="drum" turns="2"/>
            <geom geom="idler" sidesite="side"/>
            <site site="end"/>
          </spatial>
          <spatial name="direct">
            <site site="anchor"/>
            <geom geom="drum" turns="2"/>
            <site site="end"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    fn = jax.jit(mjx.tendon)

    # idler touched outside, lifted off outside, and lifted off inside the drum
    # (planar, off-axis, rotated, helical, and on-axis)
    for qpos, wrapnum in (
        ([0.0, 0.0, 0.0, 0.0], 6),
        ([0.0, -0.35, 0.0, 0.0], 4),
        ([0.0, -0.45, 0.0, 0.0], 2),
        ([0.0, -0.47, 0.04, 0.0], 2),
        ([0.7, -0.45, 0.02, 0.0], 2),
        ([0.0, -0.45, 0.0, 0.2], 2),
        ([0.0, -0.5, 0.0, 0.0], 2),
    ):
      d.qpos[:] = qpos
      dx = self._assert_tendon_chain(m, d, mx, fn)
      self.assertEqual(d.ten_wrapnum[0], wrapnum, f'wrapnum {qpos}')
      self._assert_tendon_grad(mx, dx, f'one-idler {qpos}')

    # two-idler U-turn back inside the drum keeps the drum and idlers wrapped
    m2 = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="drum">
            <joint name="drum" type="hinge" axis="0 0 1"/>
            <geom name="drum" type="cylinder" size=".1 .05"/>
            <site name="anchor" pos=".1 0 0"/>
          </body>
          <geom name="idler1" type="cylinder" pos=".25 .12 0" size=".04 .05"/>
          <site name="side1" pos=".30 .20 0"/>
          <geom name="idler2" type="cylinder" pos=".25 -.12 0" size=".04 .05"/>
          <site name="side2" pos=".30 -.20 0"/>
          <body name="end" pos=".04 0 .1">
            <joint name="sx" type="slide" axis="1 0 0"/>
            <joint name="sy" type="slide" axis="0 1 0"/>
            <joint name="sz" type="slide" axis="0 0 1"/>
            <geom type="sphere" size=".01" contype="0" conaffinity="0"/>
            <site name="end"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="rope">
            <site site="anchor"/>
            <geom geom="drum" turns="2"/>
            <geom geom="idler1" sidesite="side1"/>
            <geom geom="idler2" sidesite="side2"/>
            <site site="end"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d2 = mujoco.MjData(m2)
    mx2 = mjx.put_model(m2)
    dx2 = self._assert_tendon_chain(m2, d2, mx2, fn)
    self.assertEqual(d2.ten_wrapnum[0], 8)
    self._assert_tendon_grad(mx2, dx2, 'two-idler U-turn')

  def test_tendon_spool_collinear_sidesite(self):
    """Tests spool + idler invariance with a collinear side site."""

    def _spool_idler_xml(
        *, body_pos, axis, drum_size, orient, anc, idler_pos, idler_size, side,
        eye, turns
    ):
      return f"""
      <mujoco>
        <worldbody>
          <body name="shaft" pos="{body_pos}">
            <joint axis="{axis}"/>
            <geom name="drum" type="cylinder" size="{drum_size}" {orient}/>
            <site name="anc" pos="{anc}"/>
          </body>
          <geom name="idler" type="cylinder" pos="{idler_pos}"
                size="{idler_size}" {orient}/>
          <site name="side" pos="{side}"/>
          <site name="eye" pos="{eye}"/>
        </worldbody>
        <tendon>
          <spatial>
            <site site="anc"/>
            <geom geom="drum" turns="{turns}"/>
            <geom geom="idler" sidesite="side"/>
            <site site="eye"/>
          </spatial>
        </tendon>
      </mujoco>"""

    planar = dict(
        body_pos='-.25 0 .50',
        axis='0 -1 0',
        drum_size='.08 .02',
        anc='0 0 .08',
        idler_pos='.25 0 .50',
        idler_size='.08 .02',
        side='.42 0 .50',
        eye='0 0 .42',
    )
    tilted = dict(
        body_pos='1.5 -0.8 0.6',
        axis='1 1 1',
        drum_size='.10 .05',
        orient='zaxis="1 1 1"',
        anc='-.1 .1 0',
        idler_pos='1.85 -1.15 0.6',
        idler_size='.08 .05',
        side='2.00 -1.30 0.6',
        eye='1.58 -0.72 0.44',
    )
    cases = (
        # planar collinear (side_z = .50): tie broken by winding sense o0
        ('planar_zpos_t20', planar | dict(orient='zaxis="0 1 0"', turns=20), 6,
         16),
        ('planar_zneg_t20', planar | dict(orient='zaxis="0 -1 0"', turns=20), 6,
         16),
        ('planar_zpos_tm20', planar | dict(orient='zaxis="0 1 0"', turns=-20),
         4, 16),
        ('planar_zneg_tm20', planar | dict(orient='zaxis="0 -1 0"', turns=-20),
         4, 16),
        # planar outside tie-break tolerance opposing o0: offset wins
        ('planar_zpos_t20_off',
         planar | dict(orient='zaxis="0 1 0"', side='.42 0 .499', turns=20), 4,
         16),
        ('planar_zneg_t20_off',
         planar | dict(orient='zaxis="0 -1 0"', side='.42 0 .499', turns=20), 4,
         16),
        ('planar_zpos_tm20_off',
         planar | dict(orient='zaxis="0 1 0"', side='.42 0 .501', turns=-20), 6,
         16),
        ('planar_zneg_tm20_off',
         planar | dict(orient='zaxis="0 -1 0"', side='.42 0 .501', turns=-20),
         6, 16),
        # helical offset along cylinder axis (y = 0.1), euler="90 0 0"
        ('helical_eul90', dict(
            body_pos='0 0 0',
            axis='0 1 0',
            drum_size='.10 .05',
            orient='euler="90 0 0"',
            anc='-.15 0 0',
            idler_pos='.50 .10 0',
            idler_size='.08 .05',
            side='.62 .10 0',
            eye='0 0 -.15',
            turns=5,
        ), 4, 12),
        # helical pitch and tilted axis (1, 1, 1)
        ('tilted turns=5', tilted | dict(turns=5), 4, 12),
        ('tilted turns=-5', tilted | dict(turns=-5), 6, 12),
    )
    fn = jax.jit(mjx.tendon)
    for label, cfg, exp_wn, nq in cases:
      m = mujoco.MjModel.from_xml_string(_spool_idler_xml(**cfg))
      d = mujoco.MjData(m)
      mx = mjx.put_model(m)
      for q in np.linspace(0.0, 2.0 * np.pi, nq, endpoint=False):
        d.qpos[0] = q
        dx = self._assert_tendon_chain(m, d, mx, fn)
        self.assertEqual(d.ten_wrapnum[0], exp_wn, f'{label} q={q}')
      self._assert_tendon_grad(mx, dx, label)

    # payout continuity through darc = 0 (wound -> paid-out keeps idler active)
    mp = mujoco.MjModel.from_xml_string(
        _spool_idler_xml(**(planar | dict(orient='zaxis="0 1 0"', turns=0.25)))
    )
    dp = mujoco.MjData(mp)
    mxp = mjx.put_model(mp)
    wns = []
    lens = []
    for q in np.linspace(0.2, -0.6, 16):
      dp.qpos[0] = q
      dxp = self._assert_tendon_chain(mp, dp, mxp, fn)
      wns.append(int(dp.ten_wrapnum[0]))
      lens.append(float(dxp.ten_length[0]))
    self.assertIn(6, wns)
    self.assertIn(4, wns)
    self.assertLess(max(np.abs(np.diff(lens))), 0.02)
    # exact darc == 0 transition: length stays continuous across f64/f32
    dp.qpos[0] = 0.0
    mujoco.mj_forward(mp, dp)
    dx0 = fn(mxp, mjx.put_data(mp, dp).replace(ten_length=jp.zeros(mp.ntendon)))
    _assert_eq(dp.ten_length, dx0.ten_length, 'payout darc=0 length')
    self._assert_tendon_grad(mxp, dxp, 'payout')

    # axis-frame reference seam at |z_y| = 0.5 stays continuous with finite grad
    ms = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="rig">
            <joint name="tilt" type="hinge" axis="1 0 0"/>
            <geom name="c1" type="cylinder" pos="0 0 0" size=".08 .04"/>
            <geom name="c2" type="cylinder" pos=".5 0 0" size=".05 .04"/>
            <site name="s0" pos="-.2 -.1 -.05"/>
            <site name="ss1" pos="0 .15 0"/>
            <site name="ss2" pos=".5 .12 0"/>
            <site name="s1" pos=".7 -.1 .05"/>
          </body>
        </worldbody>
        <tendon>
          <spatial>
            <site site="s0"/>
            <geom geom="c1" sidesite="ss1"/>
            <geom geom="c2" sidesite="ss2"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>""")
    ds = mujoco.MjData(ms)
    mxs = mjx.put_model(ms)
    ref_len = None
    for q in (0.49, 0.5235, 0.5237, 0.56, -0.5237):
      ds.qpos[0] = q
      dxs = self._assert_tendon_chain(ms, ds, mxs, fn)
      if ref_len is None:
        ref_len = float(dxs.ten_length[0])
      self.assertAlmostEqual(float(dxs.ten_length[0]), ref_len, places=5)
      self._assert_tendon_grad(mxs, dxs, f'seam q={q}')

  def _assert_capstan_tendon_parity(
      self, m, qpos=None, check_grad=True, check_jslip=True
  ):
    d = mujoco.MjData(m)
    if qpos is not None:
      d.qpos[:] = qpos
    mujoco.mj_fwdPosition(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d).tree_replace({
        '_impl.cap_beta': jp.zeros(m.ncap, dtype=jp.float32),
        '_impl.cap_weight': jp.zeros(m.ncap, dtype=jp.float32),
        '_impl.ten_Jslip': jp.zeros((m.ncap, m.nv), dtype=jp.float32),
    })
    dx = jax.jit(mjx.tendon)(mx, dx)
    mj_jslip = np.zeros((m.ncap, m.nv))
    for t in np.nonzero(m.tendon_capnum > 0)[0]:
      capadr, capnum = int(m.tendon_capadr[t]), int(m.tendon_capnum[t])
      slipadr, nnz = int(m.tendon_slipadr[t]), int(m.ten_J_rownnz[t])
      cols = m.ten_J_colind[m.ten_J_rowadr[t] : m.ten_J_rowadr[t] + nnz]
      for b in range(capnum):
        mj_jslip[capadr + b, cols] = d.ten_Jslip[
            slipadr + b * nnz : slipadr + (b + 1) * nnz
        ]
    _assert_eq(d.ten_length, dx.ten_length, 'ten_length')
    _assert_eq(d.cap_beta, dx._impl.cap_beta, 'cap_beta')
    _assert_eq(d.cap_weight, dx._impl.cap_weight, 'cap_weight')
    if check_jslip:
      _assert_eq(mj_jslip, dx._impl.ten_Jslip, 'ten_Jslip')
    if check_grad and m.nq > 0:

      def _cap_sum(qp):
        dq = mjx.kinematics(mx, dx.replace(qpos=qp))
        dq = mjx.tendon(mx, mjx.com_pos(mx, dq))
        return (
            jp.sum(dq._impl.cap_beta)
            + jp.sum(dq._impl.cap_weight)
            + jp.sum(dq._impl.ten_Jslip)
        )

      g = jax.jit(jax.grad(_cap_sum))(dx.qpos)
      self.assertTrue(np.all(np.isfinite(g)))
    return d, dx

  def test_tendon_capstan(self):
    """Tests capstan bend angles, tail weights, and slip Jacobians vs C."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="base" pos="0 0 1">
            <freejoint/>
            <geom size=".1"/>
            <body name="mount">
              <joint axis="0 0 1"/>
              <geom size=".05"/>
              <body name="upper">
                <joint axis="0 1 0"/>
                <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03"/>
                <site name="s_upper" pos=".05 0 0"/>
                <site name="s_upper_mid" pos="0 .06 -.05"/>
                <site name="s_upper2" pos="-.05 0 -.1"/>
                <body name="lower" pos="0 0 -.3">
                  <joint axis="1 0 0"/>
                  <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03"/>
                  <site name="s_lower" pos=".08 .04 0"/>
                  <body name="hand" pos="0 0 -.3">
                    <joint type="ball"/>
                    <geom size=".03"/>
                    <site name="s_hand" pos=".05 -.06 0"/>
                  </body>
                </body>
              </body>
              <body name="other" pos=".25 0 -.2">
                <joint axis="0 0 1"/>
                <geom size=".03"/>
                <site name="s_other" pos="0 .12 -.1"/>
              </body>
            </body>
          </body>
          <body name="w0" pos="2 0 0">
            <joint type="slide" axis="1 0 0"/>
            <geom size=".02"/>
            <site name="ws0" pos="0 0 0"/>
          </body>
          <geom name="wg1" type="cylinder" pos="2.5 0 .1" size=".08 .05"
                zaxis="0 1 0"/>
          <site name="wside1" pos="2.5 0 .25"/>
          <geom name="wg2" type="cylinder" pos="2.8 0 .15" size=".06 .05"
                zaxis="0 1 0"/>
          <site name="wside2" pos="2.8 0 .28"/>
          <site name="wmid" pos="3.1 0 0"/>
          <geom name="wsph" type="sphere" pos="3.4 0 .1" size=".07"/>
          <site name="wsph_side" pos="3.4 0 .25"/>
          <body name="w1" pos="3.7 0 -.1">
            <joint type="slide" axis="1 0 0"/>
            <geom size=".02"/>
            <site name="ws1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="cap_mean" tensionref="mean" stiffness="50">
            <site site="s_upper"/>
            <site site="s_lower" capstan="0.3"/>
            <site site="s_hand" capstan="0.25"/>
            <site site="s_other"/>
          </spatial>
          <spatial name="cap_first" tensionref="first" stiffness="50">
            <site site="s_upper"/>
            <site site="s_lower" capstan="0.4"/>
            <site site="s_hand"/>
          </spatial>
          <spatial name="cap_last" tensionref="last" stiffness="50">
            <site site="s_upper"/>
            <site site="s_upper_mid" capstan="0.3"/>
            <site site="s_upper2"/>
          </spatial>
          <spatial name="cap_wrap" tensionref="mean" stiffness="50">
            <site site="ws0"/>
            <geom geom="wg1" sidesite="wside1"/>
            <geom geom="wg2" sidesite="wside2"/>
            <site site="wmid" capstan="0.35"/>
            <geom geom="wsph" sidesite="wsph_side"/>
            <site site="ws1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    rng = np.random.default_rng(7)
    qpos = np.array(m.qpos0, copy=True)
    qpos[7:] = rng.uniform(-0.3, 0.3, m.nq - 7)
    self._assert_capstan_tendon_parity(m, qpos=qpos)

  def test_tendon_capstan_geom(self):
    """Tests geom capstan bend angles, weights, slip Jacobians, and grad."""
    # Hinged helical sheave, floating sphere, 3-idler chain (with lift-off),
    # spool chain with mixed idlers, moving inside cylinder, planar cylinder,
    # and inside sphere.
    m_mov = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <worldbody>
          <body name="b0" pos="-0.8 -0.3 -0.2">
            <joint type="slide" axis="0 -1 0"/>
            <geom size="0.04" mass="1"/>
            <site name="s0"/>
          </body>
          <body name="sheave" pos="-0.2 0.2 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="cyl" type="cylinder" size="0.12 0.5" mass="1"/>
          </body>
          <site name="side" pos="-0.2 0.5 0"/>
          <site name="peg" pos="0.3 0.2 0.1"/>
          <body name="b1" pos="0.8 -0.3 0.3">
            <joint type="slide" axis="0 -1 0"/>
            <geom size="0.04" mass="2"/>
            <site name="s1"/>
          </body>

          <body name="fsph" pos="0 2 0.3">
            <freejoint/>
            <geom name="sph" type="sphere" size="0.12" mass="1"/>
          </body>
          <site name="fs0" pos="-0.6 2 -0.2"/>
          <site name="fside" pos="0 2 0.6"/>
          <site name="fs1" pos="0.6 2 -0.2"/>

          <body name="c_end0" pos="-1.0 4 0">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.03" mass="1"/>
            <site name="cs0"/>
          </body>
          <geom name="id0" type="cylinder" pos="-0.4 4.2 0" size="0.1 0.5"/>
          <site name="cside0" pos="-0.4 4.4 0"/>
          <body name="id1_body" pos="0 4.2 0">
            <joint name="id1_y" type="slide" axis="0 1 0"/>
            <geom name="id1" type="cylinder" size="0.1 0.5" mass="1"/>
          </body>
          <site name="cside1" pos="0 4.5 0"/>
          <geom name="id2" type="cylinder" pos="0.4 4.2 0" size="0.1 0.5"/>
          <site name="cside2" pos="0.4 4.4 0"/>
          <body name="c_end1" pos="1.0 4 0.3">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.03" mass="1"/>
            <site name="cs1"/>
          </body>

          <body name="drum_b" pos="-0.6 6 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum" type="cylinder" size="0.1 0.5" mass="1"/>
            <site name="sp0" pos="0 0.1 0"/>
          </body>
          <geom name="sid0" type="cylinder" pos="0 6.2 0" size="0.08 0.5"/>
          <site name="sside0" pos="0 6.4 0"/>
          <geom name="sid1" type="cylinder" pos="0.4 6.1 0" size="0.08 0.5"/>
          <site name="sside1" pos="0.4 6.3 0"/>
          <body name="sp_end" pos="1.0 6 0.1">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.03" mass="1"/>
            <site name="sp1"/>
          </body>

          <body name="in_b" pos="0 8 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="in_cyl" type="cylinder" size="0.2 1.0" mass="1"/>
            <site name="in_side" pos="0 0.05 0"/>
          </body>
          <site name="in_s0" pos="-1.0 8.8 -0.2"/>
          <site name="in_s1" pos="1.0 8.8 0.2"/>

          <geom name="cyl_p" type="cylinder" pos="0 10 0" size="0.2 1"/>
          <site name="side_p" pos="0 10.5 0"/>
          <site name="p0" pos="-0.2 9 0"/>
          <site name="p1" pos="0.2 9 0"/>

          <geom name="sph_in" type="sphere" pos="0 12 0" size="0.2"/>
          <site name="side_si" pos="0 12.05 0"/>
          <site name="si0" pos="-1 12.8 0"/>
          <site name="si1" pos="1 12.8 0"/>
        </worldbody>
        <tendon>
          <spatial name="fwd" stiffness="500" tensionref="mean">
            <site site="s0"/>
            <geom geom="cyl" sidesite="side" capstan="0.4"/>
            <site site="peg" capstan="0.3"/>
            <site site="s1"/>
          </spatial>
          <spatial name="t_sph" stiffness="500" tensionref="first">
            <site site="fs0"/>
            <geom geom="sph" sidesite="fside" capstan="0.35"/>
            <site site="fs1"/>
          </spatial>
          <spatial name="t_chain" stiffness="500" tensionref="mean">
            <site site="cs0"/>
            <geom geom="id0" sidesite="cside0" capstan="0.3"/>
            <geom geom="id1" sidesite="cside1" capstan="0.4"/>
            <geom geom="id2" sidesite="cside2" capstan="0.25"/>
            <site site="cs1"/>
          </spatial>
          <spatial name="t_spool" stiffness="500" tensionref="mean">
            <site site="sp0"/>
            <geom geom="drum" turns="1"/>
            <geom geom="sid0" sidesite="sside0"/>
            <geom geom="sid1" sidesite="sside1" capstan="0.2"/>
            <site site="sp1"/>
          </spatial>
          <spatial name="t_in_mov" stiffness="500" tensionref="mean">
            <site site="in_s0"/>
            <geom geom="in_cyl" sidesite="in_side" capstan="0.35"/>
            <site site="in_s1"/>
          </spatial>
          <spatial name="t_p" stiffness="100">
            <site site="p0"/>
            <geom geom="cyl_p" sidesite="side_p" capstan="0.5"/>
            <site site="p1"/>
          </spatial>
          <spatial name="t_si" stiffness="100">
            <site site="si0"/>
            <geom geom="sph_in" sidesite="side_si" capstan="0.5"/>
            <site site="si1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    qpos_wrapped = np.array(m_mov.qpos0, copy=True)
    qpos_wrapped[0:3] = [0.05, 0.2, -0.04]
    qpos_wrapped[3:10] = [0.03, 2.02, 0.31, 0.96, 0.15, -0.2, 0.12]
    id1_qadr = int(m_mov.jnt_qposadr[m_mov.joint('id1_y').id])
    qpos_wrapped[id1_qadr] = 0.08  # middle idler wrapped
    _, dx_w = self._assert_capstan_tendon_parity(m_mov, qpos=qpos_wrapped)
    self.assertGreater(float(dx_w._impl.cap_beta[8]), 0.1)
    self.assertGreater(float(dx_w._impl.cap_beta[9]), 0.1)

    # Middle idler and floating sphere lifted off: cap_beta == 0, matches C
    qpos_lift = np.array(qpos_wrapped, copy=True)
    qpos_lift[id1_qadr] = -0.35
    qpos_lift[5] = -0.8
    _, dx_l = self._assert_capstan_tendon_parity(m_mov, qpos=qpos_lift)
    self.assertEqual(float(dx_l._impl.cap_beta[2]), 0.0)
    self.assertEqual(float(dx_l._impl.cap_beta[4]), 0.0)
    self.assertGreater(float(dx_l._impl.cap_beta[3]), 0.05)
    self.assertGreater(float(dx_l._impl.cap_beta[5]), 0.05)

    # Spool paid out + mixed non-frictional/frictional idlers
    qpos_paid = np.array(qpos_lift, copy=True)
    qpos_paid[-3] = -10.0
    self._assert_capstan_tendon_parity(m_mov, qpos=qpos_paid)

  def test_capstan_spool_mean_excludes_turns(self):
    """Tests tensionref='mean' excludes spool drum turns on all MJX paths."""
    xml = """
      <mujoco>
        <default><geom contype="0" conaffinity="0"/></default>
        <worldbody>
          <body name="d1" pos="0 0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum1" type="cylinder" size="0.1 0.5"/>
            <site name="a1" pos="0 -0.1 0"/>
          </body>
          <site name="p1" pos="0.4 -0.1 0"/>
          <site name="e1" pos="0.7 0.2 0"/>
          <body name="d2" pos="0 1.5 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum2" type="cylinder" size="0.1 0.5"/>
            <site name="a2" pos="0 -0.1 0"/>
          </body>
          <geom name="idl2" type="cylinder" pos="0.4 1.5 0" size="0.1 0.5"/>
          <site name="sd2" pos="0.4 1.3 0"/>
          <site name="p2" pos="0.7 1.7 0"/>
          <site name="e2" pos="1.0 2.0 0"/>
          <body name="d3" pos="0 3.0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum3" type="cylinder" size="0.1 0.5"/>
            <site name="a3" pos="0 -0.1 0"/>
          </body>
          <body name="b3" pos="0.5 3.0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="idl3" type="cylinder" size="0.1 0.5"/>
          </body>
          <site name="sd3" pos="0.5 2.8 0"/>
          <site name="e3" pos="0.7 3.2 0"/>
          <body name="dz" pos="0 0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drumz" type="cylinder" size="0.5 0.2"/>
            <site name="az" pos="0.5 0 0"/>
          </body>
          <site name="bz" pos="0.5 0 0"/>
          <site name="cz" pos="0.5 0 0"/>
        </worldbody>
        <tendon>
          <spatial name="single_t50" stiffness="100" tensionref="mean">
            <site site="a1"/>
            <geom geom="drum1" turns="50"/>
            <site site="p1" capstan="0.3"/>
            <site site="e1"/>
          </spatial>
          <spatial name="chain_nf_t50" stiffness="100" tensionref="mean">
            <site site="a2"/>
            <geom geom="drum2" turns="50"/>
            <geom geom="idl2" sidesite="sd2"/>
            <site site="p2" capstan="0.3"/>
            <site site="e2"/>
          </spatial>
          <spatial name="chain_f_t50" stiffness="100" tensionref="mean">
            <site site="a3"/>
            <geom geom="drum3" turns="50"/>
            <geom geom="idl3" sidesite="sd3" capstan="0.3"/>
            <site site="e3"/>
          </spatial>
          <spatial name="zero_free" stiffness="100" tensionref="mean">
            <site site="az"/>
            <geom geom="drumz" turns="2"/>
            <site site="bz" capstan="0.3"/>
            <site site="cz"/>
          </spatial>
        </tendon>
      </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    self._assert_capstan_tendon_parity(m, check_grad=False, check_jslip=False)

    # Parity across payout transition (wound -> unwound at turns=50 -> 0).
    for turns_off in (50.0 - 1e-3, 50.0 + 1e-3):
      qp = np.zeros(m.nq)
      qp[[0, 1, 2]] = -turns_off * 2.0 * np.pi
      self._assert_capstan_tendon_parity(
          m, qpos=qp, check_grad=False, check_jslip=False
      )

  def test_capstan_helical_cylinder_near_surface(self):
    """Tests helical cylinder cap_beta near-surface accuracy and gradients."""
    r = 0.2
    mu = 0.4

    tendon_jit = jax.jit(lambda mx, dx: mjx.tendon(mx, mjx.kinematics(mx, dx)))
    # Test both power-of-2 radius (exact r^2, so tangent residual sqrt(0)) and
    # r=0.2 (non-binary float32, where XLA FMA in sqlen - r^2 introduces an
    # O(sqrt(eps)) tangent shift ~1.3e-4).
    for label, rad, pos, eul, z0, dz, off_r, rel_tol in [
        ('pow2_mid', 0.25, (0, 0, 0), (0, 0, 0), 0.49, 0.50, 0.0, 1e-5),
        ('origin_hi', r, (0, 0, 0), (0, 0, 0), 0.73, 1.00, 0.0, 3e-4),
        ('steep_60', 0.25, (0, 0, 0), (0, 0, 0), 0.73, 60.0, 0.0, 1e-5),
        (
            'rot_far', r, (9.51, 2.41, 4.12), (51, 87, 129), 0.0, 1.00,
            1e-5 * r, 1e-3,
        ),
    ]:
      ro = rad + off_r
      alpha = np.arccos(rad / ro) if off_r > 0.0 else 0.0
      dphi = np.pi - 2.0 * alpha
      sxy = np.sqrt(max(0.0, ro * ro - rad * rad)) if off_r > 0.0 else 0.0
      tot_xy = rad * dphi + 2.0 * sxy
      bex = mu * dphi * (tot_xy / np.hypot(tot_xy, dz))
      xml = f"""
        <mujoco>
          <worldbody>
            <body pos="0 -5 0">
              <joint type="slide" axis="1 0 0"/>
              <geom size="0.01" mass="1" contype="0" conaffinity="0"/>
            </body>
            <body pos="{pos[0]} {pos[1]} {pos[2]}"
                  euler="{eul[0]} {eul[1]} {eul[2]}">
              <geom name="cyl" type="cylinder" size="{rad} 100"/>
              <site name="side" pos="{1.75 * rad} 0 {z0}"/>
              <site name="s0" pos="0 {ro:.17g} {z0}"/>
              <site name="s1" pos="0 {-ro:.17g} {z0 + dz:.17g}"/>
            </body>
          </worldbody>
          <tendon>
            <spatial name="t" stiffness="1000" springlength="0 0.5">
              <site site="s0"/>
              <geom geom="cyl" sidesite="side" capstan="{mu}"/>
              <site site="s1"/>
            </spatial>
          </tendon>
        </mujoco>
      """
      m = mujoco.MjModel.from_xml_string(xml)
      mx = mjx.put_model(m)
      dx = mjx.put_data(m, mujoco.MjData(m))
      dx = tendon_jit(mx, dx)
      got = float(dx._impl.cap_beta[0])
      rel_err = abs(got - bex) / bex
      self.assertLess(
          rel_err, rel_tol, f'{label}: got={got} exact={bex} rel={rel_err}'
      )

    # Moving axial endpoint across planar (dz=0), slope=1 (|dz|=tot), and steep.
    xml_grad = f"""
      <mujoco>
        <worldbody>
          <geom name="cyl" type="cylinder" size="{r} 100"/>
          <site name="side" pos="{1.75 * r} 0 0"/>
          <site name="s0" pos="0 {r + 0.05} 0"/>
          <body pos="0 {-(r + 0.05)} 0">
            <joint name="jz" type="slide" axis="0 0 1"/>
            <geom size="0.01" mass="1" contype="0" conaffinity="0"/>
            <site name="s1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="100">
            <site site="s0"/>
            <geom geom="cyl" sidesite="side" capstan="{mu}"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>
    """
    mg = mujoco.MjModel.from_xml_string(xml_grad)
    mxg = mjx.put_model(mg)
    dxg = mjx.put_data(mg, mujoco.MjData(mg))

    def _beta_of_dz(z):
      d1 = mjx.kinematics(mxg, dxg.replace(qpos=jp.array([z])))
      d1 = mjx.tendon(mxg, d1)
      return d1._impl.cap_beta[0]

    val_and_grad = jax.jit(jax.value_and_grad(_beta_of_dz))
    ro = r + 0.05
    alpha = np.arccos(r / ro)
    dphi = np.pi - 2.0 * alpha
    tot_xy = r * dphi + 2.0 * np.sqrt(ro * ro - r * r)
    for z in (0.0, 0.3, tot_xy, -tot_xy, 3.0, -3.0):
      val, g = val_and_grad(jp.float32(z))
      hyp = np.hypot(tot_xy, z)
      bex = mu * dphi * tot_xy / hyp
      gex = -mu * dphi * tot_xy * z / (hyp ** 3)
      self.assertTrue(np.isfinite(float(g)), f'z={z} non-finite grad {g}')
      np.testing.assert_allclose(float(val), bex, rtol=1e-5, atol=1e-6)
      np.testing.assert_allclose(float(g), gex, rtol=1e-4, atol=1e-5)


if __name__ == '__main__':
  absltest.main()
