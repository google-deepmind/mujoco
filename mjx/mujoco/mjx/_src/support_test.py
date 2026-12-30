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
"""Tests for support."""

from absl.testing import absltest
from absl.testing import parameterized
import jax
from jax import numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import support
from mujoco.mjx._src import test_util
import numpy as np


class SupportTest(parameterized.TestCase):

  def test_mul_m(self):
    m = test_util.load_test_file('pendula.xml')
    # first test sparse
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    vec = np.random.random(m.nv)
    mjx_vec = jax.jit(mjx.mul_m)(mx, dx, jp.array(vec))
    mj_vec = np.zeros(m.nv)
    mujoco.mj_mulM(m, d, mj_vec, vec)
    np.testing.assert_allclose(mjx_vec, mj_vec, atol=5e-5, rtol=5e-5)

    # also check dense
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    mjx_vec = jax.jit(mjx.mul_m)(mx, dx, jp.array(vec))
    np.testing.assert_allclose(mjx_vec, mj_vec, atol=5e-5, rtol=5e-5)

  def test_full_m(self):
    m = test_util.load_test_file('pendula.xml')
    # for the model to be sparse to exercise MJX full_M
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    mjx_full_m = jax.jit(support.full_m)(mx, dx)
    mj_full_m = np.zeros((m.nv, m.nv), dtype=np.float64)
    mujoco.mju_sym2dense(mj_full_m, d.M, m.M_rownnz, m.M_rowadr, m.M_colind)
    np.testing.assert_allclose(mjx_full_m, mj_full_m, atol=5e-5, rtol=5e-5)

  @parameterized.parameters('constraints.xml', 'pendula.xml')
  def test_jac(self, fname):
    np.random.seed(0)

    m = test_util.load_test_file(fname)
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    point = np.random.randn(3)
    body = np.random.choice(m.nbody)
    jacp, jacr = jax.jit(support.jac)(mx, dx, point, body)

    jacp_expected, jacr_expected = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, jacp_expected, jacr_expected, point, body)
    np.testing.assert_almost_equal(jacp, jacp_expected.T, 6)
    np.testing.assert_almost_equal(jacr, jacr_expected.T, 6)

  @parameterized.parameters('constraints.xml', 'pendula.xml')
  def test_jac_dot(self, fname):
    np.random.seed(0)

    m = test_util.load_test_file(fname)
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-zero velocities
    d.qvel = np.random.random(m.nv)
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    point = np.random.randn(3)
    jac_dot = jax.jit(support.jac_dot)

    for body in range(m.nbody):
      jacp, jacr = jac_dot(mx, dx, point, body)

      jacp_expected, jacr_expected = np.zeros((3, m.nv)), np.zeros((3, m.nv))
      mujoco.mj_jacDot(m, d, jacp_expected, jacr_expected, point, body)
      np.testing.assert_allclose(jacp, jacp_expected.T, atol=5e-5, rtol=5e-5)
      np.testing.assert_allclose(jacr, jacr_expected.T, atol=5e-5, rtol=5e-5)

  def test_xfrc_accumulate(self):
    """Tests that xfrc_accumulate ouput matches mj_xfrcAccumulate."""
    np.random.seed(0)

    m = test_util.load_test_file('pendula.xml')
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    self.assertFalse((dx.xipos == 0.0).all())

    xfrc = np.random.rand(*dx.xfrc_applied.shape)

    d.xfrc_applied[:] = xfrc
    dx = dx.replace(xfrc_applied=jp.array(xfrc))

    qfrc = jax.jit(support.xfrc_accumulate)(mx, dx)
    qfrc_expected = np.zeros(m.nv)
    for i in range(1, m.nbody):
      mujoco.mj_applyFT(
          m,
          d,
          d.xfrc_applied[i, :3],
          d.xfrc_applied[i, 3:],
          d.xipos[i],
          i,
          qfrc_expected,
      )

    np.testing.assert_almost_equal(qfrc, qfrc_expected, 6)

  def test_custom(self):
    xml = """
    <mujoco model="right_shadow_hand">
        <custom>
          <numeric data="15" name="max_contact_points"/>
          <numeric data="42" name="max_geom_pairs"/>
        </custom>
    </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)

    def _get_numeric(m, name):
      id_ = support.name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, name)
      return int(m.numeric_data[id_]) if id_ >= 0 else -1

    self.assertEqual(_get_numeric(m, 'something'), -1)
    self.assertEqual(_get_numeric(m, 'max_contact_points'), 15)
    self.assertEqual(_get_numeric(m, 'max_geom_pairs'), 42)

    mx = mjx.put_model(m)
    self.assertEqual(_get_numeric(mx, 'something'), -1)
    self.assertEqual(_get_numeric(mx, 'max_contact_points'), 15)
    self.assertEqual(_get_numeric(mx, 'max_geom_pairs'), 42)

  def test_names_and_ids(self):
    m = test_util.load_test_file('pendula.xml')
    mx = mjx.put_model(m)

    nums = {
        mujoco.mjtObj.mjOBJ_JOINT: m.njnt,
        mujoco.mjtObj.mjOBJ_GEOM: m.ngeom,
        mujoco.mjtObj.mjOBJ_BODY: m.nbody,
    }

    for obj in nums:
      names = [mujoco.mj_id2name(m, obj.value, i) for i in range(nums[obj])]
      for i, n in enumerate(names):
        self.assertEqual(support.id2name(mx, obj, i), n)
        i = i if n is not None else -1
        self.assertEqual(support.name2id(mx, obj, n), i)

  def test_bind(self):
    xml = """
    <mujoco model="test_bind_model">
        <worldbody>
          <body pos="10 20 30" name="body1">
            <joint axis="1 0 0" type="ball" name="joint1"/>
            <geom size="1 2 3" type="box" name="geom1" pos="0 1 0"/>
          </body>
          <body pos="40 50 60" name="body2">
            <joint axis="0 1 0" type="slide" name="joint2"/>
            <geom size="4 5 6" type="box" name="geom2"/>
          </body>
          <body pos="70 80 90" name="body3">
            <joint axis="0 0 1" type="slide" name="joint3"/>
            <geom size="7 8 9" type="box" name="geom3"/>
          </body>
          <body pos="100 110 120" name="body4" mocap="true"/>
          <body pos="130 140 150" name="body5" mocap="true"/>
        </worldbody>

        <actuator>
          <motor joint="joint1"/>
          <motor joint="joint2"/>
          <motor joint="joint3"/>
        </actuator>

        <sensor>
          <framepos objtype="body" objname="body1"/>
          <framepos objtype="body" objname="body2"/>
          <framepos objtype="body" objname="body3"/>
        </sensor>
    </mujoco>
    """

    s = mujoco.MjSpec.from_string(xml)
    m = s.compile()
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    mujoco.mj_step(m, d)
    dx = mjx.step(mx, dx)

    # test getting
    np.testing.assert_array_equal(mx.bind(s.bodies).pos, m.body_pos)
    np.testing.assert_array_equal(dx.bind(mx, s.bodies).xpos, d.xpos)
    np.testing.assert_array_equal(m.bind(s.bodies[0]).mass, m.body_mass[0])
    np.testing.assert_array_equal(m.bind(s.bodies[0:1]).mass, [m.body_mass[0]])
    np.testing.assert_array_equal(mx.bind(s.bodies[0]).mass, m.body_mass[0])
    np.testing.assert_array_equal(mx.bind(s.bodies[0:1]).mass, [m.body_mass[0]])
    for i in range(m.nbody):
      np.testing.assert_array_equal(m.bind(s.bodies[i]).pos, m.body_pos[i, :])
      np.testing.assert_array_equal(mx.bind(s.bodies[i]).pos, m.body_pos[i, :])
      np.testing.assert_array_equal(d.bind(s.bodies[i]).xpos, d.xpos[i, :])
      np.testing.assert_array_equal(
          dx.bind(mx, s.bodies[i]).xpos, d.xpos[i, :]
          )
      np.testing.assert_array_equal(
          dx.bind(mx, s.bodies[i]).xfrc_applied, d.xfrc_applied[i, :]
      )

    np.testing.assert_array_equal(mx.bind(s.geoms).size, m.geom_size)
    np.testing.assert_array_equal(dx.bind(mx, s.geoms).xpos, d.geom_xpos)
    for i in range(m.ngeom):
      np.testing.assert_array_equal(m.bind(s.geoms[i]).size, m.geom_size[i, :])
      np.testing.assert_array_equal(mx.bind(s.geoms[i]).size, m.geom_size[i, :])
      np.testing.assert_array_equal(d.bind(s.geoms[i]).xpos, d.geom_xpos[i, :])
      np.testing.assert_array_equal(
          dx.bind(mx, s.geoms[i]).xpos, d.geom_xpos[i, :]
      )

    np.testing.assert_array_equal(mx.bind(s.joints).axis, m.jnt_axis)
    np.testing.assert_array_equal(mx.bind(s.joints).qposadr, m.jnt_qposadr)
    np.testing.assert_array_equal(mx.bind(s.joints).dofadr, m.jnt_dofadr)
    np.testing.assert_array_equal(dx.bind(mx, s.joints[1]).id, 1)
    np.testing.assert_array_equal(dx.bind(mx, s.joints[1:2]).id, [1])
    qposnum = [4, 1, 1]  # one ball joint (4) and two slide joints (1)
    dofnum = [3, 1, 1]  # one ball joint (3) and two slide joints (1)
    for i in range(m.njnt):
      np.testing.assert_array_equal(m.bind(s.joints[i]).axis, m.jnt_axis[i, :])
      np.testing.assert_array_equal(mx.bind(s.joints[i]).axis, m.jnt_axis[i, :])
      np.testing.assert_array_almost_equal(
          dx.bind(mx, s.joints[i]).qpos,
          d.qpos[m.jnt_qposadr[i]:m.jnt_qposadr[i] + qposnum[i]], decimal=6
      )
      np.testing.assert_array_almost_equal(
          dx.bind(mx, s.joints[i]).qvel,
          d.qvel[m.jnt_dofadr[i]:m.jnt_dofadr[i] + dofnum[i]], decimal=6
      )
      np.testing.assert_array_almost_equal(
          dx.bind(mx, s.joints[i]).qacc,
          d.qacc[m.jnt_dofadr[i]:m.jnt_dofadr[i] + dofnum[i]], decimal=6
      )
      np.testing.assert_array_almost_equal(
          dx.bind(mx, s.joints[i]).qfrc_actuator,
          d.qfrc_actuator[m.jnt_dofadr[i] : m.jnt_dofadr[i] + dofnum[i]],
          decimal=6,
      )

    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, d.ctrl)
    for i in range(m.nu):
      np.testing.assert_array_equal(d.bind(s.actuators[i]).ctrl, d.ctrl[i])
      np.testing.assert_array_equal(
          dx.bind(mx, s.actuators[i]).ctrl, d.ctrl[i]
      )

    np.testing.assert_array_equal(
        dx.bind(mx, s.sensors).sensordata, d.sensordata
    )
    for i in range(m.nsensor):
      np.testing.assert_array_equal(
          dx.bind(mx, s.sensors[i]).sensordata,
          d.sensordata[m.sensor_adr[i] : m.sensor_adr[i] + m.sensor_dim[i]],
      )

    # test setting
    np.testing.assert_array_equal(d.ctrl, [0, 0, 0])
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, d.ctrl)
    dx2 = dx.bind(mx, s.actuators).set('ctrl', [1, 2, 3])
    np.testing.assert_array_equal(dx2.bind(mx, s.actuators).ctrl, [1, 2, 3])
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, [0, 0, 0])
    dx3 = dx.bind(mx, s.actuators[1:]).set('ctrl', [4, 5])
    np.testing.assert_array_equal(dx3.bind(mx, s.actuators).ctrl, [0, 4, 5])
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, [0, 0, 0])
    dx4 = dx.bind(mx, s.actuators[1]).set('ctrl', [6])
    np.testing.assert_array_equal(dx4.bind(mx, s.actuators).ctrl, [0, 6, 0])
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, [0, 0, 0])
    dx5 = dx.bind(mx, s.actuators[1]).set('ctrl', 7)
    np.testing.assert_array_equal(dx5.bind(mx, s.actuators).ctrl, [0, 7, 0])
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, [0, 0, 0])

    qpos_1step = [1.00000e00, -3.67875e-06, 0, 0, 0, -3.924e-05]
    qpos_desired = [1, 0, 0, 0, 0, 8]
    np.testing.assert_array_almost_equal(d.qpos, qpos_1step)
    np.testing.assert_array_almost_equal(dx.bind(mx, s.joints).qpos, d.qpos)
    dx6 = dx.bind(mx, s.joints[::2]).set('qpos', [1, 0, 0, 0, 8])
    np.testing.assert_array_equal(dx6.bind(mx, s.joints).qpos, qpos_desired)
    np.testing.assert_array_almost_equal(dx.bind(mx, s.joints).qpos, d.qpos)
    dx6a = dx.bind(mx, s.joints[0]).set('qpos', qpos_desired[:4])
    np.testing.assert_array_equal(
        dx6a.bind(mx, s.joints[0]).qpos, qpos_desired[:4]
    )
    dx7 = dx.bind(mx, s.joints[::2]).set('qvel', [2.0, -1.2, 0.5, 0.3])
    np.testing.assert_array_almost_equal(
        dx7.bind(mx, s.joints).qvel, [2.0, -1.2, 0.5, 0.0, 0.3], decimal=6
    )
    dx8 = dx.bind(mx, s.joints[::2]).set('qacc', [3.0, -2.1, 0.6, 0.4])
    np.testing.assert_array_almost_equal(
        dx8.bind(mx, s.joints).qacc, [3.0, -2.1, 0.6, 0.0, 0.4], decimal=6
    )
    # generalized forces are addressed by dof, like qvel and qacc
    dx8a = dx.bind(mx, s.joints[::2]).set('qfrc_applied', [4.0, -3.1, 0.7, 0.5])
    np.testing.assert_array_almost_equal(
        dx8a.qfrc_applied, [4.0, -3.1, 0.7, 0.0, 0.5], decimal=6
    )
    dx8b = dx.bind(mx, s.joints[0]).set('qfrc_applied', [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(dx8b.qfrc_applied, [1, 2, 3, 0, 0])
    dx8c = dx.bind(mx, s.joints[2]).set('qfrc_applied', 6.0)
    np.testing.assert_array_equal(dx8c.qfrc_applied, [0, 0, 0, 0, 6])

    dx9 = dx.bind(mx, s.bodies[1]).set('xfrc_applied', [1, 2, 3, 4, 5, 6])
    np.testing.assert_array_equal(
        dx9.bind(mx, s.bodies[1]).xfrc_applied, [1, 2, 3, 4, 5, 6]
    )
    for body in s.bodies[:1] + s.bodies[2:]:
      np.testing.assert_array_equal(
          dx7.bind(mx, body).xfrc_applied, [0, 0, 0, 0, 0, 0]
      )
    dx10 = dx.bind(mx, s.bodies[0:2]).set(
        'xfrc_applied',
        np.array([np.array([1, 1, 1, 1, 1, 1]), np.array([2, 2, 2, 2, 2, 2])]),
    )
    np.testing.assert_array_equal(
        dx10.bind(mx, s.bodies[0]).xfrc_applied, [1, 1, 1, 1, 1, 1]
    )
    np.testing.assert_array_equal(
        dx10.bind(mx, s.bodies[1]).xfrc_applied, [2, 2, 2, 2, 2, 2]
    )
    dx11 = dx.bind(mx, s.bodies[-1]).set(
        'mocap_pos',
        [1, 2, 3],
    )
    np.testing.assert_array_equal(
        dx11.bind(mx, s.bodies[-2]).mocap_pos, [100, 110, 120]
    )
    np.testing.assert_array_equal(
        dx11.bind(mx, s.bodies[-1]).mocap_pos, [1, 2, 3]
    )

    # test attribute and type mismatches
    with self.assertRaisesRegex(
        AttributeError, 'ctrl is not available for this type'
    ):
      print(dx.bind(mx, s.geoms).ctrl)
    with self.assertRaises(KeyError):
      print(dx.bind(mx, s.actuators).actuator_ctrl)
    with self.assertRaisesRegex(
        AttributeError,
        "'Data' object has no attribute 'actuator_actuator_ctrl'",
    ):
      print(dx.bind(mx, s.actuators).set('actuator_ctrl', [1, 2, 3]))
    with self.assertRaisesRegex(
        AttributeError, 'qpos, qvel, qacc, qfrc are not available for this type'
    ):
      print(dx.bind(mx, s.geoms).qpos)

    # test that modified names do not raise an error
    s.actuators[0].name = 'modified_actuator_name'
    np.testing.assert_array_equal(dx.bind(mx, s.actuators).ctrl, d.ctrl)
    s.geoms[0].name = 'modified_geom_name'
    np.testing.assert_array_equal(mx.bind(s.geoms[0]).pos, m.geom_pos[0, :])

    # test batched data
    batch_size = 16
    ds = [d for _ in range(batch_size)]
    vdx = jax.vmap(lambda xpos: dx.replace(xpos=xpos))(
        jp.array([d.xpos for d in ds], device=jax.devices('cpu')[0]))
    for i in range(m.nbody):
      np.testing.assert_array_equal(
          vdx.bind(mx, s.bodies[i]).xpos, [d.xpos[i, :]] * batch_size
      )

    # test that adding a body requires recompilation
    s.worldbody.add_body()
    with self.assertRaises(ValueError) as e:
      mx.bind(s.bodies)
    self.assertEqual(
        str(e.exception),
        'mjSpec signature does not match mjx.Model signature:'
        ' 0 != 2785811613804955188',
    )

    # what happens when we bind to an actuator that was removed?
    bygone_actuators = []
    for act in s.actuators:
      bygone_actuators.append(act)
      s.delete(act)
    m = s.compile()
    d = mujoco.MjData(m)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = mjx.step(mx, dx)
    with self.assertRaisesRegex(KeyError, 'invalid id: -1'):
      dx.bind(mx, bygone_actuators)

  _CONTACTS = """
    <mujoco>
      <worldbody>
        <body pos="0 0 0.55" euler="1 0 0">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule" condim="6"/>
        </body>
        <body pos="0 0 0.5" euler="0 1 0">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule" condim="3"/>
        </body>
        <body pos="0 0 0.445" euler="0 90 0">
          <joint axis="1 0 0" type="free"/>
          <geom fromto="-0.4 0 0 0.4 0 0" size="0.05" type="capsule" condim="1"/>
        </body>
      </worldbody>
    </mujoco>
  """

  def test_contact_force(self):
    m = mujoco.MjModel.from_xml_string(self._CONTACTS)
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d)
    assert (
        np.unique(d.contact.geom).shape[0] == 3
    ), 'This test assumes all capsule are in contact.'
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    mujoco.mj_step(m, d)
    dx = mjx.step(mx, dx)

    # map MJX contacts to MJ ones
    def _find(g):
      val = (g == dx._impl.contact.geom).sum(axis=1)
      return np.where(val == 2)[0][0]

    contact_id_map = {i: _find(d.contact.geom[i]) for i in range(d.ncon)}

    for i in range(d.ncon):
      result = np.zeros(6, dtype=float)
      mujoco.mj_contactForce(m, d, i, result)

      j = contact_id_map[i]
      force = jax.jit(support.contact_force, static_argnums=(2,))(mx, dx, j)
      np.testing.assert_allclose(result, force, rtol=1e-5, atol=2)

      # check for zeros after first condim elements
      condim = dx._impl.contact.dim[j]
      if condim < 6:
        np.testing.assert_allclose(force[condim:], 0, rtol=1e-5, atol=1e-5)

      # test world conversion
      force = jax.jit(
          support.contact_force,
          static_argnums=(
              2,
              3,
          ),
      )(mx, dx, j, True)
      # back to contact frame
      force = force.at[:3].set(dx._impl.contact.frame[j] @ force[:3])
      force = force.at[3:].set(dx._impl.contact.frame[j] @ force[3:])
      np.testing.assert_allclose(result, force, rtol=1e-5, atol=2)

  def test_wrap_inside(self):
    maxiter = 5
    tolerance = 1.0e-4
    z_init = 1.0 - 1.0e-5

    # len0 <= radius
    np.testing.assert_equal(
        support.wrap_inside(
            jp.array([1.0, 0, 0, 0]),
            jp.array([1.0]),
            maxiter,
            tolerance,
            z_init,
        )[0],
        jp.array([-1]),
    )

    # len1 <= radius
    np.testing.assert_equal(
        support.wrap_inside(
            jp.array([0, 0, 1.0, 0]),
            jp.array([1.0]),
            maxiter,
            tolerance,
            z_init,
        )[0],
        jp.array([-1]),
    )

    # radius < mjMINVAL
    np.testing.assert_equal(
        support.wrap_inside(
            jp.array([1, 0, 0, 1]), jp.array([0.1 * mujoco.mjMINVAL]), maxiter,
            tolerance,
            z_init,
        )[0],
        jp.array([-1]),
    )

    # len0 < mjMINVAL and radius < mjMINVAL
    np.testing.assert_equal(
        support.wrap_inside(
            jp.array([0.1 * mujoco.mjMINVAL, 0, 0, 0]),
            jp.array([0.1 * mujoco.mjMINVAL]),
            maxiter,
            tolerance,
            z_init,
        )[0],
        jp.array([-1]),
    )

    # len1 < mjMINVAL and radius < mjMINVAL
    np.testing.assert_equal(
        support.wrap_inside(
            jp.array([0, 0, 0.1 * mujoco.mjMINVAL, 0]),
            jp.array([0.1 * mujoco.mjMINVAL]),
            maxiter,
            tolerance,
            z_init,
        )[0],
        jp.array([-1]),
    )

    # wrap: p0 = [1, 0], p1 = [0, 1]
    status, pnt = support.wrap_inside(
        jp.array([1, 0, 0, 1]), jp.array([0.5]), maxiter, tolerance, z_init
    )
    np.testing.assert_allclose(
        pnt,
        jp.array([0.353553, 0.353553, 0.353553, 0.353553]),
        atol=1e-3,
        rtol=1e-3,
    )
    np.testing.assert_equal(status, jp.array([0]))

    # no wrap, point on circle: p0 = [1, 0], p1 = [0, 0.5]
    status, pnt = support.wrap_inside(
        jp.array([1, 0, 0, 0.5]), jp.array([0.5]), maxiter, tolerance, z_init
    )
    np.testing.assert_allclose(
        pnt,
        jp.zeros(4),
        atol=1e-3,
        rtol=1e-3,
    )
    np.testing.assert_equal(status, jp.array([-1]))

    # no wrap, segment-circle intersection: p0 = [0.75, 0], p1 = [0, 0.51]
    status, pnt = support.wrap_inside(
        jp.array([0.75, 0, 0, 0.51]),
        jp.array([0.5]),
        maxiter,
        tolerance,
        z_init,
    )
    np.testing.assert_allclose(
        pnt,
        jp.zeros(4),
        atol=1e-3,
        rtol=1e-3,
    )
    np.testing.assert_equal(status, jp.array([-1]))

    # wrap: p0 = [-0.5, 1], p1 = [0.5, 1]
    status, pnt = support.wrap_inside(
        jp.array([-0.5, 1, 0.5, 1]),
        jp.array([0.5]),
        maxiter,
        tolerance,
        z_init,
    )
    np.testing.assert_allclose(
        pnt,
        jp.array([0, 0.5, 0, 0.5]),
        atol=1e-3,
        rtol=1e-3,
    )
    np.testing.assert_equal(status, jp.array([0]))

    # TODO(taylorhowell): improve wrap_inside testing with additional test cases

  def test_muscle_gain_length(self):
    lmin = 0.5
    lmax = 1.5
    np.testing.assert_allclose(
        support.muscle_gain_length(0, lmin, lmax),
        jp.zeros(1),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(0.5, lmin, lmax),
        jp.zeros(1),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(0.6, lmin, lmax),
        jp.array([0.08]),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(0.75, lmin, lmax),
        jp.array([0.5]),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(1.0, lmin, lmax),
        jp.ones(1),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(1.25, lmin, lmax),
        jp.array([0.5]),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(1.5, lmin, lmax),
        jp.zeros(1),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        support.muscle_gain_length(2.0, lmin, lmax),
        jp.zeros(1),
        rtol=1e-5,
        atol=1e-5,
    )

  def test_muscle_gain(self):
    length = jp.array([1.0])
    lengthrange = jp.array([0.0, 1.0])
    acc0 = jp.array([1.0])
    prm = jp.array([0.0, 1.0, 1.0, 200.0, 0.5, 3.0, 1.0, 0.0, 2.0, 0.0])

    # V <= -1
    vel = jp.array([-1.5])
    np.testing.assert_allclose(
        support.muscle_gain(length, vel, lengthrange, acc0, prm),
        jp.array([-0.0]),
        rtol=1e-5,
        atol=1e-5,
    )

    # V <= 0
    vel = jp.array([-0.5])
    np.testing.assert_allclose(
        support.muscle_gain(length, vel, lengthrange, acc0, prm),
        jp.array([-0.25]),
        rtol=1e-5,
        atol=1e-5,
    )

    # V <= y
    vel = jp.array([0.5])
    np.testing.assert_allclose(
        support.muscle_gain(length, vel, lengthrange, acc0, prm),
        jp.array([-1.75]),
        rtol=1e-5,
        atol=1e-5,
    )

    # V > y
    vel = jp.array([1.5])
    np.testing.assert_allclose(
        support.muscle_gain(length, vel, lengthrange, acc0, prm),
        jp.array([-2.0]),
        rtol=1e-5,
        atol=1e-5,
    )

    # force < 0
    prm = prm.at[2].set(-1.0)
    np.testing.assert_allclose(
        support.muscle_gain(length, vel, lengthrange, acc0, prm),
        jp.array([-400.0]),
        rtol=1e-5,
        atol=1e-5,
    )

  def test_muscle_bias(self):
    lengthrange = jp.array([0.0, 1.0])
    acc0 = jp.array([1.0])
    prm = jp.array([0.0, 1.0, 1.0, 200.0, 0.5, 3.0, 1.5, 1.3, 1.2, 0.0])

    # L <= 1
    length = jp.array([0.5])
    np.testing.assert_allclose(
        support.muscle_bias(length, lengthrange, acc0, prm),
        jp.array([0.0]),
        rtol=1e-5,
        atol=1e-5,
    )

    # L <= b
    length = jp.array([1.5])
    np.testing.assert_allclose(
        support.muscle_bias(length, lengthrange, acc0, prm),
        jp.array([-0.1625]),
        rtol=1e-5,
        atol=1e-5,
    )

    # L > b
    length = jp.array([2.5])
    np.testing.assert_allclose(
        support.muscle_bias(length, lengthrange, acc0, prm),
        jp.array([-1.3]),
        rtol=1e-5,
        atol=1e-5,
    )

    # force < 0
    prm = prm.at[2].set(-1.0)
    np.testing.assert_allclose(
        support.muscle_bias(length, lengthrange, acc0, prm),
        jp.array([-260.0]),
        rtol=1e-5,
        atol=1e-5,
    )

  def test_smooth_muscle_dynamics(self):
    # compute time constant as in Millard et al. (2013)
    # https://doi.org/10.1115/1.4023390
    def _muscle_dynamics_millard(ctrl, act, prm):
      ctrlclamp = jp.clip(ctrl, 0, 1)
      actclamp = jp.clip(act, 0, 1)

      tau0 = prm[0] * (0.5 + 1.5 * actclamp)
      tau1 = prm[1] / (0.5 + 1.5 * actclamp)
      tau = jp.where(ctrlclamp > act, tau0, tau1)

      return (ctrlclamp - act) / jp.maximum(mujoco.mjMINVAL, tau)

    prm = jp.array([0.01, 0.04, 0.0])

    # exact equality if tau_smooth = 0
    grad_millard = jax.jit(jax.grad(_muscle_dynamics_millard, argnums=(0, 1)))
    grad_muscle = jax.jit(jax.grad(support.muscle_dynamics, argnums=(0, 1)))
    for ctrl in [-0.1, 0.0, 0.4, 0.5, 1.0, 1.0]:
      for act in [-0.1, 0.0, 0.4, 0.5, 1.0, 1.1]:
        actdot_old = _muscle_dynamics_millard(ctrl, act, prm)
        actdot_new = support.muscle_dynamics(ctrl, act, prm)
        np.testing.assert_allclose(actdot_old, actdot_new, rtol=1e-5, atol=1e-5)
        grad_old = grad_millard(jp.float32(ctrl), jp.float32(act), prm)
        grad_new = grad_muscle(jp.float32(ctrl), jp.float32(act), prm)
        np.testing.assert_allclose(grad_old, grad_new, rtol=1e-5, atol=1e-5)

    # positive tau_smooth
    tau_smooth = 0.2
    prm = prm.at[2].set(tau_smooth)
    act = 0.5
    eps = 1.0e-6

    ctrl = 0.4 - eps  # smaller than act by just over 0.5 * tau_smooth
    np.testing.assert_allclose(
        _muscle_dynamics_millard(ctrl, act, prm),
        support.muscle_dynamics(ctrl, act, prm),
        rtol=1e-5,
        atol=1e-5,
    )

    ctrl = 0.6 + eps  # larger than act by just over 0.5 * tau_smooth
    np.testing.assert_allclose(
        _muscle_dynamics_millard(ctrl, act, prm),
        support.muscle_dynamics(ctrl, act, prm),
        rtol=1e-5,
        atol=1e-5,
    )

    # right in the middle should give average of time constants
    tau_act = 0.2
    tau_deact = 0.3
    for dctrl in [0.0, 0.1, 0.2, 1.0, 1.1]:
      lower = support.muscle_dynamics_timescale(
          -dctrl, tau_act, tau_deact, tau_smooth
      )
      upper = support.muscle_dynamics_timescale(
          dctrl, tau_act, tau_deact, tau_smooth
      )
      np.testing.assert_allclose(
          0.5 * (upper + lower),
          0.5 * (tau_act + tau_deact),
          rtol=1e-5,
          atol=1e-5,
      )

  def test_wrap_chain_degenerate_grad(self):
    """Tests finite gradients of _sweep and _chain_tangent at zero inputs."""
    # _sweep with a point coinciding with the center (arctan2(0, 0))
    c = jp.array([0.3, -0.2])
    other = jp.array([1.1, 0.5])
    for a, b in ((c, other), (other, c), (c, c)):
      val = support._sweep(c, a, b)
      self.assertEqual(float(val), 0.0)
      for g in jax.grad(support._sweep, argnums=(0, 1, 2))(c, a, b):
        self.assertTrue(np.all(np.isfinite(g)))

    # _chain_tangent with concentric circles (dif == [0, 0]): pinched opposite
    # sides, same side with unequal radii, and same side with equal radii
    def _tan_loss(ci, ri, cj, rj, oi, oj):
      ti, tj, u = support._chain_tangent(ci, ri, oi, cj, rj, oj)
      return jp.sum(ti) + jp.sum(tj) + jp.sum(u)

    for ri, rj, oi, oj in (
        (0.2, 0.3, 1.0, -1.0),
        (0.2, 0.3, 1.0, 1.0),
        (0.2, 0.2, 1.0, 1.0),
    ):
      grads = jax.grad(_tan_loss, argnums=(0, 1, 2, 3))(
          c,
          jp.array(ri),
          c,
          jp.array(rj),
          jp.array(oi),
          jp.array(oj),
      )
      for g in grads:
        self.assertTrue(np.all(np.isfinite(g)))

    # end-to-end wrap_chain with concentric pinched circles and endpoint at
    # a circle center
    def _chain_len(end, center, radius, side):
      return support.wrap_chain(end, center, radius, side)[0]

    end = jp.array([0.0, 0.0, 1.0, 0.0])
    center = jp.array([[0.0, 0.0], [0.0, 0.0]])
    radius = jp.array([0.2, 0.3])
    side = jp.array([[0.0, 1.0], [0.0, -1.0]])
    for g in jax.grad(_chain_len, argnums=(0, 1, 2, 3))(
        end, center, radius, side
    ):
      self.assertTrue(np.all(np.isfinite(g)))

  def test_wrap_spool_degenerate_grad(self):
    """Tests finite gradients of spool wrap helpers at degenerate inputs."""
    # _winding_angle with a zero vector (arctan2(0, 0))
    z = jp.zeros(2)
    v = jp.array([0.04, 0.0])
    for p, q in ((z, v), (v, z), (z, z)):
      self.assertEqual(float(support._winding_angle(p, q)), 0.0)
      for g in jax.grad(support._winding_angle, argnums=(0, 1))(p, q):
        self.assertTrue(np.all(np.isfinite(g)))

    # wrap_spool_circle with fairlead or anchor on axis, and rad == 0
    def _wsc_loss(d, wind, rad):
      wlen, pnt = support.wrap_spool_circle(d, wind, rad)
      return wlen + jp.sum(pnt)

    for d, rad in (
        (jp.array([0.04, 0.0, 0.0, 0.0]), jp.array(0.04)),
        (jp.array([0.0, 0.0, 0.2, 0.0]), jp.array(0.04)),
        (jp.array([0.04, 0.0, 0.0, 0.0]), jp.array(0.0)),
        (jp.array([0.0, 0.0, 0.2, 0.0]), jp.array(0.0)),
    ):
      for g in jax.grad(_wsc_loss, argnums=(0, 1, 2))(d, jp.array(6.0), rad):
        self.assertTrue(np.all(np.isfinite(g)))

    # wrap_spool with fairlead on cylinder axis, positive and zero radius
    def _ws_loss(x0, x1, xpos, xmat, size, wind):
      wlen, p0, p1 = support.wrap_spool(x0, x1, xpos, xmat, size, wind)
      return wlen + jp.sum(p0) + jp.sum(p1)

    xpos = jp.array([0.1, -0.2, 0.3])
    xmat = jp.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    x0 = xpos + xmat @ jp.array([0.04, 0.0, 0.0])
    x1 = xpos + xmat @ jp.array([0.0, 0.0, 0.5])
    for size in (jp.array(0.04), jp.array(0.0)):
      for g in jax.grad(_ws_loss, argnums=(0, 1, 2, 3, 4, 5))(
          x0, x1, xpos, xmat, size, jp.array(6.0)
      ):
        self.assertTrue(np.all(np.isfinite(g)))

  def test_wrap_circle_grad_at_zero_and_pi(self):
    """Tests finite forward/reverse AD of _length_circle at theta=0 and pi."""
    rad = jp.array(0.2)
    # Direct _length_circle across quadrants, 0, pi, and zero vectors
    for ind_val in (0, 1):
      ind = jp.array(ind_val)
      for dth in (0.0, 0.5, np.pi / 2, np.pi, 3 * np.pi / 2, 5.5):
        p0 = jp.array([0.2, 0.0])
        sgn = -1.0 if ind_val == 0 else 1.0
        ang = sgn * dth
        p1 = jp.array([0.2 * np.cos(ang), 0.2 * np.sin(ang)])
        val = support._length_circle(p0, p1, ind, rad)
        np.testing.assert_allclose(float(val), 0.2 * dth, atol=1e-5)
        g_rev = jax.grad(support._length_circle, argnums=(0, 1, 3))(
            p0, p1, ind, rad
        )
        g_fwd = jax.jacfwd(support._length_circle, argnums=(0, 1, 3))(
            p0, p1, ind, rad
        )
        for gr, gf in zip(g_rev, g_fwd):
          self.assertTrue(np.all(np.isfinite(gr)), (ind_val, dth, gr))
          self.assertTrue(np.all(np.isfinite(gf)), (ind_val, dth, gf))
          np.testing.assert_allclose(gr, gf, atol=1e-5, rtol=1e-5)
      # reflex flip guard (-1e-6) avoids a 2*pi jump on float32 rounding noise
      sgn = -1.0 if ind_val == 0 else 1.0
      for dth, exp_ang in (
          (-5e-7, 5e-7),
          (-2e-6, 2 * np.pi - 2e-6),
      ):
        p0 = jp.array([0.2, 0.0])
        ang = sgn * dth
        p1 = jp.array([0.2 * np.cos(ang), 0.2 * np.sin(ang)])
        val = support._length_circle(p0, p1, ind, rad)
        np.testing.assert_allclose(float(val), 0.2 * exp_ang, atol=1e-6)
        for gr in jax.grad(support._length_circle, argnums=(0, 1, 3))(
            p0, p1, ind, rad
        ):
          self.assertTrue(np.all(np.isfinite(gr)), (ind_val, dth, gr))
        for gf in jax.jacfwd(support._length_circle, argnums=(0, 1, 3))(
            p0, p1, ind, rad
        ):
          self.assertTrue(np.all(np.isfinite(gf)), (ind_val, dth, gf))
      z = jp.zeros(2)
      for gr in jax.grad(support._length_circle, argnums=(0, 1, 3))(
          z, jp.array([0.2, 0.0]), ind, rad
      ):
        self.assertTrue(np.all(np.isfinite(gr)))

    # wrap_circle at exact theta=0 and theta=pi, with and without sidesite
    def _wc_len(d, sd, use_side, r):
      return support.wrap_circle(d, sd, use_side, r)[0]

    sd = jp.array([0.0, 0.5])
    cases = (
        jp.array([-1.0, 0.2, 1.0, 0.2]),    # tangent touchdown (theta=0)
        jp.array([-0.2, -1.0, 0.2, -1.0]),  # 180-deg wrap (theta=pi)
    )
    for d_vec in cases:
      for use_side in (jp.bool_(False), jp.bool_(True)):
        g_rev = jax.grad(_wc_len, argnums=(0, 1, 3))(d_vec, sd, use_side, rad)
        g_fwd = jax.jacfwd(_wc_len, argnums=(0, 1, 3))(d_vec, sd, use_side, rad)
        for gr, gf in zip(g_rev, g_fwd):
          self.assertTrue(np.all(np.isfinite(gr)), (d_vec, use_side, gr))
          self.assertTrue(np.all(np.isfinite(gf)), (d_vec, use_side, gf))

    # End-to-end tendon length grad on cylinder and sphere at theta=0 and pi
    for gtype in ('cylinder', 'sphere'):
      size = '0.2 0.1' if gtype == 'cylinder' else '0.2'
      rot = 'euler="90 0 0"' if gtype == 'cylinder' else ''
      for side_attr in ('', 'sidesite="ss"'):
        for pos0, pos1 in (
            ('-1 0 0.2', '1 0 0.2'),    # theta=0 touchdown
            ('-0.2 0 -1', '0.2 0 -1'),  # theta=pi 180-deg wrap
        ):
          m = mujoco.MjModel.from_xml_string(f"""
            <mujoco>
              <worldbody>
                <geom name="g" type="{gtype}" size="{size}" {rot}/>
                <site name="ss" pos="0 0 0.5"/>
                <body pos="{pos0}">
                  <joint type="slide" axis="0 0 1"/>
                  <geom size="0.02" contype="0" conaffinity="0"/>
                  <site name="s0"/>
                </body>
                <body pos="{pos1}">
                  <joint type="slide" axis="0 0 1"/>
                  <geom size="0.02" contype="0" conaffinity="0"/>
                  <site name="s1"/>
                </body>
              </worldbody>
              <tendon>
                <spatial>
                  <site site="s0"/>
                  <geom geom="g" {side_attr}/>
                  <site site="s1"/>
                </spatial>
              </tendon>
            </mujoco>
          """)
          mx = mjx.put_model(m)
          dx0 = mjx.make_data(mx)
          tlen = lambda q, m_=mx, d_=dx0: mjx.fwd_position(
              m_, d_.replace(qpos=q)
          ).ten_length[0]
          gr = jax.jit(jax.grad(tlen))(jp.zeros(2))
          gf = jax.jit(jax.jacfwd(tlen))(jp.zeros(2))
          self.assertTrue(np.all(np.isfinite(gr)), (gtype, side_attr, pos0, gr))
          self.assertTrue(np.all(np.isfinite(gf)), (gtype, side_attr, pos0, gf))

  def test_wrap_inside_grad_degenerate(self):
    """Tests finite forward/reverse AD of wrap_inside at 0/180 deg and enter."""
    def _wi_loss(end, r):
      status, pnt = support.wrap_inside(end, r, 5, 1e-6, 1.0 - 1e-5)
      return jp.sum(pnt) + 0.0 * jp.sum(status)

    rad = jp.array(0.05)
    cases = (
        ('86deg', jp.array([-0.2, 0.0, 0.02, -0.2])),
        ('0deg_straight', jp.array([-0.2, 0.0, 0.2, 0.0])),
        ('enter', jp.array([-0.04, 0.0, 0.02, -0.2])),
        ('180deg_hairpin', jp.array([-0.2, 0.0, -0.2, 0.0])),
        ('zero_end', jp.array([0.0, 0.0, 0.0, 0.0])),
    )
    for name, end in cases:
      for r_val in (rad, jp.array(0.0)):
        if name != '86deg' and float(r_val) == 0.0 and name != 'zero_end':
          continue
        g_rev = jax.grad(_wi_loss, argnums=(0, 1))(end, r_val)
        g_fwd = jax.jacfwd(_wi_loss, argnums=(0, 1))(end, r_val)
        for gr, gf in zip(g_rev, g_fwd):
          self.assertTrue(np.all(np.isfinite(gr)), (name, float(r_val), gr))
          self.assertTrue(np.all(np.isfinite(gf)), (name, float(r_val), gf))

    # Active 86deg control matches forward and reverse derivatives
    gr86 = jax.grad(_wi_loss)(cases[0][1], rad)
    gf86 = jax.jacfwd(_wi_loss)(cases[0][1], rad)
    np.testing.assert_allclose(gr86, gf86, atol=1e-4, rtol=1e-4)

    # Active asymmetric input: validate Newton branch against central FD
    asym = jp.array([-0.2, 0.0, 0.02, -0.4])
    gr_a = np.asarray(jax.grad(_wi_loss)(asym, rad))
    gf_a = np.asarray(jax.jacfwd(_wi_loss)(asym, rad))
    np.testing.assert_allclose(gr_a, gf_a, atol=1e-4, rtol=1e-4)
    eps_fd = 1e-4
    fd_a = np.zeros(4)
    for i in range(4):
      e = np.zeros(4, dtype=np.float32)
      e[i] = eps_fd
      fd_a[i] = (
          float(_wi_loss(asym + e, rad)) - float(_wi_loss(asym - e, rad))
      ) / (2.0 * eps_fd)
    np.testing.assert_allclose(gr_a, fd_a, atol=5e-3, rtol=5e-3)
    # Confirm Newton solution differs from fallback midpoint average
    _, pnt_a = support.wrap_inside(asym, rad, 5, 1e-6, 1.0 - 1e-5)
    mid = 0.5 * jp.array([asym[0] + asym[2], asym[1] + asym[3]])
    pnt_avg = 0.05 * mid / jp.linalg.norm(mid)
    self.assertGreater(float(jp.linalg.norm(pnt_a[:2] - pnt_avg)), 1e-3)

    # End-to-end sphere & cylinder wrap_inside tendon length gradients
    for gtype in ('sphere', 'cylinder'):
      gattr = (
          'type="sphere" size="0.05"'
          if gtype == 'sphere'
          else 'type="cylinder" size="0.05 0.05" zaxis="0 1 0"'
      )
      m = mujoco.MjModel.from_xml_string(f"""
        <mujoco>
          <worldbody>
            <body pos="0 0 0">
              <joint type="slide" axis="1 0 0"/>
              <geom size="0.01" mass="1"/>
              <site name="s0"/>
            </body>
            <geom name="g" {gattr}/>
            <site name="ss" pos="0 0 0.01"/>
            <body pos="0 0 0">
              <joint type="slide" axis="1 0 0"/>
              <joint type="slide" axis="0 0 1"/>
              <geom size="0.01" mass="2"/>
              <site name="s1"/>
            </body>
          </worldbody>
          <tendon>
            <spatial>
              <site site="s0"/>
              <geom geom="g" sidesite="ss"/>
              <site site="s1"/>
            </spatial>
          </tendon>
        </mujoco>
      """)
      mx = mjx.put_model(m)
      dx0 = mjx.make_data(mx)
      tlen = lambda q, m_=mx, d_=dx0: mjx.fwd_position(
          m_, d_.replace(qpos=q)
      ).ten_length[0]
      grad_fn = jax.jit(jax.grad(tlen))
      jac_fn = jax.jit(jax.jacfwd(tlen))
      for tag, q in (
          ('86deg', jp.array([-0.2, 0.02, -0.2])),
          ('0deg', jp.array([-0.2, 0.2, 0.0])),
          ('enter', jp.array([-0.04, 0.02, -0.2])),
          ('180deg', jp.array([-0.2, -0.2, 0.0])),
          ('on_axis', jp.array([0.0, 0.02, -0.2])),
          ('origin', jp.array([0.0, 0.0, 0.0])),
      ):
        gr = grad_fn(q)
        gf = jac_fn(q)
        self.assertTrue(np.all(np.isfinite(gr)), (gtype, tag, gr))
        self.assertTrue(np.all(np.isfinite(gf)), (gtype, tag, gf))


if __name__ == '__main__':
  absltest.main()
