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
"""Tests passive forces."""

from absl.testing import absltest
import jax
import mujoco
from mujoco import mjx
from mujoco.mjx._src import derivative
from mujoco.mjx._src import passive
from mujoco.mjx._src import test_util
import numpy as np

# tolerance for difference between MuJoCo and MJX passive calculations - mostly
# due to float precision
_TOLERANCE = 1e-7


def _assert_eq(a, b, name):
  tol = _TOLERANCE * 10  # avoid test noise
  err_msg = f'mismatch: {name}'
  np.testing.assert_allclose(a, b, err_msg=err_msg, atol=tol, rtol=tol)


def _assert_attr_eq(a, b, attr):
  _assert_eq(getattr(a, attr), getattr(b, attr), attr)


class PassiveTest(absltest.TestCase):

  def test_passive(self):
    m = test_util.load_test_file('pendula.xml')
    d = mujoco.MjData(m)
    # give the system a little kick to ensure we have non-identity rotations
    d.ctrl = np.array(
        [0.1, -0.1, 0.2, 0.3, -0.4, 0.5, -0.6, 0.1, -0.2, 0.1, 0.2]
    )
    mujoco.mj_step(m, d, 10)  # let dynamics get state significantly non-zero
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)

    dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qfrc_passive')
    _assert_attr_eq(d, dx, 'qfrc_gravcomp')

    # test with fluid forces
    m.opt.density = 0.01
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qfrc_passive')
    _assert_attr_eq(d, dx, 'qfrc_gravcomp')

    m.opt.viscosity = 0.02
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qfrc_passive')
    _assert_attr_eq(d, dx, 'qfrc_gravcomp')

    m.opt.wind = np.array([0.03, 0.04, 0.05])
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qfrc_passive')
    _assert_attr_eq(d, dx, 'qfrc_gravcomp')

    # test disable passive
    mx = mx.tree_replace(
        {'opt.disableflags': mjx.DisableBit.SPRING | mjx.DisableBit.DAMPER}
    )
    dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
    np.testing.assert_allclose(dx.qfrc_passive, 0)

  def test_actuator_gravcomp(self):
    xml = """
    <mujoco>
      <option gravity="0 0 -10">
        <flag contact="disable"/>
      </option>
      <worldbody>
        <body gravcomp="1">
          <joint name="j0" axis="0 1 0"/>
          <geom size=".05" pos="0.5 0 0" mass="1"/>
        </body>
        <body pos="0 1 0" gravcomp="1">
          <joint name="j1" axis="0 1 0"/>
          <geom size=".05" pos="0.5 0 0" mass="2"/>
        </body>
        <body pos="0 2 0" gravcomp="1">
          <joint name="j2" axis="0 1 0" damping="0.5"/>
          <geom size=".05" pos="0.4 0 0" mass="1.5"/>
        </body>
        <body pos="0 3 0" gravcomp="1">
          <joint name="j3" type="slide" axis="0 0 1"/>
          <geom size=".05" mass="1.2"/>
        </body>
      </worldbody>
      <actuator>
        <motor joint="j0"/>
        <motor joint="j1" gear="2" group="1" gravcomp="true"/>
        <motor joint="j2"/>
        <motor jointinparent="j2" gear="-2" group="1" gravcomp="true"/>
        <motor joint="j3" gear="0.5" gravcomp="true"/>
      </actuator>
    </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qpos[:] = [0.1, 0.2, -0.3, 0.0]
    d.qvel[:] = [0.0, 0.0, 0.4, 0.0]

    for disableflags, disableactuator in (
        (0, 0),
        (int(mujoco.mjtDisableBit.mjDSBL_ACTUATION), 0),
        (0, 1 << 1),
        (int(mujoco.mjtDisableBit.mjDSBL_GRAVITY), 0),
    ):
      m.opt.disableflags = (
          int(mujoco.mjtDisableBit.mjDSBL_CONTACT) | disableflags
      )
      m.opt.disableactuator = disableactuator
      mujoco.mj_forward(m, d)
      mx = mjx.put_model(m)
      dx = jax.jit(mjx.passive)(mx, mjx.put_data(m, d))
      _assert_attr_eq(d, dx, 'qfrc_gravcomp')
      _assert_attr_eq(d, dx, 'qfrc_passive')
      self.assertEqual(float(dx.qfrc_passive[1]), 0.0)
      self.assertEqual(float(dx.qfrc_passive[3]), 0.0)

  _CABLE_XML = """
    <mujoco>
      <option gravity="0 0 0" integrator="implicitfast"/>
      <worldbody>
        <site name="a0"/>
        <site name="a1" pos="0 1 0"/>
        <body pos="1 0 0">
          <joint name="j0" type="slide" axis="1 0 0"/>
          <geom size=".05"/>
          <site name="s0"/>
        </body>
        <body pos="1 1 0">
          <joint name="j1" type="slide" axis="1 0 0"/>
          <geom size=".05"/>
          <site name="s1"/>
        </body>
      </worldbody>
      <tendon>
        <spatial stiffness="100" damping="20" springlength="0 .9">
          <site site="a0"/>
          <site site="s0"/>
        </spatial>
        <spatial stiffness="50" damping="3" springlength="0 .9">
          <site site="a1"/>
          <site site="s1"/>
        </spatial>
        <spatial stiffness="100" damping="20" springlength="0 0">
          <site site="a1"/>
          <site site="s1"/>
        </spatial>
        <fixed stiffness="100" damping="20" springlength="0 .9">
          <joint joint="j1" coef="1"/>
        </fixed>
      </tendon>
    </mujoco>
  """

  def test_cable(self):
    """Pull-only spring-damper of spatial tendons with springlength 0 L."""
    m = mujoco.MjModel.from_xml_string(self._CABLE_XML)
    d = mujoco.MjData(m)
    states = (
        ([0.02, 0.05], [-1.0, 2.0]),  # taut: shortening, lengthening
        ([-0.2, -0.05], [3.0, -3.0]),  # slack, moving
        ([0.02, 0.05], [1e6, -1e6]),  # saturated
        ([0.02, 0.05], [0.0, 0.0]),  # D = 0
    )
    mx = mjx.put_model(m)
    passive_fn = jax.jit(mjx.passive)
    deriv_fn = jax.jit(derivative.deriv_smooth_vel)
    batch_d = []
    expected_passive = []
    expected_qvel = []
    for qpos, qvel in states:
      d.qpos[:] = qpos
      d.qvel[:] = qvel
      mujoco.mj_forward(m, d)
      dx = mjx.put_data(m, d)
      dx = dx.replace(qfrc_passive=jax.numpy.full_like(dx.qfrc_passive, np.inf))
      batch_d.append(dx)
      expected_passive.append(d.qfrc_passive.copy())
      np.testing.assert_allclose(
          passive_fn(mx, dx).qfrc_passive, d.qfrc_passive, atol=1e-6, rtol=1e-6
      )
      mujoco.mj_step(m, d)
      expected_qvel.append(d.qvel.copy())
      qderiv_c = np.zeros((m.nv, m.nv))
      mujoco.mju_sparse2dense(
          qderiv_c, d.qDeriv, m.D_rownnz, m.D_rowadr, m.D_colind
      )
      np.testing.assert_allclose(
          deriv_fn(mx, dx), qderiv_c, atol=1e-5, rtol=1e-5
      )

    # multi-world vmap parity for passive and implicitfast step
    batch_dx = jax.tree_util.tree_map(
        lambda *xs: jax.numpy.stack(xs), *batch_d
    )
    out_passive = jax.jit(jax.vmap(mjx.passive, in_axes=(None, 0)))(
        mx, batch_dx
    )
    np.testing.assert_allclose(
        out_passive.qfrc_passive, expected_passive, atol=1e-6, rtol=1e-6
    )
    out_step = jax.jit(jax.vmap(mjx.step, in_axes=(None, 0)))(mx, batch_dx)
    np.testing.assert_allclose(
        out_step.qvel, expected_qvel, atol=1e-5, rtol=1e-5
    )

    # disable flags: each flag alone and both together match MuJoCo C
    for flags in (
        mjx.DisableBit.SPRING,
        mjx.DisableBit.DAMPER,
        mjx.DisableBit.SPRING | mjx.DisableBit.DAMPER,
    ):
      m.opt.disableflags = flags
      mx_flag = mjx.put_model(m)
      d.qpos[:] = [0.02, 0.05]
      d.qvel[:] = [-1.0, 2.0]
      mujoco.mj_forward(m, d)
      dx_in = mjx.put_data(m, d)
      dx_in = dx_in.replace(
          qfrc_passive=jax.numpy.full_like(dx_in.qfrc_passive, np.inf)
      )
      dx = passive_fn(mx_flag, dx_in)
      np.testing.assert_allclose(
          dx.qfrc_passive, d.qfrc_passive, atol=1e-6, rtol=1e-6
      )
      mujoco.mj_step(m, d)
      qderiv_c = np.zeros((m.nv, m.nv))
      mujoco.mju_sparse2dense(
          qderiv_c, d.qDeriv, m.D_rownnz, m.D_rowadr, m.D_colind
      )
      np.testing.assert_allclose(
          deriv_fn(mx_flag, dx_in), qderiv_c, atol=1e-5, rtol=1e-5
      )
    m.opt.disableflags = 0

    # deep unloading through mjx.passive stays accurate without cancellation
    m.tendon_stiffness[0] = 1.0
    m.tendon_lengthspring[0, 1] = 0.5
    mx_unload = mjx.put_model(m)
    d.qpos[:] = [0.5, -0.05]  # cable 0: length = 1.5, x = 1, S = 1 (exact f32)
    d.qvel[:] = [-175.0, 0.0]  # cable 0: D = -3500, z = -3500
    mujoco.mj_forward(m, d)
    dx_unload = mjx.put_data(m, d)
    dx_unload = dx_unload.replace(
        qfrc_passive=jax.numpy.full_like(dx_unload.qfrc_passive, np.inf)
    )
    dx = passive_fn(mx_unload, dx_unload)
    ref_t = 1.0 / (1.0 + 3500.0**2 + 3500.0 * np.sqrt(1.0 + 3500.0**2))
    np.testing.assert_allclose(-dx.qfrc_passive[0], ref_t, rtol=1e-5)

  def test_cable_grad(self):
    """Cable tension and its gradients are finite everywhere."""
    fn = lambda x, s, dmp: passive.cable_tension(x, s, dmp)[0]
    grad = jax.grad(fn, argnums=(0, 1, 2))
    self.addCleanup(
        jax.config.update, 'jax_enable_x64', jax.config.jax_enable_x64
    )
    for x64, dtype in ((False, np.float32), (True, np.float64)):
      jax.config.update('jax_enable_x64', x64)
      edge = (
          (0.0, 0.0, 0.0),
          (-0.1, -10.0, 3.0),
          (0.1, 0.0, 3.0),
          (0.1, -1.0, 3.0),
          (0.1, 1.0, 0.0),
          (0.1, 1.0, -0.0),
          (0.1, 1e-30, 1e5),
          (0.1, 1.0, 1e25),
          (0.1, 1.0, -1e25),
          (0.1, 1.0, 4095.9),
          (0.1, 1.0, -4096.1),
      )
      for x, s, dmp in edge:
        args = [jax.numpy.asarray(v, dtype=dtype) for v in (x, s, dmp)]
        t = fn(*args)
        g = grad(*args)
        self.assertEqual(t.dtype, dtype)
        self.assertTrue(np.isfinite(t), (dtype, x, s, dmp))
        self.assertTrue(np.all(np.isfinite(g)), (dtype, x, s, dmp))
        self.assertGreaterEqual(float(t), 0.0)
        self.assertLessEqual(float(t), 3.0 * max(s, 0.0) * (1 + 1e-6))

      # S > FLT_MAX / 2 must not overflow g * S in primal evaluation
      t_huge = fn(dtype(0.1), dtype(1.8e38), dtype(1e37))
      self.assertTrue(np.isfinite(t_huge))
      self.assertGreater(float(t_huge), 1.85e38)

      # no cancellation on the unloading branch
      dmp = jax.numpy.linspace(-4000.0, -50.0, 100, dtype=dtype)
      t = jax.vmap(fn, in_axes=(None, None, 0))(dtype(0.1), dtype(1.0), dmp)
      z = np.asarray(dmp, dtype=np.float64)
      ref = 1 + z / np.sqrt(1 + z * z)
      np.testing.assert_allclose(t, ref, rtol=1e-5)

      # C2 across D = 0
      gd = jax.grad(fn, argnums=2)
      hd = jax.grad(gd, argnums=2)
      x, one, zero = dtype(0.1), dtype(1.0), dtype(0.0)
      self.assertAlmostEqual(float(gd(x, one, zero)), 1.0, places=6)
      self.assertAlmostEqual(float(gd(x, one, -zero)), 1.0, places=6)
      self.assertAlmostEqual(float(hd(x, one, zero)), 0.0, places=6)
      self.assertAlmostEqual(float(hd(x, one, dtype(-1e-6))), 0.0, places=4)

    # gradient matches finite differences in float64
    x, s, dmp = [
        jax.numpy.asarray(v, dtype=np.float64) for v in (0.1, 2.0, 1.5)
    ]
    g = grad(x, s, dmp)
    eps = 1e-6
    for i in range(3):
      p = [x, s, dmp]
      q = [x, s, dmp]
      p[i] = p[i] + eps
      q[i] = q[i] - eps
      fd = (fn(*p) - fn(*q)) / (2 * eps)
      np.testing.assert_allclose(g[i], fd, rtol=1e-6, atol=1e-8)

  def test_cable_jaxpr(self):
    """Models without cables trace no cable code."""
    m = test_util.load_test_file('pendula.xml')
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, mujoco.MjData(m))
    self.assertFalse(mx._impl.tendon_iscable.any())
    self.assertNotIn('rsqrt', str(jax.make_jaxpr(mjx.passive)(mx, dx)))
    self.assertNotIn(
        'rsqrt', str(jax.make_jaxpr(derivative.deriv_smooth_vel)(mx, dx))
    )

    m = mujoco.MjModel.from_xml_string(self._CABLE_XML)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, mujoco.MjData(m))
    np.testing.assert_array_equal(
        mx._impl.tendon_iscable, [True, True, False, False]
    )
    self.assertIn('rsqrt', str(jax.make_jaxpr(mjx.passive)(mx, dx)))
    self.assertIn(
        'rsqrt', str(jax.make_jaxpr(derivative.deriv_smooth_vel)(mx, dx))
    )

  def test_cable_overflow(self):
    """Extreme/overflowing cable spring and damper terms produce no NaNs."""
    self.addCleanup(
        jax.config.update, 'jax_enable_x64', jax.config.jax_enable_x64
    )
    for x64, dtype in ((False, np.float32), (True, np.float64)):
      jax.config.update('jax_enable_x64', x64)
      inf = dtype(np.inf)
      for s, dmp, exp_t, exp_dtdd in (
          (inf, dtype(0.0), inf, dtype(1.0)),
          (inf, dtype(10.0), inf, dtype(1.0)),
          (inf, dtype(-10.0), inf, dtype(1.0)),
          (inf, inf, inf, dtype(0.0)),
          (inf, -inf, dtype(0.0), dtype(0.0)),
          (dtype(1.0), inf, dtype(3.0), dtype(0.0)),
          (dtype(1.0), -inf, dtype(0.0), dtype(0.0)),
      ):
        t, dtdd = passive.cable_tension(dtype(1.0), s, dmp)
        self.assertFalse(np.isnan(t), (dtype, s, dmp))
        self.assertFalse(np.isnan(dtdd), (dtype, s, dmp))
        self.assertEqual(float(t), float(exp_t), (dtype, s, dmp))
        self.assertEqual(float(dtdd), float(exp_dtdd), (dtype, s, dmp))

    m = mujoco.MjModel.from_xml_string(self._CABLE_XML)
    d = mujoco.MjData(m)
    d.qpos[:] = [0.05, 0.05]
    d.qvel[:] = [1.0, -1.0]
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    mx_inf = mx.tree_replace(
        {'tendon_damping': jax.numpy.full_like(mx.tendon_damping, np.inf)}
    )
    frc, dtdv, iscable = passive.cable(mx_inf, dx)
    self.assertFalse(np.any(np.isnan(frc[iscable])))
    self.assertFalse(np.any(np.isnan(dtdv[iscable])))
    np.testing.assert_array_equal(dtdv[iscable], 0.0)

    # undamped cable (or DisableBit.DAMPER) with infinite velocity: T = S,
    # dT/dv = 0, and jax.grad is finite in float32 and float64
    undamped_xml = """
      <mujoco>
        <option gravity="0 0 0" integrator="implicitfast"/>
        <worldbody>
          <site name="a0"/>
          <body pos="1 0 0">
            <joint name="j0" type="slide" axis="1 0 0"/>
            <geom size=".05"/>
            <site name="s0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial stiffness="100" damping="0" springlength="0 .9">
            <site site="a0"/>
            <site site="s0"/>
          </spatial>
        </tendon>
      </mujoco>
    """
    m_u = mujoco.MjModel.from_xml_string(undamped_xml)
    d_u = mujoco.MjData(m_u)
    d_u.qpos[:] = [0.05]
    d_u.qvel[:] = [0.0]
    mujoco.mj_forward(m_u, d_u)
    exp_qfrc = d_u.qfrc_passive.copy()  # -S = -15.0

    for x64, dtype in ((False, np.float32), (True, np.float64)):
      jax.config.update('jax_enable_x64', x64)
      mx_u = mjx.put_model(m_u)
      dx_u = mjx.put_data(m_u, d_u)
      dx_u = dx_u.replace(
          qfrc_passive=jax.numpy.full_like(dx_u.qfrc_passive, np.inf)
      )

      def _passive_sum(ten_len, ten_vel, k, b, m0=mx_u, d0=dx_u):
        m_ = m0.tree_replace({'tendon_stiffness': k, 'tendon_damping': b})
        d_ = d0.tree_replace(
            {'ten_length': ten_len, '_impl.ten_velocity': ten_vel}
        )
        return mjx.passive(m_, d_).qfrc_passive.sum()

      def _deriv_sum(ten_len, ten_vel, k, b, m0=mx_u, d0=dx_u):
        m_ = m0.tree_replace({'tendon_stiffness': k, 'tendon_damping': b})
        d_ = d0.tree_replace(
            {'ten_length': ten_len, '_impl.ten_velocity': ten_vel}
        )
        return derivative.deriv_smooth_vel(m_, d_).sum()

      g_passive = jax.grad(_passive_sum, argnums=(0, 1, 2, 3))
      g_deriv = jax.grad(_deriv_sum, argnums=(0, 1, 2, 3))

      for v_inf in (np.inf, -np.inf):
        tv = jax.numpy.array([v_inf], dtype=dtype)
        dx_inf = dx_u.tree_replace({'_impl.ten_velocity': tv})
        frc_u, dtdv_u, _ = passive.cable(mx_u, dx_inf)
        np.testing.assert_allclose(frc_u, exp_qfrc, atol=1e-6, rtol=1e-6)
        np.testing.assert_array_equal(dtdv_u, 0.0)
        np.testing.assert_allclose(
            mjx.passive(mx_u, dx_inf).qfrc_passive,
            exp_qfrc,
            atol=1e-6,
            rtol=1e-6,
        )
        np.testing.assert_array_equal(
            derivative.deriv_smooth_vel(mx_u, dx_inf), 0.0
        )

        # DisableBit.DAMPER on a damped cable with infinite velocity
        mx_dsbl = mx_u.tree_replace({
            'tendon_damping': jax.numpy.array([20.0], dtype=dtype),
            'opt.disableflags': mjx.DisableBit.DAMPER,
        })
        frc_d, dtdv_d, _ = passive.cable(mx_dsbl, dx_inf)
        np.testing.assert_allclose(frc_d, exp_qfrc, atol=1e-6, rtol=1e-6)
        np.testing.assert_array_equal(dtdv_d, 0.0)
        np.testing.assert_allclose(
            mjx.passive(mx_dsbl, dx_inf).qfrc_passive,
            exp_qfrc,
            atol=1e-6,
            rtol=1e-6,
        )

        args = (dx_u.ten_length, tv, mx_u.tendon_stiffness, mx_u.tendon_damping)
        for g in g_passive(*args) + g_deriv(*args):
          self.assertTrue(np.all(np.isfinite(g)), (dtype, v_inf, g))

      # exact d/d(damping) preserved at damping = 0 for finite velocity
      tv_fin = jax.numpy.array([2.0], dtype=dtype)
      args_fin = (
          dx_u.ten_length,
          tv_fin,
          mx_u.tendon_stiffness,
          mx_u.tendon_damping,
      )
      np.testing.assert_allclose(
          g_passive(*args_fin)[3], [-2.0], atol=1e-6, rtol=1e-6
      )
      np.testing.assert_allclose(
          g_deriv(*args_fin)[3], [-1.0], atol=1e-6, rtol=1e-6
      )

  def test_deriv_actuator_efficiency_vel(self):
    """Tests unshifted deriv_smooth_vel and efficiency damping parity vs C."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep="0.002" gravity="0 0 0" integrator="implicitfast"/>
        <worldbody>
          <body>
            <joint name="j0" type="slide" axis="1 0 0" damping="1.5"/>
            <geom size="0.1" mass="2"/>
          </body>
          <body>
            <joint name="j1" type="slide" axis="1 0 0"/>
            <geom size="0.1" mass="1"/>
          </body>
        </worldbody>
        <actuator>
          <position joint="j0" kp="20" kv="6" group="0" efficiency="0.6 0.333"/>
          <general joint="j1" dyntype="filter" dynprm="0.1" gaintype="affine"
                   gainprm="0 0 -3" gear="2" group="1" efficiency="0.7 0.4"/>
        </actuator>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.ctrl[:] = [1.0, 2.0]
    d.act[:] = [0.5]
    d.qvel[:] = [-2.0, 1.0]
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    # Unshifted deriv_smooth_vel matches C qDeriv with FRICTIONLOSS disabled
    # (mjd_smooth_vel is not exposed in Python bindings).
    d_unshifted = mujoco.MjData(m)
    mujoco.mj_copyData(d_unshifted, m, d)
    orig_flags = m.opt.disableflags
    m.opt.disableflags = orig_flags | mujoco.mjtDisableBit.mjDSBL_FRICTIONLOSS
    mujoco.mj_step(m, d_unshifted)
    m.opt.disableflags = orig_flags
    qderiv_c = np.zeros((m.nv, m.nv))
    mujoco.mju_sparse2dense(
        qderiv_c, d_unshifted.qDeriv, m.D_rownnz, m.D_rowadr, m.D_colind
    )
    qderiv_smooth = jax.jit(derivative.deriv_smooth_vel)(mx, dx)
    np.testing.assert_allclose(qderiv_smooth, np.diag([-7.5, -6.0]), atol=1e-5)
    np.testing.assert_allclose(qderiv_smooth, qderiv_c, atol=1e-5, rtol=1e-5)

    # Implicit step adds -mu_dif * d(qfrc_actuator)/d(qvel) to d.qDeriv.
    mujoco.mj_step(m, d)
    qderiv_imp = np.zeros((m.nv, m.nv))
    mujoco.mju_sparse2dense(
        qderiv_imp, d.qDeriv, m.D_rownnz, m.D_rowadr, m.D_colind
    )
    eff_deriv = jax.jit(derivative.deriv_actuator_efficiency_vel)(mx, dx)
    np.testing.assert_allclose(
        qderiv_smooth + eff_deriv, qderiv_imp, atol=1e-5, rtol=1e-5
    )

    # disableactuator skips only disabled groups; all disabled returns None.
    mx_g1 = mx.tree_replace({'opt._impl.disableactuator': 1 << 1})
    eff_g1 = derivative.deriv_actuator_efficiency_vel(mx_g1, dx)
    np.testing.assert_allclose(eff_g1[0, 0], eff_deriv[0, 0], atol=1e-6)
    self.assertEqual(float(eff_g1[1, 1]), 0.0)
    mx_all = mx.tree_replace({'opt._impl.disableactuator': 0b11})
    self.assertIsNone(derivative.deriv_actuator_efficiency_vel(mx_all, dx))

    # Gated off by ACTUATION, FRICTIONLOSS, CONSTRAINT, and flg_efficiency.
    for flag in (
        mjx.DisableBit.ACTUATION,
        mjx.DisableBit.FRICTIONLOSS,
        mjx.DisableBit.CONSTRAINT,
    ):
      mx_d = mx.tree_replace({'opt.disableflags': mx.opt.disableflags | flag})
      self.assertIsNone(derivative.deriv_actuator_efficiency_vel(mx_d, dx))
    self.assertIsNone(
        derivative.deriv_actuator_efficiency_vel(
            mx.replace(flg_efficiency=False), dx
        )
    )


if __name__ == '__main__':
  absltest.main()
