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
"""Tests for inverse dynamics functions."""
from absl.testing import absltest
from absl.testing import parameterized
from jax import numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import support
from mujoco.mjx._src import test_util
import numpy as np

# tolerance for difference between MuJoCo and MJX calculations - mostly
# due to float precision
_TOLERANCE = 1e-5


def _assert_eq(a, b, name, tol=_TOLERANCE):
  tol = tol * 10  # avoid test noise
  err_msg = f'mismatch: {name}'
  np.testing.assert_allclose(a, b, err_msg=err_msg, atol=tol, rtol=tol)


class InverseTest(parameterized.TestCase):

  @parameterized.parameters(
      (mujoco.mjtIntegrator.mjINT_EULER, False, False),
      (mujoco.mjtIntegrator.mjINT_EULER, False, True),
      (mujoco.mjtIntegrator.mjINT_EULER, True, False),
      (mujoco.mjtIntegrator.mjINT_EULER, True, True),
      (mujoco.mjtIntegrator.mjINT_IMPLICITFAST, False, False),
      (mujoco.mjtIntegrator.mjINT_IMPLICITFAST, True, False),
  )
  def test_forward_inverse_match(self, integrator, invdiscrete, eulerdamp):
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep=".005" gravity="-1 -1 -10"/>
        <worldbody>
          <geom type="plane" size="10 10 .001"/>
          <body pos="0 0 1">
            <geom type="sphere" size=".1" pos=".1 .2 .3"/>
            <joint name="jnt1" type="hinge" axis="0 1 0" stiffness=".25" damping=".125"/>
            <body pos="0 0 1">
              <geom type="sphere" size=".1" pos=".1 .2 .3"/>
              <joint name="jnt2" type="hinge" axis="0 1 0" stiffness=".6" damping=".3"/>
            </body>
          </body>
        </worldbody>
        <actuator>
          <motor joint="jnt1"/>
        </actuator>
        <equality>
          <joint joint1="jnt1" joint2="jnt2"/>
        </equality>
      </mujoco>
    """)
    m.opt.integrator = integrator
    if invdiscrete:
      m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_INVDISCRETE
    if not eulerdamp:
      m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_EULERDAMP

    d = mujoco.MjData(m)
    d.qvel = np.random.uniform(low=-0.01, high=0.01, size=d.qvel.shape)
    d.ctrl = np.random.uniform(low=-0.01, high=0.01, size=d.ctrl.shape)
    d.qfrc_applied = np.random.uniform(
        low=-0.01, high=0.01, size=d.qfrc_applied.shape
    )
    d.xfrc_applied = np.random.uniform(
        low=-0.01, high=0.01, size=d.xfrc_applied.shape
    )
    mujoco.mj_step(m, d, 100)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx_next = mjx.step(mx, dx)
    qacc_fd = (dx_next.qvel - dx.qvel) / mx.opt.timestep

    dx = mjx.forward(mx, dx)

    if invdiscrete:
      dx = dx.replace(qacc=qacc_fd)

    dxinv = mjx.inverse(mx, dx)

    fwdinv0 = jp.linalg.norm(
        dxinv.qfrc_constraint - dx.qfrc_constraint, ord=np.inf
    )
    fwdinv1 = jp.linalg.norm(
        dxinv.qfrc_inverse
        - (
            dx.qfrc_applied + dx.qfrc_actuator + support.xfrc_accumulate(mx, dx)
        ),
        ord=np.inf,
    )

    self.assertLess(fwdinv0, 1.0e-3)
    self.assertLess(fwdinv1, 1.0e-3)
    _assert_eq(dxinv.qacc, dx.qacc, 'qacc')

  def test_inverse_tendon_armature(self):
    m = test_util.load_test_file('tendon/armature.xml')

    d = mujoco.MjData(m)
    d.qvel = np.random.uniform(low=-0.01, high=0.01, size=d.qvel.shape)
    d.ctrl = np.random.uniform(low=-0.01, high=0.01, size=d.ctrl.shape)
    d.qfrc_applied = np.random.uniform(
        low=-0.01, high=0.01, size=d.qfrc_applied.shape
    )
    d.xfrc_applied = np.random.uniform(
        low=-0.01, high=0.01, size=d.xfrc_applied.shape
    )
    mujoco.mj_step(m, d, 10)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    dx = mjx.forward(mx, dx)
    dxinv = mjx.inverse(mx, dx)

    fwdinv0 = jp.linalg.norm(
        dxinv.qfrc_constraint - dx.qfrc_constraint, ord=np.inf
    )
    fwdinv1 = jp.linalg.norm(
        dxinv.qfrc_inverse
        - (
            dx.qfrc_applied + dx.qfrc_actuator + support.xfrc_accumulate(mx, dx)
        ),
        ord=np.inf,
    )

    self.assertLess(fwdinv0, 1.0e-3)
    self.assertLess(fwdinv1, 1.0e-3)
    _assert_eq(dxinv.qacc, dx.qacc, 'qacc')

  def test_inverse_capstan(self):
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 -10" tolerance="1e-10"/>
        <worldbody>
          <body pos="-1 0 0">
            <joint type="slide" axis="0 0 -1"/>
            <geom size="0.05" mass="1" contype="0" conaffinity="0"/>
            <site name="s0"/>
          </body>
          <site name="p1" pos="-0.3 0 0.8"/>
          <site name="p2" pos="0.3 0 0.8"/>
          <body pos="1 0 0">
            <joint type="slide" axis="0 0 -1"/>
            <geom size="0.05" mass="2.5" contype="0" conaffinity="0"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="600" damping="5" springlength="2.0">
            <site site="s0"/>
            <site site="p1" capstan="0.4"/>
            <site site="p2" capstan="0.3"/>
            <site site="s1"/>
          </spatial>
        </tendon>
        <actuator>
          <motor tendon="t" gear="1"/>
        </actuator>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.qvel[:] = [0.2, -0.5]
    d.ctrl[0] = -10.0
    mujoco.mj_step(m, d, 5)

    mx = mjx.put_model(m)
    dx = mjx.forward(mx, mjx.put_data(m, d))
    dxinv = mjx.inverse(mx, dx)

    fwdinv0 = jp.linalg.norm(
        dxinv.qfrc_constraint - dx.qfrc_constraint, ord=np.inf
    )
    fwdinv1 = jp.linalg.norm(
        dxinv.qfrc_inverse
        - (
            dx.qfrc_applied + dx.qfrc_actuator + support.xfrc_accumulate(mx, dx)
        ),
        ord=np.inf,
    )
    self.assertLess(fwdinv0, 1.0e-3)
    self.assertLess(fwdinv1, 1.0e-3)
    _assert_eq(dxinv.qacc, dx.qacc, 'qacc')

    # ten_tref stays fresh when efc_J.size == 0 (no contacts + disabled)
    orig_flags = m.opt.disableflags
    for flag in (mjx.DisableBit.FRICTIONLOSS, mjx.DisableBit.CONSTRAINT):
      m.opt.disableflags = orig_flags | flag
      d_dis = mujoco.MjData(m)
      d_dis.qvel[:] = [0.2, -0.3]
      d_dis.ctrl[0] = -10.0
      mx_dis = mjx.put_model(m)
      dx_dirty = mjx.put_data(m, d_dis).tree_replace(
          {'_impl.ten_tref': jp.full(m.ntendon, -999.0)}
      )
      self.assertEqual(dx_dirty._impl.efc_J.size, 0)
      mujoco.mj_forward(m, d_dis)
      dx_fwd = mjx.forward(mx_dis, dx_dirty)
      _assert_eq(dx_fwd._impl.ten_tref, d_dis.ten_tref, 'fwd tref')
      mujoco.mj_inverse(m, d_dis)
      dx_inv = mjx.inverse(
          mx_dis,
          dx_dirty.replace(
              qacc=dx_fwd.qacc, actuator_force=dx_fwd.actuator_force
          ),
      )
      _assert_eq(dx_inv._impl.ten_tref, d_dis.ten_tref, 'inv tref')

  @parameterized.product(
      integrator=(
          mujoco.mjtIntegrator.mjINT_EULER,
          mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
      ),
      invdiscrete=(False, True),
      sliding=(False, True),
  )
  def test_inverse_actuator_efficiency(self, integrator, invdiscrete, sliding):
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep="0.002" gravity="0 0 0" iterations="100"
                tolerance="1e-10">
          <flag contact="disable"/>
        </option>
        <worldbody>
          <body>
            <joint name="j0" type="slide" axis="1 0 0" damping="0.5"/>
            <geom size="0.1" mass="1.5"/>
            <body>
              <joint name="j1" type="slide" axis="1 0 0" frictionloss="0.5"/>
              <geom size="0.1" mass="1.0"/>
            </body>
          </body>
          <body>
            <joint name="j2" type="hinge" axis="0 0 1"/>
            <geom size="0.1" mass="1.0" pos="0.5 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <fixed name="t">
            <joint joint="j0" coef="1.0"/>
            <joint joint="j1" coef="-0.5"/>
          </fixed>
        </tendon>
        <actuator>
          <position joint="j0" kp="20" kv="4" efficiency="0.6 0.333"/>
          <motor joint="j2" gear="-2" efficiency="0.7 0.5"/>
          <velocity tendon="t" kv="2" efficiency="0.8 0.4"/>
        </actuator>
      </mujoco>
    """)
    m.opt.integrator = integrator
    if invdiscrete:
      m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_INVDISCRETE

    d = mujoco.MjData(m)
    d.ctrl[:] = [0.5, -3.0, 2.0]
    if sliding:
      d.qvel[:] = [-2.0, 1.0, 2.0]
    else:
      d.qfrc_applied[:] = [-14.0, 1.5, -6.5]

    mx = mjx.put_model(m)
    dx0 = mjx.put_data(m, d)
    dx = mjx.forward(mx, dx0)
    if invdiscrete:
      dx_next = mjx.step(mx, dx0)
      dx = dx.replace(qacc=(dx_next.qvel - dx0.qvel) / mx.opt.timestep)
    dxinv = mjx.inverse(mx, dx)

    fwdinv0 = jp.linalg.norm(
        dxinv.qfrc_constraint - dx.qfrc_constraint, ord=np.inf
    )
    fwdinv1 = jp.linalg.norm(
        dxinv.qfrc_inverse - (dx.qfrc_applied + dx.qfrc_actuator), ord=np.inf
    )
    self.assertLess(float(fwdinv0), 5e-3)
    self.assertLess(float(fwdinv1), 5e-3)
    _assert_eq(dxinv.qacc, dx.qacc, 'qacc')

    mujoco.mj_forward(m, d)
    d.qacc[:] = np.asarray(dx.qacc)
    mujoco.mj_inverse(m, d)
    _assert_eq(dxinv.qfrc_inverse, d.qfrc_inverse, 'qfrc_inverse', tol=5e-4)
    _assert_eq(dxinv._impl.efc_force, d.efc_force, 'efc_force', tol=5e-4)
    _assert_eq(dxinv._impl.efc_frictionloss, d.efc_frictionloss, 'floss')

  def test_inverse_actuator_efficiency_fresh_and_disabled(self):
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 0"><flag contact="disable"/></option>
        <worldbody>
          <body><joint name="j0" type="slide" axis="1 0 0"/>
                <geom size="0.1" mass="1"/></body>
          <body><joint name="j1" type="slide" axis="1 0 0" frictionloss="0.5"/>
                <geom size="0.1" mass="1"/></body>
        </worldbody>
        <actuator>
          <motor joint="j0" group="0" efficiency="0.7 0.5"/>
          <motor joint="j1" group="1" efficiency="0.6 0.4"/>
        </actuator>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.qvel[:] = [-2.0, 2.0]
    d.ctrl[:] = [10.0, 5.0]
    mx = mjx.put_model(m)
    dx_fwd = mjx.forward(mx, mjx.put_data(m, d))

    # Fresh Data without actuator_force uses only base frictionloss.
    dx_fresh = mjx.put_data(m, d).replace(qacc=dx_fwd.qacc)
    dx_inv0 = mjx.inverse(mx, dx_fresh)
    _assert_eq(dx_inv0._impl.efc_frictionloss, [0.0, 0.5], 'fresh_floss')
    _assert_eq(dx_inv0._impl.efc_force, [0.0, -0.5], 'fresh_force')

    # Calling fwd_actuation first recovers forward constraint forces.
    dx_act = mjx.fwd_actuation(
        mx, mjx.fwd_velocity(mx, mjx.fwd_position(mx, dx_fresh))
    )
    dx_inv1 = mjx.inverse(mx, dx_act)
    _assert_eq(dx_inv1.qfrc_constraint, dx_fwd.qfrc_constraint, 'qfrc_c')

    # DISABLE_ACTUATION and disableactuator ignore stale actuator_force.
    mx_noact = mx.tree_replace(
        {'opt.disableflags': mx.opt.disableflags | mjx.DisableBit.ACTUATION}
    )
    dx_noact = mjx.inverse(mx_noact, dx_act)
    _assert_eq(dx_noact._impl.efc_force, [0.0, -0.5], 'noact_force')

    mx_grp = mx.tree_replace({'opt._impl.disableactuator': 1 << 1})
    dx_grp = mjx.inverse(mx_grp, dx_act)
    _assert_eq(dx_grp._impl.efc_force[1], -0.5, 'grp_force')


if __name__ == '__main__':
  absltest.main()
