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
"""Tests for constraint functions."""

from absl.testing import absltest
from absl.testing import parameterized
from jax import numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import constraint
from mujoco.mjx._src import test_util
import numpy as np


# tolerance for difference between MuJoCo and MJX constraint calculations,
# mostly due to float precision
_TOLERANCE = 5e-5


def _assert_eq(a, b, name):
  tol = _TOLERANCE * 10  # avoid test noise
  err_msg = f'mismatch: {name}'
  np.testing.assert_allclose(a, b, err_msg=err_msg, atol=tol, rtol=tol)


def _assert_attr_eq(a, b, attr):
  _assert_eq(getattr(a, attr), getattr(b, attr), attr)


class ConstraintTest(parameterized.TestCase):

  def setUp(self):
    super().setUp()
    np.random.seed(42)

  @parameterized.parameters(
      {'cone': mujoco.mjtCone.mjCONE_PYRAMIDAL, 'rand_eq_active': False},
      {'cone': mujoco.mjtCone.mjCONE_ELLIPTIC, 'rand_eq_active': False},
      {'cone': mujoco.mjtCone.mjCONE_PYRAMIDAL, 'rand_eq_active': True},
      {'cone': mujoco.mjtCone.mjCONE_ELLIPTIC, 'rand_eq_active': True},
  )
  def test_constraints(self, cone, rand_eq_active):
    """Test constraints."""
    m = test_util.load_test_file('constraints.xml')
    m.opt.cone = cone
    d = mujoco.MjData(m)

    # sample a mix of active/inactive constraints at different timesteps
    for key in range(3):
      mujoco.mj_resetDataKeyframe(m, d, key)
      # scale down velocities to minimize Jdotv effect (not in MJX)
      # TODO(team): remove this change when mjx supports this feature
      d.qvel[:] *= 1e-2
      if rand_eq_active:
        d.eq_active[:] = np.random.randint(0, 2, size=m.neq)
      mujoco.mj_forward(m, d)
      mx = mjx.put_model(m)
      dx = mjx.put_data(m, d)
      dx = mjx.make_constraint(mx, dx)

      order = test_util.efc_order(m, d, dx)
      d_efc_j = d.efc_J.reshape((-1, m.nv))
      _assert_eq(d_efc_j, dx._impl.efc_J[order][: d.nefc], 'efc_J')
      _assert_eq(0, dx._impl.efc_J[order][d.nefc :], 'efc_J')
      _assert_eq(d.efc_aref, dx._impl.efc_aref[order][: d.nefc], 'efc_aref')
      _assert_eq(0, dx._impl.efc_aref[order][d.nefc :], 'efc_aref')
      _assert_eq(d.efc_D, dx._impl.efc_D[order][: d.nefc], 'efc_D')
      _assert_eq(d.efc_pos, dx._impl.efc_pos[order][: d.nefc], 'efc_pos')
      _assert_eq(dx._impl.efc_pos[order][d.nefc :], 0, 'efc_pos')
      _assert_eq(
          d.efc_frictionloss,
          dx._impl.efc_frictionloss[order][: d.nefc],
          'efc_frictionloss',
      )

  def test_implicitfrictionloss(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.enableflags |= (
        mujoco.mjtEnableBit.mjENBL_IMPLICITFRICTIONLOSS
    )
    # joint: default timeconst below 2 * timestep; tendon: direct format
    m.tendon_solref_fri[0] = (-1000, -50)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] *= 1e-2
    mujoco.mj_forward(m, d)
    dx = mjx.make_constraint(mjx.put_model(m), mjx.put_data(m, d))

    order = test_util.efc_order(m, d, dx)
    _assert_eq(d.efc_aref, dx._impl.efc_aref[order][: d.nefc], 'efc_aref')
    _assert_eq(d.efc_D, dx._impl.efc_D[order][: d.nefc], 'efc_D')

  def test_disable_refsafe(self):
    m = test_util.load_test_file('constraints.xml')

    timeconst = m.opt.timestep / 4.0  # timeconst < 2 * timestep
    solimp = jp.array([timeconst, 1.0])
    solref = jp.array([0.8, 0.99, 0.001, 0.2, 2])
    pos = jp.ones(3)

    m.opt.disableflags = m.opt.disableflags | mjx.DisableBit.REFSAFE
    mx = mjx.put_model(m)
    k, *_ = constraint._kbi(mx, solimp, solref, pos)
    self.assertEqual(k, 1 / (0.99**2 * timeconst**2))

  def test_disable_constraint(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.disableflags = m.opt.disableflags | mjx.DisableBit.CONSTRAINT
    ne, nf, nl, nc = constraint.counts(constraint.make_efc_type(m))
    self.assertEqual(ne, 0)
    self.assertEqual(nf, 0)
    self.assertEqual(nl, 0)
    self.assertEqual(nc, 0)
    dx = constraint.make_constraint(mjx.put_model(m), mjx.make_data(m))
    self.assertEqual(dx._impl.efc_J.shape[0], 0)

  def test_disable_equality(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.disableflags = m.opt.disableflags | mjx.DisableBit.EQUALITY
    ne, nf, nl, nc = constraint.counts(constraint.make_efc_type(m))
    self.assertEqual(ne, 0)
    self.assertEqual(nf, 2)
    self.assertEqual(nl, 5)
    self.assertEqual(nc, 180)
    dx = constraint.make_constraint(mjx.put_model(m), mjx.make_data(m))
    self.assertEqual(
        dx._impl.efc_J.shape[0], 187
    )  # only joint/tendon limit, contact

  def test_disable_contact(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.disableflags = m.opt.disableflags | mjx.DisableBit.CONTACT
    ne, nf, nl, nc = constraint.counts(constraint.make_efc_type(m))
    self.assertEqual(ne, 20)
    self.assertEqual(nf, 2)
    self.assertEqual(nl, 5)
    self.assertEqual(nc, 0)
    dx = constraint.make_constraint(mjx.put_model(m), mjx.make_data(m))
    self.assertEqual(
        dx._impl.efc_J.shape[0], 27
    )  # only equality, joint/tendon limit

  def test_disable_frictionloss(self):
    m = test_util.load_test_file('constraints.xml')
    m.opt.disableflags = m.opt.disableflags | mjx.DisableBit.FRICTIONLOSS
    ne, nf, nl, nc = constraint.counts(constraint.make_efc_type(m))
    self.assertEqual(ne, 20)
    self.assertEqual(nf, 0)
    self.assertEqual(nl, 5)
    self.assertEqual(nc, 180)
    dx = constraint.make_constraint(mjx.put_model(m), mjx.make_data(m))
    self.assertEqual(dx._impl.efc_J.shape[0], 205)

  def test_margin(self):
    """Test margin."""
    m = mujoco.MjModel.from_xml_string("""
       <mujoco>
          <worldbody>
            <geom name="floor" size="0 0 .05" type="plane" condim="3"/>
            <body pos="0 0 0.1">
              <freejoint/>
              <geom size="0.1" margin="0.25"/>
            </body>
            <body pos="0 0 1">
              <joint type="hinge" limited="true" range="-1 1" margin="0.005"/>
              <geom size="1" margin="0.01"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = mjx.make_constraint(mx, dx)

    order = test_util.efc_order(m, d, dx)
    _assert_eq(d.efc_pos, dx._impl.efc_pos[order][: d.nefc], 'efc_pos')
    _assert_eq(d.efc_margin, dx._impl.efc_margin[order][: d.nefc], 'efc_margin')

  def test_capstan_constraint(self):
    """Tests capstan constraint rows, Tref refresh, and disable flags vs C."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 -10"/>
        <worldbody>
          <body pos="-1 0 0">
            <joint type="slide" axis="-1 0 0" frictionloss="0.3"/>
            <geom size="0.05" mass="1"/>
            <site name="s0" pos="0 0 0"/>
          </body>
          <site name="peg" pos="0 0 1"/>
          <body pos="1 0 0">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.05" mass="1"/>
            <site name="s1" pos="0 0 0"/>
          </body>
          <site name="w0" pos="3 0 0"/>
          <site name="wpeg" pos="4 0 1"/>
          <body pos="5 0 0">
            <joint type="slide" axis="0 0 -1"/>
            <geom size="0.05" mass="1"/>
            <site name="ws1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="elastic" stiffness="200" damping="5"
                   springlength="2.0" frictionloss="0.1">
            <site site="s0"/>
            <site site="peg" capstan="0.5"/>
            <site site="s1"/>
          </spatial>
          <spatial name="cable" stiffness="300" damping="2"
                   springlength="0 3.0">
            <site site="s0"/>
            <site site="peg" capstan="0.4"/>
            <site site="s1"/>
          </spatial>
          <spatial name="zeroslip" stiffness="100" springlength="2.0"
                   tensionref="last">
            <site site="w0"/>
            <site site="wpeg" capstan="0.5"/>
            <site site="ws1"/>
          </spatial>
        </tendon>
        <actuator>
          <motor name="act" tendon="elastic" gear="1"/>
        </actuator>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.qpos[1] = 0.4
    d.qvel[:] = [0.2, -0.3, 0.1]
    d.ctrl[0] = -15.0
    mujoco.mj_forward(m, d)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = mjx.fwd_position(mx, dx)
    dx = mjx.fwd_velocity(mx, dx)
    dx = mjx.fwd_actuation(mx, dx)
    dx = constraint.capstan_refresh_tref(mx, dx)

    # Active rows in MJX match C rows (zeroslip row has J=0 so is masked out).
    # Both C and MJX order FRICTION_DOF, FRICTION_TENDON, FRICTION_CAPSTAN.
    c_j = d.efc_J.reshape((-1, m.nv))
    self.assertEqual(d.nf, 4)  # 1 dof + 1 tendon + 2 active capstan
    self.assertEqual(dx._impl.nf, 5)  # +1 static zero-slip capstan row
    # Verify exact row-by-row match by matching (type, id)
    c_map = {
        (int(d.efc_type[r]), int(d.efc_id[r])): r for r in range(d.nefc)
    }
    cap_adr = constraint.capstan_efc_adr(mx, dx)
    for b in range(m.ncap):
      r_mjx = cap_adr + b
      key = (int(mujoco.mjtConstraint.mjCNSTR_FRICTION_CAPSTAN), b)
      if key in c_map:
        r_c = c_map[key]
        _assert_eq(c_j[r_c], dx._impl.efc_J[r_mjx], f'efc_J cap {b}')
        _assert_eq(d.efc_D[r_c], dx._impl.efc_D[r_mjx], f'efc_D cap {b}')
        _assert_eq(
            d.efc_aref[r_c], dx._impl.efc_aref[r_mjx], f'efc_aref cap {b}'
        )
        _assert_eq(
            d.efc_frictionloss[r_c],
            dx._impl.efc_frictionloss[r_mjx],
            f'efc_frictionloss cap {b}',
        )
        self.assertEqual(float(dx._impl.efc_frictionloss[r_mjx]), 0.0)
      else:
        np.testing.assert_array_equal(dx._impl.efc_J[r_mjx], 0.0)
    _assert_eq(d.ten_tref, dx._impl.ten_tref, 'ten_tref')
    _assert_eq(
        d.ten_tref[m.cap_tendonid],
        constraint.capstan_tref(mx, dx),
        'capstan_tref',
    )

    # Disabling FRICTIONLOSS removes all friction rows (including capstan)
    m.opt.disableflags |= mjx.DisableBit.FRICTIONLOSS
    _, nf, _, _ = constraint.counts(constraint.make_efc_type(m))
    self.assertEqual(nf, 0)


if __name__ == '__main__':
  absltest.main()
