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
# ==============================================================================
"""Tests for collision driver."""
import os
import tempfile

from absl.testing import absltest
from absl.testing import parameterized
import jax
import mujoco
from mujoco import mjx
from mujoco.mjx._src import io
import mujoco.mjx.warp as mjxw
from mujoco.mjx.warp import test_util as tu
from mujoco.mjx.warp import warp as wp  # pylint: disable=g-importing-member
import numpy as np


try:
  from mujoco.mjx.warp import collision_driver  # pylint: disable=g-import-not-at-top
  from mujoco.mjx.warp import smooth  # pylint: disable=g-import-not-at-top
except ImportError:
  collision_driver = None
  smooth = None

_FORCE_TEST = os.environ.get('MJX_WARP_FORCE_TEST', '0') == '1'


class CollisionTest(parameterized.TestCase):

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if mjxw.WARP_INSTALLED:
      cls.tempdir = tempfile.TemporaryDirectory()
      wp.config.kernel_cache_dir = cls.tempdir.name

  @classmethod
  def tearDownClass(cls):
    super().tearDownClass()
    if hasattr(cls, 'tempdir'):
      cls.tempdir.cleanup()

  def setUp(self):
    super().setUp()
    np.random.seed(0)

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

  def test_collision_nested_vmap(self):
    """Tests collision with batched data."""
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')
      if not io.has_cuda_gpu_device():
        self.skipTest('No CUDA GPU device available.')

    m = mujoco.MjModel.from_xml_string(self._SPHERE_SPHERE)
    d = mujoco.MjData(m)
    mx = mjx.put_model(m, impl='warp')

    def make_data(rng):
      dx = mjx.make_data(m, impl='warp')
      _, key = jax.random.split(rng)
      qpos = jax.random.uniform(key, (m.nq,), minval=-0.01, maxval=0.01)
      return dx.replace(
          qpos=qpos,
      )

    rng = jax.random.split(jax.random.PRNGKey(0), 8)
    rng = rng.reshape((2, 4, -1))
    dx_batch = jax.vmap(jax.vmap(make_data))(rng)

    dx_batch = jax.jit(
        jax.vmap(
            jax.vmap(smooth.kinematics, in_axes=(None, 0)), in_axes=(None, 0)
        )
    )(mx, dx_batch)
    dx_batch = jax.jit(
        jax.vmap(
            jax.vmap(collision_driver.collision, in_axes=(None, 0)),
            in_axes=(None, 0),
        )
    )(mx, dx_batch)

    for i in range(2):
      for j in range(4):
        dx = dx_batch[i, j]

        d.qpos[:] = dx.qpos
        mujoco.mj_forward(m, d)

        if not d.contact.pos.shape[0]:
          continue
        tu.assert_contact_eq(d, dx, worldid=i * 4 + j)

  @parameterized.parameters('max', 'geometric', 'min')
  def test_collision_fricmix(self, fricmix):
    """Tests option.fricmix through MJX Warp collision driver."""
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')
      if not io.has_cuda_gpu_device():
        self.skipTest('No CUDA GPU device available.')

    m = mujoco.MjModel.from_xml_string(f"""
      <mujoco>
        <option fricmix="{fricmix}"/>
        <worldbody>
          <geom type="plane" size="2 2 0.01" friction="0.16 0.04 0.01"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom size="0.1" friction="0.64 0.16 0.09"/>
          </body>
        </worldbody>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m, impl='warp')
    dx = mjx.make_data(m, impl='warp')
    dx = jax.jit(smooth.kinematics)(mx, dx)
    dx = jax.jit(collision_driver.collision)(mx, dx)
    tu.assert_contact_eq(d, dx, worldid=0)
    tu.assert_eq(
        dx._impl.contact__friction[0], d.contact.friction[0], 'friction'
    )

  def test_solmix(self):
    """Tests that MJX-Warp contact solref/solimp match MuJoCo under solmix."""
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')
      if not io.has_cuda_gpu_device():
        self.skipTest('No CUDA GPU device available.')

    for solmix in ('average', 'series'):
      xml = f"""
        <mujoco>
          <option solmix="{solmix}"/>
          <worldbody>
            <geom type="plane" size="5 5 0.1"
                  solref="0.02 1" solimp="0.9 0.95 0 0.5 2"/>
            <body pos="0 0 0.09">
              <freejoint/>
              <geom type="sphere" size="0.1"
                    solref="0.004 0.5" solimp="0 0.8 0.01 0.3 3"/>
            </body>
            <body pos="0.5 0 0.09">
              <freejoint/>
              <geom type="sphere" size="0.1"
                    solref="-1000 0" solimp="0.5 0.85 0.004 0.7 2"/>
            </body>
          </worldbody>
        </mujoco>
      """
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      mujoco.mj_forward(m, d)

      mx = mjx.put_model(m, impl='warp')
      dx = mjx.make_data(m, impl='warp')
      dx = jax.jit(smooth.kinematics)(mx, dx)
      dx = jax.jit(collision_driver.collision)(mx, dx)
      tu.assert_contact_eq(d, dx, worldid=0)

  @parameterized.named_parameters(
      dict(
          testcase_name='box_ridge_cols',
          nrow=2,
          ncol=3,
          size='0.01 0.005 0.08170526325702666 0.05',
          elevation='0 1 0.9672054046914733 0 1 0.9672054046914733',
          pos='-0.031787214 -0.056396242 0.108755259',
          quat='0.997449616 -0.002908575 0.060325181 -0.038035197',
          geom='type="box" size="0.0913 0.0656 0.023"',
      ),
      dict(
          testcase_name='box_ridge_rows',
          nrow=3,
          ncol=2,
          size='0.005 0.01 0.07770526260137557 0.05667949169874192',
          elevation=(
              '0 0.034482763084188794 1 1 0.9655172512981973 0.9655172512981973'
          ),
          pos='0.00801783 0.002176158 0.138239975',
          quat='0.397758921 -0.596141571 0.30731082 0.626069587',
          geom='type="box" size="0.05942 0.0235 0.015"',
      ),
      dict(
          testcase_name='capsule_rim',
          nrow=5,
          ncol=5,
          size='0.02 0.02 0.08 0.05',
          elevation=(
              '0.076798 0.086561 0.072277 0.091331 0.075679 '
              '0.091316 0.090692 0.083094 0.083936 0.087884 '
              '0.525630 0.525924 0.548041 0.537228 0.534698 '
              '0.525984 0.541427 0.525680 0.526658 0.528687 '
              '0.999323 0.996241 0.980104 0.985409 0.982660'
          ),
          pos='0.002484149 -0.048914834 0.055171376',
          quat='0.351750107 -0.095962781 0.13616769 0.921152195',
          geom='type="capsule" size="0.02 0.06"',
      ),
      dict(
          testcase_name='capsule_rough1',
          nrow=5,
          ncol=5,
          size='0.02 0.02 0.08 0.05',
          elevation=(
              '0.313427 0.300695 0.305598 0.301195 0.307272 '
              '0.304045 0.306186 0.321297 0.301363 0.324300 '
              '0.320042 0.305729 0.313278 0.319839 0.320076 '
              '0.306653 0.300501 0.313587 0.323887 0.310663 '
              '0.319444 0.309534 0.306402 0.314348 0.307837'
          ),
          pos='-0.046355532 0.002582034 0.023389262',
          quat='0.116868054 0.083156083 -0.060105303 0.987833122',
          geom='type="capsule" size="0.02 0.06"',
      ),
      dict(
          testcase_name='capsule_rough2',
          nrow=5,
          ncol=5,
          size='0.02 0.02 0.08 0.05',
          elevation=(
              '0.311262 0.318778 0.323712 0.315948 0.322976 '
              '0.320817 0.312723 0.323734 0.320427 0.321431 '
              '0.303811 0.326211 0.302330 0.312351 0.315553 '
              '0.303839 0.300236 0.313922 0.318861 0.316873 '
              '0.325349 0.302784 0.322205 0.323497 0.319533'
          ),
          pos='-0.002549452 -0.0486458 0.034726888',
          quat='-0.306029283 0.15398464 0.062192105 0.937425704',
          geom='type="capsule" size="0.02 0.06"',
      ),
  )
  def test_hfield_shallow_ridge_contact(
      self, nrow, ncol, size, elevation, pos, quat, geom
  ):
    """Tests that shallow contacts at steep hfield ridges stay shallow."""
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')
      if not io.has_cuda_gpu_device():
        self.skipTest('No CUDA GPU device available.')

    m = mujoco.MjModel.from_xml_string(f"""
      <mujoco>
        <asset>
          <hfield name="hf" nrow="{nrow}" ncol="{ncol}" size="{size}"
                  elevation="{elevation}"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="hf"/>
          <body pos="{pos}" quat="{quat}">
            <freejoint/>
            <geom {geom}/>
          </body>
        </worldbody>
      </mujoco>
    """)

    mx = mjx.put_model(m, impl='warp')
    dx = mjx.make_data(m, impl='warp')
    dx = jax.jit(smooth.kinematics)(mx, dx)
    dx = jax.jit(collision_driver.collision)(mx, dx)

    ncon = int(dx._impl.nacon[0])
    self.assertGreater(ncon, 0)
    self.assertGreater(np.min(dx._impl.contact__dist[:ncon]), -1e-3)


if __name__ == '__main__':
  absltest.main()
