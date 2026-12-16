# Copyright 2022 DeepMind Technologies Limited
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
"""tests for rollout function."""

import concurrent.futures
import copy
import os
import threading

from absl.testing import absltest
from absl.testing import parameterized

import mujoco
from mujoco import rollout

import numpy as np


DTYPE = mujoco.MJTNUM_DTYPE


def randn(*shape):
  return np.random.standard_normal(shape).astype(DTYPE)


def empty(*shape):
  return np.empty(shape, dtype=DTYPE)


def zeros(*shape):
  return np.zeros(shape, dtype=DTYPE)

# -------------------------- models used for testing ---------------------------

TEST_XML = r"""
<mujoco>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="5 5 .1"/>
    <body pos="0 0 .1">
      <joint name="yaw" axis="0 0 1"/>
      <joint name="pitch" axis="0 1 0"/>
      <geom type="capsule" size=".02" fromto="0 0 0 1 0 0"/>
      <geom type="box" pos="1 0 0" size=".1 .1 .1"/>
      <site name="site" pos="1 0 0"/>
    </body>
  </worldbody>
  <actuator>
    <general joint="pitch" gainprm="100"/>
    <general joint="yaw" dyntype="filter" dynprm="1" gainprm="100"/>
  </actuator>
  <sensor>
    <accelerometer site="site"/>
  </sensor>
</mujoco>
"""

TEST_XML_NO_SENSORS = r"""
<mujoco>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="5 5 .1"/>
    <body pos="0 0 .1">
      <joint name="yaw" axis="0 0 1"/>
      <joint name="pitch" axis="0 1 0"/>
      <geom type="capsule" size=".02" fromto="0 0 0 1 0 0"/>
      <geom type="box" pos="1 0 0" size=".1 .1 .1"/>
      <site name="site" pos="1 0 0"/>
    </body>
  </worldbody>
  <actuator>
    <general joint="pitch" gainprm="100"/>
    <general joint="yaw" dyntype="filter" dynprm="1" gainprm="100"/>
  </actuator>
</mujoco>
"""

TEST_XML_NO_ACTUATORS = r"""
<mujoco>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="5 5 .1"/>
    <body pos="0 0 .1">
      <joint name="yaw" axis="0 0 1"/>
      <joint name="pitch" axis="0 1 0"/>
      <geom type="capsule" size=".02" fromto="0 0 0 1 0 0"/>
      <geom type="box" pos="1 0 0" size=".1 .1 .1"/>
      <site name="site" pos="1 0 0"/>
    </body>
  </worldbody>
  <sensor>
    <accelerometer site="site"/>
  </sensor>
</mujoco>
"""

TEST_XML_MOCAP = r"""
<mujoco>
  <worldbody>
    <body name="1" mocap="true">
    </body>
    <body name="2" mocap="true">
    </body>
  </worldbody>
  <sensor>
    <framepos objtype="xbody" objname="1"/>
    <framequat objtype="xbody" objname="1"/>
  </sensor>
</mujoco>
"""

TEST_XML_EMPTY = r"""
<mujoco>
</mujoco>
"""

TEST_XML_DIVERGE = r"""
<mujoco>
  <option>
    <flag gravity="disable"/>
  </option>

  <worldbody>
    <geom type="plane" size="5 5 .1"/>
    <body pos="0 0 -.3" euler="30 45 90">
      <freejoint/>
      <geom type="box" size=".1 .2 .4"/>
    </body>
  </worldbody>

  <keyframe>
    <key name="non-diverging" qpos="0 0 .5 1 0 0 0"/>
  </keyframe>
</mujoco>
"""

ALL_MODELS = {
    'TEST_XML': TEST_XML,
    'TEST_XML_NO_SENSORS': TEST_XML_NO_SENSORS,
    'TEST_XML_NO_ACTUATORS': TEST_XML_NO_ACTUATORS,
    'TEST_XML_EMPTY': TEST_XML_EMPTY,
}

# ------------------------------ tests -----------------------------------------


class MuJoCoRolloutTest(parameterized.TestCase):

  def setUp(self):
    super().setUp()
    np.random.seed(42)

  # ----------------------------- test basic operation

  @parameterized.parameters(ALL_MODELS.keys())
  def test_single_step(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    initial_state = randn(nstate)
    control = randn(model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    mujoco.mj_resetData(model, data)
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(1, 2)
  def test_data_accepts_a_sequence(self, num_workers):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = [mujoco.MjData(model) for _ in range(num_workers)]
    initial_state = randn(4, nstate)

    state_list, sensordata_list = rollout.rollout(
        model, data, initial_state, nstep=2
    )
    state_tuple, sensordata_tuple = rollout.rollout(
        model, tuple(data), initial_state, nstep=2
    )
    np.testing.assert_array_equal(state_list, state_tuple)
    np.testing.assert_array_equal(sensordata_list, sensordata_tuple)

    try:
      state_persistent, sensordata_persistent = rollout.rollout(
          model, tuple(data), initial_state, nstep=2, persistent_pool=True
      )
    finally:
      rollout.shutdown_persistent_pool()
    np.testing.assert_array_equal(state_list, state_persistent)
    np.testing.assert_array_equal(sensordata_list, sensordata_persistent)

    nthread = num_workers if num_workers > 1 else 0
    with rollout.Rollout(nthread=nthread) as rollout_:
      state_obj, sensordata_obj = rollout_.rollout(
          model, tuple(data), initial_state, nstep=2
      )
    np.testing.assert_array_equal(state_list, state_obj)
    np.testing.assert_array_equal(sensordata_list, sensordata_obj)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_one_rollout(self, model_name):
    nstep = 3  # number of timesteps

    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    initial_state = randn(nstate)
    control = randn(nstep, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_multi_step(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nbatch, nstate)
    control = randn(nbatch, nstep, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    mujoco.mj_resetData(model, data)
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_infer_nbatch_initial_state(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nbatch, nstate)
    control = randn(nstep, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    mujoco.mj_resetData(model, data)
    control = np.tile(control, (nbatch, 1, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_infer_nbatch_control(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nstate)
    control = randn(nbatch, nstep, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    mujoco.mj_resetData(model, data)
    initial_state = np.tile(initial_state, (nbatch, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_infer_nbatch_warmstart(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nstate)
    control = randn(nstep, model.nu)
    initial_warmstart = np.tile(data.qacc_warmstart.copy(), (nbatch, 1))
    state, sensordata = rollout.rollout(
        model, data, initial_state, control, initial_warmstart=initial_warmstart
    )

    mujoco.mj_resetData(model, data)
    initial_state = np.tile(initial_state, (nbatch, 1))
    control = np.tile(control, (nbatch, 1, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_infer_nbatch_state(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nstate)
    control = randn(nstep, model.nu)
    state = empty(nbatch, nstep, nstate)
    state, sensordata = rollout.rollout(
        model, data, initial_state, control, state=state
    )

    mujoco.mj_resetData(model, data)
    initial_state = np.tile(initial_state, (nbatch, 1))
    control = np.tile(control, (nbatch, 1, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_infer_nbatch_sensordata(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 5  # number of rollouts
    nstep = 1  # number of steps

    initial_state = randn(nstate)
    control = randn(nstep, model.nu)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    state, sensordata = rollout.rollout(
        model, data, initial_state, control, sensordata=sensordata
    )

    mujoco.mj_resetData(model, data)
    initial_state = np.tile(initial_state, (nbatch, 1))
    control = np.tile(control, (nbatch, 1, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_one_rollout_fixed_ctrl(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 1  # number of rollouts
    nstep = 3  # number of steps

    initial_state = randn(nstate)
    control = randn(model.nu)
    state = empty(nbatch, nstep, nstate)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    rollout.rollout(
        model, data, initial_state, control, state=state, sensordata=sensordata
    )

    control = np.tile(control, (nstep, 1))
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_multi_rollout(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 2  # number of initial states
    nstep = 3  # number of timesteps

    initial_state = randn(nbatch, nstate)
    control = randn(nbatch, nstep, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_multi_model(self, model_name):
    nbatch = 3  # number of initial states and models
    nstep = 3  # number of timesteps

    spec = mujoco.MjSpec.from_string(ALL_MODELS[model_name])

    if len(spec.bodies) > 1:
      model = []
      for i in range(nbatch):
        body = spec.bodies[1]
        assert body.name != 'world'
        body.pos = body.pos + i
        model.append(spec.compile())
    else:
      model = [spec.compile() for _ in range(nbatch)]

    nstate = mujoco.mj_stateSize(model[0], mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model[0])

    initial_state = randn(nbatch, nstate)
    control = randn(nbatch, nstep, model[0].nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_multi_rollout_fixed_ctrl_infer_from_output(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 2  # number of rollouts
    nstep = 3  # number of timesteps

    initial_state = randn(nbatch, nstate)
    control = randn(nbatch, 1, model.nu)
    state = empty(nbatch, nstep, nstate)
    state, sensordata = rollout.rollout(
        model, data, initial_state, control, state=state
    )

    control = np.repeat(control, nstep, axis=1)
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.parameters(ALL_MODELS.keys())
  def test_py_rollout_generalized_control(self, model_name):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 4  # number of rollouts
    nstep = 3  # number of timesteps

    initial_state = randn(nbatch, nstate)

    control_spec = (
        mujoco.mjtState.mjSTATE_CTRL
        | mujoco.mjtState.mjSTATE_QFRC_APPLIED
        | mujoco.mjtState.mjSTATE_XFRC_APPLIED
    )
    ncontrol = mujoco.mj_stateSize(model, control_spec)
    control = randn(nbatch, nstep, ncontrol)

    state, sensordata = rollout.rollout(
        model, data, initial_state, control, control_spec=control_spec
    )

    py_state, py_sensordata = py_rollout(
        model, data, initial_state, control, control_spec=control_spec
    )
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  @parameterized.product(
      model_name=tuple(ALL_MODELS),
      state_spec=(
          mujoco.mjtState.mjSTATE_QPOS | mujoco.mjtState.mjSTATE_QVEL,
          mujoco.mjtState.mjSTATE_FULLPHYSICS | mujoco.mjtState.mjSTATE_CTRL,
          mujoco.mjtState.mjSTATE_INTEGRATION,
      ),
      nthread=(0, 2),
  )
  def test_state_spec(self, model_name, state_spec, nthread):
    model = mujoco.MjModel.from_xml_string(ALL_MODELS[model_name])
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    nstate_out = mujoco.mj_stateSize(model, state_spec)
    data = [mujoco.MjData(model) for _ in range(max(1, nthread))]

    nbatch = 4  # number of rollouts
    nstep = 3  # number of timesteps

    initial_state = randn(nbatch, nstate)
    control_spec = (
        mujoco.mjtState.mjSTATE_CTRL | mujoco.mjtState.mjSTATE_QFRC_APPLIED
    )
    ncontrol = mujoco.mj_stateSize(model, control_spec)
    control = randn(nbatch, nstep, ncontrol)

    state, sensordata = rollout.rollout(
        model,
        data,
        initial_state,
        control,
        control_spec=control_spec,
        state_spec=state_spec,
    )
    self.assertEqual(state.shape, (nbatch, nstep, nstate_out))

    py_state, py_sensordata = py_rollout(
        model,
        data[0],
        initial_state,
        control,
        control_spec=control_spec,
        state_spec=state_spec,
    )
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

    # skip_checks with a preallocated output gives the same result
    state_skip = empty(nbatch, nstep, nstate_out)
    sensordata_skip = empty(nbatch, nstep, model.nsensordata)
    with rollout.Rollout(nthread=nthread) as rollout_:
      rollout_.rollout(
          [model] * nbatch,
          data,
          initial_state,
          control,
          control_spec=control_spec,
          skip_checks=True,
          nstep=nstep,
          state=state_skip,
          sensordata=sensordata_skip,
          state_spec=state_spec,
      )
    np.testing.assert_array_equal(state_skip, py_state)
    np.testing.assert_array_equal(sensordata_skip, py_sensordata)

  @parameterized.parameters(0, 2)
  def test_state_spec_records_applied_control(self, nthread):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = [mujoco.MjData(model) for _ in range(max(1, nthread))]

    nbatch = 3
    nstep = 5
    initial_state = zeros(nbatch, nstate)
    control = randn(nbatch, nstep, model.nu)

    # closed-loop controller that overrides the open-loop controls
    def controller(m, d):
      del m  # unused
      d.ctrl[0] = d.time
      d.ctrl[1] = -d.ctrl[1]

    state_spec = mujoco.mjtState.mjSTATE_TIME | mujoco.mjtState.mjSTATE_CTRL
    previous = mujoco.get_mjcb_control()
    mujoco.set_mjcb_control(controller)
    try:
      state, _ = rollout.rollout(
          model, data, initial_state, control, state_spec=state_spec
      )
    finally:
      mujoco.set_mjcb_control(previous)

    # time is recorded after the step, the control is the one applied during
    # it, so the first control equals the time at the start of that step
    time = state[..., 0]
    applied = state[..., 1:]
    np.testing.assert_array_equal(applied[:, 0, 0], initial_state[:, 0])
    np.testing.assert_array_equal(applied[:, 1:, 0], time[:, :-1])
    np.testing.assert_array_equal(applied[..., 1], -control[..., 1])

  def test_bad_state_spec(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)
    initial_state = zeros(1, nstate)
    bad_spec = 1 << mujoco.mjtState.mjNSTATE.value

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'state_spec contains invalid mjtState bits'
    ):
      rollout.rollout(model, data, initial_state, state_spec=bad_spec)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'state_spec contains invalid mjtState bits'
    ):
      rollout.rollout(
          [model],
          data,
          initial_state,
          skip_checks=True,
          nstep=1,
          state=zeros(1, 1, nstate),
          sensordata=zeros(1, 1, model.nsensordata),
          state_spec=bad_spec,
      )

    # the state output must match state_spec, not mjSTATE_FULLPHYSICS
    state_spec = mujoco.mjtState.mjSTATE_QPOS
    nqpos = mujoco.mj_stateSize(model, state_spec)
    with self.assertRaisesWithLiteralMatch(
        ValueError, f'trailing dimension of state must be {nqpos}, got {nstate}'
    ):
      rollout.rollout(
          model,
          data,
          initial_state,
          state=zeros(1, 2, nstate),
          state_spec=state_spec,
      )

  def test_detect_divergence(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML_DIVERGE)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 4  # number of rollouts
    initial_state = empty(nbatch, nstate)

    # get diverging (0, 2) and non-diverging (1, 3) states
    mujoco.mj_getState(
        model, data, initial_state[0], mujoco.mjtState.mjSTATE_FULLPHYSICS
    )
    mujoco.mj_getState(
        model, data, initial_state[2], mujoco.mjtState.mjSTATE_FULLPHYSICS
    )
    mujoco.mj_resetDataKeyframe(model, data, 0)  # keyframe 0 does not diverge
    mujoco.mj_getState(
        model, data, initial_state[1], mujoco.mjtState.mjSTATE_FULLPHYSICS
    )
    mujoco.mj_getState(
        model, data, initial_state[3], mujoco.mjtState.mjSTATE_FULLPHYSICS
    )

    nstep = 10000  # divergence after ~15s, timestep = 2e-3

    state = randn(nbatch, nstep, nstate)

    rollout.rollout(model, data, initial_state, state=state)

    # initial_state[0,2] diverged, final timesteps are identical
    assert state[0][-1][0] == state[0][-2][0]
    assert state[2][-1][0] == state[2][-2][0]

    # initial_state[1,3] did not diverge, final timesteps are different
    assert state[1][-1][0] != state[1][-2][0]
    assert state[3][-1][0] != state[3][-2][0]

  # ----------------------------- test threaded operation

  def test_threading(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    num_workers = 32
    nbatch = 100
    nstep = 5
    initial_state = randn(nbatch, nstate)
    state = empty(nbatch, nstep, nstate)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    control = randn(nbatch, nstep, model.nu)

    thread_local = threading.local()

    def thread_initializer():
      thread_local.data = mujoco.MjData(model)

    model_list = [copy.copy(model) for _ in range(nbatch)]

    def call_rollout(initial_state, control, state, sensordata):
      rollout.rollout(
          model_list,
          [thread_local.data],
          initial_state,
          control,
          skip_checks=True,
          nstep=nstep,
          state=state,
          sensordata=sensordata,
      )

    n = nbatch // num_workers  # integer division
    chunks = []  # a list of tuples, one per worker
    for i in range(num_workers - 1):
      chunks.append((
          initial_state[i * n : (i + 1) * n],
          control[i * n : (i + 1) * n],
          state[i * n : (i + 1) * n],
          sensordata[i * n : (i + 1) * n],
      ))

    # last chunk, absorbing the remainder:
    chunks.append((
        initial_state[(num_workers - 1) * n :],
        control[(num_workers - 1) * n :],
        state[(num_workers - 1) * n :],
        sensordata[(num_workers - 1) * n :],
    ))

    with concurrent.futures.ThreadPoolExecutor(
        max_workers=num_workers, initializer=thread_initializer
    ) as executor:
      futures = []
      for chunk in chunks:
        futures.append(executor.submit(call_rollout, *chunk))
      for future in concurrent.futures.as_completed(futures):
        future.result()

    data = mujoco.MjData(model)
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  def test_threading_native(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    num_workers = 32
    nbatch = 100
    nstep = 5
    initial_state = randn(nbatch, nstate)
    state = empty(nbatch, nstep, nstate)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    control = randn(nbatch, nstep, model.nu)

    model_list = [copy.copy(model) for _ in range(nbatch)]
    data_list = [mujoco.MjData(model) for _ in range(num_workers)]

    rollout.rollout(
        model_list,
        data_list,
        initial_state,
        control,
        nstep=nstep,
        state=state,
        sensordata=sensordata,
    )

    data = mujoco.MjData(model)
    py_state, py_sensordata = py_rollout(model, data, initial_state, control)
    np.testing.assert_array_equal(state, py_state)
    np.testing.assert_array_equal(sensordata, py_sensordata)

  def test_threading_native_persistent_object(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    num_workers = 32
    nbatch = 100
    nstep = 5
    initial_state = randn(nbatch, nstate)
    state = empty(nbatch, nstep, nstate)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    control = randn(nbatch, nstep, model.nu)

    model_list = [copy.copy(model) for _ in range(nbatch)]
    data_list = [mujoco.MjData(model) for _ in range(num_workers)]

    with rollout.Rollout(nthread=num_workers) as rollout_:
      for _ in range(2):
        rollout_.rollout(
            model_list,
            data_list,
            initial_state,
            control,
            nstep=nstep,
            state=state,
            sensordata=sensordata,
        )

      data = mujoco.MjData(model)
      py_state, py_sensordata = py_rollout(model, data, initial_state, control)
      np.testing.assert_array_equal(state, py_state)
      np.testing.assert_array_equal(sensordata, py_sensordata)

    rollout_ = rollout.Rollout(nthread=num_workers)
    for _ in range(2):
      rollout_.rollout(
          model_list,
          data_list,
          initial_state,
          control,
          nstep=nstep,
          state=state,
          sensordata=sensordata,
      )

      data = mujoco.MjData(model)
      py_state, py_sensordata = py_rollout(model, data, initial_state, control)
      np.testing.assert_array_equal(state, py_state)
      np.testing.assert_array_equal(sensordata, py_sensordata)
    rollout_.close()

  def test_threading_native_persistent_function(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    num_workers = 32
    nbatch = 100
    nstep = 5
    initial_state = randn(nbatch, nstate)
    state = empty(nbatch, nstep, nstate)
    sensordata = empty(nbatch, nstep, model.nsensordata)
    control = randn(nbatch, nstep, model.nu)

    model_list = [copy.copy(model) for _ in range(nbatch)]
    data_list = [mujoco.MjData(model) for _ in range(num_workers)]

    for _ in range(2):
      rollout.rollout(
          model_list,
          data_list,
          initial_state,
          control,
          nstep=nstep,
          state=state,
          sensordata=sensordata,
          persistent_pool=True,
      )

      data = mujoco.MjData(model)
      py_state, py_sensordata = py_rollout(model, data, initial_state, control)
      np.testing.assert_array_equal(state, py_state)
      np.testing.assert_array_equal(sensordata, py_sensordata)
    rollout.shutdown_persistent_pool()

  # ---------------------------- test advanced operation

  def test_warmstart(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    # take one step, save the state
    state0 = zeros(nstate)
    control = zeros(model.nu)
    state1, _ = step(model, data, state0, control)

    # save qacc_warmstart
    initial_warmstart = data.qacc_warmstart.copy()

    # take one more step (uses correct warmstart)
    state2, _ = step(model, data, state1[0], control)

    # take step using rollout, don't take warmstart into account
    state, _ = rollout.rollout(model, data, state1[0], control)

    # assert that stepping without warmstarts is not exact
    np.testing.assert_raises(
        AssertionError, np.testing.assert_array_equal, state, state2
    )

    # take step using rollout, take warmstart into account
    state, _ = rollout.rollout(
        model, data, state1, control, initial_warmstart=initial_warmstart
    )

    # assert exact equality
    np.testing.assert_array_equal(state, np.expand_dims(state2, axis=0))

  def test_mocap(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML_MOCAP)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    initial_state = zeros(nstate)

    control_spec = (
        mujoco.mjtState.mjSTATE_MOCAP_POS | mujoco.mjtState.mjSTATE_MOCAP_QUAT
    )

    pos1 = np.array((1.0, 2.0, 3.0), dtype=DTYPE)
    quat1 = np.array((1.0, 2.0, 3.0, 4.0), dtype=DTYPE)
    quat1 /= np.linalg.norm(quat1)
    pos2 = np.array((2.0, 3.0, 4.0), dtype=DTYPE)
    quat2 = np.array((2.0, 3.0, 4.0, 5.0), dtype=DTYPE)
    quat2 /= np.linalg.norm(quat2)
    control = np.hstack((pos1, pos2, quat1, quat2))

    _, sensordata = rollout.rollout(
        model, data, initial_state, control, control_spec=control_spec
    )

    np.testing.assert_array_almost_equal(sensordata[0][0][:3], pos1)
    np.testing.assert_array_almost_equal(sensordata[0][0][3:], quat1)

  # ---------------------------- test correctness

  def test_intercept_mj_errors(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 1
    nstep = 3

    initial_state = zeros(nbatch, nstate)
    ctrl = zeros(nbatch, nstep, model.nu)

    model.opt.solver = 10  # invalid solver type
    with self.assertRaisesWithLiteralMatch(
        mujoco.FatalError, 'mj_fwdConstraint: unknown solver type 10'
    ):
      rollout.rollout(model, data, initial_state, ctrl)

  def test_invalid(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 1

    initial_state = zeros(nbatch, nstate)

    control = 'string'
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'control must be a numpy array or float'
    ):
      rollout.rollout(model, data, initial_state, control)

    control = zeros(2, 3, 4, 5)
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'control can have at most 3 dimensions'
    ):
      rollout.rollout(model, data, initial_state, control)

  def test_nstep_zero_and_negative(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    nbatch = 4
    initial_state = zeros(nbatch, nstate)

    for data in (
        mujoco.MjData(model),
        [mujoco.MjData(model), mujoco.MjData(model)],
    ):
      state, sensordata = rollout.rollout(
          model, data, initial_state, nstep=0
      )
      self.assertEqual(state.shape, (nbatch, 0, nstate))
      self.assertEqual(sensordata.shape, (nbatch, 0, model.nsensordata))

      state_ctrl, sensordata_ctrl = rollout.rollout(
          model, data, initial_state, zeros(model.nu), nstep=0
      )
      self.assertEqual(state_ctrl.shape, (nbatch, 0, nstate))
      self.assertEqual(sensordata_ctrl.shape, (nbatch, 0, model.nsensordata))

    data = mujoco.MjData(model)
    with self.assertRaisesRegex(ValueError, 'dimension 1 inferred as 0'):
      rollout.rollout(
          model, data, initial_state, zeros(nbatch, 3, model.nu), nstep=0
      )

    for bad_nstep in (-1, 1.5, False):
      with self.assertRaises(ValueError):
        rollout.rollout(model, data, initial_state, nstep=bad_nstep)

    with self.assertRaisesRegex(ValueError, 'nstep must be non-negative'):
      rollout.rollout(
          [model] * nbatch,
          [data],
          initial_state,
          nstep=-1,
          skip_checks=True,
      )

  def test_explicit_single_step(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    data = mujoco.MjData(model)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    initial_state = zeros(nstate)
    control = zeros(3, model.nu)

    with self.assertRaisesRegex(ValueError, 'dimension 1 inferred as 1'):
      rollout.rollout(model, data, initial_state, control, nstep=1)

    # With no explicit step count, infer it from the control trajectory.
    state, _ = rollout.rollout(model, data, initial_state, control)
    self.assertEqual(state.shape, (1, 3, nstate))

    state, _ = rollout.rollout(
        model, data, initial_state, control[:1], nstep=1
    )
    self.assertEqual(state.shape, (1, 1, nstate))

  def test_chunk_size_validation(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    nbatch = 4
    initial_state = zeros(nbatch, nstate)
    threaded_data = [mujoco.MjData(model), mujoco.MjData(model)]

    for bad_chunk in (0, -1, 1.5, False):
      with self.assertRaises(ValueError):
        rollout.rollout(
            model, threaded_data, initial_state, chunk_size=bad_chunk
        )

    for bad_chunk in (0, -1):
      with self.assertRaisesRegex(
          ValueError, 'chunk_size must be a positive integer'
      ):
        rollout.rollout(
            [model] * nbatch,
            threaded_data,
            initial_state,
            nstep=2,
            state=empty(nbatch, 2, nstate),
            sensordata=empty(nbatch, 2, model.nsensordata),
            chunk_size=bad_chunk,
            skip_checks=True,
        )

  def test_scalar_float_inputs(self):
    xml_1d = """
    <mujoco>
      <worldbody>
        <body>
          <joint name="j" type="slide"/>
          <geom size="0.1"/>
        </body>
      </worldbody>
      <actuator>
        <motor joint="j"/>
      </actuator>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml_1d)
    data = mujoco.MjData(model)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    initial_state = zeros(1, nstate)

    state_float, _ = rollout.rollout(
        model, data, initial_state, control=0.5, initial_warmstart=0.25, nstep=3
    )
    state_array, _ = rollout.rollout(
        model,
        data,
        initial_state,
        control=np.array([0.5], dtype=DTYPE),
        initial_warmstart=np.array([0.25], dtype=DTYPE),
        nstep=3,
    )
    np.testing.assert_array_equal(state_float, state_array)

    model_2u = mujoco.MjModel.from_xml_string(TEST_XML)
    data_2u = mujoco.MjData(model_2u)
    nstate_2u = mujoco.mj_stateSize(
        model_2u, mujoco.mjtState.mjSTATE_FULLPHYSICS
    )
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'trailing dimension of control must be 2, got 1'
    ):
      rollout.rollout(model_2u, data_2u, zeros(1, nstate_2u), control=0.5)

  def test_threadpool_rejected(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = [mujoco.MjData(model) for _ in range(2)]
    mujoco.mju_threadpool(data[1], 2)
    initial_state = zeros(4, nstate)
    with self.assertRaisesRegex(ValueError, r'data\[1\] has a thread pool'):
      rollout.rollout(model, data, initial_state)
    with self.assertRaisesRegex(ValueError, r'data\[0\] has a thread pool'):
      rollout.rollout(model, data[1], initial_state)

  def test_bad_sizes(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nbatch = 1
    nstep = 3

    initial_state = randn(nbatch, nstate + 1)
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'trailing dimension of initial_state must be 6, got 7'
    ):
      rollout.rollout(model, data, initial_state)

    initial_state = randn(nbatch, nstate)
    control = randn(1, nstep, model.nu + 1)
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'trailing dimension of control must be 2, got 3'
    ):
      rollout.rollout(model, data, initial_state, control)

    control = randn(nbatch, nstep, model.nu)
    state = randn(nbatch, nstep + 1, nstate)  # incompatible nstep
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'dimension 1 inferred as 3 but state has 4'
    ):
      rollout.rollout(model, data, initial_state, control, state=state)

    initial_state = randn(nbatch, nstate)
    control = randn(nbatch, nstep, model.nu)
    bad_spec = mujoco.mjtState.mjSTATE_ACT
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'control_spec can only contain bits in mjSTATE_USER'
    ):
      rollout.rollout(
          model, data, initial_state, control, control_spec=bad_spec
      )

  @parameterized.product(
      nthread=(1, 2),
      control_spec=(mujoco.mjtState.mjSTATE_CTRL, mujoco.mjtState.mjSTATE_USER),
      xml=(TEST_XML, TEST_XML_MOCAP),
  )
  def test_no_control_is_stateless(self, nthread, control_spec, xml):
    model = mujoco.MjModel.from_xml_string(xml)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = [mujoco.MjData(model) for _ in range(nthread)]
    initial_state = randn(4, nstate)
    expected = rollout.rollout(
        model, data, initial_state, nstep=3, control_spec=control_spec
    )
    for d in data:
      d.ctrl[:] = randn(model.nu)
      d.qfrc_applied[:] = randn(model.nv)
      d.xfrc_applied[:] = randn(model.nbody, 6)
      d.mocap_pos[:] = randn(model.nmocap, 3)
      d.mocap_quat[:] = randn(model.nmocap, 4)
      d.eq_active[:] = 1 - model.eq_active0
    actual = rollout.rollout(
        model, data, initial_state, nstep=3, control_spec=control_spec
    )
    for want, got in zip(expected, actual):
      np.testing.assert_array_equal(want, got)

  @parameterized.parameters(False, True)
  def test_unspecified_userdata_is_reset(self, provide_control):
    model = mujoco.MjModel.from_xml_string(
        TEST_XML.replace('<worldbody>', '<size nuserdata="2"/><worldbody>')
    )
    data = mujoco.MjData(model)
    data.userdata[:] = [1, 2]
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    control = zeros(model.nu) if provide_control else None
    rollout.rollout(model, data, zeros(nstate), control)
    np.testing.assert_array_equal(data.userdata, zeros(model.nuserdata))

  def test_no_control_resets_quaternion_ctrl_to_identity(self):
    xml = """
    <mujoco>
      <worldbody>
        <body>
          <joint name="ball" type="ball"/>
          <geom size="0.1"/>
        </body>
      </worldbody>
      <actuator>
        <orientation joint="ball" kp="10" input="quat"/>
      </actuator>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.ctrl[:] = [0, 1, 0, 0]
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    state0 = zeros(nstate)
    mujoco.mj_getState(model, data, state0, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    rollout.rollout(model, data, state0, nstep=1)
    np.testing.assert_array_equal(data.ctrl, [1, 0, 0, 0])

  def test_mismatched_data_layout_rejected(self):
    model_userdata = mujoco.MjModel.from_xml_string(
        TEST_XML.replace('<worldbody>', '<size nuserdata="4"/><worldbody>')
    )
    model_plain = mujoco.MjModel.from_xml_string(TEST_XML)
    data_plain = mujoco.MjData(model_plain)
    nstate = mujoco.mj_stateSize(
        model_userdata, mujoco.mjtState.mjSTATE_FULLPHYSICS
    )
    with self.assertRaisesRegex(ValueError, r'data\[0\].*mjData layout'):
      rollout.rollout(model_userdata, data_plain, zeros(1, nstate), nstep=1)
    with self.assertRaisesRegex(ValueError, r'model\[1\].*mjData layout'):
      rollout.rollout(
          [model_userdata, model_plain],
          mujoco.MjData(model_userdata),
          zeros(2, nstate),
          nstep=1,
      )

  def test_mismatched_plugin_config_rejected(self):
    plugin_xml = """
    <mujoco>
      <extension>
        <plugin plugin="mujoco.pid"/>
      </extension>
      <worldbody>
        <body pos="0 0 1">
          <joint name="j" type="slide" axis="0 0 1"/>
          <geom size=".1"/>
        </body>
      </worldbody>
      <actuator>
        <plugin plugin="mujoco.pid" joint="j" actdim="0">
          <config key="kp" value="{kp}"/>
        </plugin>
      </actuator>
    </mujoco>
    """
    model_a = mujoco.MjModel.from_xml_string(plugin_xml.format(kp='10'))
    model_b = mujoco.MjModel.from_xml_string(plugin_xml.format(kp='20'))
    data_b = mujoco.MjData(model_b)
    nstate = mujoco.mj_stateSize(model_a, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    with self.assertRaisesRegex(ValueError, r'data\[0\].*mjData layout'):
      rollout.rollout(model_a, data_b, zeros(1, nstate), nstep=1)
    with self.assertRaisesRegex(ValueError, r'model\[1\].*mjData layout'):
      rollout.rollout(
          [model_a, model_b],
          mujoco.MjData(model_a),
          zeros(2, nstate),
          nstep=1,
      )

  @parameterized.parameters(0, 1)
  def test_empty_batch(self, nstep):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    data = mujoco.MjData(model)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    state, sensordata = rollout.rollout(
        model, data, zeros(0, nstate), nstep=nstep
    )
    self.assertEqual(state.shape, (0, nstep, nstate))
    self.assertEqual(sensordata.shape, (0, nstep, model.nsensordata))

  def test_none_element_in_model_or_data_rejected(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    data = mujoco.MjData(model)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    with self.assertRaisesRegex(TypeError, r'data\[0\].*MjData'):
      rollout.rollout(model, [None], zeros(1, nstate), nstep=1)
    with self.assertRaisesRegex(TypeError, r'model\[0\].*MjModel'):
      rollout.rollout([None], data, zeros(1, nstate), nstep=1, skip_checks=True)

  def test_stateless(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    # step with a clean mjData
    initial_state = randn(nstate)
    control = randn(3, 3, model.nu)
    state, sensordata = rollout.rollout(model, data, initial_state, control)

    # fill user fields with random values
    for attr in [
        'ctrl',
        'qfrc_applied',
        'xfrc_applied',
        'mocap_pos',
        'mocap_quat',
    ]:
      setattr(data, attr, randn(*getattr(data, attr).shape))

    # roll out again
    state2, sensordata2 = rollout.rollout(model, data, initial_state, control)

    # assert that we still get the same outputs
    np.testing.assert_array_equal(state, state2)
    np.testing.assert_array_equal(sensordata, sensordata2)

  def test_length_one_model_list(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    initial_state = randn(nstate)
    control = randn(3, 3, model.nu)

    state, sensordata = rollout.rollout(model, data, initial_state, control)
    state2, sensordata2 = rollout.rollout([model], data, initial_state, control)

    # assert that we get same outputs
    np.testing.assert_array_equal(state, state2)
    np.testing.assert_array_equal(sensordata, sensordata2)

  def test_data_sizes(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    initial_state = randn(nstate)
    control = randn(3, 3, model.nu)

    # Test passing empty lists for data
    with self.assertRaisesWithLiteralMatch(
        ValueError, 'The list of data instances is empty'
    ):
      rollout.rollout(model, [], initial_state, control)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'The list of data instances is empty'
    ):
      with rollout.Rollout(nthread=0) as rollout_:
        rollout_.rollout(model, [], initial_state, control)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'The list of data instances is empty'
    ):
      with rollout.Rollout(nthread=1) as rollout_:
        rollout_.rollout(model, [], initial_state, control)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'The list of data instances is empty'
    ):
      with rollout.Rollout(nthread=2) as rollout_:
        rollout_.rollout(model, [], initial_state, control)

    # Test checking that len(data) equals nthread
    with self.assertRaisesWithLiteralMatch(
        ValueError,
        'More than one data instance passed but rollout is configured to run on'
        ' main thread',
    ):
      with rollout.Rollout(nthread=0) as rollout_:
        rollout_.rollout(
            model, [copy.copy(data) for _ in range(2)], initial_state, control
        )

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'Length of data: 1 not equal to nthread: 2'
    ):
      with rollout.Rollout(nthread=2) as rollout_:
        rollout_.rollout(model, data, initial_state, control)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'Length of data: 1 not equal to nthread: 2'
    ):
      with rollout.Rollout(nthread=2) as rollout_:
        rollout_.rollout(model, [data], initial_state, control)

    with self.assertRaisesWithLiteralMatch(
        ValueError, 'Length of data: 3 not equal to nthread: 2'
    ):
      with rollout.Rollout(nthread=2) as rollout_:
        rollout_.rollout(
            model, [copy.copy(data) for _ in range(3)], initial_state, control
        )

  @absltest.skip(reason='Takes a long time to run')
  def test_large_state(self):
    model = mujoco.MjModel.from_xml_string(TEST_XML)
    nstate = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    data = mujoco.MjData(model)

    nthread = os.cpu_count()
    nbatch = nthread

    nstep = ((2**31) // (nstate * nbatch)) + 2
    assert nstep * nstate * nbatch > 2**31

    initial_state = randn(nbatch, nstate)
    rollout.rollout(
        model,
        [copy.copy(data) for _ in range(nthread)],
        initial_state,
        nstep=nstep,
    )


# -------------- Python implementation of rollout functionality ----------------


def get_state(model, data, state_spec=mujoco.mjtState.mjSTATE_FULLPHYSICS):
  nstate = mujoco.mj_stateSize(model, state_spec)
  state = empty(nstate)
  mujoco.mj_getState(model, data, state, state_spec)
  return state.reshape((1, nstate))


def step(
    model,
    data,
    state,
    control,
    control_spec=mujoco.mjtState.mjSTATE_CTRL,
    state_spec=mujoco.mjtState.mjSTATE_FULLPHYSICS,
):
  if state is not None:
    mujoco.mj_setState(model, data, state, mujoco.mjtState.mjSTATE_FULLPHYSICS)
  mujoco.mj_setState(model, data, control, control_spec)
  mujoco.mj_step(model, data)
  return (get_state(model, data, state_spec), data.sensordata)


def one_rollout(
    model,
    data,
    initial_state,
    control,
    control_spec=mujoco.mjtState.mjSTATE_CTRL,
    state_spec=mujoco.mjtState.mjSTATE_FULLPHYSICS,
):
  nstep = control.shape[0]
  nstate = mujoco.mj_stateSize(model, state_spec)
  state = empty(nstep, nstate)
  sensordata = empty(nstep, model.nsensordata)

  mujoco.mj_resetData(model, data)
  for t in range(nstep):
    state[t], sensordata[t] = step(
        model,
        data,
        initial_state if t == 0 else None,
        control[t],
        control_spec,
        state_spec,
    )
  return state, sensordata


def ensure_2d(arg):
  if arg is None:
    return None
  else:
    return np.ascontiguousarray(np.atleast_2d(arg), dtype=DTYPE)


def ensure_3d(arg):
  if arg is None:
    return None
  else:
    # np.atleast_3d adds both leading and trailing dims, we want only leading
    if arg.ndim == 0:
      arg = arg[np.newaxis, np.newaxis, np.newaxis, ...]
    elif arg.ndim == 1:
      arg = arg[np.newaxis, np.newaxis, ...]
    elif arg.ndim == 2:
      arg = arg[np.newaxis, ...]
    return np.ascontiguousarray(arg, dtype=DTYPE)


def py_rollout(
    model,
    data,
    initial_state,
    control,
    control_spec=mujoco.mjtState.mjSTATE_CTRL,
    state_spec=mujoco.mjtState.mjSTATE_FULLPHYSICS,
):
  initial_state = ensure_2d(initial_state)
  control = ensure_3d(control)
  nbatch = initial_state.shape[0]
  nstep = control.shape[1]

  if isinstance(model, mujoco.MjModel):
    model = [copy.copy(model) for _ in range(nbatch)]

  nstate = mujoco.mj_stateSize(model[0], state_spec)

  state = empty(nbatch, nstep, nstate)
  sensordata = empty(nbatch, nstep, model[0].nsensordata)
  for r in range(nbatch):
    state_r, sensordata_r = one_rollout(
        model[r], data, initial_state[r], control[r], control_spec, state_spec
    )
    state[r] = state_r
    sensordata[r] = sensordata_r
  return state, sensordata


if __name__ == '__main__':
  absltest.main()
