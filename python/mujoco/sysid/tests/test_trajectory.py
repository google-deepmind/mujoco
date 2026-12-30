# Copyright 2026 DeepMind Technologies Limited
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
"""Tests for the SystemTrajectory class."""

from unittest import mock

import mujoco
from mujoco import rollout
from mujoco.sysid._src import timeseries
from mujoco.sysid._src.trajectory import create_initial_state
from mujoco.sysid._src.trajectory import ModelSequences
from mujoco.sysid._src.trajectory import sysid_rollout
from mujoco.sysid._src.trajectory import SystemTrajectory
import numpy as np
import pytest


@pytest.fixture
def mock_model():
  model = mock.Mock(spec=mujoco.MjModel)
  model.nsensordata = 2
  model.nu = 1
  model.nq = 1
  model.nv = 1
  return model


@pytest.fixture
def sample_trajectory(mock_model):
  """Create a sample SystemTrajectory for testing."""
  with mock.patch.object(
      SystemTrajectory, "check_compatible", return_value=None
  ):
    times = np.array([0.0, 1.0, 2.0])
    control_mapping = {"ctrl1": (timeseries.SignalType.MjCtrl, np.array([0]))}
    sensordata_mapping = {
        "sensor1": (timeseries.SignalType.MjSensor, np.array([0])),
        "sensor2": (timeseries.SignalType.MjSensor, np.array([1])),
    }
    state_mapping = {
        "qpos1": (timeseries.SignalType.MjStateQPos, np.array([0]))
    }

    control = timeseries.TimeSeries(
        times=times,
        data=np.array([[1.0], [2.0], [3.0]]),
        signal_mapping=control_mapping,
    )
    sensordata = timeseries.TimeSeries(
        times=times,
        data=np.array([[0.1, 0.2], [0.3, 0.4], [0.5, 0.6]]),
        signal_mapping=sensordata_mapping,
    )
    state = timeseries.TimeSeries(
        times=times,
        data=np.array([[0.01], [0.02], [0.03]]),
        signal_mapping=state_mapping,
    )

    traj = SystemTrajectory(
        model=mock_model,
        control=control,
        sensordata=sensordata,
        initial_state=np.array([0.0]),
        state=state,
    )
    yield traj, control_mapping, sensordata_mapping, state_mapping


@pytest.mark.parametrize("names", ["only_one", ["extra", "unexpected"]])
def test_model_sequences_rejects_mismatched_names(names):
  spec = mujoco.MjSpec.from_string("<mujoco/>")
  model = spec.compile()
  signal = timeseries.TimeSeries(np.array([0.0]), np.empty((1, 0)))
  initial_state = np.zeros(
      mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS.value)
  )
  count = 2 if isinstance(names, str) else 1
  with pytest.raises(ValueError, match="sequence_name"):
    ModelSequences(
        "model",
        spec,
        names,
        [initial_state] * count,
        [signal] * count,
        [signal] * count,
    )


def test_save_and_load_with_signal_mapping(
    sample_trajectory, mock_model, tmp_path
):
  """Saving and loading a trajectory preserves all signal mappings (control, sensor, state)."""
  traj, control_mapping, sensordata_mapping, state_mapping = sample_trajectory

  path = tmp_path / "test_traj.npz"
  traj.save_to_disk(path)

  with mock.patch.object(
      SystemTrajectory, "check_compatible", return_value=None
  ):
    loaded = SystemTrajectory.load_from_disk(path, mock_model)

  ctrl_map = loaded.control.signal_mapping
  assert ctrl_map is not None
  assert ctrl_map.keys() == control_mapping.keys()
  for key in control_mapping:
    assert ctrl_map[key][0] == control_mapping[key][0]
    np.testing.assert_array_equal(ctrl_map[key][1], control_mapping[key][1])

  sensor_map = loaded.sensordata.signal_mapping
  assert sensor_map is not None
  assert sensor_map.keys() == sensordata_mapping.keys()
  for key in sensordata_mapping:
    assert sensor_map[key][0] == sensordata_mapping[key][0]
    np.testing.assert_array_equal(
        sensor_map[key][1], sensordata_mapping[key][1]
    )

  assert loaded.state is not None
  state_map = loaded.state.signal_mapping
  assert state_map is not None
  assert state_map.keys() == state_mapping.keys()
  for key in state_mapping:
    assert state_map[key][0] == state_mapping[key][0]
    np.testing.assert_array_equal(state_map[key][1], state_mapping[key][1])


def test_get_sensordata_slice_interleaved(sample_trajectory):
  """Interleaved and absent joint sensors are sliced by actual address."""
  xml = """
  <mujoco>
    <worldbody>
      <body>
        <joint name="j"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="j"/>
      <jointvel joint="j"/>
      <jointpos joint="j"/>
    </sensor>
  </mujoco>
  """
  model = mujoco.MjModel.from_xml_string(xml)
  values = np.arange(9).reshape(3, 3)
  traj, *_ = sample_trajectory
  traj = traj.replace(
      model=model,
      sensordata=timeseries.TimeSeries(traj.sensordata.times, values),
  )
  np.testing.assert_array_equal(
      traj.get_sensordata_slice("joint_pos"), values[:, [0, 2]]
  )
  assert traj.get_sensordata_slice("joint_torque").shape == (3, 0)


def test_create_initial_state(box_model):
  """The initial MuJoCo state (qpos, qvel, act) is packed into a flat vector for rollout."""
  qpos = np.zeros(box_model.nq)
  qvel = np.zeros(box_model.nv)
  state = create_initial_state(box_model, qpos, qvel)
  expected_size = mujoco.mj_stateSize(
      box_model, mujoco.mjtState.mjSTATE_FULLPHYSICS
  )
  assert state.shape == (expected_size,)


def test_create_initial_state_wrong_qpos(box_model):
  """Wrong-sized qpos is caught early rather than causing a silent rollout bug."""
  with pytest.raises(ValueError, match="qpos"):
    create_initial_state(box_model, np.zeros(999))


def test_create_initial_state_with_names():
  """Named mapping places qpos/qvel into correct slots for a subset of joints."""
  xml = """
  <mujoco>
    <worldbody>
      <body name="box" pos="0 0 1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
      <body>
        <joint name="h1" type="hinge"/>
        <geom size="0.1" mass="1"/>
        <body>
          <joint name="h2" type="hinge"/>
          <geom size="0.1" mass="1"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  """
  model = mujoco.MjModel.from_xml_string(xml)
  data = mujoco.MjData(model)

  # Map only the two hinge joints by name, leaving the free body at defaults.
  qpos_subset = np.array([1.1, 2.2])
  qvel_subset = np.array([3.3, 4.4])
  state = create_initial_state(
      model, qpos_subset, qvel_subset,
      qpos_names=["h1_qpos", "h2_qpos"],
      qvel_names=["h1_qvel", "h2_qvel"],
  )

  # Unpack the state to verify values ended up in the right slots.
  mujoco.mj_setState(
      model, data, state, mujoco.mjtState.mjSTATE_FULLPHYSICS.value
  )
  # Free body qpos (indices 0-6) should be at model defaults.
  # Hinge joints at qposadr 7 and 8.
  np.testing.assert_allclose(data.qpos[7], 1.1)
  np.testing.assert_allclose(data.qpos[8], 2.2)
  # Hinge joints at dofadr 6 and 7.
  np.testing.assert_allclose(data.qvel[6], 3.3)
  np.testing.assert_allclose(data.qvel[7], 4.4)


def test_create_initial_state_multidof_names():
  """Named mapping supports joints with state width > 1 (freejoint, ball)."""
  xml = """
  <mujoco>
    <worldbody>
      <body name="box" pos="0 0 1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
      <body>
        <joint name="b1" type="ball"/>
        <geom size="0.1" mass="1"/>
        <body>
          <joint name="h1" type="hinge"/>
          <geom size="0.1" mass="1"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  """
  model = mujoco.MjModel.from_xml_string(xml)
  data = mujoco.MjData(model)

  # box: freejoint (7 qpos, 6 qvel); b1: ball (4 qpos, 3 qvel); h1: hinge (1, 1)
  qpos_subset = np.array(
      [0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.5]
  )
  qvel_subset = np.array([0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.1, 0.2, 0.3, 2.5])
  state = create_initial_state(
      model,
      qpos_subset,
      qvel_subset,
      qpos_names=["box_qpos", "b1_qpos", "h1_qpos"],
      qvel_names=["box_qvel", "b1_qvel", "h1_qvel"],
  )

  mujoco.mj_setState(
      model, data, state, mujoco.mjtState.mjSTATE_FULLPHYSICS.value
  )
  np.testing.assert_allclose(data.qpos, qpos_subset)
  np.testing.assert_allclose(data.qvel, qvel_subset)

  with pytest.raises(ValueError, match="Expected qpos to have shape 12"):
    create_initial_state(
        model,
        np.zeros(3),
        qpos_names=["box_qpos", "b1_qpos", "h1_qpos"],
    )


def test_split(sample_trajectory):
  """A long trajectory can be split into smaller chunks for batched optimization."""
  traj, *_ = sample_trajectory
  chunks = traj.split(chunk_size=1)
  assert len(chunks) == 3
  assert len(chunks[0].sensordata) == 1
  for chunk in chunks:
    assert chunk.control.signal_mapping == traj.control.signal_mapping
    assert chunk.sensordata.signal_mapping == traj.sensordata.signal_mapping
    assert chunk.state is not None and traj.state is not None
    assert chunk.state.signal_mapping == traj.state.signal_mapping


@pytest.mark.parametrize("chunk_size", [0, -1])
def test_split_rejects_nonpositive_chunk_sizes(sample_trajectory, chunk_size):
  """Splitting with a zero or negative chunk size raises ValueError."""
  traj, _, _, _ = sample_trajectory
  with pytest.raises(ValueError, match="chunk_size must be positive"):
    traj.split(chunk_size)


def test_check_compatible_sensor_mismatch(box_model):
  """Mismatched sensor dimensions between data and model are caught before rollout."""
  times = np.array([0.0, 0.01, 0.02])
  sensordata = timeseries.TimeSeries(times, np.ones((3, 5)))
  control = timeseries.TimeSeries(times, np.ones((3, box_model.nu)))
  initial_state = np.zeros(
      mujoco.mj_stateSize(box_model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
  )
  traj = SystemTrajectory(
      model=box_model,
      control=control,
      sensordata=sensordata,
      initial_state=initial_state,
      state=None,
  )
  with pytest.raises(ValueError, match="Sensor data dimension"):
    traj.check_compatible()


@pytest.mark.parametrize(
    ("model_input", "state_input", "control_input"),
    [
        ("single", "vector", "single"),
        ("single", "batched", "batched"),
        ("single", "vector", "batched"),
        ("single", "singleton", "batched"),
        ("single", "batched", "single"),
        ("single", "batched", "singleton"),
        ("singleton", "batched", "batched"),
        ("batched", "vector", "single"),
        ("batched", "batched", "batched"),
    ],
)
def test_sysid_rollout_broadcasts_inputs(
    model_input, state_input, control_input
):
  """Broadcast rollout inputs retain the matching trajectory metadata."""
  models = [mujoco.MjModel.from_xml_string(f"""
      <mujoco>
        <option timestep="0.01" gravity="0 0 0"/>
        <worldbody>
          <body>
            <joint name="slide" type="slide" axis="1 0 0"/>
            <geom size="0.1" mass="{mass}"/>
          </body>
        </worldbody>
        <actuator><motor name="motor" joint="slide"/></actuator>
        <sensor><jointpos name="position" joint="slide"/></sensor>
      </mujoco>
      """) for mass in (1.0, 2.0)]
  initial_states = np.stack([
      create_initial_state(models[0], np.array([position]))
      for position in (0.1, 0.2)
  ])
  times = np.arange(5) * models[0].opt.timestep
  controls = [
      timeseries.TimeSeries(times, np.full((len(times), 1), force))
      for force in (0.5, 1.0)
  ]
  model_arg = {
      "single": models[0],
      "singleton": models[:1],
      "batched": models,
  }[model_input]
  state_arg = {
      "vector": initial_states[0],
      "singleton": initial_states[:1],
      "batched": initial_states,
  }[state_input]
  control_arg = {
      "single": controls[0],
      "singleton": controls[:1],
      "batched": controls,
  }[control_input]

  actual = sysid_rollout(
      model_arg, mujoco.MjData(models[0]), control_arg, state_arg
  )

  nbatch = 2 if "batched" in (model_input, state_input, control_input) else 1
  assert len(actual) == nbatch
  for i, actual_traj in enumerate(actual):
    model = models[i if model_input == "batched" else 0]
    initial_state = initial_states[i if state_input == "batched" else 0]
    control = controls[i if control_input == "batched" else 0]
    expected = sysid_rollout(
        model, mujoco.MjData(model), control, initial_state
    )[0]

    assert actual_traj.model is model
    np.testing.assert_array_equal(actual_traj.initial_state, initial_state)
    np.testing.assert_array_equal(actual_traj.control.times, control.times)
    np.testing.assert_array_equal(actual_traj.control.data, control.data)
    assert actual_traj.state is not None and expected.state is not None
    np.testing.assert_array_equal(actual_traj.state.data, expected.state.data)
    np.testing.assert_array_equal(
        actual_traj.sensordata.data, expected.sensordata.data
    )


_TWO_MOTOR_XML = """
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body name="x_body">
        <joint name="x" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="y_body" pos="0 1 0">
        <joint name="y" type="slide" axis="0 1 0"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <actuator>
      <motor name="mx" joint="x"/>
      <motor name="my" joint="y"/>
    </actuator>
    <sensor>
      <jointactuatorfrc name="fx" joint="x"/>
      <jointactuatorfrc name="fy" joint="y"/>
    </sensor>
  </mujoco>
"""


@pytest.mark.parametrize("named", [False, True])
@pytest.mark.parametrize("precomputed_mappings", [False, True])
def test_rollout_applies_reordered_named_controls(named, precomputed_mappings):
  """Named controls are reordered to model actuator order during rollout."""
  model = mujoco.MjModel.from_xml_string(_TWO_MOTOR_XML)
  initial = create_initial_state(model, np.array([0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  canonical = np.tile([1.0, 2.0], (len(times), 1))
  recorded = canonical[:, ::-1].copy() if named else canonical.copy()
  if named:
    control = timeseries.TimeSeries.from_control_names(
        times, recorded, model, names=["my", "mx"]
    )
  else:
    control = timeseries.TimeSeries(times, recorded)
  expected_state, expected_sensor = rollout.rollout(
      model, mujoco.MjData(model), initial, canonical
  )

  kwargs = {}
  if precomputed_mappings:
    qpos, qvel, act, ctrl = timeseries.TimeSeries.compute_all_state_mappings(
        model
    )
    kwargs = {
        "rollout_signal_mapping": (
            timeseries.TimeSeries.compute_all_sensor_mapping(model)
        ),
        "rollout_state_mapping": qpos | qvel | act,
        "ctrl_mapping": ctrl,
    }
    with mock.patch.object(
        timeseries.TimeSeries,
        "compute_all_control_mapping",
        autospec=True,
        side_effect=AssertionError("should reuse precomputed ctrl_mapping"),
    ):
      actual = sysid_rollout(
          model, mujoco.MjData(model), control, initial, **kwargs
      )[0]
  else:
    actual = sysid_rollout(
        model, mujoco.MjData(model), control, initial, **kwargs
    )[0]

  np.testing.assert_array_equal(actual.sensordata.data, expected_sensor[0])
  np.testing.assert_array_equal(actual.state.data, expected_state[0])
  np.testing.assert_array_equal(actual.control.data, canonical)
  np.testing.assert_array_equal(actual.control.get_indices("mx_ctrl")[1], [0])
  np.testing.assert_array_equal(actual.control.get_indices("my_ctrl")[1], [1])
  np.testing.assert_array_equal(control.data, recorded)


_MULTI_INPUT_XML = """
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body pos="0 1 0">
        <joint name="slide" type="slide"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <actuator>
      <orientation name="ori" joint="ball" kp="1"/>
      <motor name="motor" joint="slide"/>
    </actuator>
  </mujoco>
"""


@pytest.mark.parametrize("names", [None, ["ori", "motor"], ["motor", "ori"]])
def test_rollout_applies_named_multi_input_controls(names):
  """All columns of a multi-input actuator reach its controls, in order."""
  model = mujoco.MjModel.from_xml_string(_MULTI_INPUT_XML)
  initial = create_initial_state(model, model.qpos0)
  times = np.arange(4) * model.opt.timestep
  canonical = np.tile([0.1, 0.2, 0.3, 4.0], (len(times), 1))
  recorded = canonical
  if names == ["motor", "ori"]:
    recorded = canonical[:, [3, 0, 1, 2]]
  control = timeseries.TimeSeries.from_control_names(
      times, recorded, model, names=names
  )
  expected_state, _ = rollout.rollout(
      model, mujoco.MjData(model), initial, canonical
  )

  actual = sysid_rollout(model, mujoco.MjData(model), control, initial)[0]

  np.testing.assert_array_equal(actual.control.data, canonical)
  np.testing.assert_array_equal(actual.state.data, expected_state[0])
  np.testing.assert_array_equal(
      actual.control.get_indices("ori_ctrl")[1], [0, 1, 2]
  )
  np.testing.assert_array_equal(
      actual.control.get_indices("motor_ctrl")[1], [3]
  )


def test_multi_input_control_mapping_with_wrong_width_raises():
  """A mapping must provide one column per control of the actuator."""
  model = mujoco.MjModel.from_xml_string(_MULTI_INPUT_XML)
  initial = create_initial_state(model, model.qpos0)
  times = np.arange(4) * model.opt.timestep
  mapping = {
      "ori_ctrl": (timeseries.SignalType.MjCtrl, np.array([0])),
      "motor_ctrl": (timeseries.SignalType.MjCtrl, np.array([3])),
  }
  control = timeseries.TimeSeries(
      times, np.ones((len(times), model.nu)), mapping
  )

  with pytest.raises(ValueError, match="ori_ctrl must map to 3 integer"):
    sysid_rollout(model, mujoco.MjData(model), control, initial)


def test_each_batch_uses_its_own_control_mapping():
  """Batched rollouts resolve each trajectory's controls independently."""
  model = mujoco.MjModel.from_xml_string(_TWO_MOTOR_XML)
  initial = create_initial_state(model, np.array([0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  controls = [
      timeseries.TimeSeries.from_control_names(
          times, np.tile([1.0, 2.0], (len(times), 1)), model
      ),
      timeseries.TimeSeries.from_control_names(
          times, np.tile([4.0, 3.0], (len(times), 1)), model, names=["my", "mx"]
      ),
  ]

  actual = sysid_rollout(
      model, mujoco.MjData(model), controls, [initial, initial]
  )

  for trajectory, expected in zip(
      actual, [[1.0, 2.0], [3.0, 4.0]], strict=True
  ):
    np.testing.assert_array_equal(
        trajectory.sensordata.data, np.tile(expected, (len(times), 1))
    )
    np.testing.assert_array_equal(
        trajectory.control.data, np.tile(expected, (len(times), 1))
    )


def test_rollout_without_actuators():
  """Models with no actuators roll out cleanly with zero-column controls."""
  model = mujoco.MjModel.from_xml_string("""
  <mujoco>
    <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
    <sensor><jointpos name="pos" joint="j"/></sensor>
  </mujoco>
  """)
  initial = create_initial_state(model, np.array([0.2]))
  times = np.arange(4) * model.opt.timestep
  control = timeseries.TimeSeries.from_control_names(
      times, np.empty((len(times), 0)), model
  )

  actual = sysid_rollout(model, mujoco.MjData(model), control, initial)[0]

  assert actual.control.data.shape == (len(times), 0)
  np.testing.assert_allclose(actual.sensordata.data, 0.2)


def test_canonical_controls_for_unnamed_actuators_keep_their_order():
  """Unnamed actuators keep their canonical control column order."""
  xml = _TWO_MOTOR_XML.replace('name="mx"', "").replace('name="my"', "")
  model = mujoco.MjModel.from_xml_string(xml)
  initial = create_initial_state(model, np.array([0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  control = timeseries.TimeSeries.from_control_names(
      times, np.tile([1.0, 2.0], (len(times), 1)), model
  )

  actual = sysid_rollout(model, mujoco.MjData(model), control, initial)[0]

  np.testing.assert_array_equal(actual.sensordata.data, control.data)


def test_reordered_controls_for_unnamed_actuators_raises():
  """Reordering controls raises ValueError when actuators lack unique names."""
  xml = """
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="x" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body>
        <joint name="y" type="slide" axis="0 1 0"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body>
        <joint name="z" type="slide" axis="0 0 1"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <actuator>
      <motor joint="x"/>
      <motor joint="y"/>
      <motor name="mz" joint="z"/>
    </actuator>
  </mujoco>
  """
  model = mujoco.MjModel.from_xml_string(xml)
  initial = create_initial_state(model, np.array([0.1, 0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  mapping = {
      "_ctrl": (timeseries.SignalType.MjCtrl, np.array([2])),
      "mz_ctrl": (timeseries.SignalType.MjCtrl, np.array([1])),
  }
  control = timeseries.TimeSeries(
      times, np.tile([1.0, 2.0, 3.0], (len(times), 1)), mapping
  )

  with pytest.raises(ValueError, match="unique names"):
    sysid_rollout(model, mujoco.MjData(model), control, initial)


@pytest.mark.parametrize(
    "invalid,message", [("missing", "mx_ctrl"), ("duplicate", "exactly once")]
)
def test_invalid_control_mapping_is_not_silently_ignored(invalid, message):
  """Missing or duplicate control mappings raise ValueError during rollout."""
  model = mujoco.MjModel.from_xml_string(_TWO_MOTOR_XML)
  initial = create_initial_state(model, np.array([0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  mapping = timeseries.TimeSeries.compute_all_control_mapping(model)
  if invalid == "missing":
    del mapping["mx_ctrl"]
  else:
    mapping["my_ctrl"] = (timeseries.SignalType.MjCtrl, np.array([0]))
  control = timeseries.TimeSeries(
      times, np.ones((len(times), model.nu)), mapping
  )

  with pytest.raises(ValueError, match=message):
    sysid_rollout(model, mujoco.MjData(model), control, initial)


@pytest.mark.parametrize("start_time", [0.0, 0.12])
def test_sysid_rollout_stamps_sensors_when_they_are_evaluated(start_time):
  """Sensor sample k is computed at the start of step k and stamped t_k."""
  model = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep="0.01" gravity="0 0 0"/>
        <worldbody>
          <body>
            <joint name="slide" type="slide" axis="1 0 0"/>
            <geom size="0.1" mass="1"/>
          </body>
        </worldbody>
        <sensor><jointpos name="position" joint="slide"/></sensor>
      </mujoco>
      """)
  # Unit velocity and no forces, so position(t) = t.
  initial_state = create_initial_state(
      model, np.array([start_time]), np.array([1.0])
  )
  initial_state[0] = start_time
  times = start_time + np.arange(4) * model.opt.timestep
  control = timeseries.TimeSeries(times, np.zeros((len(times), 0)))

  traj = sysid_rollout(model, mujoco.MjData(model), control, initial_state)[0]

  assert traj.state is not None
  expected_times = np.concatenate(([initial_state[0]], traj.state.times[:-1]))
  np.testing.assert_array_equal(traj.sensordata.times, expected_times)
  np.testing.assert_allclose(
      traj.sensordata.data[:, 0], traj.sensordata.times, atol=1e-12
  )
