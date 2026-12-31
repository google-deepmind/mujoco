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
"""Tests for residual functions."""

import mujoco
from mujoco import rollout
from mujoco import sysid
from mujoco.sysid._src import model_modifier
from mujoco.sysid._src import residual
from mujoco.sysid._src import timeseries
import numpy as np
import pytest


@pytest.fixture
def gain_problem():
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body name="mass">
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <actuator><motor name="motor" joint="slide"/></actuator>
    <sensor>
      <jointpos name="position" joint="slide"/>
      <jointvel name="velocity" joint="slide"/>
    </sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(
      model, np.array([0.2]), np.array([0.1])
  )
  times = np.arange(6) * model.opt.timestep
  control = sysid.TimeSeries(times, np.full((len(times), 1), 0.5))
  rollout = sysid.sysid_rollout(
      model, mujoco.MjData(model), control, initial_state
  )[0]
  measured = rollout.sensordata.data.copy()
  measured[:, 0] *= 1.5
  sequence = sysid.ModelSequences(
      "gain_model",
      spec,
      "measurement",
      initial_state,
      control,
      sysid.TimeSeries(
          rollout.sensordata.times,
          measured,
          rollout.sensordata.signal_mapping,
      ),
  )
  params = sysid.ParameterDict()
  params.add(sysid.Parameter("gain", 1.0, 0.5, 2.0))
  transform = sysid.SignalTransform(normalize=False)
  transform.gain("position", params["gain"], target="predicted")
  transform.enable_sensors(["position"])
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence],
      modify_residual=transform.apply,
      n_threads=1,
      return_pred_all=False,
  )
  return sequence, params, residual_fn


@pytest.mark.parametrize("optimizer", ["scipy", "scipy_parallel_fd", "mujoco"])
def test_conditioning_keeps_initial_parameters(gain_problem, optimizer):
  _, params, residual_fn = gain_problem
  initial = params.as_vector().copy()
  options = {} if optimizer == "mujoco" else {"diff_step": 0.05}

  fitted, _ = sysid.optimize(
      params,
      residual_fn,
      optimizer=optimizer,
      check_conditioning=True,
      verbose=False,
      **options,
  )

  np.testing.assert_array_equal(params.as_vector(), initial)
  np.testing.assert_allclose(fitted.as_vector(), [1.5], atol=1e-6)


def test_failed_conditioning_keeps_initial_parameters(gain_problem):
  _, params, residual_fn = gain_problem
  initial = params.as_vector().copy()

  def failing_residual(x, working_params):
    result = residual_fn(x, working_params)
    if not np.array_equal(x.ravel(), initial):
      raise RuntimeError("perturbed model could not be evaluated")
    return result

  with pytest.raises(RuntimeError, match="perturbed model"):
    sysid.optimize(
        params,
        failing_residual,
        optimizer="scipy",
        check_conditioning=True,
        diff_step=0.05,
        verbose=False,
    )

  np.testing.assert_array_equal(params.as_vector(), initial)


def test_return_pred_all_override_does_not_change_captured_default(
    gain_problem,
):
  _, params, residual_fn = gain_problem
  x = params.as_vector()
  before = residual_fn(x, params)
  all_signals = residual_fn(x, params, return_pred_all=True)
  after = residual_fn(x, params)

  assert before[1][0][0].data.shape[1] == 1
  assert all_signals[1][0][0].data.shape[1] == 2
  assert after[1][0][0].data.shape[1] == 1
  np.testing.assert_array_equal(before[0], after[0])
  np.testing.assert_allclose(
      all_signals[1][0][0].data[:, 0], before[1][0][0].data[:, 0]
  )


def test_thread_count_override_preserves_native_residual(gain_problem):
  _, params, residual_fn = gain_problem
  x = params.as_vector()
  expected = residual_fn(x, params)
  actual = residual_fn(x, params, n_threads=2)

  np.testing.assert_array_equal(actual[0], expected[0])
  np.testing.assert_array_equal(actual[1][0][0].data, expected[1][0][0].data)


@pytest.mark.parametrize(
    "weights, expected_gain",
    [
        ({"position": 0.0, "velocity": 1.0}, 1.0),
        ({"position": 1.0, "velocity": 0.0}, 1.5),
    ],
)
def test_sensor_weights_reach_signal_transform(
    gain_problem, weights, expected_gain
):
  """Sensor weights are forwarded from build_residual_fn to modify_residual."""
  sequence, params, _ = gain_problem
  transform = sysid.SignalTransform(normalize=False)
  transform.gain("*", params["gain"], target="predicted")
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence],
      modify_residual=transform.apply,
      sensor_weights=weights,
      n_threads=1,
  )

  fitted, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )

  assert result.success
  np.testing.assert_allclose(fitted["gain"].value, expected_gain, atol=1e-6)
  np.testing.assert_allclose(result.fun, 0.0, atol=1e-7)


def test_save_results_can_request_all_signals(gain_problem, tmp_path):
  sequence, params, residual_fn = gain_problem
  opt_params, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False, max_iters=20
  )
  np.testing.assert_allclose(opt_params["gain"].value, [1.5], atol=1e-6)

  sysid.save_results(
      tmp_path, [sequence], params, opt_params, result, residual_fn
  )

  for name in (
      "params_x_0.yaml",
      "params_x_hat.yaml",
      "results.pkl",
      "confidence.pkl",
      "gain_model.xml",
  ):
    assert (tmp_path / name).is_file()
  assert residual_fn(result.x, opt_params)[1][0][0].data.shape[1] == 1


def test_construct_ts_from_defaults_reordered_and_subset_sensors():
  """Predicted sensors align by name rather than measured column index."""
  times = np.array([0.0, 0.1])
  state_mapping = {
      "j1_qpos": (timeseries.SignalType.MjStateQPos, np.array([0])),
  }
  state_ts = timeseries.TimeSeries(
      times, np.array([[0.5], [0.6]]), signal_mapping=state_mapping
  )

  # Predicted has extra leading "unused", then "pos" (3-D), then "vel" (1-D).
  pred_mapping = {
      "unused": (timeseries.SignalType.MjSensor, np.array([0])),
      "pos": (timeseries.SignalType.MjSensor, np.array([1, 2, 3])),
      "vel": (timeseries.SignalType.MjSensor, np.array([4])),
  }
  pred_data = np.array([
      [99.0, 1.0, 2.0, 3.0, 10.0],
      [99.0, 4.0, 5.0, 6.0, 20.0],
  ])
  pred_ts = timeseries.TimeSeries(times, pred_data, signal_mapping=pred_mapping)

  # Measured data has "vel" in column 0 and "pos" in columns 1..3.
  measured_mapping = {
      "vel": (timeseries.SignalType.MjSensor, np.array([0])),
      "pos": (timeseries.SignalType.MjSensor, np.array([1, 2, 3])),
  }
  measured_data = np.array([
      [10.0, 1.0, 2.0, 3.0],
      [20.0, 4.0, 5.0, 6.0],
  ])
  measured_ts = timeseries.TimeSeries(
      times, measured_data, signal_mapping=measured_mapping
  )

  sel_measured, sel_predicted = residual.construct_ts_from_defaults(
      state_ts, pred_ts, measured_ts
  )

  np.testing.assert_allclose(sel_measured.data, measured_data)
  np.testing.assert_allclose(sel_predicted.data, measured_data)


@pytest.fixture(params=[False, True], ids=["equal_samples", "unequal_samples"])
def mass_problem(request):
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body name="body">
        <joint name="slide" type="slide" axis="1 0 0"/>
        <inertial mass="1" pos="0 0 0" diaginertia="0.01 0.01 0.01"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <actuator><motor name="motor" joint="slide"/></actuator>
    <sensor>
      <jointpos name="position" joint="slide"/>
      <jointvel name="velocity" joint="slide"/>
    </sensor>
  </mujoco>
  """)
  model = spec.compile()
  times = np.arange(16) * model.opt.timestep
  trajectories = []
  for i in range(3):
    initial_state = sysid.create_initial_state(
        model, np.array([0.2 + 0.1 * i]), np.array([0.1])
    )
    control = np.full((len(times), 1), 0.5 + i)
    state, sensor = rollout.rollout(
        model, mujoco.MjData(model), initial_state, control
    )
    stride = i + 1 if request.param else 1
    trajectories.append(
        sysid.SystemTrajectory(
            model,
            sysid.TimeSeries(times, control),
            sysid.TimeSeries.from_names(
                np.concatenate(([initial_state[0]], state[0, :-1, 0]))[::stride],
                sensor[0, ::stride],
                model,
            ),
            initial_state,
            state=None,
        )
    )

  params = sysid.ParameterDict()
  params.add(
      sysid.Parameter(
          "mass",
          1.5,
          0.5,
          2.0,
          modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
      )
  )

  def evaluate(x, p, n_chunks=2, chunk_index=None, modify_residual=None):
    selected = (
        trajectories[:n_chunks]
        if chunk_index is None
        else [trajectories[chunk_index]]
    )
    return residual.model_residual(
        x,
        p,
        lambda values: model_modifier.apply_param_modifiers(values, spec),
        selected,
        modify_residual=modify_residual,
        n_threads=1,
    )

  return params, evaluate


@pytest.mark.parametrize(
    "n_chunks,n_fd", [(1, 1), (1, 2), (2, 1), (2, 2), (3, 2)]
)
def test_batched_columns_match_separate_native_evaluations(
    mass_problem, n_chunks, n_fd
):
  params, evaluate = mass_problem
  candidates = np.linspace(0.8, 1.4, n_fd)[None, :]
  expected = np.column_stack([
      np.concatenate([
          evaluate(candidates[:, i], params, chunk_index=j)[0]
          for j in range(n_chunks)
      ])
      for i in range(n_fd)
  ])

  actual = evaluate(candidates, params, n_chunks)[0]

  assert actual.shape == expected.shape
  np.testing.assert_allclose(actual, expected)


@pytest.mark.parametrize("optimizer", ["mujoco", "scipy_parallel_fd"])
def test_multitrajectory_optimization_recovers_mass(mass_problem, optimizer):
  params, evaluate = mass_problem

  def residual_fn(x, p):
    values, predicted, measured = evaluate(x, p)
    return [values], predicted, measured

  optimized, result = sysid.optimize(
      params, residual_fn, optimizer=optimizer, verbose=False, max_iters=30
  )

  np.testing.assert_allclose(optimized["mass"].value, [1.0], atol=1e-5)
  assert result.jac.shape[1] == 1
  assert np.isfinite(result.jac).all()


@pytest.mark.parametrize("custom_residual", [False, True])
@pytest.mark.parametrize("batched", [False, True])
def test_residual_shapes_match_independent_chunks(
    mass_problem, custom_residual, batched
):
  params, evaluate = mass_problem

  def modify_residual(
      params, predicted, measured, model, return_pred_all, **kw
  ):
    del params, model, return_pred_all, kw
    predicted = predicted.resample(measured.times)
    values = measured.data - predicted.data
    # A custom objective can select one channel for lower-rate experiments.
    if len(measured) < 10:
      values = values[:, 0]
    return values, predicted, measured

  callback = modify_residual if custom_residual else None
  candidates = np.array([[0.8, 1.4]])
  expected = np.column_stack([
      np.concatenate([
          evaluate(x, params, chunk_index=j, modify_residual=callback)[0]
          for j in range(3)
      ])
      for x in candidates.T
  ])
  x = candidates if batched else candidates[:, 0]
  expected = expected if batched else expected[:, 0]

  actual = evaluate(x, params, n_chunks=3, modify_residual=callback)[0]

  assert actual.shape == expected.shape
  np.testing.assert_allclose(actual, expected)


def test_residual_count_must_match_across_candidates(mass_problem):
  params, evaluate = mass_problem

  def modify_residual(
      params, predicted, measured, model, return_pred_all, **kw
  ):
    del model, return_pred_all, kw
    predicted = predicted.resample(measured.times)
    values = measured.data - predicted.data
    if params["mass"].value[0] < 1.0:
      values = values[:, 0]
    return values, predicted, measured

  with pytest.raises(ValueError):
    evaluate(
        np.array([[0.8, 1.4]]),
        params,
        n_chunks=3,
        modify_residual=modify_residual,
    )


@pytest.mark.parametrize("enabled", [["position"], ["x"], ["position", "x"]])
def test_shared_measurements_do_not_create_spurious_residuals(enabled):
  """Shared-column measured signals do not duplicate residual columns."""
  times = np.arange(3.0)
  data = np.array([[2.0, 3.0], [4.0, 5.0], [6.0, 7.0]])
  measured = timeseries.TimeSeries.create(
      times,
      data,
      {
          "position": (timeseries.SignalType.MjSensor, [0, 1]),
          "x": (timeseries.SignalType.MjSensor, [0]),
      },
  )
  sensors = timeseries.TimeSeries.create(
      times,
      np.column_stack([data, data[:, 0]]),
      {
          "position": (timeseries.SignalType.MjSensor, [0, 1]),
          "x": (timeseries.SignalType.MjSensor, [2]),
      },
  )
  state = timeseries.TimeSeries(times, np.empty((3, 0)), {})

  selected, predicted = residual.construct_ts_from_defaults(
      state,
      sensors,
      measured,
      [(name, timeseries.SignalType.MjSensor) for name in enabled],
  )

  np.testing.assert_array_equal(predicted.data, selected.data)
  assert np.sum((predicted.data - selected.data) ** 2) == 0


def test_enable_sensors_3d_through_residual():
  """enable_sensors with a 3-D accelerometer runs cleanly via residual."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <body>
        <joint name="j" type="hinge"/>
        <geom size="0.1"/>
        <site name="s" pos="0 0 0"/>
      </body>
    </worldbody>
    <sensor>
      <accelerometer name="acc" site="s"/>
      <jointpos name="pos" joint="j"/>
    </sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(model, np.array([0.2]))
  times = np.arange(5) * model.opt.timestep
  control = timeseries.TimeSeries(times, np.zeros((5, 0)))
  measured = sysid.sysid_rollout(
      model, mujoco.MjData(model), control, initial_state
  )[0].sensordata
  transform = sysid.SignalTransform(normalize=False)
  transform.enable_sensors(["acc"])
  seq = sysid.ModelSequences("m", spec, "s", initial_state, control, measured)
  residual_fn = sysid.build_residual_fn(
      models_sequences=[seq], modify_residual=transform.apply, n_threads=1
  )
  res = residual_fn(np.zeros(0), sysid.ParameterDict())[0][0]
  assert res.shape == (len(measured) * 3,)
  np.testing.assert_allclose(res, 0.0, atol=1e-12)


def test_custom_modify_residual_distinct_3d_signal_mappings():
  """Distinct signal_mapping dicts with 3-D ndarray indices compare cleanly."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <body><joint name="j" type="hinge"/><geom size="0.1"/><site name="s"/></body>
    </worldbody>
    <sensor><accelerometer name="acc" site="s"/></sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(model, np.array([0.2]))
  times = np.arange(5) * model.opt.timestep
  control = timeseries.TimeSeries(times, np.zeros((5, 0)))
  measured = sysid.sysid_rollout(
      model, mujoco.MjData(model), control, initial_state
  )[0].sensordata

  def custom_mod(params, pred, meas, m, return_pred_all, state=None):
    del params, m, return_pred_all, state
    pred_s = timeseries.TimeSeries.slice_by_name(pred, ["acc"])
    meas_s = timeseries.TimeSeries.slice_by_name(meas, ["acc"])
    assert pred_s.signal_mapping is not meas_s.signal_mapping
    return meas_s.data - pred_s.data, pred_s, meas_s

  seq = sysid.ModelSequences("m", spec, "s", initial_state, control, measured)
  residual_fn = sysid.build_residual_fn(
      models_sequences=[seq], modify_residual=custom_mod, n_threads=1
  )
  res = residual_fn(np.zeros(0), sysid.ParameterDict())[0][0]
  assert res.shape == (len(measured) * 3,)
  np.testing.assert_allclose(res, 0.0, atol=1e-12)


_SLIDE_XML = """
<mujoco>
  <option timestep="0.01" gravity="0 0 0"/>
  <worldbody>
    <body name="mass">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom size="0.1" mass="1"/>
    </body>
  </worldbody>
  <actuator><motor name="motor" joint="slide"/></actuator>
  <sensor>
    <jointpos name="position" joint="slide"/>
    <jointvel name="velocity" joint="slide"/>
  </sensor>
</mujoco>
"""


def _slide_rollout(model, n_steps=6):
  initial_state = sysid.create_initial_state(
      model, np.array([0.2]), np.array([0.1])
  )
  times = np.arange(n_steps) * model.opt.timestep
  control = sysid.TimeSeries(times, np.full((n_steps, 1), 0.5))
  predicted = sysid.sysid_rollout(
      model, mujoco.MjData(model), control, initial_state
  )[0]
  return initial_state, control, predicted.sensordata


def test_default_residual_weights_follow_measured_layout():
  model = mujoco.MjModel.from_xml_string(_SLIDE_XML)
  initial_state, control, predicted = _slide_rollout(model)
  measured = sysid.TimeSeries.from_names(
      predicted.times,
      np.column_stack([predicted.data[:, 1] + 1.0, predicted.data[:, 0] + 2.0]),
      model,
      names=["velocity", "position"],
  )
  trajectory = sysid.SystemTrajectory(
      model, control, measured, initial_state, state=None
  )

  res, _, _ = residual.model_residual(
      np.zeros(0),
      sysid.ParameterDict(),
      lambda _: model,
      trajectory,
      n_threads=1,
      sensor_weights={"position": 5.0},
  )

  scale = np.linalg.norm(measured.data, axis=0) / np.sqrt(2)
  expected = np.column_stack(
      [np.ones(len(measured)), np.full(len(measured), 10.0)]
  )
  np.testing.assert_allclose(res.reshape(-1, 2), expected / scale, atol=1e-12)


def test_shared_column_sensor_weights_not_clobbered():
  """Absent alias sharing a column must not overwrite a set sensor weight."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
    <sensor>
      <jointpos name="s1" joint="j"/>
      <jointpos name="s2" joint="j"/>
    </sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(model, np.array([0.2]))
  times = np.arange(5) * model.opt.timestep
  control = sysid.TimeSeries(times, np.zeros((5, 0)))
  shared_map = {
      "s1": (sysid.SignalType.MjSensor, np.array([0])),
      "s2": (sysid.SignalType.MjSensor, np.array([0])),
  }
  measured = sysid.TimeSeries(times, np.ones((5, 1)), shared_map)
  seq = sysid.ModelSequences(
      "m",
      spec,
      "s",
      initial_state,
      control,
      measured,
      allow_missing_sensors=True,
  )
  r_unw = sysid.build_residual_fn(models_sequences=[seq], n_threads=1)(
      np.zeros(0), sysid.ParameterDict()
  )[0][0]
  r_w = sysid.build_residual_fn(
      models_sequences=[seq], n_threads=1, sensor_weights={"s1": 3.0}
  )(np.zeros(0), sysid.ParameterDict())[0][0]
  np.testing.assert_allclose(r_w, 3.0 * r_unw)
  with pytest.raises(ValueError, match="Unknown sensor weight"):
    sysid.build_residual_fn(
        models_sequences=[seq], n_threads=1, sensor_weights={"s1_typo": 3.0}
    )(np.zeros(0), sysid.ParameterDict())


@pytest.mark.parametrize("start_time", [0.0, 0.12])
@pytest.mark.parametrize("resample_true", [True, False])
@pytest.mark.parametrize(
    "names", [["position"], ["slide_qpos"], ["position", "slide_qpos"]]
)
def test_perfect_model_has_zero_residual_for_sensors_and_states(
    names, resample_true, start_time
):
  """Sensor and state predictions are compared at their true sample times."""
  model = mujoco.MjModel.from_xml_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="slide" type="slide"/><geom size="0.1"/></body>
    </worldbody>
    <sensor><jointpos name="position" joint="slide"/></sensor>
  </mujoco>
  """)
  # Unit velocity and no forces: position(t) = t.
  initial_state = sysid.create_initial_state(
      model, np.array([start_time]), np.array([1.0])
  )
  initial_state[0] = start_time
  n_samples = 4
  times = start_time + np.arange(n_samples) * model.opt.timestep
  control = sysid.TimeSeries(times, np.zeros((n_samples, 0)))
  types = {
      "position": sysid.SignalType.MjSensor,
      "slide_qpos": sysid.SignalType.MjStateQPos,
  }
  measured = sysid.TimeSeries(
      times,
      np.tile(times[:, None], (1, len(names))),
      {name: (types[name], np.array([i])) for i, name in enumerate(names)},
  )
  trajectory = sysid.SystemTrajectory(
      model, control, measured, initial_state, state=None
  )

  res, _, _ = residual.model_residual(
      np.zeros(0),
      sysid.ParameterDict(),
      lambda _: model,
      trajectory,
      n_threads=1,
      resample_true=resample_true,
  )

  assert res.size == n_samples * len(names)
  np.testing.assert_allclose(res, 0.0, atol=1e-12)


def test_two_sample_trajectory_uses_final_sample():
  """A 2-sample trajectory predicts both samples so state fits see dynamics."""
  model = mujoco.MjModel.from_xml_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="slide" type="slide"/><geom size="0.1"/></body>
    </worldbody>
    <sensor><jointpos name="position" joint="slide"/></sensor>
  </mujoco>
  """)
  initial_state = sysid.create_initial_state(
      model, np.array([0.0]), np.array([1.0])
  )
  times = np.array([0.0, 0.01])
  control = sysid.TimeSeries(times, np.zeros((2, 0)))
  # Perturb sample 1 so a model predicting sample 1 sees a nonzero residual.
  measured = sysid.TimeSeries(
      times,
      np.array([[0.0], [0.05]]),
      {"slide_qpos": (sysid.SignalType.MjStateQPos, np.array([0]))},
  )
  trajectory = sysid.SystemTrajectory(
      model, control, measured, initial_state, state=None
  )

  res, _, _ = residual.model_residual(
      np.zeros(0),
      sysid.ParameterDict(),
      lambda _: model,
      trajectory,
      n_threads=1,
      resample_true=False,
  )

  assert res.size == 2
  assert np.linalg.norm(res) > 0.0


def test_resample_false_rejects_mismatched_measured_length():
  """resample_true=False raises when measured length does not match rollout."""
  model = mujoco.MjModel.from_xml_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="slide" type="slide"/><geom size="0.1"/></body>
    </worldbody>
    <sensor><jointpos name="position" joint="slide"/></sensor>
  </mujoco>
  """)
  initial_state = sysid.create_initial_state(model, np.array([0.0]))
  control_times = np.arange(3) * model.opt.timestep
  control = sysid.TimeSeries(control_times, np.zeros((3, 0)))
  measured_times = np.arange(6) * model.opt.timestep
  measured = sysid.TimeSeries(
      measured_times,
      np.zeros((6, 1)),
      {"position": (sysid.SignalType.MjSensor, np.array([0]))},
  )
  trajectory = sysid.SystemTrajectory(
      model, control, measured, initial_state, state=None
  )

  with pytest.raises(ValueError, match="must have 3 or 4 samples"):
    residual.model_residual(
        np.zeros(0),
        sysid.ParameterDict(),
        lambda _: model,
        trajectory,
        n_threads=1,
        resample_true=False,
    )


def test_construct_ts_from_defaults_rejects_mismatched_state_times():
  """State observations require state_ts.times to match pred_sensordata.times."""
  pred_times = np.array([0.0, 0.01, 0.02])
  post_times = np.array([0.01, 0.02, 0.03])
  state_ts = sysid.TimeSeries(
      post_times,
      np.zeros((3, 1)),
      {"slide_qpos": (sysid.SignalType.MjStateQPos, np.array([0]))},
  )
  pred_sensordata = sysid.TimeSeries(
      pred_times,
      np.zeros((3, 1)),
      {"position": (sysid.SignalType.MjSensor, np.array([0]))},
  )
  measured = sysid.TimeSeries(
      pred_times,
      np.zeros((3, 1)),
      {"slide_qpos": (sysid.SignalType.MjStateQPos, np.array([0]))},
  )

  with pytest.raises(ValueError, match="state_ts.times must match"):
    residual.construct_ts_from_defaults(state_ts, pred_sensordata, measured)


def test_modify_residual_receives_pre_step_state():
  """modify_residual receives pre-step states aligned with pred_sensordata."""
  model = mujoco.MjModel.from_xml_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="slide" type="slide"/><geom size="0.1"/></body>
    </worldbody>
    <sensor><jointpos name="position" joint="slide"/></sensor>
  </mujoco>
  """)
  initial_state = sysid.create_initial_state(
      model, np.array([0.0]), np.array([1.0])
  )
  times = np.arange(4) * model.opt.timestep
  control = sysid.TimeSeries(times, np.zeros((4, 0)))
  measured = sysid.TimeSeries(
      times,
      times[:, None],
      {"position": (sysid.SignalType.MjSensor, np.array([0]))},
  )
  trajectory = sysid.SystemTrajectory(
      model, control, measured, initial_state, state=None
  )

  seen = {}

  def custom_mod(
      params, pred_sensordata, measured_sensordata, mdl, return_pred_all, state
  ):
    del params, mdl, return_pred_all
    seen["state"] = state
    seen["pred"] = pred_sensordata
    return np.zeros(len(pred_sensordata)), pred_sensordata, measured_sensordata

  residual.model_residual(
      np.zeros(0),
      sysid.ParameterDict(),
      lambda _: model,
      trajectory,
      modify_residual=custom_mod,
      n_threads=1,
  )

  np.testing.assert_array_equal(seen["state"][:, 0], seen["pred"].times)
  np.testing.assert_allclose(
      seen["state"][:, 1], seen["pred"].data[:, 0], atol=1e-12
  )
