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
        model, mujoco.MjData(model), initial_state, control[:-1]
    )
    stride = i + 1 if request.param else 1
    trajectories.append(
        sysid.SystemTrajectory(
            model,
            sysid.TimeSeries(times, control),
            sysid.TimeSeries.from_names(
                state[0, ::stride, 0], sensor[0, ::stride], model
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
