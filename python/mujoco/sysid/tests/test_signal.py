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
"""Tests for signal_modifier and SignalTransform."""

import fnmatch

import mujoco
from mujoco import sysid
from mujoco.sysid._src import optimize
from mujoco.sysid._src import parameter
from mujoco.sysid._src import signal_modifier
from mujoco.sysid._src import timeseries
from mujoco.sysid._src.parameter import Parameter
from mujoco.sysid._src.parameter import ParameterDict
from mujoco.sysid._src.signal_transform import SignalTransform
import numpy as np
import pytest

# ===========================================================================
# Helpers
# ===========================================================================


def _make_pdict(*params: Parameter) -> ParameterDict:
  pdict = ParameterDict()
  for p in params:
    pdict.add(p)
  return pdict


def _make_arm_sensor_ts(arm_model):
  """Create a synthetic TimeSeries with signal_mapping matching arm sensors."""
  n_steps = 10
  n_sensors = arm_model.nsensordata
  times = np.linspace(0, 1, n_steps)
  data = np.random.default_rng(42).standard_normal((n_steps, n_sensors))

  mapping = {}
  for i in range(arm_model.nsensor):
    name = arm_model.sensor(i).name
    adr = arm_model.sensor_adr[i]
    dim = arm_model.sensor_dim[i]
    mapping[name] = (timeseries.SignalType.MjSensor, np.arange(adr, adr + dim))

  return timeseries.TimeSeries(times, data, signal_mapping=mapping)


def _make_resample_ts(n_steps, n_cols, seed=0):
  """Deterministic TimeSeries for resample tests."""
  rng = np.random.default_rng(seed)
  times = np.linspace(0, 1, n_steps)
  data = rng.standard_normal((n_steps, n_cols))
  mapping = {
      f"s{i}": (timeseries.SignalType.MjSensor, np.array([i]))
      for i in range(n_cols)
  }
  return timeseries.TimeSeries(times, data, signal_mapping=mapping)


def _make_transform_sensor_ts(n_steps=50, n_sensors=15, seed=0):
  """Deterministic TimeSeries with named MjSensor columns for transforms."""
  rng = np.random.default_rng(seed)
  times = np.linspace(0, 1, n_steps)
  data = rng.standard_normal((n_steps, n_sensors))
  mapping = {
      f"joint{i + 1}_pos": (timeseries.SignalType.MjSensor, np.array([i]))
      for i in range(5)
  }
  mapping.update({
      f"joint{i - 4}_vel": (timeseries.SignalType.MjSensor, np.array([i]))
      for i in range(5, 10)
  })
  mapping.update({
      f"joint{i - 9}_torque": (timeseries.SignalType.MjSensor, np.array([i]))
      for i in range(10, 15)
  })
  return timeseries.TimeSeries(times, data, signal_mapping=mapping)


def _resample_and_delay_columnwise(ts, times, delays):
  """Reference implementation: resample each column independently."""
  columns = [
      timeseries.TimeSeries(ts.times, ts.data[:, i : i + 1]).resample(times + d)
      for i, d in enumerate(delays)
  ]
  return np.concatenate([c.data for c in columns], axis=1)


def _run_both(ts, times, default_delay, sensor_delays, predicted_data):
  """Run grouped and column-wise implementations, return both."""
  delays = signal_modifier.build_per_column_delays(
      ts, default_delay, sensor_delays, predicted_data
  )
  reference = _resample_and_delay_columnwise(ts, times, delays)
  result = signal_modifier.apply_resample_and_delay(
      ts,
      times,
      default_delay,
      sensor_delays=sensor_delays,
      predicted_data=predicted_data,
  )
  return result.data, reference


def _gains_biases_reference(transform, ts, target_label, params):
  """Reference implementation: one full copy per gain/bias application."""
  names = list(ts.signal_mapping or ())
  for pattern, param_name, target in transform._gains:
    if target in (target_label, "both"):
      for name in fnmatch.filter(names, pattern):
        ts = signal_modifier.apply_gain(ts, name, params[param_name])
  for pattern, param_name, target in transform._biases:
    if target in (target_label, "both"):
      for name in fnmatch.filter(names, pattern):
        ts = signal_modifier.apply_bias(ts, name, params[param_name])
  return ts


def _run_gains_biases_both(transform, ts, target_label, params):
  """Run new and reference implementations, return both results."""
  new_result = transform._apply_gains_biases(ts, target_label, params)
  ref_result = _gains_biases_reference(transform, ts, target_label, params)
  return new_result, ref_result


# ===========================================================================
# signal_modifier: get_sensor_indices
# ===========================================================================


def test_get_sensor_indices(arm_model):
  """Sensor name lookup returns the right data column indices for one or many sensors."""
  indices = signal_modifier.get_sensor_indices(arm_model, "joint1_pos")
  assert isinstance(indices, list)
  assert len(indices) == 1

  indices = signal_modifier.get_sensor_indices(
      arm_model, ["joint1_pos", "joint2_pos"]
  )
  assert len(indices) == 2


# ===========================================================================
# signal_modifier: apply_gain / apply_bias
# ===========================================================================


def test_apply_gain(arm_model):
  """Gain scaling affects only the named sensor's columns, leaving others untouched."""
  ts = _make_arm_sensor_ts(arm_model)
  gain = parameter.Parameter("gain", 2.0, 0.5, 3.0)

  result = signal_modifier.apply_gain(ts, "joint1_torque", gain)

  idx = ts.get_indices("joint1_torque")[1]
  np.testing.assert_allclose(result.data[:, idx], ts.data[:, idx] * 2.0)
  other = [i for i in range(ts.data.shape[1]) if i not in idx]
  np.testing.assert_array_equal(result.data[:, other], ts.data[:, other])


def test_apply_bias(arm_model):
  """Bias offset affects only the named sensor's columns, leaving others untouched."""
  ts = _make_arm_sensor_ts(arm_model)
  bias = parameter.Parameter("bias", 0.5, -1.0, 1.0)

  result = signal_modifier.apply_bias(ts, "joint1_pos", bias)

  idx = ts.get_indices("joint1_pos")[1]
  np.testing.assert_allclose(result.data[:, idx], ts.data[:, idx] + 0.5)
  other = [i for i in range(ts.data.shape[1]) if i not in idx]
  np.testing.assert_array_equal(result.data[:, other], ts.data[:, other])


# ===========================================================================
# signal_modifier: apply_delayed_ts_window
# ===========================================================================


def test_apply_delayed_ts_window(arm_model):
  """Time-windowing crops timestamps to the overlapping region between two series."""
  ts = _make_arm_sensor_ts(arm_model)
  ts_delayed = _make_arm_sensor_ts(arm_model)

  result = signal_modifier.apply_delayed_ts_window(
      ts, ts_delayed, min_delay=0.0, max_delay=0.0
  )
  assert result.times[0] >= ts_delayed.times[0]
  assert result.times[-1] <= ts_delayed.times[-1]


def test_apply_delayed_ts_window_delays(arm_model):
  """Windowing with [min_d, max_d] restricts range to [T0+max_d, TN+min_d]."""
  times = np.linspace(0.0, 1.0, 11)
  data = np.zeros((11, arm_model.nsensordata))
  ts = timeseries.TimeSeries(times, data)

  pos_result = signal_modifier.apply_delayed_ts_window(
      ts, ts, min_delay=0.0, max_delay=0.2
  )
  np.testing.assert_allclose(pos_result.times[0], 0.2)
  np.testing.assert_allclose(pos_result.times[-1], 1.0)

  signed_result = signal_modifier.apply_delayed_ts_window(
      ts, ts, min_delay=-0.1, max_delay=0.2
  )
  np.testing.assert_allclose(signed_result.times[0], 0.2)
  np.testing.assert_allclose(signed_result.times[-1], 0.9)


# ===========================================================================
# signal_modifier: weighted_diff / normalize_residual
# ===========================================================================


def test_weighted_diff_basic():
  """Without weights, the residual is simply measured minus predicted."""
  predicted = np.array([[1.0, 2.0], [3.0, 4.0]])
  measured = np.array([[1.1, 2.2], [3.3, 4.4]])
  result = signal_modifier.weighted_diff(predicted, measured)
  np.testing.assert_allclose(result, measured - predicted)


def test_weighted_diff_with_weights(arm_model):
  """Sensor weights let you emphasize or de-emphasize specific channels in the residual."""
  n = arm_model.nsensordata
  predicted = np.ones((5, n))
  measured = np.ones((5, n)) * 2.0
  weights = {"joint1_pos": 0.5}
  result = signal_modifier.weighted_diff(
      predicted, measured, arm_model, weights
  )
  idx = signal_modifier.get_sensor_indices(arm_model, "joint1_pos")
  np.testing.assert_allclose(result[:, idx], 0.5)
  other = [i for i in range(n) if i not in idx]
  np.testing.assert_allclose(result[:, other], 1.0)


def test_prepare_sensor_weights_multidimensional():
  """Dictionary sensor weights broadcast to all components of vector sensors."""
  xml = """
  <mujoco>
    <worldbody>
      <body name="b">
        <joint name="j" type="hinge"/>
        <geom size="0.1"/>
        <site name="s"/>
      </body>
    </worldbody>
    <sensor>
      <framepos name="p" objtype="site" objname="s"/>
      <jointpos name="jp" joint="j"/>
    </sensor>
  </mujoco>
  """
  model = mujoco.MjModel.from_xml_string(xml)
  weights = signal_modifier.prepare_sensor_weights(
      {"p": 0.5}, model.nsensordata, model
  )
  assert weights.shape == (4,)
  np.testing.assert_allclose(weights, [0.5, 0.5, 0.5, 1.0])

  flat = signal_modifier.prepare_sensor_weights(
      np.array([0.5, 0.5, 0.5, 1.0]), model.nsensordata, model
  )
  np.testing.assert_allclose(weights, flat)


def test_normalize_residual():
  """Normalization makes residuals comparable across sensors with different scales."""
  residual = np.array([[2.0, 4.0], [6.0, 8.0]])
  measured = np.array([[1.0, 2.0], [3.0, 4.0]])
  result = signal_modifier.normalize_residual(residual, measured)
  norm = np.linalg.norm(measured, axis=0) / np.sqrt(2)
  np.testing.assert_allclose(result, residual / norm)


@pytest.mark.parametrize("dtype", [np.float32, np.float64])
@pytest.mark.parametrize("zero_channel_residual", [0.0, 2.0])
def test_normalize_residual_zero_measured_channel(dtype, zero_channel_residual):
  """Zero measured channels retain their residual without dividing by zero."""
  measured = np.array([[0.0, 1.0], [0.0, 3.0]], dtype=dtype)
  residual = np.array(
      [[zero_channel_residual, 2.0], [zero_channel_residual, 6.0]], dtype=dtype
  )

  with np.errstate(divide="raise", invalid="raise"):
    result = signal_modifier.normalize_residual(residual, measured)

  np.testing.assert_array_equal(result[:, 0], residual[:, 0])
  np.testing.assert_allclose(
      result[:, 1],
      residual[:, 1] / (np.linalg.norm(measured[:, 1]) / np.sqrt(2)),
  )


@pytest.mark.parametrize("predicted_value", [0.0, 0.5])
def test_signal_transform_zero_measurements(arm_model, predicted_value):
  """Default normalization keeps stationary sensor errors finite and nonzero."""
  measured = _make_arm_sensor_ts(arm_model)
  measured.data[:] = 0.0
  predicted = timeseries.TimeSeries(
      measured.times,
      np.full_like(measured.data, predicted_value),
      measured.signal_mapping,
  )

  with np.errstate(divide="raise", invalid="raise"):
    result, _, _ = SignalTransform().apply(
        ParameterDict(), predicted, measured, arm_model, return_pred_all=True
    )

  np.testing.assert_allclose(result, -predicted_value)


def test_optimize_bias_with_zero_measurements(arm_model):
  """A nonzero prediction against zero measurements still drives optimization."""
  measured = _make_arm_sensor_ts(arm_model)
  measured.data[:] = 0.0
  bias = Parameter("bias", [1.0], [-2.0], [2.0])
  params = _make_pdict(bias)
  transform = SignalTransform()
  transform.bias("*", bias, target="predicted")

  def residual_fn(x, current_params):
    current_params.update_from_vector(x)
    return transform.apply(
        current_params, measured, measured, arm_model, return_pred_all=True
    )

  opt_params, result = optimize.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )

  assert result.success
  np.testing.assert_allclose(opt_params["bias"].value, 0.0, atol=1e-8)


# ===========================================================================
# signal_modifier: resample_and_delay grouped vs columnwise equivalence
# ===========================================================================


def test_resample_delay_mixed_delays():
  """Optimized grouped resampling gives identical results to naive per-column resampling."""
  ts = _make_resample_ts(200, 8, seed=42)
  out_times = np.linspace(0.05, 0.95, 150)
  sensor_delays = {
      "s0": 0.01,
      "s1": 0.01,
      "s2": 0.01,
      "s3": 0.03,
      "s4": 0.03,
  }
  result, reference = _run_both(ts, out_times, 0.0, sensor_delays, True)
  np.testing.assert_array_equal(result, reference)


# ===========================================================================
# SignalTransform: pattern matching
# ===========================================================================


class TestPatternMatching:
  """Tests for signal transform pattern matching."""

  def test_basic_glob(self):
    """Wildcard patterns select the right sensors (e.g.

    '*_pos' matches positions only).
    """
    transform = SignalTransform()
    delay_param = Parameter("delay", [0.01], [0.0], [0.05])
    transform.delay("*_pos", delay_param)
    pdict = _make_pdict(delay_param)

    resolved = transform._resolve_delays(
        ["joint1_pos", "joint2_pos", "joint1_vel"], pdict
    )
    assert "joint1_pos" in resolved
    assert "joint2_pos" in resolved
    assert "joint1_vel" not in resolved
    assert resolved["joint1_pos"] == pytest.approx(0.01)

  def test_last_match_wins(self):
    """When patterns overlap, the last one registered takes priority."""
    transform = SignalTransform()
    general_delay = Parameter("delay_general", [0.01], [0.0], [0.05])
    specific_delay = Parameter("delay_specific", [0.05], [0.0], [0.1])
    transform.delay("*_torque", general_delay)
    transform.delay("joint5_torque", specific_delay)
    pdict = _make_pdict(general_delay, specific_delay)

    resolved = transform._resolve_delays(
        ["joint1_torque", "joint5_torque"], pdict
    )
    assert resolved["joint1_torque"] == pytest.approx(0.01)
    assert resolved["joint5_torque"] == pytest.approx(0.05)

  def test_no_match(self):
    """Patterns that don't match any sensor names produce no delay entries."""
    transform = SignalTransform()
    delay_param = Parameter("delay", [0.01], [0.0], [0.05])
    transform.delay("*_pos", delay_param)
    pdict = _make_pdict(delay_param)

    resolved = transform._resolve_delays(["joint1_vel", "joint2_vel"], pdict)
    assert not resolved


# ===========================================================================
# SignalTransform: delay bounds
# ===========================================================================


class TestDelayBounds:
  """Tests for delay bound computation."""

  def test_single_param(self):
    """The min/max delay window is derived from a parameter's declared bounds."""
    transform = SignalTransform()
    delay_param = Parameter("delay", [0.01], [-0.02], [0.05])
    transform.delay("*_pos", delay_param)

    min_d, max_d = transform._compute_delay_bounds(
        _make_transform_sensor_ts(), _make_pdict(delay_param)
    )
    assert min_d == pytest.approx(-0.02)
    assert max_d == pytest.approx(0.05)

  def test_dedup_by_name(self):
    """Reusing one delay param across patterns doesn't double-count its bounds."""
    transform = SignalTransform()
    delay_param = Parameter("delay", [0.01], [-0.01], [0.05])
    transform.delay("*_pos", delay_param)
    transform.delay("*_vel", delay_param)

    min_d, max_d = transform._compute_delay_bounds(
        _make_transform_sensor_ts(), _make_pdict(delay_param)
    )
    assert min_d == pytest.approx(-0.01)
    assert max_d == pytest.approx(0.05)


# ===========================================================================
# SignalTransform: edge cases
# ===========================================================================


class TestEdgeCases:
  """Tests for edge cases in signal transforms."""

  def test_enable_sensors_stores_copy(self):
    """The sensor list is defensively copied so callers can't mutate it after the fact."""
    transform = SignalTransform()
    sensors = ["a", "b"]
    transform.enable_sensors(sensors)
    sensors.append("c")
    assert transform._enabled_sensors == ["a", "b"]

  def test_invalid_target(self):
    """Typos in the target argument ('predicted'/'measured'/'both') are caught early."""
    transform = SignalTransform()
    param = Parameter("gain", [1.0], [0.5], [2.0])
    with pytest.raises(ValueError, match="target must be"):
      transform.gain("*", param, target="invalid")

    bias_param = Parameter("bias", [0.0], [-1.0], [1.0])
    with pytest.raises(ValueError, match="target must be"):
      transform.bias("*", bias_param, target="invalid")


# ===========================================================================
# SignalTransform: _apply_gains_biases equivalence
# ===========================================================================


class TestApplyGainsBiasesEquivalence:
  """Tests for gains/biases application equivalence."""

  def test_gains_and_biases_mixed(self):
    """Applying gains and biases together produces the same result as the reference path."""
    ts = _make_transform_sensor_ts()
    gain = Parameter("torque_scale", [1.5], [0.5], [3.0])
    bias = Parameter("torque_bias", [0.3], [-1.0], [1.0])
    pdict = _make_pdict(gain, bias)

    transform = SignalTransform()
    transform.gain("*_torque", gain, target="both")
    transform.bias("*_torque", bias, target="both")

    new, ref = _run_gains_biases_both(transform, ts, "predicted", pdict)
    np.testing.assert_array_equal(new.data, ref.data)

  def test_target_filtering(self):
    """A gain meant for measured data doesn't accidentally affect the predicted side."""
    ts = _make_transform_sensor_ts()
    gain = Parameter("gain", [2.0], [0.5], [3.0])
    pdict = _make_pdict(gain)

    transform = SignalTransform()
    transform.gain("*_torque", gain, target="measured")

    new, ref = _run_gains_biases_both(transform, ts, "predicted", pdict)
    np.testing.assert_array_equal(new.data, ref.data)
    np.testing.assert_array_equal(new.data, ts.data)

  def test_original_ts_not_mutated(self):
    """Signal transforms produce new data without mutating the input TimeSeries."""
    ts = _make_transform_sensor_ts()
    original_data = ts.data.copy()
    gain = Parameter("gain", [2.0], [0.5], [3.0])
    pdict = _make_pdict(gain)

    transform = SignalTransform()
    transform.gain("*_torque", gain, target="predicted")

    transform._apply_gains_biases(ts, "predicted", pdict)
    np.testing.assert_array_equal(ts.data, original_data)


def test_apply_delay_does_not_mutate_input():
  """apply_delay returns delayed data without mutating input TimeSeries.data."""
  times = np.linspace(0.0, 1.0, 11)
  data = np.arange(22, dtype=np.float64).reshape(11, 2)
  mapping = {
      "s1": (timeseries.SignalType.MjSensor, np.array([0])),
      "s2": (timeseries.SignalType.MjSensor, np.array([1])),
  }
  ts = timeseries.TimeSeries(times, data, mapping)
  original_data = data.copy()

  delay = parameter.Parameter("delay", [0.1], [0.0], [0.5])
  delayed_ts = signal_modifier.apply_delay(ts, "s1", delay)

  assert not np.array_equal(delayed_ts.data[:, 0], original_data[:, 0])
  np.testing.assert_array_equal(delayed_ts.data[:, 1], original_data[:, 1])
  np.testing.assert_array_equal(ts.data, original_data)


@pytest.mark.parametrize("dtype", [np.int64, np.float64])
@pytest.mark.parametrize(
    "operation,value,expected",
    [
        (signal_modifier.apply_gain, 0.5, [0.0, 0.5, 1.0]),
        (signal_modifier.apply_bias, 0.25, [0.25, 1.25, 2.25]),
        (signal_modifier.apply_delay, 0.5, [0.0, 0.5, 1.5]),
    ],
)
def test_signal_modifiers_preserve_fractional_values(
    dtype, operation, value, expected
):
  """Signal modifiers promote integer recordings to preserve fractional values."""
  values = np.array([[0, 10], [1, 11], [2, 12]], dtype=dtype)
  series = timeseries.TimeSeries.from_custom_map(
      np.arange(3, dtype=float), values, ["selected", "other"]
  )
  param = Parameter("value", value, 0.0, 2.0)

  actual = operation(series, "selected", param)

  np.testing.assert_allclose(actual.data[:, 0], expected)
  np.testing.assert_array_equal(actual.data[:, 1], values[:, 1])
  np.testing.assert_array_equal(series.data, values)


@pytest.mark.parametrize("dtype", [np.int64, np.float64])
def test_fused_gain_and_bias_match_reference(dtype):
  """Fused gain and bias promote integer signals identically to the reference."""
  values = np.array([[0, 10], [1, 11], [2, 12]], dtype=dtype)
  series = timeseries.TimeSeries.from_custom_map(
      np.arange(3, dtype=float), values, ["selected", "other"]
  )
  gain = Parameter("gain", 0.5, 0.0, 2.0)
  bias = Parameter("bias", 0.25, 0.0, 2.0)
  params = ParameterDict({"gain": gain, "bias": bias})
  transform = SignalTransform()
  transform.gain("selected", gain, target="measured")
  transform.bias("selected", bias, target="measured")

  actual = transform._apply_gains_biases(series, "measured", params)
  expected = signal_modifier.apply_bias(
      signal_modifier.apply_gain(series, "selected", gain), "selected", bias
  )

  np.testing.assert_allclose(actual.data[:, 0], [0.25, 0.75, 1.25])
  np.testing.assert_array_equal(actual.data, expected.data)
  np.testing.assert_array_equal(actual.data[:, 1], values[:, 1])
  np.testing.assert_array_equal(series.data, values)


@pytest.mark.parametrize("delay", [1.0, -1.0])
@pytest.mark.parametrize("map_second_column", [True, False])
def test_undelayed_columns_bound_the_common_window(delay, map_second_column):
  """A delayed channel must not permit extrapolation of another channel."""
  times = np.arange(5, dtype=float)
  measured_times = np.arange(-1, 6, dtype=float)
  mapping = {"a": (timeseries.SignalType.CustomObs, np.array([0]))}
  if map_second_column:
    mapping["b"] = (timeseries.SignalType.CustomObs, np.array([1]))
  predicted = timeseries.TimeSeries(
      times, np.column_stack([times, 2 * times]), mapping
  )
  measured = timeseries.TimeSeries(
      measured_times,
      np.column_stack([measured_times - delay, 2 * measured_times]),
      mapping,
  )
  param = Parameter("delay", delay, delay, delay)
  transform = SignalTransform(normalize=False)
  transform.delay("a", param)
  residual, pred, observed = transform.apply(
      ParameterDict({"delay": param}),
      predicted,
      measured,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )
  if map_second_column:
    expected_times = np.arange(1, 5) if delay > 0 else np.arange(4)
  else:
    # Unmapped columns are dropped, leaving only the delayed channel "a".
    expected_times = times + delay
  np.testing.assert_array_equal(observed.times, expected_times)
  np.testing.assert_array_equal(pred.times, expected_times)
  np.testing.assert_allclose(residual, 0, atol=1e-14)


@pytest.mark.parametrize("overridden", [False, True])
def test_inactive_delay_bounds_do_not_discard_observations(overridden):
  """Unmatched and fully overridden delays do not constrain interpolation."""
  times = np.arange(5, dtype=float)
  ts = timeseries.TimeSeries.from_custom_map(times, times[:, None], ["a"])
  unused = Parameter("unused", 10.0, 9.0, 11.0)
  zero = Parameter("zero", 0.0, 0.0, 0.0)
  transform = SignalTransform(normalize=False)
  transform.delay("*" if overridden else "missing", unused)
  if overridden:
    transform.delay("a", zero)
  residual, pred, observed = transform.apply(
      ParameterDict({"unused": unused, "zero": zero}),
      ts,
      ts,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )
  np.testing.assert_array_equal(observed.times, times)
  np.testing.assert_array_equal(pred.data, ts.data)
  np.testing.assert_array_equal(residual, np.zeros((5, 1)))


def test_fully_delayed_series_keeps_its_shifted_endpoint():
  """Zero is not included when every column has the same positive delay."""
  times = np.arange(5, dtype=float)
  predicted = timeseries.TimeSeries.from_custom_map(
      times, times[:, None], ["a"]
  )
  measured = timeseries.TimeSeries.from_custom_map(
      times + 1, times[:, None], ["a"]
  )
  delay = Parameter("delay", 1.0, 1.0, 1.0)
  transform = SignalTransform(normalize=False)
  transform.delay("*", delay)
  residual, _, observed = transform.apply(
      ParameterDict({"delay": delay}),
      predicted,
      measured,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )
  np.testing.assert_array_equal(observed.times, times + 1)
  np.testing.assert_array_equal(residual, np.zeros((5, 1)))


def test_shared_column_bounds_follow_the_applied_alias():
  """An alias overwritten at column expansion cannot narrow the window."""
  times = np.arange(5, dtype=float)
  ts = timeseries.TimeSeries(
      times,
      times[:, None],
      {
          "first": (timeseries.SignalType.CustomObs, np.array([0])),
          "last": (timeseries.SignalType.CustomObs, np.array([0])),
      },
  )
  unused = Parameter("unused", 10.0, 10.0, 10.0)
  zero = Parameter("zero", 0.0, 0.0, 0.0)
  transform = SignalTransform(normalize=False)
  transform.delay("first", unused)
  transform.delay("last", zero)
  residual, _, observed = transform.apply(
      ParameterDict({"unused": unused, "zero": zero}),
      ts,
      ts,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )
  np.testing.assert_array_equal(observed.times, times)
  np.testing.assert_array_equal(residual, np.zeros((5, 1)))


def _arm_predicted_and_reversed_measured(arm_model):
  """Predicted in model order; measured = predicted + offset, names reversed."""
  times = np.linspace(0.0, 1.0, 11)
  predicted = timeseries.TimeSeries.from_names(
      times,
      np.random.default_rng(0).standard_normal((11, arm_model.nsensordata)),
      arm_model,
  )
  names = list(predicted.signal_mapping)[::-1]
  offsets = {name: float(i + 1) for i, name in enumerate(names)}
  measured = timeseries.TimeSeries.from_names(
      times,
      np.column_stack([
          predicted.data[:, predicted.get_indices(n)[1][0]] + offsets[n]
          for n in names
      ]),
      arm_model,
      names=names,
  )
  return predicted, measured, offsets


def test_signal_transform_aligns_predicted_to_measured_layout(arm_model):
  """Residual columns, weights and enabled sensors follow measured names."""
  predicted, measured, offsets = _arm_predicted_and_reversed_measured(arm_model)
  transform = SignalTransform(normalize=False)
  transform.set_sensor_weights({"joint1_pos": 10.0})

  res, pred_out, meas_out = transform.apply(
      ParameterDict(), predicted, measured, arm_model, return_pred_all=False
  )
  for name, offset in offsets.items():
    weight = 10.0 if name == "joint1_pos" else 1.0
    cols = measured.get_indices(name)[1]
    np.testing.assert_allclose(res[:, cols], weight * offset)
    np.testing.assert_allclose(
        meas_out.data[:, cols] - pred_out.data[:, cols], offset
    )

  transform.enable_sensors(["joint1_pos", "joint3_vel"])
  res, pred_out, meas_out = transform.apply(
      ParameterDict(), predicted, measured, arm_model, return_pred_all=False
  )
  assert list(meas_out.signal_mapping) == ["joint1_pos", "joint3_vel"]
  assert list(pred_out.signal_mapping) == ["joint1_pos", "joint3_vel"]
  for name in ("joint1_pos", "joint3_vel"):
    weight = 10.0 if name == "joint1_pos" else 1.0
    np.testing.assert_allclose(
        res[:, meas_out.get_indices(name)[1]], weight * offsets[name]
    )


def test_signal_transform_accepts_measured_subset(arm_model):
  predicted, measured, offsets = _arm_predicted_and_reversed_measured(arm_model)
  subset = timeseries.TimeSeries.slice_by_name(
      measured, ["joint2_torque", "joint4_pos"]
  )
  res, _, _ = SignalTransform(normalize=False).apply(
      ParameterDict(), predicted, subset, arm_model, return_pred_all=False
  )
  np.testing.assert_allclose(
      res[:, subset.get_indices("joint4_pos")[1]], offsets["joint4_pos"]
  )
  np.testing.assert_allclose(
      res[:, subset.get_indices("joint2_torque")[1]], offsets["joint2_torque"]
  )


def test_signal_transform_gain_and_bias_default_to_predicted(arm_model):
  times = np.linspace(0.0, 1.0, 11)
  predicted = timeseries.TimeSeries.from_names(
      times,
      np.random.default_rng(1).standard_normal((11, arm_model.nsensordata)),
      arm_model,
  )
  measured = timeseries.TimeSeries.from_names(
      times, 1.5 * predicted.data + 0.2, arm_model
  )
  gain = Parameter("gain", 1.5, 0.5, 2.0)
  bias = Parameter("bias", 0.2, -1.0, 1.0)
  transform = SignalTransform(normalize=False)
  transform.gain("*", gain)
  transform.bias("*", bias)

  res, _, _ = transform.apply(
      _make_pdict(gain, bias), predicted, measured, arm_model, False
  )
  np.testing.assert_allclose(res, 0.0, atol=1e-12)


def test_signal_transform_partial_column_mapping(arm_model):
  """Unmapped columns in measured.data do not read uninitialized indices."""
  predicted, measured, offsets = _arm_predicted_and_reversed_measured(arm_model)
  # Build measured data with extra unmapped columns interleaved.
  c0 = measured.data[:, measured.get_indices("joint1_pos")[1][0]]
  c2 = measured.data[:, measured.get_indices("joint3_vel")[1][0]]
  padded = np.column_stack([c0, np.full_like(c0, 999.0), c2, np.zeros_like(c0)])
  partial_mapping = {
      "joint1_pos": (timeseries.SignalType.MjSensor, np.array([0])),
      "joint3_vel": (timeseries.SignalType.MjSensor, np.array([2])),
  }
  partial_meas = timeseries.TimeSeries(measured.times, padded, partial_mapping)

  res, pred_out, meas_out = SignalTransform(normalize=False).apply(
      ParameterDict(), predicted, partial_meas, arm_model, return_pred_all=False
  )
  assert res.shape == (len(measured.times), 2)
  assert list(meas_out.signal_mapping) == ["joint1_pos", "joint3_vel"]
  assert list(pred_out.signal_mapping) == ["joint1_pos", "joint3_vel"]
  np.testing.assert_allclose(
      res[:, meas_out.get_indices("joint1_pos")[1]], offsets["joint1_pos"]
  )
  np.testing.assert_allclose(
      res[:, meas_out.get_indices("joint3_vel")[1]], offsets["joint3_vel"]
  )


def test_signal_transform_enable_sensors_shared_columns_and_empty():
  """Step 7 matches slice_by_name column order and handles empty sensors."""
  times = np.arange(4, dtype=float)
  mapping = {
      "ab": (timeseries.SignalType.CustomObs, np.array([0, 1])),
      "b": (timeseries.SignalType.CustomObs, np.array([1])),
      "a": (timeseries.SignalType.CustomObs, np.array([0])),
  }
  predicted = timeseries.TimeSeries(
      times, np.column_stack([np.zeros(4), np.zeros(4)]), mapping
  )
  measured = timeseries.TimeSeries(
      times, np.column_stack([np.ones(4), np.full(4, 2.0)]), mapping
  )
  model = mujoco.MjModel.from_xml_string("<mujoco/>")

  transform = SignalTransform(normalize=False)
  transform.enable_sensors(["b", "a"])
  res, pred_out, meas_out = transform.apply(
      ParameterDict(), predicted, measured, model, return_pred_all=False
  )
  np.testing.assert_allclose(res, meas_out.data - pred_out.data)
  np.testing.assert_allclose(res[:, meas_out.get_indices("a")[1]], 1.0)
  np.testing.assert_allclose(res[:, meas_out.get_indices("b")[1]], 2.0)

  transform.enable_sensors([])
  res_empty, pred_empty, meas_empty = transform.apply(
      ParameterDict(), predicted, measured, model, return_pred_all=False
  )
  assert res_empty.shape == (4, 0)
  assert pred_empty.data.shape == (4, 0)
  assert meas_empty.data.shape == (4, 0)


def test_signal_transform_mapping_edge_cases_and_shared_weights():
  """Tests mapping guards and shared-column sensor_weights preservation."""
  times = np.arange(4, dtype=float)
  model = mujoco.MjModel.from_xml_string("<mujoco/>")
  mapping = {
      "s1": (timeseries.SignalType.CustomObs, np.array([0])),
      "s2": (timeseries.SignalType.CustomObs, np.array([0])),
  }
  pred_ok = timeseries.TimeSeries(times, np.zeros((4, 1)), mapping)
  meas_ok = timeseries.TimeSeries(times, np.ones((4, 1)), mapping)

  # Shared column weight must not be overwritten by later alias not in weights.
  res, _, _ = SignalTransform(normalize=False).apply(
      ParameterDict(),
      pred_ok,
      meas_ok,
      model,
      False,
      sensor_weights={"s1": 10.0},
  )
  np.testing.assert_allclose(res, 10.0)

  # Typo'd weight keys raise ValueError; valid model keys absent from measured
  # subset are ignored cleanly.
  with pytest.raises(ValueError, match="Unknown sensor weight"):
    SignalTransform(normalize=False).apply(
        ParameterDict(),
        pred_ok,
        meas_ok,
        model,
        False,
        sensor_weights={"s1_typo": 10.0},
    )
  meas_sub = timeseries.TimeSeries(
      times, np.ones((4, 1)), {"s1": mapping["s1"]}
  )
  res_sub, _, _ = SignalTransform(normalize=False).apply(
      ParameterDict(),
      pred_ok,
      meas_sub,
      model,
      False,
      sensor_weights={"s1": 3.0, "s2": 9.0},
  )
  np.testing.assert_allclose(res_sub, 3.0)

  # Enabled sensors absent from the measured data are named up front, unless
  # return_pred_all skips the slicing.
  transform = SignalTransform(normalize=False)
  transform.enable_sensors(["s1", "s2"])
  with pytest.raises(ValueError, match=r"measured data: \['s2'\]"):
    transform.apply(ParameterDict(), pred_ok, meas_sub, model, False)
  transform.apply(ParameterDict(), pred_ok, meas_sub, model, True)

  # Measured-only mapping (predicted.signal_mapping=None) raises ValueError.
  pred_unmapped = timeseries.TimeSeries(times, np.zeros((4, 1)))
  with pytest.raises(ValueError, match="signal_mapping"):
    SignalTransform().apply(
        ParameterDict(), pred_unmapped, meas_ok, model, False
    )

  # Unmapped measured data with mismatched column count raises ValueError.
  for width in (0, 2):
    meas_bad_w = timeseries.TimeSeries(times, np.zeros((4, width)))
    with pytest.raises(ValueError, match="width"):
      SignalTransform().apply(
          ParameterDict(), pred_ok, meas_bad_w, model, False
      )

  # Empty measured mapping ({}) stays empty rather than falling back via `or`.
  meas_empty_map = timeseries.TimeSeries(times, np.ones((4, 1)), {})
  res_0, pred_0, meas_0 = SignalTransform(normalize=False).apply(
      ParameterDict(), pred_ok, meas_empty_map, model, False
  )
  assert res_0.shape == (4, 0)
  assert pred_0.data.shape == (4, 0)
  assert meas_0.data.shape == (4, 0)


def test_signal_transform_enable_sensors_3d_mapping_equality():
  """3-D sensors with enable_sensors avoid ndarray truthiness error."""
  times = np.arange(4, dtype=float)
  mapping = {
      "acc": (timeseries.SignalType.CustomObs, np.array([0, 1, 2])),
      "pos": (timeseries.SignalType.CustomObs, np.array([3])),
  }
  pred = timeseries.TimeSeries(times, np.zeros((4, 4)), mapping)
  meas = timeseries.TimeSeries(times, np.ones((4, 4)), mapping)
  model = mujoco.MjModel.from_xml_string("<mujoco/>")
  transform = SignalTransform(normalize=False)
  transform.enable_sensors(["acc"])
  res, pred_out, meas_out = transform.apply(
      ParameterDict(), pred, meas, model, return_pred_all=False
  )
  assert pred_out.signal_mapping is not None
  assert meas_out.signal_mapping is not None
  assert (
      list(pred_out.signal_mapping) == list(meas_out.signal_mapping) == ["acc"]
  )
  assert pred_out.signal_mapping["acc"][0] == meas_out.signal_mapping["acc"][0]
  np.testing.assert_array_equal(
      pred_out.signal_mapping["acc"][1], meas_out.signal_mapping["acc"][1]
  )
  np.testing.assert_allclose(res, 1.0)


@pytest.mark.parametrize("delay_value", [-1.0, 0.0, 1.0])
@pytest.mark.parametrize("registered_frozen", [False, True])
def test_frozen_delay_uses_current_parameter_values(
    delay_value, registered_frozen
):
  times = np.arange(5, dtype=float)
  predicted = timeseries.TimeSeries.from_custom_map(
      times, times[:, None], ["a"]
  )
  measured = timeseries.TimeSeries.from_custom_map(
      times + delay_value, times[:, None], ["a"]
  )
  delay = Parameter("delay", 0.0, -10.0, 10.0, frozen=registered_frozen)
  transform = SignalTransform(normalize=False)
  transform.delay("*", delay)
  current_params = _make_pdict(delay).copy()
  current_params["delay"].value[:] = delay_value
  current_params["delay"].frozen = True

  residual, pred, observed = transform.apply(
      current_params,
      predicted,
      measured,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )

  np.testing.assert_array_equal(observed.times, measured.times)
  np.testing.assert_array_equal(pred.data, measured.data)
  np.testing.assert_array_equal(residual, np.zeros((5, 1)))
  np.testing.assert_array_equal(delay.value, [0.0])
  assert delay.frozen == registered_frozen


@pytest.mark.parametrize("delay_value", [-0.01, 0.0, 0.01])
def test_optimize_gain_with_frozen_delay(arm_model, delay_value):
  times = np.arange(21) * arm_model.opt.timestep
  control = timeseries.TimeSeries(
      times, np.full((len(times), arm_model.nu), 0.1)
  )
  data = mujoco.MjData(arm_model)
  initial_state = sysid.create_initial_state(
      arm_model, data.qpos, data.qvel, data.act
  )
  predicted = sysid.sysid_rollout(arm_model, data, control, initial_state)[
      0
  ].sensordata
  measured = timeseries.TimeSeries(
      predicted.times + delay_value,
      predicted.data * 1.5,
      predicted.signal_mapping,
  )
  delay = Parameter("delay", 0.0, -1.0, 1.0)
  gain = Parameter("gain", 1.0, 0.5, 2.0)
  transform = SignalTransform(normalize=False)
  transform.delay("*", delay)
  transform.gain("*", gain, target="predicted")
  params = _make_pdict(delay, gain).copy()
  params["delay"].value[:] = delay_value
  params["delay"].frozen = True

  def residual_fn(x, current_params):
    current_params.update_from_vector(x)
    values, pred, observed = transform.apply(
        current_params, predicted, measured, arm_model, return_pred_all=True
    )
    return [values.ravel()], [pred], [observed]

  optimized, result = optimize.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )

  assert result.success
  assert optimized.size == 1
  assert optimized["delay"].frozen
  np.testing.assert_array_equal(optimized["delay"].value, [delay_value])
  np.testing.assert_allclose(optimized["gain"].value, [1.5], atol=1e-8)
  np.testing.assert_allclose(result.fun, 0.0, atol=1e-8)


@pytest.mark.parametrize("free_value", [-0.5, 0.0, 1.0])
def test_mixed_frozen_and_free_delays_preserve_active_bounds(free_value):
  times = np.arange(5, dtype=float)
  mapping = {
      "first": (timeseries.SignalType.CustomObs, np.array([0])),
      "alias": (timeseries.SignalType.CustomObs, np.array([0])),
      "free": (timeseries.SignalType.CustomObs, np.array([1])),
  }
  predicted = timeseries.TimeSeries(
      times, np.column_stack([times, 2 * times]), mapping
  )
  measured = timeseries.TimeSeries(
      times, np.column_stack([times - 0.25, 2 * (times - free_value)]), mapping
  )
  fixed = Parameter("fixed", 0.25, -10.0, 10.0, frozen=True)
  free = Parameter("free", free_value, -0.5, 1.0)
  unused = Parameter("unused", 99.0, -100.0, 100.0, frozen=True)
  transform = SignalTransform(normalize=False)
  transform.delay("*", fixed)
  transform.delay("free", free)
  transform.delay("first", unused)

  residual, _, observed = transform.apply(
      _make_pdict(fixed, free, unused),
      predicted,
      measured,
      mujoco.MjModel.from_xml_string("<mujoco/>"),
      return_pred_all=True,
  )

  # The later alias replaces "first" at column expansion. Only the free
  # parameter's declared range, rather than its current value, crops the data.
  np.testing.assert_array_equal(observed.times, [1.0, 2.0, 3.0])
  np.testing.assert_allclose(residual, np.zeros((3, 2)), atol=1e-14)
