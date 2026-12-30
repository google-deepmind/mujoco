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
"""Tests for the Parameter and ParameterDict classes."""

import pickle

import mujoco
from mujoco import sysid
from mujoco.sysid._src import model_modifier
from mujoco.sysid._src import parameter
import numpy as np
import pytest


def test_scalar_parameter():
  """A single-valued parameter round-trips through vector conversion, sampling, and reset."""
  param = parameter.Parameter("test", 1.0, 0.5, 2.0)

  assert param.name == "test"
  assert param.size == 1
  assert param.shape == (1,)
  assert param.nominal == 1.0
  assert param.value == 1.0
  assert param.min_value == 0.5
  assert param.max_value == 2.0

  np.testing.assert_array_equal(param.as_vector(), [1.0])
  param.update_from_vector(np.array([1.5]))
  np.testing.assert_array_equal(param.value, [1.5])
  np.testing.assert_array_equal(param.as_vector(), [1.5])

  lower, upper = param.get_bounds()
  np.testing.assert_array_equal(lower, [0.5])
  np.testing.assert_array_equal(upper, [2.0])

  param.reset()
  np.testing.assert_array_equal(param.value, [1.0])

  rng = np.random.default_rng(42)
  sample = param.sample(rng)
  assert 0.5 <= sample[0] <= 2.0


def test_vector_parameter():
  """A multi-valued parameter preserves element-wise bounds and resets correctly."""
  param = parameter.Parameter("test_vector", [1.0, 2.0], [0.5, 1.0], [2.0, 3.0])

  assert param.name == "test_vector"
  assert param.size == 2
  assert param.shape == (2,)
  np.testing.assert_array_equal(param.nominal, [1.0, 2.0])
  np.testing.assert_array_equal(param.value, [1.0, 2.0])
  np.testing.assert_array_equal(param.min_value, [0.5, 1.0])
  np.testing.assert_array_equal(param.max_value, [2.0, 3.0])

  np.testing.assert_array_equal(param.as_vector(), [1.0, 2.0])
  param.update_from_vector(np.array([1.5, 2.5]))
  np.testing.assert_array_equal(param.value, [1.5, 2.5])

  lower, upper = param.get_bounds()
  np.testing.assert_array_equal(lower, [0.5, 1.0])
  np.testing.assert_array_equal(upper, [2.0, 3.0])

  param.reset()
  np.testing.assert_array_equal(param.value, [1.0, 2.0])


def test_parameter_dict():
  """A dict of mixed scalar/vector params flattens to one vector and reconstructs."""
  param1 = parameter.Parameter("param1", 1.0, 0.5, 2.0)
  param2 = parameter.Parameter("param2", [2.0, 3.0], [1.0, 2.0], [3.0, 4.0])
  params = parameter.ParameterDict({"param1": param1, "param2": param2})

  assert params.size == 3  # 1 + 2
  assert len(params) == 2

  assert params["param1"] is param1
  assert params["param2"] is param2

  np.testing.assert_array_equal(params.as_vector(), [1.0, 2.0, 3.0])

  params.update_from_vector(np.array([1.5, 2.5, 3.5]))
  np.testing.assert_array_equal(params["param1"].value, [1.5])
  np.testing.assert_array_equal(params["param2"].value, [2.5, 3.5])

  lower, upper = params.get_bounds()
  np.testing.assert_array_equal(lower, [0.5, 1.0, 2.0])
  np.testing.assert_array_equal(upper, [2.0, 3.0, 4.0])

  params.reset()
  np.testing.assert_array_equal(params["param1"].value, [1.0])
  np.testing.assert_array_equal(params["param2"].value, [2.0, 3.0])

  rng = np.random.default_rng(42)
  sample = params.sample(rng=rng)
  assert len(sample) == 3


def test_save_and_load_round_trip(tmp_path):
  """Saving to YAML and loading back recovers modified values, nominals, and bounds."""
  param1 = parameter.Parameter("p1", 1.0, 0.0, 2.0)
  param2 = parameter.Parameter("p2", [3.0, 4.0], [1.0, 2.0], [5.0, 6.0])
  params = parameter.ParameterDict({"p1": param1, "p2": param2})
  params.update_from_vector(np.array([0.7, 3.5, 4.5]))

  path = tmp_path / "params.yaml"
  params.save_to_disk(path)

  loaded = parameter.ParameterDict.load_from_disk(path)
  np.testing.assert_array_equal(loaded.as_vector(), [0.7, 3.5, 4.5])
  np.testing.assert_array_equal(loaded["p1"].nominal, [1.0])
  np.testing.assert_array_equal(loaded["p2"].min_value, [1.0, 2.0])


@pytest.mark.parametrize("serialization", ["yaml", "pickle"])
def test_restored_parameters_can_apply_modifiers(
    tmp_path, box_spec, serialization
):
  mass = parameter.Parameter(
      "mass",
      5.0,
      1.0,
      10.0,
      modifier=lambda spec, p: setattr(spec.body("box"), "mass", p.value[0]),
  )
  params = parameter.ParameterDict({"mass": mass})
  params.update_from_vector(np.array([7.0]))

  if serialization == "yaml":
    path = tmp_path / "params.yaml"
    params.save_to_disk(path)
    restored = parameter.ParameterDict.load_from_disk(path)
  else:
    restored = pickle.loads(pickle.dumps(params))

  model = model_modifier.apply_param_modifiers(restored, box_spec)
  assert model.body("box").mass[0] == pytest.approx(5.0)
  assert restored["mass"].modifier is None
  np.testing.assert_array_equal(restored["mass"].value, [7.0])

  restored["mass"].modifier = mass.modifier
  model = model_modifier.apply_param_modifiers(restored, box_spec)
  assert model.body("box").mass[0] == pytest.approx(7.0)


@pytest.mark.parametrize("serialization", ["yaml", "pickle"])
@pytest.mark.parametrize("scale_rot_inertia", [False, True])
@pytest.mark.parametrize("inertia_type", list(parameter.InertiaType))
def test_restored_inertia_parameters_can_be_applied(
    tmp_path, box_spec, serialization, scale_rot_inertia, inertia_type
):
  """Restored inertia parameters give the same model as the originals."""
  param = model_modifier.body_inertia_param(
      box_spec,
      box_spec.compile(),
      "box",
      inertia_type=inertia_type,
      scale_rot_inertia=scale_rot_inertia,
  )
  params = parameter.ParameterDict({param.name: param})
  params.randomize(rng=np.random.default_rng(0))

  if serialization == "yaml":
    path = tmp_path / "params.yaml"
    params.save_to_disk(path)
    restored = parameter.ParameterDict.load_from_disk(path)
  else:
    restored = pickle.loads(pickle.dumps(params))
  restored[param.name].modifier = (
      lambda spec, p: model_modifier.apply_body_inertia(spec, "box", p)
  )

  expected = model_modifier.apply_param_modifiers(params, box_spec).body("box")
  actual = model_modifier.apply_param_modifiers(restored, box_spec).body("box")
  assert restored[param.name].inertia_type is inertia_type
  np.testing.assert_array_equal(actual.mass, expected.mass)
  np.testing.assert_array_equal(actual.ipos, expected.ipos)
  np.testing.assert_array_equal(actual.inertia, expected.inertia)
  np.testing.assert_array_equal(actual.iquat, expected.iquat)


def test_randomize_stays_in_bounds():
  """Randomized parameter values always stay within their declared bounds."""
  param1 = parameter.Parameter("a", 5.0, 2.0, 8.0)
  param2 = parameter.Parameter("b", [1.0, 2.0], [0.0, 0.0], [3.0, 3.0])
  params = parameter.ParameterDict({"a": param1, "b": param2})

  rng = np.random.default_rng(0)
  for _ in range(10):
    params.randomize(rng=rng)
    lower, upper = params.get_bounds()
    vec = params.as_vector()
    assert np.all(vec >= lower)
    assert np.all(vec <= upper)


def test_frozen_param_excluded():
  """Freezing a parameter hides it from the optimizer: excluded from vector ops."""
  p1 = parameter.Parameter("free", 1.0, 0.0, 2.0)
  p2 = parameter.Parameter("frozen", 5.0, 3.0, 7.0, frozen=True)
  params = parameter.ParameterDict({"free": p1, "frozen": p2})

  assert params.size == 1
  np.testing.assert_array_equal(params.as_vector(), [1.0])

  params.update_from_vector(np.array([1.5]))
  np.testing.assert_array_equal(params["free"].value, [1.5])
  # Frozen param unchanged.
  np.testing.assert_array_equal(params["frozen"].value, [5.0])


def test_move_off_bound():
  """At-bound (or essentially at-bound) values shift inward; interior is untouched."""
  # At lower bound, at upper bound, essentially-at-lower, interior, vector mixed,
  # custom fraction, and degenerate (zero-range) bounds.
  cases = [
      (0.0, 0.0, 20.0, 0.05, 1.0),    # at lower -> 0.05 * 20
      (1e-8, 0.0, 20.0, 0.05, 1.0),   # essentially at lower
      (20.0, 0.0, 20.0, 0.05, 19.0),  # at upper -> 20 - 0.05 * 20
      (5.0, 0.0, 20.0, 0.05, 5.0),    # interior unchanged
      (0.0, 0.0, 100.0, 0.1, 10.0),   # custom fraction
      (3.0, 3.0, 3.0, 0.05, 3.0),     # zero-range bound, pinned
  ]
  for nominal, lo, hi, fraction, expected in cases:
    p = parameter.Parameter("d", nominal, lo, hi)
    p.move_off_bound(fraction=fraction)
    np.testing.assert_allclose(p.value, [expected])

  # Vector parameter: only at-bound components are shifted.
  p = parameter.Parameter(
      "v", [0.0, 5.0, 10.0], [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]
  )
  p.move_off_bound()
  np.testing.assert_allclose(p.value, [0.5, 5.0, 9.5])


def test_move_off_bounds_dict_skips_frozen_and_returns_self():
  """ParameterDict shifts free params, leaves frozen alone, returns self."""
  pdict = parameter.ParameterDict()
  pdict.add(parameter.Parameter("free", 0.0, 0.0, 1.0))
  pdict.add(parameter.Parameter("frozen", 0.0, 0.0, 1.0, frozen=True))
  assert pdict.move_off_bounds() is pdict
  np.testing.assert_allclose(pdict["free"].value, [0.05])
  np.testing.assert_allclose(pdict["frozen"].value, [0.0])


@pytest.mark.parametrize(
    "nominal,lower,upper",
    [
        (1.0, -np.inf, np.inf),
        (1.0, 0.0, np.inf),
        (1.0, -np.inf, 10.0),
    ],
)
def test_move_off_bound_preserves_unbounded_components(nominal, lower, upper):
  param = parameter.Parameter("value", nominal, lower, upper)

  with np.errstate(invalid="raise", over="raise"):
    param.move_off_bound()

  np.testing.assert_array_equal(param.value, [nominal])
  np.testing.assert_array_equal(param.min_value, [lower])
  np.testing.assert_array_equal(param.max_value, [upper])


@pytest.mark.parametrize(
    "nominal,lower,upper,fraction,expected",
    [
        (0.0, 0.0, np.inf, 0.05, 0.05),
        (1e-6, 0.0, np.inf, 0.05, 0.05),
        (10.0, 10.0, np.inf, 0.05, 10.5),
        (-10.0, -10.0, np.inf, 0.05, -9.5),
        (0.0, -np.inf, 0.0, 0.05, -0.05),
        (10.0, -np.inf, 10.0, 0.05, 9.5),
        (10.0 - 1e-4, -np.inf, 10.0, 0.05, 9.5),
        (0.0, 0.0, np.inf, 0.1, 0.1),
    ],
)
def test_move_off_bound_nudges_one_sided_bounds(
    nominal, lower, upper, fraction, expected
):
  """Values on a one-sided finite bound shift inward using max(|bound|, 1)."""
  param = parameter.Parameter("value", nominal, lower, upper)

  with np.errstate(invalid="raise", over="raise"):
    param.move_off_bound(fraction=fraction)

  np.testing.assert_allclose(param.value, [expected])
  np.testing.assert_array_equal(param.min_value, [lower])
  np.testing.assert_array_equal(param.max_value, [upper])


@pytest.mark.parametrize("dtype", [np.int64, np.float32, np.float64])
def test_move_off_bound_handles_mixed_matrix_bounds(dtype):
  nominal = np.array([[0, 10, 1], [0, 10, 3], [1, 1, 3]], dtype=dtype)
  lower = np.array([[0, 0, -np.inf], [0, -np.inf, 3], [0, -np.inf, 3]])
  upper = np.array([[10, 10, np.inf], [np.inf, 10, 3], [np.inf, 10, 3]])
  param = parameter.Parameter("values", nominal, lower, upper)

  with np.errstate(invalid="raise", over="raise"):
    param.move_off_bound()

  np.testing.assert_allclose(
      param.value, [[0.5, 9.5, 1.0], [0.05, 9.5, 3.0], [1.0, 1.0, 3.0]]
  )
  np.testing.assert_array_equal(param.nominal, nominal)
  np.testing.assert_array_equal(param.min_value, lower)
  np.testing.assert_array_equal(param.max_value, upper)


def test_moved_start_allows_unbounded_sensor_calibration(arm_model):
  times = np.arange(21) * arm_model.opt.timestep
  control = sysid.TimeSeries(times, np.full((len(times), arm_model.nu), 0.1))
  data = mujoco.MjData(arm_model)
  initial_state = sysid.create_initial_state(
      arm_model, data.qpos, data.qvel, data.act
  )
  predicted = sysid.sysid_rollout(arm_model, data, control, initial_state)[
      0
  ].sensordata
  measured = sysid.TimeSeries(
      predicted.times,
      1.5 * predicted.data - 0.25,
      predicted.signal_mapping,
  )
  gain = parameter.Parameter("gain", 0.5, 0.5, 2.0)
  bias = parameter.Parameter("bias", 1.0, -np.inf, np.inf)
  params = parameter.ParameterDict({"gain": gain, "bias": bias})
  params.move_off_bounds()
  transform = sysid.SignalTransform(normalize=False)
  transform.gain("*", gain, target="predicted")
  transform.bias("*", bias, target="predicted")

  def residual_fn(x, current_params):
    current_params.update_from_vector(x)
    values, pred, observed = transform.apply(
        current_params, predicted, measured, arm_model, return_pred_all=True
    )
    return [values.ravel()], [pred], [observed]

  optimized, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )

  assert result.success
  np.testing.assert_allclose(optimized.as_vector(), [1.5, -0.25], atol=1e-8)
  np.testing.assert_allclose(result.fun, 0.0, atol=1e-8)


@pytest.mark.parametrize("shape", [(1,), (3,), (2, 3), (2, 1, 2)])
def test_randomize_preserves_shapes_and_frozen_values(shape):
  """Randomized parameters retain their shapes and leave frozen values intact."""
  nominal = np.zeros(shape)
  lower = np.full(shape, -1.0)
  upper = np.full(shape, 1.0)
  free = parameter.Parameter("free", nominal, lower, upper)
  frozen = parameter.Parameter("frozen", nominal, lower, upper, frozen=True)
  frozen.value = np.full(shape, 0.25)
  params = parameter.ParameterDict({"free": free, "frozen": frozen})

  params.randomize(np.random.default_rng(42))
  first_sample = free.value.copy()

  assert free.value.shape == shape
  assert np.all(free.value >= lower)
  assert np.all(free.value <= upper)
  np.testing.assert_array_equal(free.nominal, nominal)
  np.testing.assert_array_equal(frozen.value, np.full(shape, 0.25))

  # Re-seeding with the same seed reproduces the same shaped sample.
  params.randomize(np.random.default_rng(42))
  np.testing.assert_array_equal(free.value, first_sample)


def test_randomized_matrix_reaches_native_model_modifier(box_spec):
  """Randomized multidimensional parameters retain their shape for modifiers."""
  nominal = np.array([[0.1, 0.1, 0.1], [0.0, 0.0, 0.0]])
  lower = np.array([[0.08, 0.08, 0.08], [-0.01, -0.01, -0.01]])
  upper = np.array([[0.12, 0.12, 0.12], [0.01, 0.01, 0.01]])

  def modify_body(spec, param):
    body = spec.body("box")
    body.inertia[:] = param.value[0]
    body.ipos[:] = param.value[1]

  param = parameter.Parameter(
      "inertial", nominal, lower, upper, modifier=modify_body
  )
  params = parameter.ParameterDict({"inertial": param})
  params.randomize(np.random.default_rng(42))
  model = model_modifier.apply_param_modifiers(params, box_spec)

  assert param.value.shape == nominal.shape
  np.testing.assert_allclose(model.body("box").inertia, param.value[0])
  np.testing.assert_allclose(model.body("box").ipos, param.value[1])
