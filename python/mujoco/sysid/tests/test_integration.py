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
"""End-to-end integration tests for mujoco.sysid."""

import logging
import pathlib
import tempfile

import mujoco
import mujoco.rollout as rollout
from mujoco import sysid
import numpy as np
import pytest


# ---------------------------------------------------------------------------
# Models
# ---------------------------------------------------------------------------

SPRING_MASS_XML = """\
<mujoco model="spring_mass">
  <option timestep="0.002">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <body name="ball" pos="0 0 0.1">
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.001 0.001 0.001"/>
      <joint name="slide" type="slide" axis="1 0 0"
             stiffness="100" damping="5.0"/>
      <geom type="sphere" size="0.05"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="push" joint="slide"/>
  </actuator>
  <sensor>
    <jointpos name="position" joint="slide"/>
    <jointvel name="velocity" joint="slide"/>
  </sensor>
</mujoco>
"""

ARM_XML = """\
<mujoco model="arm">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <body name="link1" pos="0 0 0.1">
      <inertial pos="0 0 0.05" mass="1.0" diaginertia="0.01 0.01 0.005"/>
      <joint name="joint1" type="hinge" axis="0 0 1" range="-3.14 3.14"
             armature="0.5" damping="1.0"/>
      <geom type="capsule" fromto="0 0 0 0 0 0.1" size="0.04"/>
      <body name="link2" pos="0 0 0.1">
        <inertial pos="0 0 0.05" mass="0.8" diaginertia="0.008 0.008 0.004"/>
        <joint name="joint2" type="hinge" axis="0 1 0" range="-3.14 3.14"
               armature="0.4" damping="0.8"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.1" size="0.035"/>
        <body name="link3" pos="0 0 0.1">
          <inertial pos="0 0 0.05" mass="0.6" diaginertia="0.006 0.006 0.003"/>
          <joint name="joint3" type="hinge" axis="0 1 0" range="-3.14 3.14"
                 armature="0.3" damping="0.6"/>
          <geom type="capsule" fromto="0 0 0 0 0 0.1" size="0.03"/>
          <body name="link4" pos="0 0 0.1">
            <inertial pos="0 0 0.04" mass="0.4" diaginertia="0.004 0.004 0.002"/>
            <joint name="joint4" type="hinge" axis="0 0 1" range="-3.14 3.14"
                   armature="0.2" damping="0.4"/>
            <geom type="capsule" fromto="0 0 0 0 0 0.08" size="0.025"/>
            <body name="link5" pos="0 0 0.08">
              <inertial pos="0 0 0.03" mass="0.2" diaginertia="0.002 0.002 0.001"/>
              <joint name="joint5" type="hinge" axis="0 1 0" range="-3.14 3.14"
                     armature="0.1" damping="0.2"/>
              <geom type="capsule" fromto="0 0 0 0 0 0.06" size="0.02"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="act1" joint="joint1"/>
    <motor name="act2" joint="joint2"/>
    <motor name="act3" joint="joint3"/>
    <motor name="act4" joint="joint4"/>
    <motor name="act5" joint="joint5"/>
  </actuator>
  <sensor>
    <jointpos name="joint1_pos" joint="joint1"/>
    <jointpos name="joint2_pos" joint="joint2"/>
    <jointpos name="joint3_pos" joint="joint3"/>
    <jointpos name="joint4_pos" joint="joint4"/>
    <jointpos name="joint5_pos" joint="joint5"/>
    <jointvel name="joint1_vel" joint="joint1"/>
    <jointvel name="joint2_vel" joint="joint2"/>
    <jointvel name="joint3_vel" joint="joint3"/>
    <jointvel name="joint4_vel" joint="joint4"/>
    <jointvel name="joint5_vel" joint="joint5"/>
  </sensor>
</mujoco>
"""

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5"]
TRUE_ARMATURE = {"joint1": 0.5, "joint2": 0.4, "joint3": 0.3,
                 "joint4": 0.2, "joint5": 0.1}


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _generate_data(xml, ctrl_fn, duration):
  """Rollout a model and return (spec, initial_state, control_ts, sensor_ts)."""
  spec = mujoco.MjSpec.from_string(xml)
  model = spec.compile()
  data = mujoco.MjData(model)

  n_steps = int(duration / model.opt.timestep)
  t = np.arange(n_steps) * model.opt.timestep
  ctrl = ctrl_fn(t)

  initial_state = sysid.create_initial_state(
      model, data.qpos, data.qvel, data.act
  )
  state, sensor = rollout.rollout(model, data, initial_state, ctrl)
  state = np.squeeze(state, axis=0)
  sensor = np.squeeze(sensor, axis=0)
  # Sensor sample k is evaluated at the start of step k.
  times = np.concatenate(([initial_state[0]], state[:-1, 0]))

  control_ts = sysid.TimeSeries(t, ctrl)
  sensor_ts = sysid.TimeSeries.from_names(times, sensor, model)
  return spec, initial_state, control_ts, sensor_ts


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

def test_spring_mass_recover_mass():
  """Recover true mass=1.0 starting from initial guess of 2.0."""
  spec, initial_state, control_ts, sensor_ts = _generate_data(
      SPRING_MASS_XML,
      ctrl_fn=lambda t: (
          5.0 * np.sin(2 * np.pi * 1.5 * t)
          + 3.0 * np.sin(2 * np.pi * 3.7 * t)
      ).reshape(-1, 1),
      duration=3.0,
  )

  params = sysid.ParameterDict()
  params.add(sysid.Parameter(
      "mass", nominal=1.0, min_value=0.3, max_value=3.0,
      modifier=lambda s, p: setattr(s.body("ball"), "mass", p.value[0]),
  ))
  params["mass"].value[:] = 2.0

  ms = sysid.ModelSequences(
      "spring_mass", spec, "measured", initial_state, control_ts, sensor_ts,
  )
  residual_fn = sysid.build_residual_fn(models_sequences=[ms])
  opt_params, _ = sysid.optimize(
      initial_params=params, residual_fn=residual_fn, optimizer="mujoco",
  )

  np.testing.assert_allclose(opt_params["mass"].value[0], 1.0, atol=1e-4)


def test_arm_recover_armature():
  """Recover 5 joint armature values and verify save_results."""
  spec, initial_state, control_ts, sensor_ts = _generate_data(
      ARM_XML,
      ctrl_fn=lambda t: np.column_stack([
          5.0 * np.sin(2 * np.pi * 0.5 * t),
          4.0 * np.sin(2 * np.pi * 0.7 * t + 0.5),
          3.0 * np.sin(2 * np.pi * 0.4 * t + 1.0),
          2.0 * np.sin(2 * np.pi * 0.9 * t + 1.5),
          1.0 * np.sin(2 * np.pi * 0.6 * t + 2.0),
      ]),
      duration=2.0,
  )

  params = sysid.ParameterDict()
  for name in JOINT_NAMES:
    params.add(sysid.Parameter(
        f"{name}_armature",
        nominal=TRUE_ARMATURE[name],
        min_value=0.001,
        max_value=1.0,
        modifier=lambda s, p, n=name: setattr(
            s.joint(n), "armature", p.value[0]
        ),
    ))
    params[f"{name}_armature"].value[:] = 0.01

  ms = sysid.ModelSequences(
      "arm", spec, "sinusoidal", initial_state, control_ts, sensor_ts,
  )
  residual_fn = sysid.build_residual_fn(models_sequences=[ms])
  opt_params, opt_result = sysid.optimize(
      initial_params=params, residual_fn=residual_fn, optimizer="mujoco",
  )

  for name in JOINT_NAMES:
    np.testing.assert_allclose(
        opt_params[f"{name}_armature"].value[0],
        TRUE_ARMATURE[name],
        atol=1e-4,
    )

  # Verify save_results produces expected files.
  with tempfile.TemporaryDirectory() as tmpdir:
    sysid.save_results(
        experiment_results_folder=tmpdir,
        models_sequences=[ms],
        initial_params=params,
        opt_params=opt_params,
        opt_result=opt_result,
        residual_fn=residual_fn,
    )
    result_dir = pathlib.Path(tmpdir)
    assert (result_dir / "params_x_0.yaml").exists()
    assert (result_dir / "params_x_hat.yaml").exists()
    assert (result_dir / "results.pkl").exists()
    assert (result_dir / "confidence.pkl").exists()
    assert (result_dir / "arm.xml").exists()


def test_save_results_writes_the_identified_model(tmp_path):
  """Saved XML reflects opt_params even when spec starts at another value."""
  spec, initial_state, control_ts, sensor_ts = _generate_data(
      SPRING_MASS_XML,
      ctrl_fn=lambda t: (
          5.0 * np.sin(2 * np.pi * 1.5 * t) + 3.0 * np.sin(2 * np.pi * 3.7 * t)
      ).reshape(-1, 1),
      duration=1.0,
  )
  # Give the caller's spec a different initial mass from the true mass (1.0).
  spec.body("ball").mass = 2.0
  spec.compile()

  params = sysid.ParameterDict()
  params.add(
      sysid.Parameter(
          "mass",
          nominal=2.0,
          min_value=0.3,
          max_value=3.0,
          modifier=lambda s, p: setattr(s.body("ball"), "mass", p.value[0]),
      )
  )
  ms = sysid.ModelSequences(
      "spring_mass", spec, "measured", initial_state, control_ts, sensor_ts
  )
  residual_fn = sysid.build_residual_fn(models_sequences=[ms], n_threads=1)
  opt_params, opt_result = sysid.optimize(
      initial_params=params,
      residual_fn=residual_fn,
      optimizer="mujoco",
      verbose=False,
      max_iters=30,
  )

  sysid.save_results(
      tmp_path, [ms], params, opt_params, opt_result, residual_fn
  )

  saved = mujoco.MjSpec.from_file(
      (tmp_path / "spring_mass.xml").as_posix()
  ).compile()
  identified = sysid.apply_param_modifiers(opt_params, spec)
  np.testing.assert_allclose(saved.body_mass, identified.body_mass, rtol=1e-6)
  assert not np.allclose(saved.body_mass, spec.compile().body_mass)


def _rank_1_residual_fn(x, p):
  # Residual depends only on x[0]: J = [[1, 0], [2, 0]] is 2x2 rank 1.
  del p
  if x.ndim == 1:
    r = np.array([x[0] - 1.0, 2.0 * x[0] - 2.0])
  else:
    r = np.stack([x[0] - 1.0, 2.0 * x[0] - 2.0])
  return [r], None, None


def _full_rank_residual_fn(x, p):
  del p
  if x.ndim == 1:
    r = np.array([x[0] - 1.0, x[1] - 2.0])
  else:
    r = np.stack([x[0] - 1.0, x[1] - 2.0])
  return [r], None, None


@pytest.mark.parametrize("residual_fn,expect_warning", [
    (_rank_1_residual_fn, True),
    (_full_rank_residual_fn, False),
])
def test_check_conditioning(residual_fn, expect_warning, caplog):
  """check_conditioning=True warns iff cond(J^T J) is large at the start."""
  params = sysid.ParameterDict()
  params.add(sysid.Parameter("a", 1.0, -10.0, 10.0))
  params.add(sysid.Parameter("b", 1.0, -10.0, 10.0))

  with caplog.at_level(logging.WARNING, logger="absl"):
    sysid.optimize(
        initial_params=params, residual_fn=residual_fn,
        optimizer="scipy", verbose=False, check_conditioning=True,
        max_iters=1,
    )
  fired = any("cond(J^T J)" in r.message for r in caplog.records)
  assert fired is expect_warning


def test_single_observation_native_motor_gain_calibration():
  """A single force observation is enough to calibrate a motor gain."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <actuator><motor name="motor" joint="slide"/></actuator>
    <sensor><jointactuatorfrc name="force" joint="slide"/></sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(model, np.array([0.2]))
  control = sysid.TimeSeries(np.array([0.0, 0.01]), np.full((2, 1), 2.0))
  state, sensor = rollout.rollout(
      model, mujoco.MjData(model), initial_state, control.data
  )
  sequence = sysid.ModelSequences(
      "motor",
      spec,
      "measurement",
      initial_state,
      control,
      sysid.TimeSeries.from_names(
          np.concatenate(([initial_state[0]], state[0, :-1, 0])),
          sensor[0],
          model,
      ),
  )
  def set_gain(model_spec, p):
    model_spec.actuator("motor").gainprm[0] = p.value[0]

  params = sysid.ParameterDict()
  params.add(sysid.Parameter("gain", 1.5, 0.5, 2.0, modifier=set_gain))
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence], n_threads=1
  )

  optimized, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False, max_iters=20
  )

  np.testing.assert_allclose(optimized["gain"].value, [1.0], atol=1e-6)
  assert np.isfinite(result.fun).all()


def test_identification_retains_frozen_mass():
  """Optimization excludes frozen parameters while applying their fixed values."""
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
  mass = sysid.Parameter(
      "mass",
      1.0,
      0.5,
      3.0,
      frozen=True,
      modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
  )
  mass.value[:] = 2.0
  gain = sysid.Parameter(
      "gain",
      1.0,
      0.25,
      2.0,
      modifier=lambda s, p: s.actuator("motor").gainprm.__setitem__(
          0, p.value[0]
      ),
  )
  params = sysid.ParameterDict({"mass": mass, "gain": gain})
  true_spec = spec.copy()
  true_spec.body("body").mass = 2.0
  true_spec.actuator("motor").gainprm[0] = 1.5
  model = true_spec.compile()
  initial_state = sysid.create_initial_state(
      model, np.array([0.2]), np.array([0.1])
  )
  times = np.arange(21) * model.opt.timestep
  control = np.full((len(times), 1), 2.0)
  state, sensor = rollout.rollout(
      model, mujoco.MjData(model), initial_state, control
  )
  sequence = sysid.ModelSequences(
      "body",
      spec,
      "measurement",
      initial_state,
      sysid.TimeSeries(times, control),
      sysid.TimeSeries.from_names(
          np.concatenate(([initial_state[0]], state[0, :-1, 0])),
          sensor[0],
          model,
      ),
  )
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence], n_threads=1
  )

  optimized, result = sysid.optimize(
      params, residual_fn, optimizer="mujoco", verbose=False, max_iters=30
  )

  np.testing.assert_allclose(optimized["gain"].value, [1.5], atol=1e-5)
  np.testing.assert_array_equal(optimized["mass"].value, [2.0])
  assert optimized["mass"].frozen
  assert result.x.size == 1


def test_native_calibration_with_integer_sensor_counts():
  """Calibrating a gain against integer sensor counts recovers fractional gain."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="slide" type="slide"/><geom size="0.1"/></body>
    </worldbody>
    <actuator><motor name="motor" joint="slide"/></actuator>
    <sensor><jointactuatorfrc name="force" joint="slide"/></sensor>
  </mujoco>
  """)
  model = spec.compile()
  initial_state = sysid.create_initial_state(model, np.array([0.2]))
  times = np.arange(4) * model.opt.timestep
  control = np.full((len(times), 1), 2.0)
  state, sensor = rollout.rollout(
      model, mujoco.MjData(model), initial_state, control
  )
  counts = (sensor[0] * 2).astype(np.int64)
  sequence = sysid.ModelSequences(
      "motor",
      spec,
      "measurement",
      initial_state,
      sysid.TimeSeries(times, control),
      sysid.TimeSeries.from_names(
          np.concatenate(([initial_state[0]], state[0, :-1, 0])),
          counts,
          model,
      ),
  )
  gain = sysid.Parameter("gain", 0.8, 0.25, 2.0)
  params = sysid.ParameterDict({"gain": gain})
  transform = sysid.SignalTransform(normalize=False)
  transform.gain("force", gain, target="measured")
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence], modify_residual=transform.apply, n_threads=1
  )

  optimized, _ = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False, max_iters=20
  )

  np.testing.assert_allclose(optimized["gain"].value, [0.5], atol=1e-6)
  np.testing.assert_array_equal(sequence.sensordata[0].data, counts)


@pytest.fixture
def off_grid_control_problem():
  """Builds a slide-mass problem with off-grid control timestamps."""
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
  initial_state = sysid.create_initial_state(
      model, np.array([0.2]), np.array([0.1])
  )
  recorded_times = np.array([0.0, 0.02, 0.04, 0.06, 0.08, 0.095])
  control = sysid.TimeSeries(recorded_times, (100 * recorded_times)[:, None])
  simulation_times = np.arange(11) * model.opt.timestep
  simulation_control = control.resample(new_times=simulation_times).data
  state, sensor = rollout.rollout(
      model, mujoco.MjData(model), initial_state, simulation_control
  )
  sequence = sysid.ModelSequences(
      "body",
      spec,
      "measurement",
      initial_state,
      control,
      sysid.TimeSeries.from_names(
          np.concatenate(([initial_state[0]], state[0, :-1, 0])),
          sensor[0],
          model,
      ),
  )
  params = sysid.ParameterDict()
  params.add(
      sysid.Parameter(
          "mass",
          1.0,
          0.5,
          2.0,
          modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
      )
  )
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence], n_threads=1
  )
  return params, residual_fn


def test_native_residual_matches_off_grid_control_measurements(
    off_grid_control_problem,
):
  """Native residuals are zero for off-grid controls at the true parameters."""
  params, residual_fn = off_grid_control_problem

  values, _, _ = residual_fn(params.as_vector(), params)

  np.testing.assert_allclose(values[0], 0.0, atol=1e-12)


def test_optimization_recovers_mass_with_off_grid_controls(
    off_grid_control_problem,
):
  """Optimization recovers true mass when control timestamps are off-grid."""
  params, residual_fn = off_grid_control_problem
  params["mass"].value[:] = 1.2

  optimized, _ = sysid.optimize(
      params, residual_fn, optimizer="mujoco", verbose=False, max_iters=30
  )

  np.testing.assert_allclose(optimized["mass"].value, [1.0], atol=1e-5)


@pytest.mark.parametrize("optimizer", ["mujoco", "scipy"])
def test_native_gain_calibration_with_reordered_controls(optimizer):
  """Gain calibration recovers gains when recorded controls are reordered."""
  spec = mujoco.MjSpec.from_string("""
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
  """)
  model = spec.compile()
  initial = sysid.create_initial_state(model, np.array([0.2, 0.3]))
  times = np.arange(4) * model.opt.timestep
  canonical = np.tile([1.0, 2.0], (len(times), 1))
  state, sensor = rollout.rollout(
      model, mujoco.MjData(model), initial, canonical
  )
  recorded = sysid.TimeSeries.from_control_names(
      times, canonical[:, ::-1].copy(), model, names=["my", "mx"]
  )
  sequence = sysid.ModelSequences(
      "motors",
      spec,
      "measurement",
      initial,
      recorded,
      sysid.TimeSeries.from_names(
          np.concatenate(([initial[0]], state[0, :-1, 0])), sensor[0], model
      ),
  )

  def set_gains(model_spec, param):
    model_spec.actuator("mx").gainprm[0] = param.value[0]
    model_spec.actuator("my").gainprm[0] = param.value[1]
    return model_spec

  params = sysid.ParameterDict({
      "gains": sysid.Parameter(
          "gains",
          np.array([1.2, 0.8]),
          np.full(2, 0.25),
          np.full(2, 3.0),
          modifier=set_gains,
      )
  })
  residual_fn = sysid.build_residual_fn(
      models_sequences=[sequence],
      modify_residual=sysid.SignalTransform(normalize=False).apply,
      n_threads=1,
  )

  optimized, _ = sysid.optimize(
      params, residual_fn, optimizer=optimizer, verbose=False, max_iters=20
  )

  np.testing.assert_allclose(optimized["gains"].value, [1.0, 1.0], atol=1e-6)
