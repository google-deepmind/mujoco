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
"""Tests for correlation-aware confidence intervals."""

import mujoco
from mujoco import sysid
from mujoco.sysid._src import confidence
import numpy as np
import pytest


def _ar1(rng, n, rho):
  """Unit-variance AR(1) noise."""
  x = np.empty(n)
  x[0] = rng.normal()
  e = rng.normal(0.0, np.sqrt(1.0 - rho**2), n)
  for i in range(1, n):
    x[i] = rho * x[i - 1] + e[i]
  return x


def _linear_fit(rng, n_seq):
  """Least squares on sequences with strongly autocorrelated noise."""
  t = np.arange(800) * 0.01
  jacs, ys = [], []
  for s in range(n_seq):
    x = np.stack(
        [np.sin(np.pi * t + s), np.cos(0.6 * np.pi * t + 2 * s)], axis=1
    )
    jacs.append(x)
    ys.append(x @ np.array([1.0, -0.5]) + 0.1 * _ar1(rng, len(t), 0.95))
  jac = np.concatenate(jacs)
  theta = np.linalg.lstsq(jac, np.concatenate(ys), rcond=None)[0]
  residuals = [x @ theta - y for x, y in zip(jacs, ys)]
  _, textbook = sysid.calculate_intervals(residuals, jac)
  return theta - np.array([1.0, -0.5]), residuals, jac, textbook


@pytest.mark.parametrize(
    "n_seq, method, expect_fallback",
    [(1, "subwindow_cr3", True), (8, "sequence_cr3", False)],
)
def test_robust_intervals_cover_while_textbook_intervals_do_not(
    n_seq, method, expect_fallback
):
  """Robust intervals keep coverage on autocorrelated noise; textbook fails."""
  rng = np.random.default_rng(0)
  marginal_robust = np.zeros(2, dtype=int)
  marginal_textbook = np.zeros(2, dtype=int)
  errs = []
  widths = []
  ci = None
  for _ in range(100):
    err, residuals, jac, textbook = _linear_fit(rng, n_seq)
    ci = confidence.calculate_robust_intervals(residuals, jac)
    abs_err = np.abs(err)
    errs.append(err)
    widths.append(ci.half_widths)
    marginal_robust += (abs_err <= ci.half_widths).astype(int)
    marginal_textbook += (abs_err <= textbook).astype(int)
  assert ci is not None
  assert ci.method == method
  assert ci.n_clusters == (8 if n_seq == 1 else n_seq)
  assert ci.df == ci.n_clusters - 1
  assert ("subwindow_fallback" in ci.warnings) == expect_fallback
  if not expect_fallback:
    assert ci.is_reliable
  assert np.all(marginal_robust >= 85)
  assert np.all(marginal_textbook <= 50)
  # Check widths are calibrated rather than trivially huge.
  empirical_95 = 1.96 * np.std(np.stack(errs), axis=0, ddof=1)
  median_width = np.median(np.stack(widths), axis=0)
  assert np.all(
      (median_width > 0.5 * empirical_95) & (median_width < 2.5 * empirical_95)
  )


def test_channels_are_aggregated_per_timestamp():
  """Multi-channel rows give the same result as one row per timestamp."""
  rng = np.random.default_rng(2)
  n_t, m, k = 501, 6, 3
  residuals_flat, jacs_flat, residuals_full, jacs_full = [], [], [], []
  for _ in range(2):
    r = 0.1 * _ar1(rng, n_t, 0.9)
    j = rng.normal(size=(n_t, k))
    # Spread the samples over channels: one active channel per timestamp.
    r_full = np.zeros((n_t, m))
    j_full = np.zeros((n_t, m, k))
    active = np.arange(n_t) % m
    r_full[np.arange(n_t), active] = r
    j_full[np.arange(n_t), active] = j
    residuals_flat.append(r)
    jacs_flat.append(j)
    residuals_full.append(r_full.ravel())
    jacs_full.append(j_full.reshape(-1, k))

  flat = confidence.calculate_robust_intervals(
      residuals_flat, np.concatenate(jacs_flat)
  )
  full = confidence.calculate_robust_intervals(
      residuals_full, np.concatenate(jacs_full), channels_per_sequence=[m, m]
  )

  assert full.method == flat.method == "subwindow_cr3"
  assert full.n_clusters == flat.n_clusters == 8
  np.testing.assert_allclose(full.half_widths, flat.half_widths, rtol=1e-6)
  np.testing.assert_allclose(full.cov, flat.cov, rtol=1e-6)


def test_unidentifiable_parameters_get_infinite_width():
  """Zero and collinear Jacobian columns get infinite half-widths and warn."""
  rng = np.random.default_rng(3)
  x = rng.normal(size=(600, 1))
  # Columns: x, all zeros, 2x (collinear with the first), independent.
  jac = np.hstack([x, np.zeros((600, 1)), 2.0 * x, rng.normal(size=(600, 1))])
  y = rng.normal(size=600)
  theta = np.linalg.lstsq(jac, y, rcond=None)[0]
  r = jac @ theta - y

  # With >= min_clusters sequences and J^T r == 0, only "unidentifiable" fires.
  ci = confidence.calculate_robust_intervals(np.split(r, 6), jac)
  assert ci.method == "sequence_cr3"
  assert np.all(np.isinf(ci.half_widths[:3]))
  assert np.all(np.isnan(ci.cov[:3, :]))
  assert np.all(np.isnan(ci.cov[:, :3]))
  assert ci.effective_clusters[1] == 0.0
  assert np.isfinite(ci.half_widths[3])
  assert np.isfinite(ci.cov[3, 3])
  assert ci.warnings == ("unidentifiable",)
  assert not ci.is_reliable


def test_single_cluster_excitation_gets_infinite_width():
  """A parameter excited in only 1 cluster gets inf instead of collapsing."""
  rng = np.random.default_rng(10)
  n_seq, n_t = 6, 200
  jacs, ys = [], []
  for s in range(n_seq):
    j = np.zeros((n_t, 2))
    j[:, 0] = rng.normal(size=n_t)  # Excited in every sequence.
    if s == 0:
      j[:, 1] = rng.normal(size=n_t)  # Excited only in sequence 0.
    jacs.append(j)
    ys.append(j @ np.array([1.0, 2.0]) + 0.1 * rng.normal(size=n_t))
  jac = np.concatenate(jacs)
  theta = np.linalg.lstsq(jac, np.concatenate(ys), rcond=None)[0]
  residuals = [j @ theta - y for j, y in zip(jacs, ys)]

  ci = confidence.calculate_robust_intervals(residuals, jac)
  assert ci.method == "sequence_cr3"
  assert np.isfinite(ci.half_widths[0])
  assert np.isinf(ci.half_widths[1])
  assert np.isnan(ci.cov[1, 1])
  assert ci.effective_clusters[1] == pytest.approx(1.0)
  assert "single_cluster_excitation" in ci.warnings
  assert not ci.is_reliable


def test_diagnostics_flag_degraded_assumptions():
  """Warnings catch concentrated excitation, too few clusters, and bounds."""
  rng = np.random.default_rng(11)

  # Concentrated excitation: 95% of energy in sequence 0, 5% in sequence 1.
  jacs_conc = []
  for s in range(6):
    j = np.zeros((200, 2))
    j[:, 0] = rng.normal(size=200)
    if s == 0:
      j[:, 1] = np.sqrt(0.95) * rng.normal(size=200)
    elif s == 1:
      j[:, 1] = np.sqrt(0.05) * rng.normal(size=200)
    jacs_conc.append(j)
  jac = np.concatenate(jacs_conc)
  y = jac @ np.array([1.0, 2.0]) + 0.1 * rng.normal(size=len(jac))
  theta = np.linalg.lstsq(jac, y, rcond=None)[0]
  res = [
      j @ theta - y[i * 200 : (i + 1) * 200] for i, j in enumerate(jacs_conc)
  ]
  ci_conc = confidence.calculate_robust_intervals(res, jac)
  assert "concentrated_excitation" in ci_conc.warnings
  assert ci_conc.effective_clusters[1] < 2.0

  # Too few clusters: 5 sequences with 6 parameters.
  jac_wide = rng.normal(size=(500, 6))
  y_wide = jac_wide @ np.ones(6) + 0.1 * rng.normal(size=500)
  theta_wide = np.linalg.lstsq(jac_wide, y_wide, rcond=None)[0]
  r_wide = jac_wide @ theta_wide - y_wide
  ci_few = confidence.calculate_robust_intervals(np.split(r_wide, 5), jac_wide)
  assert "too_few_clusters" in ci_few.warnings

  # Nonzero gradient (e.g. parameter stuck at a box bound).
  r_biased = r_wide + 2.0 * jac_wide[:, 0]
  ci_grad = confidence.calculate_robust_intervals(
      np.split(r_biased, 5), jac_wide
  )
  assert "nonzero_gradient" in ci_grad.warnings

  # Nonzero gradient along a collinear active pair (e.g. pinned at bounds)
  # must still be flagged even though those columns are unidentifiable.
  x0 = rng.normal(size=500)
  j_col = np.column_stack([x0, 2.0 * x0, 0.7 * x0 + 0.7 * rng.normal(size=500)])
  r_col = (
      x0
      - (np.dot(j_col[:, 2], x0) / np.dot(j_col[:, 2], j_col[:, 2]))
      * j_col[:, 2]
  )
  ci_col = confidence.calculate_robust_intervals(np.split(r_col, 5), j_col)
  assert "nonzero_gradient" in ci_col.warnings
  assert "unidentifiable" in ci_col.warnings

  # Correlated sub-windows: slow linear drift spans across slice boundaries,
  # whereas alternating sub-window residuals do not trigger the warning.
  t = np.linspace(-1.0, 1.0, 800)
  j_drift = np.ones((800, 1))
  r_drift = t - np.mean(t)  # Zero-mean (orthogonal to j_drift), strong drift.
  ci_drift = confidence.calculate_robust_intervals([r_drift], j_drift)
  assert "subwindow_fallback" in ci_drift.warnings
  assert "subwindows_correlated" in ci_drift.warnings

  r_alt = np.repeat([1.0, -1.0] * 4, 100)
  ci_alt = confidence.calculate_robust_intervals([r_alt], j_drift)
  assert "subwindow_fallback" in ci_alt.warnings
  assert "subwindows_correlated" not in ci_alt.warnings


def test_proportional_subwindow_allocation_and_alpha():
  """Sub-windows hit the exact target count and alpha scales widths."""
  rng = np.random.default_rng(12)
  # 3 equal sequences -> exact target 8 sub-windows (3, 3, 2), not 9.
  res3 = [rng.normal(size=200) for _ in range(3)]
  jac3 = rng.normal(size=(600, 2))
  ci95 = confidence.calculate_robust_intervals(res3, jac3, alpha=0.05)
  ci90 = confidence.calculate_robust_intervals(res3, jac3, alpha=0.10)
  assert ci95.method == "subwindow_cr3"
  assert ci95.n_clusters == 8
  assert np.all(ci90.half_widths < ci95.half_widths)

  # Direct proportional allocation checks (exact largest-remainder splits).
  assert confidence._allocate_subwindows([900, 100], 8) == [7, 1]
  assert confidence._allocate_subwindows([200, 200, 200], 8) == [3, 3, 2]
  assert confidence._allocate_subwindows([2, 100], 8) == [1, 7]

  # Unequal sequence lengths still sum to 8 balanced sub-windows.
  res_unequal = [rng.normal(size=900), rng.normal(size=100)]
  ci_unequal = confidence.calculate_robust_intervals(
      res_unequal, rng.normal(size=(1000, 2))
  )
  assert ci_unequal.n_clusters == 8


def test_invalid_and_degenerate_inputs():
  """Invalid inputs raise ValueError; insufficient data returns inf/nan."""
  rng = np.random.default_rng(5)

  with pytest.raises(ValueError, match="bare ndarray"):
    confidence.calculate_robust_intervals(np.zeros(10), np.zeros((10, 2)))
  with pytest.raises(ValueError, match="bare ndarray"):
    confidence.calculate_robust_intervals(np.zeros((10, 1)), np.zeros((10, 2)))
  with pytest.raises(ValueError, match="bare ndarray"):
    confidence.calculate_robust_intervals(np.array(1.0), np.zeros((1, 1)))
  with pytest.raises(ValueError, match="0-D"):
    confidence.calculate_robust_intervals(
        [np.array(0.0), np.zeros(9)], np.zeros((10, 2))
    )
  with pytest.raises(ValueError, match="0-D"):
    confidence.calculate_robust_intervals([0.0, 1.0], np.zeros((2, 1)))
  with pytest.raises(ValueError, match="jacobian rows"):
    confidence.calculate_robust_intervals([np.zeros(10)], np.zeros((9, 2)))
  with pytest.raises(ValueError, match="2D"):
    confidence.calculate_robust_intervals([np.zeros(10)], np.zeros(10))
  with pytest.raises(ValueError, match="channels_per_sequence"):
    confidence.calculate_robust_intervals(
        [np.zeros(10)], np.zeros((10, 2)), channels_per_sequence=[1, 1]
    )
  with pytest.raises(ValueError, match="positive"):
    confidence.calculate_robust_intervals(
        [np.zeros(10)], np.zeros((10, 2)), channels_per_sequence=[-1]
    )
  with pytest.raises(ValueError, match="divisible"):
    confidence.calculate_robust_intervals(
        [np.zeros(10)], np.zeros((10, 2)), channels_per_sequence=[3]
    )
  with pytest.raises(ValueError, match="finite"):
    confidence.calculate_robust_intervals(
        [np.array([np.nan] + [0.0] * 9)], np.ones((10, 2))
    )
  with pytest.raises(ValueError, match="alpha"):
    confidence.calculate_robust_intervals(
        [np.zeros(10)], np.zeros((10, 2)), alpha=1.5
    )

  # Zero parameters returns empty arrays and flags insufficient_data.
  ci_zero_k = confidence.calculate_robust_intervals(
      [np.zeros(10)], np.zeros((10, 0))
  )
  assert ci_zero_k.half_widths.shape == (0,)
  assert ci_zero_k.cov.shape == (0, 0)
  assert ci_zero_k.effective_clusters.shape == (0,)
  assert ci_zero_k.df == 0.0
  assert ci_zero_k.n_clusters == 0
  assert ci_zero_k.warnings == ("insufficient_data",)
  assert not ci_zero_k.is_reliable

  # Empty residuals, n_rows <= k, and fewer than 2 clusters return inf/nan.
  for res_case, jac_case, chans_case, expected_clusters in [
      ([np.zeros(0)], np.zeros((0, 2)), None, 0),
      ([np.zeros(2)], np.eye(2), None, 0),
      ([np.zeros(2)], np.ones((2, 3)), None, 0),
      ([np.zeros(4)], rng.normal(size=(4, 2)), [4], 1),
  ]:
    k_case = jac_case.shape[1]
    ci_insuf = confidence.calculate_robust_intervals(
        res_case, jac_case, channels_per_sequence=chans_case
    )
    assert ci_insuf.half_widths.shape == (k_case,)
    assert np.all(np.isinf(ci_insuf.half_widths))
    assert ci_insuf.cov.shape == (k_case, k_case)
    assert np.all(np.isnan(ci_insuf.cov))
    np.testing.assert_array_equal(ci_insuf.effective_clusters, np.zeros(k_case))
    assert ci_insuf.df == 0.0
    assert ci_insuf.n_clusters == expected_clusters
    assert ci_insuf.warnings == ("insufficient_data",)
    assert not ci_insuf.is_reliable

  # An empty sequence is dropped together with its channel count.
  residuals = [rng.normal(size=400), np.zeros(0), rng.normal(size=400)]
  jac_drop = rng.normal(size=(800, 2))
  ci = confidence.calculate_robust_intervals(
      residuals, jac_drop, channels_per_sequence=[2, 3, 2]
  )
  assert ci.method == "subwindow_cr3"
  assert ci.n_clusters == 8

  # eq=False gives identity equality instead of numpy's ambiguous ValueError.
  ci_other = confidence.calculate_robust_intervals(
      residuals, jac_drop, channels_per_sequence=[2, 3, 2]
  )
  assert ci == ci  # pylint: disable=comparison-with-itself
  assert ci != ci_other


def test_robust_widths_after_real_fit_with_white_noise():
  """After a real fit with white noise, robust and textbook widths agree."""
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
  rng = np.random.default_rng(4)
  times = np.arange(200) * model.opt.timestep
  sequences = []
  for i in range(3):
    initial_state = sysid.create_initial_state(
        model, np.array([0.1 * i]), np.array([0.0])
    )
    control = sysid.TimeSeries(
        times, np.sin(2.0 * np.pi * (1.0 + i) * times)[:, None]
    )
    measured = sysid.sysid_rollout(
        model, mujoco.MjData(model), control, initial_state
    )[0].sensordata
    noisy = measured.data + 1e-4 * rng.normal(size=measured.data.shape)
    sequences.append(
        sysid.ModelSequences(
            f"seq{i}",
            spec,
            "measurement",
            initial_state,
            control,
            sysid.TimeSeries(measured.times, noisy, measured.signal_mapping),
        )
    )
  params = sysid.ParameterDict()
  params.add(
      sysid.Parameter(
          "mass",
          1.3,
          0.5,
          2.0,
          modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
      )
  )
  residual_fn = sysid.build_residual_fn(models_sequences=sequences, n_threads=1)
  fitted, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )
  residuals, _, measured = residual_fn(result.x, fitted)
  _, iid = sysid.calculate_intervals(residuals, result.jac)

  channels = [
      (m[0] if isinstance(m, (list, tuple)) else m).data.shape[1]
      for m in measured
  ]
  ci = sysid.calculate_robust_intervals(
      residuals, result.jac, channels_per_sequence=channels
  )

  assert ci.method == "subwindow_cr3"
  assert ci.n_clusters == 8
  assert "subwindow_fallback" in ci.warnings
  assert "nonzero_gradient" not in ci.warnings
  assert np.all(np.isfinite(ci.half_widths))
  # Without autocorrelation the robust width is close to the textbook one.
  assert np.all((ci.half_widths > 0.3 * iid) & (ci.half_widths < 3.0 * iid))


def test_robust_widths_widen_after_real_fit_with_autocorrelated_noise():
  """On a real fit with autocorrelated noise, robust intervals widen over iid."""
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
  rng = np.random.default_rng(7)
  times = np.arange(200) * model.opt.timestep
  sequences = []
  for i in range(6):
    initial_state = sysid.create_initial_state(
        model, np.array([0.1 * i]), np.array([0.0])
    )
    control = sysid.TimeSeries(
        times, np.sin(2.0 * np.pi * (0.8 + 0.3 * i) * times)[:, None]
    )
    measured = sysid.sysid_rollout(
        model, mujoco.MjData(model), control, initial_state
    )[0].sensordata
    noise = np.column_stack([
        1e-3 * _ar1(rng, measured.data.shape[0], 0.95)
        for _ in range(measured.data.shape[1])
    ])
    sequences.append(
        sysid.ModelSequences(
            f"seq{i}",
            spec,
            "measurement",
            initial_state,
            control,
            sysid.TimeSeries(
                measured.times, measured.data + noise, measured.signal_mapping
            ),
        )
    )
  params = sysid.ParameterDict()
  params.add(
      sysid.Parameter(
          "mass",
          1.3,
          0.5,
          2.0,
          modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
      )
  )
  residual_fn = sysid.build_residual_fn(models_sequences=sequences, n_threads=1)
  fitted, result = sysid.optimize(
      params, residual_fn, optimizer="scipy", verbose=False
  )
  residuals, _, measured = residual_fn(result.x, fitted)
  _, iid = sysid.calculate_intervals(residuals, result.jac)
  channels = [
      (m[0] if isinstance(m, (list, tuple)) else m).data.shape[1]
      for m in measured
  ]
  ci = sysid.calculate_robust_intervals(
      residuals, result.jac, channels_per_sequence=channels
  )

  assert ci.method == "sequence_cr3"
  assert ci.n_clusters == 6
  assert ci.is_reliable
  assert np.all(ci.half_widths > 2.0 * iid)
