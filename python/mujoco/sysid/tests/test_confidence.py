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


def test_paired_error_test_fixed_b_and_sequence_modes():
  """Paired test switches between fixed-b DM and whole-sequence Student-t."""
  rng = np.random.default_rng(1)
  a_few = [_ar1(rng, 3000, 0.95)[:, None] for _ in range(3)]
  same_few = [_ar1(rng, 3000, 0.95)[:, None] for _ in range(3)]
  better_few = [0.5 * _ar1(rng, 3000, 0.95)[:, None] for _ in range(3)]

  res_same = sysid.paired_error_test(a_few, same_few)
  assert isinstance(res_same, sysid.PairedErrorTest)
  assert res_same.method == "fixed_b_dm"
  assert "few_sequences" in res_same.warnings
  assert "strongly_correlated" not in res_same.warnings
  assert not res_same.is_reliable
  assert not res_same.b_better and not res_same.a_better

  res_better = sysid.paired_error_test(a_few, better_few)
  assert res_better.b_better and not res_better.a_better
  res_worse = sysid.paired_error_test(better_few, a_few)
  assert res_worse.a_better and not res_worse.b_better

  # With >= min_clusters sequences, uses whole-sequence paired Student-t.
  a_many = [_ar1(rng, 500, 0.9)[:, None] for _ in range(6)]
  better_many = [0.5 * _ar1(rng, 500, 0.9)[:, None] for _ in range(6)]
  res_seq = sysid.paired_error_test(a_many, better_many)
  assert res_seq.method == "sequence_t"
  assert res_seq.is_reliable
  assert res_seq.b_better and not res_seq.a_better


def test_paired_error_test_shared_channel():
  """An identical channel halves the mean difference without changing t."""
  errors = np.arange(6.0, 11.0) * 1e-9
  a = [np.array([[1.0, e]]) for e in errors]
  b = [np.array([[1.0, 0.0]]) for _ in errors]
  result = sysid.paired_error_test(a, b)

  # Adding e**2 to 1.0 before subtracting the shared error rounds it away.
  diff = errors**2 / 2
  expected_stat = diff.mean() / (diff.std(ddof=1) / np.sqrt(diff.size))
  np.testing.assert_allclose(result.mean_diff, diff.mean(), atol=0)
  np.testing.assert_allclose(result.stat, expected_stat)
  assert result.b_better


def test_paired_error_test_strongly_correlated_warning():
  """Slow monotonic drift saturating the Bartlett window triggers a warning."""
  ramp = np.linspace(0.0, 1.0, 200)[:, None]
  zeros = np.zeros_like(ramp)
  res = sysid.paired_error_test([ramp], [zeros])
  assert res.method == "fixed_b_dm"
  assert "strongly_correlated" in res.warnings
  assert not res.is_reliable

  # Uncorrelated white noise with a small Bartlett lag must not trigger it.
  rng = np.random.default_rng(99)
  white_a = [rng.normal(size=(200, 1))]
  white_b = [rng.normal(size=(200, 1))]
  res_white = sysid.paired_error_test(white_a, white_b, bandwidth=0.01)
  assert res_white.method == "fixed_b_dm"
  assert "strongly_correlated" not in res_white.warnings


def test_paired_error_test_calibration_fixed_b():
  """Equal autocorrelated models false-alarm near 5% in fixed-b DM mode."""
  rng = np.random.default_rng(123)
  trials = 300
  false_positives = 0
  for _ in range(trials):
    a = [_ar1(rng, 600, 0.9)[:, None]]
    b = [_ar1(rng, 600, 0.9)[:, None]]
    res = sysid.paired_error_test(a, b)
    if res.b_better or res.a_better:
      false_positives += 1
  fp_rate = false_positives / trials
  assert 0.01 < fp_rate < 0.12


def test_paired_error_test_calibration_heterogeneous_trajectories():
  """Whole-sequence clustering stays calibrated when trajectory quality varies."""
  rng = np.random.default_rng(456)
  trials = 200
  false_positives = 0
  for _ in range(trials):
    scales = rng.choice([0.85, 1.15], size=10)
    a = [_ar1(rng, 200, 0.9)[:, None] for _ in range(10)]
    b = [s * _ar1(rng, 200, 0.9)[:, None] for s in scales]
    res = sysid.paired_error_test(a, b)
    assert res.method == "sequence_t" and res.is_reliable
    if res.b_better or res.a_better:
      false_positives += 1
  fp_rate = false_positives / trials
  assert 0.01 < fp_rate < 0.12


def test_paired_error_test_imbalanced_sequences_cr3():
  """Imbalanced sequence lengths use CR3 jackknife variance and warn."""
  # One dominant sequence + four tiny ones: effective clusters < 2.0.
  lengths = [1000, 50, 50, 50, 50]
  a = [np.full((m, 1), 2.0 if i == 0 else 1.0) for i, m in enumerate(lengths)]
  b = [np.zeros((m, 1)) for m in lengths]
  res = sysid.paired_error_test(a, b)
  assert res.method == "sequence_t"
  assert "concentrated_samples" in res.warnings and not res.is_reliable
  # CR3 jackknife SE avoids the leverage collapse of the unadjusted formula.
  d_seqs = [np.mean(x**2, axis=1) for x in a]
  n = sum(lengths)
  d_bar = sum(d.sum() for d in d_seqs) / n
  se_cr3 = np.sqrt(
      (4.0 / 5.0) * sum((np.sum(d - d_bar) / (n - d.size)) ** 2 for d in d_seqs)
  )
  assert res.stat == pytest.approx(d_bar / se_cr3)

  # Moderately imbalanced sequences stay calibrated without warning.
  mod_lengths = [400, 300, 200, 150, 100, 100]
  rng = np.random.default_rng(789)
  trials = 200
  false_positives = 0
  for _ in range(trials):
    scales = rng.choice([0.85, 1.15], size=len(mod_lengths))
    a_m = [_ar1(rng, m, 0.9)[:, None] for m in mod_lengths]
    b_m = [s * _ar1(rng, m, 0.9)[:, None] for m, s in zip(mod_lengths, scales)]
    res_m = sysid.paired_error_test(a_m, b_m)
    assert res_m.method == "sequence_t" and res_m.is_reliable
    if res_m.b_better or res_m.a_better:
      false_positives += 1
  assert 0.01 < false_positives / trials < 0.12


def test_paired_error_test_input_checks():
  """Empty errors give no verdict; invalid inputs raise; edge cases work."""
  result = confidence.paired_error_test([np.zeros((0, 2))], [np.zeros((0, 2))])
  assert result.crit is None
  assert result.mean_diff == 0.0
  assert not result.b_better and not result.a_better
  assert "insufficient_data" in result.warnings and not result.is_reliable
  # Single sample reports actual mean_diff even though variance is undefined.
  single = confidence.paired_error_test([np.array([2.0])], [np.array([0.0])])
  assert single.crit is None
  assert single.mean_diff == pytest.approx(4.0)
  assert "insufficient_data" in single.warnings and not single.is_reliable
  with pytest.raises(ValueError, match="bare ndarrays"):
    confidence.paired_error_test(np.zeros((5, 2)), [np.zeros((5, 2))])
  with pytest.raises(ValueError, match="bare ndarrays"):
    confidence.paired_error_test([np.zeros((5, 2))], np.zeros((5, 2)))
  with pytest.raises(ValueError, match="Shape mismatch"):
    confidence.paired_error_test([np.zeros((5, 2))], [np.zeros((5, 3))])
  with pytest.raises(ValueError, match="same length"):
    confidence.paired_error_test([np.zeros((5, 2))], [])
  with pytest.raises(ValueError, match="1D or 2D"):
    confidence.paired_error_test([np.zeros((2, 2, 2))], [np.zeros((2, 2, 2))])
  with pytest.raises(ValueError, match="channel"):
    confidence.paired_error_test([np.zeros((5, 0))], [np.zeros((5, 0))])
  with pytest.raises(ValueError, match="finite"):
    confidence.paired_error_test(
        [np.array([[np.nan, 0.0], [0.0, 0.0]])], [np.zeros((2, 2))]
    )
  with pytest.raises(ValueError, match="bandwidth must be finite"):
    confidence.paired_error_test(
        [np.ones((5, 1))], [np.zeros((5, 1))], bandwidth=0.0
    )
  with pytest.raises(ValueError, match="bandwidth must be finite"):
    confidence.paired_error_test(
        [np.ones((5, 1))], [np.zeros((5, 1))], bandwidth=0.6
    )
  with pytest.raises(ValueError, match="min_clusters must be >= 2"):
    confidence.paired_error_test(
        [np.ones((5, 1))], [np.zeros((5, 1))], min_clusters=1
    )
  # Constant nonzero difference (zero variance) yields infinite stat.
  const_res = confidence.paired_error_test(
      [np.ones((10, 1))], [np.zeros((10, 1))]
  )
  assert const_res.stat == np.inf and const_res.b_better
  same_res = confidence.paired_error_test(
      [np.ones((10, 1))], [np.ones((10, 1))]
  )
  assert (
      same_res.stat == 0.0
      and not same_res.b_better
      and not same_res.a_better
  )
  # bandwidth=0.5 on length-3 sequence keeps b_eff <= 0.5.
  short_res = confidence.paired_error_test(
      [np.ones((3, 1))], [np.zeros((3, 1))], bandwidth=0.5
  )
  assert short_res.crit == pytest.approx(confidence._fixedb_crit_95(1.0 / 3))
  assert confidence._fixedb_crit_95(0.2) == pytest.approx(2.526)
  assert confidence._fixedb_crit_95(0.5) == pytest.approx(3.449)
  # Three one-sample sequences use small-sample Student-t (df=2, crit ~4.303).
  one_sample_res = confidence.paired_error_test(
      [np.array([1.0]), np.array([2.0]), np.array([3.0])],
      [np.array([0.0]), np.array([0.0]), np.array([0.0])],
  )
  assert one_sample_res.crit == pytest.approx(4.30265, rel=1e-4)
  # A one-sample sequence mixed with a longer sequence does not break the test.
  rng = np.random.default_rng(7)
  a = [rng.normal(size=(200, 2)), rng.normal(size=(1, 2))]
  result = confidence.paired_error_test(a, [0.5 * e for e in a])
  assert result.crit is not None and np.isfinite(result.stat)


def test_bartlett_variance_matches_direct_sum():
  """The FFT long-run variance equals the direct weighted autocovariance sum."""
  assert confidence._bartlett_variance(np.zeros(0), 3) == 0.0
  assert confidence._bartlett_variance(np.array([2.0]), 3) == 4.0
  x = np.random.default_rng(6).normal(size=50)
  lag = 7
  direct = x @ x + 2.0 * sum(
      (1.0 - ell / (lag + 1.0)) * (x[ell:] @ x[:-ell])
      for ell in range(1, lag + 1)
  )
  assert confidence._bartlett_variance(x, lag) == pytest.approx(direct)
