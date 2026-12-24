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

"""Tests for sysid optimize."""

from mujoco.sysid._src import optimize
from mujoco.sysid._src import parameter
import numpy as np
import pytest


def _linear_problem(size):
  """Builds a bounded linear least-squares problem with call counters."""
  matrix = np.vstack((np.diag(np.arange(1, size + 1)), np.ones(size)))
  expected = np.linspace(0.5, 1.5, size)
  params = parameter.ParameterDict()
  params.add(
      parameter.Parameter(
          "values", np.zeros(size), -5 * np.ones(size), 5 * np.ones(size)
      )
  )
  calls = {"residual": 0, "jacobian": 0}

  def residual(x, current_params):
    calls["residual"] += 1
    columns = x.reshape(size, -1)
    current_params.update_from_vector(columns[:, -1])
    r = matrix @ (columns - expected[:, None])
    return [r if x.ndim > 1 else r.ravel()], None, None

  def jacobian(x, r=None):
    del x, r
    calls["jacobian"] += 1
    return matrix

  return params, residual, jacobian, expected, calls


@pytest.mark.parametrize("jacobian_kind", ["analytic", "3-point"])
def test_scipy_backend_forwards_explicit_jacobian(jacobian_kind):
  """The scipy backend uses a caller-supplied callable or scheme for ``jac``."""
  params, residual, jacobian, expected, calls = _linear_problem(2)
  jac = jacobian if jacobian_kind == "analytic" else jacobian_kind

  fitted, result = optimize.optimize(
      params, residual, optimizer="scipy", verbose=False, jac=jac
  )

  assert result.success
  np.testing.assert_allclose(fitted.as_vector(), expected, atol=1e-8)
  np.testing.assert_allclose(result.fun, 0.0, atol=1e-8)
  np.testing.assert_array_equal(params.as_vector(), np.zeros(2))
  if jacobian_kind == "analytic":
    assert calls["jacobian"] > 0
    np.testing.assert_array_equal(result.jac, jacobian(result.x))


def test_scipy_backend_keeps_default_finite_differences():
  params, residual, _, expected, calls = _linear_problem(2)

  fitted, result = optimize.optimize(
      params, residual, optimizer="scipy", verbose=False
  )

  assert result.success
  assert calls["jacobian"] == 0
  np.testing.assert_allclose(fitted.as_vector(), expected, atol=1e-8)


def test_analytic_jacobian_avoids_per_parameter_residual_evaluations():
  """An analytic Jacobian needs fewer residual calls than finite differences."""
  params, residual, _, expected, default_calls = _linear_problem(8)
  default_fit, default_result = optimize.optimize(
      params, residual, optimizer="scipy", verbose=False
  )
  params, residual, jacobian, _, analytic_calls = _linear_problem(8)

  analytic_fit, analytic_result = optimize.optimize(
      params, residual, optimizer="scipy", verbose=False, jac=jacobian
  )

  assert default_result.success and analytic_result.success
  np.testing.assert_allclose(default_fit.as_vector(), expected, atol=1e-8)
  np.testing.assert_allclose(analytic_fit.as_vector(), expected, atol=1e-8)
  assert analytic_calls["jacobian"] > 0
  assert analytic_calls["residual"] < default_calls["residual"]


def test_scipy_backend_options_override_defaults():
  """A caller-supplied scipy option replaces the wrapper's default."""
  params, residual, _, _, _ = _linear_problem(2)

  _, result = optimize.optimize(
      params, residual, optimizer="scipy", verbose=False, max_nfev=1
  )

  assert result.nfev == 1


@pytest.mark.parametrize(
    "optimizer,extra_kwargs,match",
    [
        ("scipy_parallel_fd", {"jac": "2-point"}, "scipy_parallel_fd"),
        ("unknown", {}, "Unsupported optimizer"),
    ],
)
@pytest.mark.parametrize("all_frozen", [False, True])
def test_optimize_validates_args_before_residual_calls(
    optimizer, extra_kwargs, match, all_frozen
):
  """Invalid optimizer arguments fail before conditioning or residual calls."""
  params, residual, _, _, calls = _linear_problem(2)
  if all_frozen:
    params["values"].frozen = True

  with pytest.raises(ValueError, match=match):
    optimize.optimize(
        params,
        residual,
        optimizer=optimizer,
        verbose=False,
        check_conditioning=True,
        **extra_kwargs,
    )

  assert calls["residual"] == 0


def test_optimize_all_frozen_returns_empty_result():
  params, residual, _, _, calls = _linear_problem(2)
  params["values"].frozen = True

  _, result = optimize.optimize(params, residual, verbose=False)

  assert calls["residual"] == 0
  assert result.x.shape == (0,)
  assert result.fun.shape == (0,)
  assert result.jac.shape == (0, 0)
  assert result.grad.shape == (0,)


@pytest.mark.parametrize(
    "optimizer,use_analytic_jac",
    [
        ("mujoco", False),
        ("mujoco", True),
        ("scipy", False),
        ("scipy_parallel_fd", False),
    ],
)
def test_backends_return_uniform_result_fields(
    optimizer, use_analytic_jac, capsys
):
  params, residual, jacobian, expected, calls = _linear_problem(2)
  kwargs = {"jacobian": jacobian} if use_analytic_jac else {}

  fitted, result = optimize.optimize(
      params,
      residual,
      optimizer=optimizer,
      verbose=False,
      check_conditioning=True,
      **kwargs,
  )

  assert not capsys.readouterr().out
  np.testing.assert_array_equal(params.as_vector(), np.zeros(2))
  np.testing.assert_allclose(fitted.as_vector(), expected, atol=1e-6)
  np.testing.assert_allclose(result.fun, 0.0, atol=1e-6)
  assert result.fun.shape == (3,)
  if use_analytic_jac:
    assert calls["jacobian"] > 0
  np.testing.assert_allclose(result.jac, jacobian(result.x), atol=1e-6)
  assert result.grad.shape == (2,)
  np.testing.assert_allclose(result.grad, 0.0, atol=1e-6)
  if optimizer == "mujoco":
    assert result.extras["objective"]
    assert np.shape(result.extras["candidate"][-1]) == (2,)
    _, init_res = optimize.optimize(
        params, residual, optimizer="mujoco", verbose=False, max_iters=0
    )
    expected_r0 = residual(params.as_vector(), params.copy())[0][0]
    np.testing.assert_allclose(init_res.fun, expected_r0, atol=1e-12)
    np.testing.assert_allclose(
        init_res.grad, init_res.jac.T @ expected_r0, atol=1e-6
    )


@pytest.mark.parametrize(
    "x0,lo,hi,expect_warning",
    [
        (0.0, 0.0, np.inf, True),
        (2.0, 0.0, np.inf, False),
        (0.0, -np.inf, np.inf, False),
        (0.0, -np.inf, 0.0, True),
    ],
)
def test_at_bound_warning_with_unbounded_sides(
    x0, lo, hi, expect_warning, caplog
):
  params = parameter.ParameterDict()
  params.add(parameter.Parameter("p", x0, lo, hi))
  with caplog.at_level("WARNING", logger="absl"):
    optimize.optimize(
        params,
        lambda x, p: ([x - 1.0], None, None),
        optimizer="scipy",
        verbose=False,
    )

  warned = any("box bound" in record.message for record in caplog.records)
  assert warned is expect_warning


def test_calculate_intervals_is_accurate_for_ill_conditioned_jacobian():
  """Intervals and covariance come from the SVD of J, not eig(J^T J)."""
  rng = np.random.default_rng(0)
  u, _ = np.linalg.qr(rng.standard_normal((50, 2)))
  angle = 0.3
  v = np.array(
      [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
  )
  singular_values = np.array([1.0, 1e-7])
  r = rng.standard_normal(50)

  _, reference = optimize.calculate_intervals([r], u @ v.T)
  cov, intervals = optimize.calculate_intervals(
      [r], u @ np.diag(singular_values) @ v.T
  )

  # Same residual and dof, so the ratio is sqrt(diag((J^T J)^-1)).
  expected_ratio = np.sqrt((v**2 / singular_values**2).sum(axis=1))
  np.testing.assert_allclose(intervals / reference, expected_ratio, rtol=1e-6)
  s2 = np.dot(r, r) / (r.size - 2)
  expected_cov = s2 * ((v / singular_values) @ (v / singular_values).T)
  np.testing.assert_allclose(cov, expected_cov, rtol=1e-6)


def test_calculate_intervals_rank_deficient_covariance_is_accurate():
  """Null singular values do not corrupt identifiable entries of Sigma_X."""
  rng = np.random.default_rng(1)
  col_dup = rng.standard_normal((50, 1))
  cols_id = rng.standard_normal((50, 2))
  jac = np.hstack([col_dup, col_dup, cols_id])
  r = rng.standard_normal(50)

  cov, intervals = optimize.calculate_intervals([r], jac)
  assert np.all(np.isinf(intervals[:2]))
  assert np.all(np.isfinite(intervals[2:]))

  # Identifiable sub-block (params 2, 3) matches the reduced full-rank problem
  # scaled to the same dof = 50 - 4.
  s2 = np.dot(r, r) / (r.size - jac.shape[1])
  jac_reduced = np.hstack([col_dup, cols_id])
  expected_id_cov = s2 * np.linalg.inv(jac_reduced.T @ jac_reduced)[1:, 1:]
  np.testing.assert_allclose(cov[2:, 2:], expected_id_cov, rtol=1e-10)

  # Covariance floor scales with s_max (scale-invariant on small Jacobians).
  cov_small, intervals_small = optimize.calculate_intervals(
      [np.ones(3)], 1e-10 * np.array([[1.0, 0.0], [0.0, 0.0], [0.0, 0.0]])
  )
  assert np.isfinite(intervals_small[0]) and np.isinf(intervals_small[1])
  assert cov_small[1, 1] > cov_small[0, 0] * 1e14


def test_calculate_intervals_without_residual_dof():
  for residuals, jac in [
      ([np.array([0.1, 0.2])], np.eye(2)),  # dof == 0
      ([np.array([0.1, 0.2])], np.ones((2, 3))),  # dof < 0
  ]:
    covariance, intervals = optimize.calculate_intervals(residuals, jac)
    assert covariance.shape == (jac.shape[1], jac.shape[1])
    assert np.all(np.isnan(covariance))
    assert np.all(np.isinf(intervals))


def test_calculate_intervals_wide_jacobian():
  """Full Vt when J.shape[0] < n_params < final_r.size avoids shape errors."""
  jac = np.array([[1.0, 0.0, 0.0], [0.0, 2.0, 0.0]])
  residuals = [np.zeros(10)]
  cov, intervals = optimize.calculate_intervals(residuals, jac)
  assert cov.shape == (3, 3)
  assert np.isinf(intervals[2])
  assert np.all(intervals[:2] == 0.0)


def test_calculate_intervals_zero_jacobian_no_warning():
  """A zero Jacobian avoids 0/0 warnings and returns infinite intervals."""
  for residuals in [[np.array([0.1, 0.2, 0.3])], [np.zeros(3)]]:
    with np.errstate(divide="raise", invalid="raise"):
      covariance, intervals = optimize.calculate_intervals(
          residuals, np.zeros((3, 2))
      )
    assert covariance.shape == (2, 2)
    assert np.all(np.isinf(intervals))

  # Zero residual with rank-deficient J avoids 0 * inf -> nan.
  jac_rank1 = np.array([[1.0, 0.0], [1.0, 0.0], [1.0, 0.0], [1.0, 0.0]])
  with np.errstate(divide="raise", invalid="raise"):
    _, zero_r_intervals = optimize.calculate_intervals([np.zeros(4)], jac_rank1)
  assert zero_r_intervals[0] == 0.0
  assert np.isinf(zero_r_intervals[1])


def test_calculate_intervals_thresholds_by_parameter_row():
  """v_zero_thresh scales by parameter row V[j, :], not column V[:, j]."""
  # sqrt(0.5) * v_zero_thresh < eps < c * v_zero_thresh separates row vs col.
  eps = 0.85e-8
  c = np.sqrt(1.0 - eps**2)
  s2 = np.sqrt(0.5)
  v0 = np.array([0.0, s2, s2])
  v1 = np.array([c, -eps * s2, eps * s2])
  # Null vector v2 = v0 x v1 = [eps, c*s2, -c*s2]: row 0 max is c ~= 1
  # (eps / c < 1e-8 -> finite); col 0 max is s2 (eps / s2 > 1e-8 -> inf).
  jac = np.vstack([2.0 * v0, v1, np.zeros((2, 3))])
  _, intervals = optimize.calculate_intervals([np.ones(4)], jac)
  assert np.isfinite(intervals[0])
  assert np.isinf(intervals[1]) and np.isinf(intervals[2])


@pytest.mark.parametrize("optimizer", ["mujoco", "scipy", "scipy_parallel_fd"])
@pytest.mark.parametrize("check_conditioning", [False, True])
def test_optimize_rejects_nonfinite_initial_residual(
    optimizer, check_conditioning
):
  params = parameter.ParameterDict()
  params.add(parameter.Parameter("p", 0.0, -1.0, 1.0))
  with pytest.raises(ValueError, match="initial parameters"):
    optimize.optimize(
        params,
        lambda x, p: ([np.array([np.nan, 0.0])], None, None),
        optimizer=optimizer,
        verbose=False,
        check_conditioning=check_conditioning,
    )


def test_parallel_fd_jacobian_reuses_latest_residual():
  """scipy_parallel_fd does not roll out again at the Jacobian point."""
  params, residual, _, expected, _ = _linear_problem(3)
  single_calls = []

  def counting_residual(x, current_params):
    if np.ndim(x) == 1:
      single_calls.append(np.array(x))
    return residual(x, current_params)

  fitted, result = optimize.optimize(
      params, counting_residual, optimizer="scipy_parallel_fd", verbose=False
  )

  np.testing.assert_allclose(fitted.as_vector(), expected, atol=1e-6)
  assert result.njev >= 1
  assert len(single_calls) == result.nfev
