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

"""Optimization routines for system identification."""

from collections.abc import Callable
from typing import Any, Literal

from absl import logging
from mujoco import minimize as mujoco_minimize
from mujoco.sysid._src import parameter
import numpy as np
import scipy.optimize as scipy_optimize
import scipy.special

_DEFAULT_FD_EPS = np.finfo(np.float64).eps ** 0.5


def _check_finite_initial_residual(r: np.ndarray) -> None:
  if not np.all(np.isfinite(r)):
    raise ValueError(
        "The residual is not finite at the initial parameters (e.g. a rollout"
        " diverged); choose a different starting point."
    )


def _warn_if_ill_conditioned(
    initial_params: parameter.ParameterDict,
    residual_fn: Callable[..., Any],
    threshold: float = 1e12,
    eps: float | None = None,
) -> None:
  """Warn if cond(J^T J) at the starting point exceeds ``threshold``.

  Costs one extra finite-difference Jacobian. ``threshold=1e12`` corresponds
  to cond(J) ~ 1e6, well below the float64 limit (~1e16). ``eps`` defaults to
  the finite-difference step used by the backends.
  """
  # Residual evaluation updates its ParameterDict for each perturbed candidate.
  initial_params = initial_params.copy()
  x0 = initial_params.as_vector()
  bounds = initial_params.get_bounds()

  def f(x):
    residuals, _, _ = residual_fn(x, initial_params)
    return np.concatenate(residuals)

  if eps is None:
    eps = _DEFAULT_FD_EPS
  r0 = f(x0).reshape(-1, 1)
  _check_finite_initial_residual(r0)
  jac = np.asarray(
      mujoco_minimize.jacobian_fd(
          residual=f,
          x=x0.reshape(-1, 1),
          r=r0,
          eps=np.float64(eps),
          n_res=0,
          bounds=[bounds[0].reshape(-1, 1), bounds[1].reshape(-1, 1)],
      )[0],
      dtype=np.float64,
  )
  cond_jtj = float(np.linalg.cond(jac)) ** 2
  if cond_jtj > threshold:
    logging.warning(
        "cond(J^T J) ~ %.1e at the starting point; the problem may be "
        "ill-conditioned. Consider x_scale='jac' or regularizing.",
        cond_jtj,
    )


def _scipy_least_squares(
    x0: np.ndarray,
    residual_fn: Callable[..., Any],
    bounds: tuple[np.ndarray, np.ndarray],
    use_mujoco_jac: bool = False,
    **kwargs,
) -> scipy_optimize.OptimizeResult:
  """Run scipy least_squares with optional MuJoCo finite-difference Jacobian."""
  if kwargs.pop("verbose", True):
    verbose = 2
  else:
    verbose = 0
  # Defaults for scipy's least_squares. Remaining kwargs are forwarded to it
  # and take precedence over these.
  options: dict[str, Any] = {
      "max_nfev": kwargs.pop("max_iters", 200),
      "verbose": verbose,
      "loss": "linear",
      "jac": "2-point",
  }

  if use_mujoco_jac:
    # This is the default step size for finite difference used in
    # scipy's least_squares and mujoco's minimize finite difference
    # https://github.com/scipy/scipy/blob/91e18f3bd355477b
    # 8b7747ec82d70ac98ffd2422/scipy/optimize/_numdiff.py#L404
    eps = _DEFAULT_FD_EPS
    if "diff_step" in kwargs:
      eps = kwargs.pop("diff_step")

    # least_squares evaluates the residual at x right before it asks for the
    # Jacobian there, so cache the latest evaluation and reuse it instead of
    # rolling out again for every Jacobian.
    cached_x: np.ndarray | None = None
    cached_r: np.ndarray | None = None

    def _caching_residual_fn(x):
      nonlocal cached_x, cached_r
      r = residual_fn(x)
      cached_x = x.copy()
      cached_r = r.copy()
      return r

    def _jac_fn(x):
      if (
          cached_r is not None
          and cached_x is not None
          and np.array_equal(x, cached_x)
      ):
        r = cached_r
      else:
        r = residual_fn(x)
      return mujoco_minimize.jacobian_fd(
          residual=residual_fn,
          x=x.reshape((-1, 1)),
          r=r.reshape((-1, 1)),
          eps=eps,
          n_res=0,
          bounds=[bounds[0].reshape((-1, 1)), bounds[1].reshape((-1, 1))],
      )[0]

    options["jac"] = _jac_fn
    lsq_residual_fn = _caching_residual_fn
  else:
    lsq_residual_fn = residual_fn

  return scipy_optimize.least_squares(
      lsq_residual_fn,
      x0,
      bounds=bounds,
      **(options | kwargs),
  )


def _mujoco_least_squares(
    x0: np.ndarray,
    residual_fn: Callable[..., Any],
    bounds: tuple[np.ndarray, np.ndarray],
    **kwargs,
) -> scipy_optimize.OptimizeResult:
  """Run MuJoCo's native least_squares optimizer.

  ``**kwargs`` are forwarded to :func:`mujoco.minimize.least_squares`; see
  its docstring (notably ``x_scale``).
  """
  if kwargs.pop("verbose", True):
    verbose = mujoco_minimize.Verbosity.ITER
  else:
    verbose = mujoco_minimize.Verbosity.SILENT
  max_iter = kwargs.pop("max_iters", 200)

  x, log = mujoco_minimize.least_squares(
      x0=x0,
      bounds=bounds,
      residual=residual_fn,
      verbose=verbose,
      max_iter=max_iter,
      **kwargs,
  )

  # Jacobian and gradient at the solution, as Verbosity.FULLITER computes them,
  # without keeping every iteration's Jacobian.
  x_col = x.reshape(-1, 1)
  r = residual_fn(x_col)
  if kwargs.get("jacobian") is not None:
    jac = kwargs["jacobian"](x_col, r)
  else:
    jac, _ = mujoco_minimize.jacobian_fd(
        residual=residual_fn,
        x=x_col,
        r=r,
        eps=np.float64(kwargs.get("eps", _DEFAULT_FD_EPS)),
        n_res=0,
        bounds=[bounds[0].reshape(-1, 1), bounds[1].reshape(-1, 1)],
    )
  norm = kwargs.get("norm", mujoco_minimize.Quadratic())
  grad, _ = norm.grad_hess(r, jac)

  return scipy_optimize.OptimizeResult(
      x=x,
      fun=r.ravel(),
      jac=jac,
      grad=grad.ravel(),
      extras={
          "objective": [entry.objective for entry in log],
          "candidate": [entry.candidate[:, 0] for entry in log],
      },
  )


def _dispatch_optimizer(
    x0: np.ndarray,
    residual_fn: Callable[..., Any],
    bounds: tuple[np.ndarray, np.ndarray],
    optimizer: Literal["scipy", "mujoco", "scipy_parallel_fd"],
    **kwargs,
) -> scipy_optimize.OptimizeResult:
  """Dispatch to the appropriate least-squares backend."""
  checked = False

  def checked_residual_fn(x):
    nonlocal checked
    r = residual_fn(x)
    if not checked:
      checked = True
      _check_finite_initial_residual(r)
    return r

  if optimizer in ["scipy", "scipy_parallel_fd"]:
    return _scipy_least_squares(
        x0,
        checked_residual_fn,
        bounds,
        use_mujoco_jac=optimizer == "scipy_parallel_fd",
        **kwargs,
    )
  return _mujoco_least_squares(x0, checked_residual_fn, bounds, **kwargs)


def optimize(
    initial_params: parameter.ParameterDict,
    residual_fn: Callable[..., Any],
    optimizer: Literal["scipy", "mujoco", "scipy_parallel_fd"] = "mujoco",
    verbose: bool = True,
    check_conditioning: bool = False,
    **optimizer_kwargs,
) -> tuple[parameter.ParameterDict, scipy_optimize.OptimizeResult]:
  """Run nonlinear least-squares optimization on the residual.

  Args:
    initial_params: Starting parameter values and bounds.
    residual_fn: Callable with signature ``(x, params) -> (residuals, ...)`` as
      returned by :func:`build_residual_fn`.
    optimizer: Backend — ``"mujoco"`` (default), ``"scipy"``, or
      ``"scipy_parallel_fd"`` (scipy with MuJoCo finite-difference Jacobian).
    verbose: If True, enable backend iteration logging and log the parameter
      comparison table after optimization.
    check_conditioning: If True, estimate ``cond(J^T J)`` at the starting
      point and emit a warning if it suggests numerical ill-conditioning.
      Costs one extra finite-difference Jacobian.
    **optimizer_kwargs: Forwarded to the backend. For the scipy backends they
      take precedence over the defaults set by this function. Common ones:

      * ``max_iters``: maximum number of optimizer iterations.
      * ``loss``: scipy loss function name (scipy backends only).
      * ``x_scale``: per-parameter scaling, forwarded to the backend; see
        :func:`scipy.optimize.least_squares` and
        :func:`mujoco.minimize.least_squares`.
      * ``jac``: Jacobian callable or finite-difference scheme for the
        ``"scipy"`` backend (defaults to ``"2-point"``). Rejected by
        ``"scipy_parallel_fd"``, which computes its own Jacobian. The
        ``"mujoco"`` backend takes ``jacobian`` instead; see
        :func:`mujoco.minimize.least_squares`.

  Returns:
    ``(opt_params, opt_result)`` — the optimized ParameterDict and a
    ``scipy.optimize.OptimizeResult`` with at least ``x``, ``fun``, ``jac``,
    ``grad``.
  """
  if optimizer not in ("scipy", "scipy_parallel_fd", "mujoco"):
    raise ValueError(
        f"Unsupported optimizer: '{optimizer}'. Expected one of: 'scipy',"
        " 'scipy_parallel_fd', or 'mujoco'."
    )
  if optimizer == "scipy_parallel_fd" and "jac" in optimizer_kwargs:
    raise ValueError(
        "The 'scipy_parallel_fd' optimizer computes the Jacobian with MuJoCo"
        " finite differences and does not accept 'jac'. Use"
        " optimizer='scipy' to pass a Jacobian."
    )

  x0 = initial_params.as_vector()
  bounds = initial_params.get_bounds()
  opt_params = initial_params.copy()

  # Check if there are any parameters to optimize.
  if not opt_params or opt_params.size == 0:
    logging.warning(
        "The ParameterDict is empty or contains only frozen Parameters. "
        "Please declare all Parameters that need to be optimized."
    )
    return opt_params, scipy_optimize.OptimizeResult(
        x=x0,
        fun=np.zeros(0),
        jac=np.zeros((0, x0.shape[0])),
        grad=np.zeros_like(x0),
        extras={},
    )

  if check_conditioning:
    _warn_if_ill_conditioned(
        initial_params,
        residual_fn,
        eps=optimizer_kwargs.get(
            "eps" if optimizer == "mujoco" else "diff_step"
        ),
    )

  # Warn if any non-frozen parameter component starts at (or essentially at)
  # a box bound. Only meaningful when x0 is feasible; otherwise the user is
  # already outside the constraint set and the optimizer will clip first.
  lo, hi = bounds
  moved = initial_params.copy().move_off_bounds().as_vector()
  at_bound = (x0 >= lo) & (x0 <= hi) & (moved != x0)
  if at_bound.any():
    logging.warning(
        "%d of %d non-frozen parameter components start at (or essentially "
        "at) a box bound. Optimization can stall in that corner on "
        "ill-conditioned problems; consider calling "
        "initial_params.move_off_bounds() before optimize().",
        int(at_bound.sum()),
        x0.size,
    )

  def optimized_residual_fn(x):
    residuals, _, _ = residual_fn(x, opt_params)
    return np.concatenate(residuals)

  opt_result = _dispatch_optimizer(
      x0,
      optimized_residual_fn,
      bounds,
      optimizer,
      verbose=verbose,
      **optimizer_kwargs,
  )

  opt_params.update_from_vector(opt_result.x)

  if verbose:
    logging.info(
        "\n%s",
        opt_params.compare_parameters(
            initial_params.as_vector(),
            opt_params.as_vector(),
            measured_params=initial_params.as_nominal_vector(),
        ),
    )

  return opt_params, opt_result


def calculate_intervals(
    residuals_star,
    J,
    alpha=0.05,
    lambda_zero_thresh=1e-15,
    v_zero_thresh=1e-8,
):
  """Calculate confidence intervals from the Jacobian at the optimum.

  Args:
    residuals_star: List of residual arrays at the optimum.
    J: Jacobian matrix at the optimum, shape ``(n_residuals, n_params)``.
    alpha: Significance level for the confidence intervals.
    lambda_zero_thresh: Relative threshold on eigenvalues (s^2) of J^T J below
      which they are treated as zero.
    v_zero_thresh: Threshold below which eigenvector elements are treated as
      zero.

  Returns:
    ``(Sigma_X, intervals)`` — the parameter covariance matrix and the
    half-width confidence intervals for each parameter. For unidentifiable
    parameters, ``intervals`` is ``inf``, whereas ``Sigma_X`` is computed with
    floored singular values so those rows/columns remain finite (large for
    nonzero residuals, ``0`` for zero residuals); check ``intervals`` before
    reading ``Sigma_X`` directly. When residual degrees of freedom are
    ``<= 0``, ``Sigma_X`` is ``NaN`` and ``intervals`` is ``inf``.
  """
  if J is None or J.size == 0:
    return np.empty((0, 0)), np.empty((0,))

  # TODO(levi): account for per sensor variance
  # Estimate sensor variance by assuming a good model fit, so
  # remaining variance in the residual is due to sensor noise.
  # Dividing by n - p is an unbiased estimate of the noise.
  final_r = np.concatenate(residuals_star)
  n_params = J.shape[1]
  dof = final_r.size - n_params
  if dof <= 0:  # No residual degrees of freedom to estimate the noise from.
    return np.full((n_params, n_params), np.nan), np.full(n_params, np.inf)
  s2 = np.dot(final_r, final_r) / dof

  # Calculate the diagonals of the inverse of H = J^T J
  # using the observation that division by zero
  # of eig(H) close to zero is canceled by numerically
  # zero elements of the eigenvectors.
  # That is numerically zero eigenvalues only
  # cause a confidence bound to be infinite if that eigenvalue
  # has a numerically non-zero effect on the considered parameter.
  # H = J^T J = V diag(s^2) V^T from the SVD of J, avoiding forming J^T J and
  # squaring cond(J). Callers using return_pred_all=True can pass residuals
  # longer than J.shape[0], so J.shape[0] < n_params is reachable when dof > 0
  # and needs full_matrices=True to get a full (n_params, n_params) Vt.
  _, s_svd, Vt = np.linalg.svd(
      np.asarray(J, dtype=float), full_matrices=(J.shape[0] < n_params)
  )
  s = np.zeros(n_params)
  s[: s_svd.size] = s_svd
  V = Vt.T
  s_max = s[0]  # np.linalg.svd returns singular values in descending order.
  s_zero_thresh = np.sqrt(lambda_zero_thresh) * s_max
  diag_inv_H = []
  for j in range(n_params):
    inv_H_jj = 0.0
    v_j_max = np.max(np.abs(V[j, :]))  # Row j: parameter j's components.
    for i in range(n_params):
      s_i = 0.0 if (s_max == 0 or s[i] < s_zero_thresh) else s[i]

      v_j_i = V[j, i]
      if np.abs(v_j_i / v_j_max) < v_zero_thresh:
        v_j_i = 0.0

      if s_i == 0.0 and v_j_i != 0.0:
        inv_H_jj += np.inf
      elif s_i == 0.0 and v_j_i == 0.0:
        pass
      else:
        inv_H_jj += (v_j_i / s_i) ** 2
    diag_inv_H.append(inv_H_jj)
  diag_inv_H = np.array(diag_inv_H)

  # TODO(levi): expand the eigenvalue/eigenvector element
  # cancelation above to the full inverse matrix.
  # Floor near-zero singular values at the same relative threshold so roundoff
  # in null-space singular values (~eps * s_max) does not corrupt Sigma_X for
  # identifiable parameters.
  s_floor = s_zero_thresh if s_max > 0 else np.sqrt(lambda_zero_thresh)
  s_safe = np.maximum(s, s_floor)
  V_scaled = V / s_safe
  inv_H = V_scaled @ V_scaled.T
  Sigma_X = s2 * inv_H
  inf = np.isinf(diag_inv_H)
  intervals = np.full(diag_inv_H.shape, np.inf)
  intervals[~inf] = np.sqrt(diag_inv_H[~inf] * s2) * scipy.special.stdtrit(
      dof, 1 - alpha / 2
  )
  return Sigma_X, intervals
