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
"""Confidence intervals that stay calibrated on autocorrelated residuals.

Tracking residuals sampled at hundreds of Hz are strongly autocorrelated, so
the textbook interval used by :func:`calculate_intervals`, ``s^2 (J^T J)^-1``,
treats thousands of nearly identical samples as independent and is often
several times too narrow. :func:`calculate_robust_intervals` instead computes
cluster-jackknife (CR3) intervals with Student-t critical values on
``n_clusters - 1`` degrees of freedom:

* A *sequence* is one recorded trajectory (one element of ``residuals``).
* A *sub-window* is a contiguous time slice cut out of a sequence.
* When at least ``min_clusters`` sequences are provided, each whole sequence is
  treated as one independent cluster (``method="sequence_cr3"``).
* With fewer sequences, sequences are split proportionally into contiguous
  sub-windows (``method="subwindow_cr3"``). Sub-windows are an approximate
  fallback that only holds when residual memory is much shorter than one slice,
  so this mode always records ``"subwindow_fallback"`` in ``warnings`` and
  checks whether neighboring slices remain positively correlated.

:func:`paired_error_test` tests whether one model's squared error is lower than
another's on the same held-out samples. With at least ``min_clusters``
trajectories it runs a paired Student-t test across whole sequences
(``method="sequence_t"``), capturing both within-sequence autocorrelation and
trajectory-to-trajectory variation. With fewer trajectories it falls back to a
fixed-b Bartlett Diebold-Mariano test (Kiefer and Vogelsang, 2005;
``method="fixed_b_dm"``) comparing the models on those specific trajectories,
which requires clips much longer (roughly 10x) than the error's correlation
time to stay calibrated.
"""

from collections.abc import Sequence
import dataclasses
import math
from typing import Literal

import numpy as np
import scipy.special

_GRADIENT_COS_TOL = 1e-2
_SUBWIN_LAG1_TOL = 0.3
_LEVERAGE_SINGULAR_TOL = 1e-6
_BARTLETT_SATURATION_TOL = 1.0 / 3.0

# Two-sided 95% Kiefer-Vogelsang fixed-b Bartlett critical values.
_KV_B = np.array(
    [0.0, 0.01, 0.02, 0.05, 0.08, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50]
)
_KV_CRIT_95 = np.array([
    1.960,
    1.971,
    2.002,
    2.081,
    2.162,
    2.217,
    2.369,
    2.526,
    2.677,
    2.829,
    3.138,
    3.449,
])

IntervalMethod = Literal["sequence_cr3", "subwindow_cr3"]
PairedTestMethod = Literal["sequence_t", "fixed_b_dm"]


@dataclasses.dataclass(frozen=True, eq=False)
class RobustIntervals:
  """Correlation-aware confidence half-widths with reliability diagnostics.

  Attributes:
    half_widths: Half-widths, one per parameter. Unidentifiable parameters (zero
      or collinear Jacobian columns), parameters identified by only a single
      cluster, and insufficient-data results get ``inf``.
    method: ``"sequence_cr3"`` (one cluster per sequence) or ``"subwindow_cr3"``
      (approximate fallback splitting sequences in time).
    df: Degrees of freedom of the Student-t critical value (``n_clusters - 1``,
      or ``0.0`` when data are insufficient).
    n_clusters: Number of clusters (sequences or sub-windows) used (``0`` when
      returned early for zero parameters or ``n_rows <= k``).
    cov: CR3 parameter covariance matrix, shape ``(k, k)``. Rows and columns for
      unidentifiable or single-cluster parameters (and all entries on
      insufficient data) are ``nan``.
    effective_clusters: Per-parameter effective cluster count ``1 / sum_c
      w_{c,j}^2`` from each cluster's share of Jacobian energy, shape ``(k,)``.
      Dead columns and insufficient-data results get ``0.0``.
    warnings: Machine-readable diagnostic codes flagging degraded assumptions
      (e.g. ``"insufficient_data"``, ``"subwindow_fallback"``,
      ``"subwindows_correlated"``, ``"too_few_clusters"``,
      ``"unidentifiable"``, ``"single_cluster_excitation"``,
      ``"concentrated_excitation"``, ``"nonzero_gradient"``).
  """

  half_widths: np.ndarray
  method: IntervalMethod
  df: float
  n_clusters: int
  cov: np.ndarray
  effective_clusters: np.ndarray
  warnings: tuple[str, ...] = ()

  @property
  def is_reliable(self) -> bool:
    """True when no reliability warnings were triggered."""
    return not self.warnings


def _insufficient_data(
    k: int, *, method: IntervalMethod, n_clusters: int
) -> RobustIntervals:
  """Build a sentinel result when CR3 intervals cannot be estimated."""
  return RobustIntervals(
      half_widths=np.full(k, np.inf, dtype=np.float64),
      method=method,
      df=0.0,
      n_clusters=n_clusters,
      cov=np.full((k, k), np.nan, dtype=np.float64),
      effective_clusters=np.zeros(k, dtype=np.float64),
      warnings=("insufficient_data",),
  )


def _validate_and_split(
    residuals: Sequence[np.ndarray],
    jacobian: np.ndarray,
    channels: Sequence[int] | None,
) -> tuple[list[np.ndarray], list[np.ndarray], list[int], int]:
  """Validate shapes and finiteness, split per sequence, and drop empty ones."""
  if isinstance(residuals, np.ndarray):
    raise ValueError(
        "residuals must be a sequence of per-sequence arrays, not a bare "
        "ndarray (pass [r] for one sequence or split opt_result.fun)."
    )
  jac = np.asarray(jacobian, dtype=np.float64)
  if jac.ndim != 2:
    raise ValueError(f"jacobian must be 2D, got shape {jac.shape}.")
  if channels is None:
    channels = [1] * len(residuals)
  elif len(channels) != len(residuals):
    raise ValueError(
        f"channels_per_sequence length ({len(channels)}) must match "
        f"residuals length ({len(residuals)})."
    )
  res: list[np.ndarray] = []
  for i, r_raw in enumerate(residuals):
    r_arr = np.asarray(r_raw, dtype=np.float64)
    if r_arr.ndim == 0:
      raise ValueError(
          f"residuals[{i}] must be at least 1D, got a 0-D scalar."
      )
    res.append(r_arr.ravel())
  total_rows = sum(r.size for r in res)
  if total_rows != jac.shape[0]:
    raise ValueError(
        f"Total residual size ({total_rows}) does not match "
        f"jacobian rows ({jac.shape[0]})."
    )
  if not np.all(np.isfinite(jac)) or any(
      not np.all(np.isfinite(r)) for r in res
  ):
    raise ValueError("residuals and jacobian must contain only finite values.")

  edges = np.cumsum([0] + [r.size for r in res])
  out_res: list[np.ndarray] = []
  out_jacs: list[np.ndarray] = []
  out_chans: list[int] = []
  for i, (r, m_raw) in enumerate(zip(res, channels)):
    if r.size == 0:
      continue
    m = int(m_raw)
    if m <= 0:
      raise ValueError(f"channels_per_sequence[{i}] must be positive, got {m}.")
    if r.size % m != 0:
      raise ValueError(
          f"residuals[{i}] size ({r.size}) is not divisible by "
          f"channels_per_sequence[{i}] ({m})."
      )
    out_res.append(r)
    out_jacs.append(jac[edges[i] : edges[i + 1]])
    out_chans.append(m)
  return out_res, out_jacs, out_chans, jac.shape[1]


def _allocate_subwindows(lengths: Sequence[int], target: int) -> list[int]:
  """Allocate ``target`` sub-windows across sequences proportional to length."""
  n_seq = len(lengths)
  total = sum(lengths)
  goal = min(target, total)
  if goal <= n_seq:
    return [1] * n_seq

  counts = [1] * n_seq
  rem = goal - n_seq
  while rem > 0:
    eligible = [i for i in range(n_seq) if counts[i] < lengths[i]]
    if not eligible:
      break
    elig_total = sum(lengths[i] for i in eligible)
    shares = [(rem * lengths[i]) / elig_total for i in eligible]
    added = 0
    for i, share in zip(eligible, shares):
      add = min(lengths[i] - counts[i], int(math.floor(share)))
      counts[i] += add
      added += add
    rem -= added
    if added == 0:
      order = sorted(
          zip(eligible, shares),
          key=lambda item: (item[1] - math.floor(item[1]), lengths[item[0]]),
          reverse=True,
      )
      for i, _ in order[:rem]:
        counts[i] += 1
      break
  return counts


def _subwindow_lag1_corr(
    whitened_scores: Sequence[np.ndarray],
    seq_slices: Sequence[tuple[int, int]],
) -> float:
  """Within-sequence lag-1 correlation of neighboring sub-window scores."""
  num = 0.0
  norm_a = 0.0
  norm_b = 0.0
  for start, end in seq_slices:
    for c in range(start, end - 1):
      a = whitened_scores[c]
      b = whitened_scores[c + 1]
      num += float(np.dot(a, b))
      norm_a += float(np.dot(a, a))
      norm_b += float(np.dot(b, b))
  denom = math.sqrt(norm_a * norm_b)
  return num / denom if denom > 0.0 else 0.0


def calculate_robust_intervals(
    residuals: Sequence[np.ndarray],
    jacobian: np.ndarray,
    *,
    channels_per_sequence: Sequence[int] | None = None,
    alpha: float = 0.05,
    min_clusters: int = 5,
    n_subwindows: int = 8,
) -> RobustIntervals:
  """Correlation-aware confidence half-widths at an unconstrained L2 optimum.

  Uses the linearized leave-one-cluster-out jackknife (CR3) in the
  identifiable parameter subspace. Assumes an unconstrained linear
  least-squares optimum (``J^T r = 0``); active box bounds, unconverged fits,
  or non-quadratic losses are flagged via ``"nonzero_gradient"``.

  Args:
    residuals: Residuals at the optimum, one flat time-major array per measured
      sequence, as returned by residual functions from
      :func:`build_residual_fn`. Callers using
      ``SignalTransform.enable_sensors`` should keep the default
      ``return_pred_all=False`` when calling ``residual_fn`` so residual rows
      match ``opt_result.jac`` (``return_pred_all=False`` still returns
      ``(residuals, preds, measured)``). Note that chunks produced by
      ``SystemTrajectory.split`` and passed as separate ``ModelSequences``
      entries are treated as independent ``sequence_cr3`` clusters rather than
      sub-windows.
    jacobian: Jacobian of the stacked residuals, shape ``(sum of sizes, k)``,
      e.g. ``opt_result.jac`` from :func:`optimize`.
    channels_per_sequence: Residual channels per timestamp in each sequence
      (e.g. ``measured.data.shape[1]``), so sub-windows never split inside a
      timestamp. Defaults to 1 per row.
    alpha: Significance level (default 0.05 for 95% confidence intervals).
    min_clusters: Fewest sequences to use as clusters directly (must be >= 2).
    n_subwindows: Target total contiguous sub-windows when fewer than
      ``min_clusters`` sequences are given (must be >= 2).

  Returns:
    A :class:`RobustIntervals`. When there are zero parameters (``k == 0``),
    ``n_rows <= k`` (including no non-empty sequences), or fewer than 2
    clusters, returns ``inf`` half-widths, ``nan`` ``cov``, zero
    ``effective_clusters`` (all empty when ``k == 0``), ``df=0.0``, and
    ``warnings=("insufficient_data",)``.

  Raises:
    ValueError: If ``residuals`` is a bare ``ndarray`` or contains a 0-D
      element, or if input shapes, channel counts, finiteness, ``alpha``,
      ``min_clusters``, or ``n_subwindows`` are invalid.
  """
  if not (0.0 < alpha < 1.0):
    raise ValueError(f"alpha must be in (0, 1), got {alpha}.")
  if min_clusters < 2:
    raise ValueError(f"min_clusters must be >= 2, got {min_clusters}.")
  if n_subwindows < 2:
    raise ValueError(f"n_subwindows must be >= 2, got {n_subwindows}.")

  res, jacs, chans, k = _validate_and_split(
      residuals, jacobian, channels_per_sequence
  )
  is_subwindow = len(res) < min_clusters
  method: IntervalMethod = "subwindow_cr3" if is_subwindow else "sequence_cr3"
  total_rows = sum(r.size for r in res)
  if k == 0 or total_rows <= k:
    return _insufficient_data(k, method=method, n_clusters=0)

  # Unit-norm columns keep parameters with very different scales (e.g. a gain
  # of 100 and an inertia of 1e-3) from making J^T J look singular.
  col_norm = np.sqrt(sum(np.sum(j**2, axis=0) for j in jacs))
  active_col = col_norm > 1e-15
  unscale = np.where(active_col, 1.0 / np.maximum(col_norm, 1e-15), 0.0)
  jacs_scaled = [j * unscale for j in jacs]

  # Partition into clusters (whole sequences or proportional time slices).
  clusters: list[tuple[np.ndarray, np.ndarray]] = []
  seq_slices: list[tuple[int, int]] = []
  if not is_subwindow:
    for j, r in zip(jacs_scaled, res):
      start = len(clusters)
      clusters.append((j, r))
      seq_slices.append((start, len(clusters)))
  else:
    lengths = [r.size // m for r, m in zip(res, chans)]
    alloc = _allocate_subwindows(lengths, n_subwindows)
    for j, r, m, n_parts in zip(jacs_scaled, res, chans, alloc):
      start = len(clusters)
      j_3d = j.reshape(-1, m, k)
      r_2d = r.reshape(-1, m)
      for idx in np.array_split(np.arange(len(r_2d)), n_parts):
        clusters.append((j_3d[idx].reshape(-1, k), r_2d[idx].ravel()))
      seq_slices.append((start, len(clusters)))

  n_clusters = len(clusters)
  if n_clusters < 2:
    return _insufficient_data(k, method=method, n_clusters=n_clusters)

  # Identify rank-deficient / collinear directions via SVD of the scaled J.
  _, sing, vt = np.linalg.svd(np.vstack(jacs_scaled), full_matrices=False)
  vec = vt.T
  null = sing <= math.sqrt(1e-15) * max(float(sing[0]), 1e-300)
  loads = np.abs(vec[:, null]) >= 1e-8 * np.max(np.abs(vec), axis=1)[:, None]
  unidentifiable = (~active_col) | np.any(loads, axis=1)

  # Per-parameter effective cluster count from Jacobian energy shares.
  energy = np.stack([np.sum(j_c**2, axis=0) for j_c, _ in clusters])
  sum_sq = np.sum(energy**2, axis=0)
  effective_clusters = np.where(
      active_col & (sum_sq > 0.0), 1.0 / np.maximum(sum_sq, 1e-300), 0.0
  )

  # Whitened identifiable subspace: Z = J_scaled @ w_mat satisfies Z^T Z = I_r.
  v_pos = vec[:, ~null]
  s_pos = sing[~null]
  r_dim = s_pos.size
  w_mat = v_pos / s_pos
  w_row_norm = np.linalg.norm(w_mat, axis=1, keepdims=True)

  single_cluster = np.zeros(k, dtype=bool)
  whitened_scores: list[np.ndarray] = []
  deltas: list[np.ndarray] = []
  eye_r = np.eye(r_dim)

  for j_c, r_c in clusters:
    if r_dim == 0:
      whitened_scores.append(np.zeros(0))
      deltas.append(np.zeros(k))
      continue
    z_c = j_c @ w_mat
    u_c = z_c.T @ r_c
    whitened_scores.append(u_c)
    # Leave-one-cluster-out Gram in whitened coordinates is I_r - Z_c^T Z_c.
    eigvals, eigvecs = np.linalg.eigh(eye_r - z_c.T @ z_c)
    sing_c = eigvals <= _LEVERAGE_SINGULAR_TOL
    if np.any(sing_c):
      bad_dirs = w_mat @ eigvecs[:, sing_c]
      loads_c = np.abs(bad_dirs) >= 1e-8 * np.maximum(w_row_norm, 1e-300)
      single_cluster |= np.any(loads_c, axis=1)
    keep_c = ~sing_c
    if np.any(keep_c):
      delta_phi = (eigvecs[:, keep_c] / eigvals[keep_c]) @ (
          eigvecs[:, keep_c].T @ u_c
      )
      deltas.append(w_mat @ delta_phi)
    else:
      deltas.append(np.zeros(k))

  # Assemble CR3 jackknife covariance and half-widths.
  df = float(n_clusters - 1)
  delta_mat = np.stack(deltas)
  cov_scaled = ((n_clusters - 1.0) / n_clusters) * (delta_mat.T @ delta_mat)
  cov = np.outer(unscale, unscale) * cov_scaled
  se = np.sqrt(np.maximum(np.diag(cov), 0.0))

  bad = unidentifiable | single_cluster
  cov = cov.copy()
  cov[bad, :] = np.nan
  cov[:, bad] = np.nan
  t_val = -float(scipy.special.stdtrit(df, alpha / 2.0))
  half_widths = np.where(bad, np.inf, t_val * se)

  # Collect reliability warnings.
  warnings_list: list[str] = []
  if is_subwindow:
    warnings_list.append("subwindow_fallback")
    if (
        r_dim > 0
        and _subwindow_lag1_corr(whitened_scores, seq_slices) > _SUBWIN_LAG1_TOL
    ):
      warnings_list.append("subwindows_correlated")
  if n_clusters <= k:
    warnings_list.append("too_few_clusters")
  if np.any(unidentifiable):
    warnings_list.append("unidentifiable")
  if np.any(single_cluster & ~unidentifiable):
    warnings_list.append("single_cluster_excitation")
  if np.any((effective_clusters < 2.0) & ~bad):
    warnings_list.append("concentrated_excitation")
  r_norm = math.sqrt(sum(float(np.dot(r, r)) for r in res))
  if r_norm > 0.0 and r_dim > 0:
    proj_cos = float(np.linalg.norm(np.sum(whitened_scores, axis=0)) / r_norm)
    if proj_cos > _GRADIENT_COS_TOL:
      warnings_list.append("nonzero_gradient")

  return RobustIntervals(
      half_widths=half_widths,
      method=method,
      df=df,
      n_clusters=n_clusters,
      cov=cov,
      effective_clusters=effective_clusters,
      warnings=tuple(warnings_list),
  )


@dataclasses.dataclass(frozen=True)
class PairedErrorTest:
  """Result of a paired squared-error comparison between two models.

  Attributes:
    stat: Test statistic (positive when model B has lower squared error).
    crit: Two-sided 5% critical value, or ``None`` when data are insufficient.
    b_better: True when model B is significantly better at the 5% level.
    a_better: True when model A is significantly better at the 5% level.
    mean_diff: Sample-weighted mean squared-error difference
      ``mean(e_a^2) - mean(e_b^2)`` (positive when B has lower error; ``0.0``
      when there are no samples).
    method: ``"sequence_t"`` (paired Student-t test across whole sequences) or
      ``"fixed_b_dm"`` (fixed-b Bartlett Diebold-Mariano fallback for fewer
      than ``min_clusters`` sequences).
    warnings: Machine-readable diagnostic codes flagging degraded assumptions
      (e.g. ``"insufficient_data"``, ``"few_sequences"``,
      ``"concentrated_samples"``, ``"strongly_correlated"``). Note that the
      absence of ``"strongly_correlated"`` does not guarantee a clip is long
      enough relative to its correlation time (it can miss very short
      autocorrelated clips and never fires on constant loss differences);
      ``"few_sequences"`` still marks ``is_reliable`` false in those cases.
  """

  stat: float
  crit: float | None
  b_better: bool
  a_better: bool
  mean_diff: float
  method: PairedTestMethod
  warnings: tuple[str, ...] = ()

  @property
  def is_reliable(self) -> bool:
    """True when no reliability warnings were triggered."""
    return not self.warnings


def _fixedb_crit_95(b: float) -> float:
  """Two-sided 95% fixed-b Bartlett critical value for bandwidth ratio ``b``."""
  return float(np.interp(np.clip(b, 0.0, _KV_B[-1]), _KV_B, _KV_CRIT_95))


def _bartlett_variance(x: np.ndarray, lag: int) -> float:
  """Bartlett-weighted sum of autocovariances of a 1-D series (unscaled)."""
  n = x.size
  lag = min(lag, n - 1)
  if lag <= 0:
    return float(x @ x)
  nfft = 1 << (n + lag).bit_length()
  spectrum = np.fft.rfft(x, nfft)
  acov = np.fft.irfft(spectrum * np.conj(spectrum), nfft)[: lag + 1]
  weights = 1.0 - np.arange(1, lag + 1) / (lag + 1.0)
  return float(acov[0] + 2.0 * weights @ acov[1:])


def _loss_diff(
    errors_a: Sequence[np.ndarray], errors_b: Sequence[np.ndarray]
) -> list[np.ndarray]:
  """Per-sample ``mean_j(e_a^2) - mean_j(e_b^2)`` for ``(N, J)`` errors."""
  if isinstance(errors_a, np.ndarray) or isinstance(errors_b, np.ndarray):
    raise ValueError(
        "errors_a and errors_b must be sequences of per-sequence arrays, not "
        "bare ndarrays (pass [e] for a single sequence)."
    )
  if len(errors_a) != len(errors_b):
    raise ValueError("errors_a and errors_b must have the same length.")
  out = []
  for a_raw, b_raw in zip(errors_a, errors_b):
    a = np.asarray(a_raw, dtype=np.float64)
    b = np.asarray(b_raw, dtype=np.float64)
    if a.ndim not in (1, 2) or b.ndim not in (1, 2):
      raise ValueError(
          f"Error arrays must be 1D or 2D, got shapes {a.shape} and {b.shape}."
      )
    a = a[:, None] if a.ndim == 1 else a
    b = b[:, None] if b.ndim == 1 else b
    if a.shape != b.shape:
      raise ValueError(f"Shape mismatch: {a.shape} vs {b.shape}.")
    if a.shape[1] == 0:
      raise ValueError("Error arrays must have at least one channel.")
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
      raise ValueError("errors_a and errors_b must contain only finite values.")
    if a.shape[0] > 0:
      # Cancel shared errors before averaging so they cannot mask smaller
      # differences in other channels.
      out.append(np.mean((a - b) * (a + b), axis=1))
  return out


def paired_error_test(
    errors_a: Sequence[np.ndarray],
    errors_b: Sequence[np.ndarray],
    *,
    bandwidth: float = 0.2,
    min_clusters: int = 5,
) -> PairedErrorTest:
  """Paired test of whether one model's squared error is lower than another's.

  When at least ``min_clusters`` non-empty sequences are provided, treats each
  whole trajectory as an independent cluster (``method="sequence_t"``) and runs
  a cluster-robust paired Student-t test on per-sequence loss differences. With
  fewer sequences, falls back to a fixed-b Bartlett Diebold-Mariano test
  (``method="fixed_b_dm"``), which compares the models on those specific
  trajectories and requires clips roughly 10x longer than the error's
  correlation time to stay calibrated.

  Args:
    errors_a: Model A errors per sequence, each ``(N, J)`` (or 1-D ``(N,)`` for
      a single channel). Pass 2-D ``(N, J)`` arrays rather than flat ``(N * J,)``
      residuals from :func:`build_residual_fn` (e.g. reshape to ``(-1, J)`` or
      compute ``pred.data - measured.data``) so channels are not interleaved
      along the time axis. Because squared errors are averaged across channels,
      normalize channels first when mixing units (e.g. positions and velocities)
      so one channel does not dominate.
    errors_b: Model B errors on the same samples, matching ``errors_a``.
    bandwidth: Bartlett bandwidth as a fraction of each sequence's length in
      ``"fixed_b_dm"`` mode (must be in ``(0, 0.5]``).
    min_clusters: Fewest non-empty sequences to use as whole-sequence clusters
      in ``"sequence_t"`` mode (must be >= 2).

  Returns:
    A :class:`PairedErrorTest` with test statistic, 5% two-sided critical value,
    significance flags, mean squared-error difference, method, and warnings.

  Raises:
    ValueError: If ``errors_a`` or ``errors_b`` is a bare ``ndarray``, or if
      shapes, finiteness, ``bandwidth``, or ``min_clusters`` are invalid.
  """
  if not (math.isfinite(bandwidth) and 0.0 < bandwidth <= _KV_B[-1]):
    raise ValueError(
        f"bandwidth must be finite and in (0, {_KV_B[-1]}], got {bandwidth}."
    )
  if min_clusters < 2:
    raise ValueError(f"min_clusters must be >= 2, got {min_clusters}.")
  d_seqs = _loss_diff(errors_a, errors_b)
  n_seq = len(d_seqs)
  n = sum(d.size for d in d_seqs)
  method: PairedTestMethod = (
      "sequence_t" if n_seq >= min_clusters else "fixed_b_dm"
  )
  d_bar = float(sum(d.sum() for d in d_seqs) / n) if n > 0 else 0.0
  if n < 2:
    return PairedErrorTest(
        stat=0.0,
        crit=None,
        b_better=False,
        a_better=False,
        mean_diff=d_bar,
        method=method,
        warnings=("insufficient_data",),
    )

  warnings_list: list[str] = []

  if method == "sequence_t":
    # CR3 leave-one-cluster-out jackknife variance (exact paired-t for equal
    # lengths, and avoids leverage collapse when one sequence dominates).
    cluster_scores = [float(np.sum(d - d_bar)) for d in d_seqs]
    var = ((n_seq - 1.0) / n_seq) * sum(
        (u / (n - d.size)) ** 2 for u, d in zip(cluster_scores, d_seqs)
    )
    se = math.sqrt(max(var, 0.0))
    crit = -float(scipy.special.stdtrit(float(n_seq - 1), 0.025))
    eff_clusters = 1.0 / sum((d.size / n) ** 2 for d in d_seqs)
    if eff_clusters < 2.0:
      warnings_list.append("concentrated_samples")
  else:
    warnings_list.append("few_sequences")
    # Floor ensures lag <= 0.5 * d.size for every sequence, so b_eff <= 0.5.
    lags = [min(d.size - 1, max(1, int(bandwidth * d.size))) for d in d_seqs]
    if all(lag == 0 for lag in lags):
      # All sequences have length 1: use exact small-sample paired Student-t.
      ss = sum((float(d[0]) - d_bar) ** 2 for d in d_seqs)
      se = math.sqrt(max(ss / (n * (n - 1.0)), 0.0))
      crit = -float(scipy.special.stdtrit(float(n - 1), 0.025))
    else:
      centered = [d - d_bar for d in d_seqs]
      meat = sum(_bartlett_variance(c, lag) for c, lag in zip(centered, lags))
      se = math.sqrt(max(meat, 0.0)) / n
      # Length-weighted bandwidth ratio, exact for unequal sequence lengths.
      b_eff = sum(d.size * lag for d, lag in zip(d_seqs, lags)) / n**2
      crit = _fixedb_crit_95(b_eff)
      ss = sum(float(np.dot(c, c)) for c in centered)
      if ss > 0.0 and meat / ss > 1.0 + _BARTLETT_SATURATION_TOL * b_eff * n:
        warnings_list.append("strongly_correlated")

  if se <= 1e-300:
    stat = 0.0 if d_bar == 0.0 else math.copysign(math.inf, d_bar)
  else:
    stat = d_bar / se
  return PairedErrorTest(
      stat=stat,
      crit=crit,
      b_better=bool(stat > crit),
      a_better=bool(stat < -crit),
      mean_diff=d_bar,
      method=method,
      warnings=tuple(warnings_list),
  )
