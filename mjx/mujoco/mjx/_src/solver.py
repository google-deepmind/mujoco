# Copyright 2023 DeepMind Technologies Limited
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
"""Constraint solvers."""

from typing import Any, List, Optional, Tuple

import jax
from jax import numpy as jp
import mujoco
from mujoco.mjx._src import constraint
from mujoco.mjx._src import math
from mujoco.mjx._src import smooth
from mujoco.mjx._src import support
# pylint: disable=g-importing-member
from mujoco.mjx._src.dataclasses import PyTreeNode
from mujoco.mjx._src.types import ConeType
from mujoco.mjx._src.types import Data
from mujoco.mjx._src.types import DataJAX
from mujoco.mjx._src.types import DisableBit
from mujoco.mjx._src.types import Model
from mujoco.mjx._src.types import ModelJAX
from mujoco.mjx._src.types import OptionJAX
from mujoco.mjx._src.types import SolverType
from mujoco.mjx._src.types import TendonRef
# pylint: enable=g-importing-member
import numpy as np


_CAP_FREE = 0
_CAP_UP = 1
_CAP_LO = 2
_CAP_EQ = 3
_CAP_LS_PIECES = 6
# bend exponents are clamped at -log(eps): exact to rounding for mean, caps the
# tension ratio at e^max for first/last (matching mjCAPBETAMAX in C / Warp)
_CAP_BETA_MAX_F32 = 16.0
_CAP_BETA_MAX_F64 = 36.0


def _efficiency_r_and_shift(
    efc_d: jax.Array, shift: jax.Array
) -> Tuple[jax.Array, jax.Array]:
  """Returns (R, shift) masked to zero on zero-padded (efc_D == 0) rows."""
  valid = efc_d > 0.0
  eff_r = jp.where(valid, 1.0 / jp.where(valid, efc_d, 1.0), 0.0)
  return eff_r, jp.where(valid, shift, 0.0)


def _has_capstan(m: Model, d: Data) -> bool:
  """Returns whether the current solve has active capstan friction blocks."""
  return bool(
      isinstance(m._impl, ModelJAX)
      and isinstance(d._impl, DataJAX)
      and m._impl.ncap > 0
      and d._impl.nf > 0
      and not (
          m.opt.disableflags
          & (DisableBit.CONSTRAINT | DisableBit.FRICTIONLOSS)
      )
  )


def _capstan_groups(
    m: Model, d: Data
) -> List[Tuple[int, np.ndarray, np.ndarray]]:
  """Groups frictional tendons by static bend count M."""
  assert isinstance(m._impl, ModelJAX) and isinstance(d._impl, DataJAX)
  cap_adr = constraint.capstan_efc_adr(m, d)
  cap_tids = np.nonzero(m._impl.tendon_capnum > 0)[0]
  groups = []
  for m_bends in np.unique(m._impl.tendon_capnum[cap_tids]):
    m_bends = int(m_bends)
    tids = cap_tids[m._impl.tendon_capnum[cap_tids] == m_bends]
    cap_idx = np.array(
        [m._impl.tendon_capadr[int(t)] + np.arange(m_bends) for t in tids],
        dtype=int,
    )
    groups.append((m_bends, cap_adr + cap_idx, cap_idx))
  return groups


def _capstan_block_inputs(
    m: Model, d: Data, row_idx: np.ndarray, cap_idx: np.ndarray
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array, jax.Array, jax.Array]:
  """Gathers (beta, dn, up, w, c, r) for a batch of M-bend capstan tendons."""
  assert isinstance(d._impl, DataJAX)
  tref_all = constraint.capstan_tref(m, d)
  tref_raw = tref_all[cap_idx[:, 0]]
  t_ok = (tref_raw > 0.0) & jp.isfinite(tref_raw)
  c = jp.where(t_ok, jp.where(t_ok, tref_raw, 0.0), 0.0)
  beta_raw = d._impl.cap_beta[cap_idx]
  beta_max = (
      _CAP_BETA_MAX_F32 if beta_raw.dtype == jp.float32 else _CAP_BETA_MAX_F64
  )
  # keep zero-slip bends active when another bend in the same block slips
  any_slip = jp.any(
      (beta_raw > 0.0) & jp.any(d._impl.efc_J[row_idx] != 0.0, axis=-1),
      axis=-1,
      keepdims=True,
  )
  b_ok = any_slip & (beta_raw > 0.0)
  beta = jp.where(
      b_ok, jp.minimum(jp.where(b_ok, beta_raw, 0.0), beta_max), 0.0
  )
  pos = beta > 0.0
  up = jp.where(pos, jp.expm1(beta), 0.0)
  dn = jp.where(pos, jp.expm1(-beta), 0.0)

  # group weights from monotone tail weights
  weight = d._impl.cap_weight[cap_idx]
  n_blk, m_bends = weight.shape
  ones = jp.ones((n_blk, 1), dtype=weight.dtype)
  zeros = jp.zeros((n_blk, 1), dtype=weight.dtype)
  w_ext = jp.concatenate([ones, weight, zeros], axis=1)
  w = jp.maximum(0.0, w_ext[:, :-1] - w_ext[:, 1:])
  wsum = jp.sum(w, axis=1, keepdims=True)
  w = jp.where(
      wsum > mujoco.mjMINVAL,
      w / jp.where(wsum > mujoco.mjMINVAL, wsum, 1.0),
      1.0 / (m_bends + 1),
  )

  efc_d = d._impl.efc_D[row_idx]
  r = 1.0 / (efc_d + (efc_d == 0.0) * mujoco.mjMINVAL)
  return beta, dn, up, w, c, r


def _capstan_basis_log(
    sig: jax.Array, beta: jax.Array, w: Optional[jax.Array] = None
) -> Tuple[jax.Array, ...]:
  """Cluster basis, plus hoisted log-sweep terms when u can underflow."""
  m_bends = beta.shape[0]
  dtype = beta.dtype
  zero = jp.zeros((), dtype=dtype)
  log_r = jp.where(sig == _CAP_UP, beta, jp.where(sig == _CAP_LO, -beta, zero))
  free = sig == _CAP_FREE
  track_w = w is not None and m_bends > (5 if dtype == jp.float32 else 19)
  has_w = (w > zero) if track_w else None

  def _fwd(carry, xs):
    lu, fmax = carry
    lr, fr = xs
    lu_next = jp.where(fr, zero, lu + lr)
    fmax_next = jp.where(fr, zero, jp.maximum(fmax, lu_next))
    return (lu_next, fmax_next), (lu_next, fmax_next)

  if not track_w:
    (_, _), (lu_tail, fmax_tail) = jax.lax.scan(
        _fwd, (zero, zero), (log_r, free)
    )
    lu = jp.concatenate([zero[None], lu_tail])
    pre_max = jp.concatenate([zero[None], fmax_tail])

    # M * beta_max <= 80 (f32) or 684 (f64) cannot underflow u = exp(lu - cmax)
    def _bwd_u(cmax_next, xs):
      fm, fr = xs
      cmax_k = jp.where(fr, fm, cmax_next)
      return cmax_k, cmax_k

    _, cmax_head = jax.lax.scan(
        _bwd_u, pre_max[-1], (pre_max[:-1], free), reverse=True
    )
    cmax = jp.concatenate([cmax_head, pre_max[-1:]])
    log_u = lu - cmax
    return jp.exp(log_u), log_u

  assert has_w is not None

  def _fwd_w(carry, xs):
    lu, fmax, hp = carry
    lr, fr, hwk = xs
    lu_next = jp.where(fr, zero, lu + lr)
    fmax_next = jp.where(fr, zero, jp.maximum(fmax, lu_next))
    hp_next = jp.where(fr, hwk, hp | hwk)
    return (lu_next, fmax_next, hp_next), (lu_next, fmax_next, hp_next)

  (_, _, _), (lu_tail, fmax_tail, wpre_tail) = jax.lax.scan(
      _fwd_w, (zero, zero, has_w[0]), (log_r, free, has_w[1:])
  )
  lu = jp.concatenate([zero[None], lu_tail])
  pre_max = jp.concatenate([zero[None], fmax_tail])
  has_w_pre = jp.concatenate([has_w[:1], wpre_tail])

  def _bwd(carry, xs):
    cmax_next, smax_next, hs_next = carry
    fm, luk, fr, hwk = xs
    cmax_k = jp.where(fr, fm, cmax_next)
    smax_k = jp.where(fr, luk, jp.maximum(luk, smax_next))
    hs_k = jp.where(fr, hwk, hs_next | hwk)
    return (cmax_k, smax_k, hs_k), (cmax_k, smax_k, hs_k)

  _, (cmax_head, smax_head, wsuf_head) = jax.lax.scan(
      _bwd,
      (pre_max[-1], lu[-1], has_w[-1]),
      (pre_max[:-1], lu[:-1], free, has_w[:-1]),
      reverse=True,
  )
  cmax = jp.concatenate([cmax_head, pre_max[-1:]])
  suf_max = jp.concatenate([smax_head, lu[-1:]])
  has_w_suf = jp.concatenate([wsuf_head, has_w[-1:]])
  log_u = lu - cmax
  return jp.exp(log_u), log_u, lu, pre_max, suf_max, cmax, has_w_pre, has_w_suf


def _capstan_face_solve(
    sig: jax.Array,
    dn: jax.Array,
    beta: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x: jax.Array,
    u: Optional[jax.Array] = None,
    log_u: Optional[jax.Array] = None,
    allow_tail: bool = True,
    force_rev: bool = False,
    use_while_gate: bool = False,
) -> Tuple[
    jax.Array, jax.Array, jax.Array, jax.Array, jax.Array, jax.Array
]:
  """O(M) scaled chain DP minimizer on a fixed face; supports 1 or K RHS."""
  m_bends = x.shape[0]
  dtype = x.dtype
  is_2d = x.ndim == 2
  zero = jp.zeros((), dtype=dtype)
  one = jp.ones((), dtype=dtype)
  rhs_zero = jp.zeros(c.shape, dtype=dtype)
  if u is None or log_u is None:
    u, log_u = _capstan_basis_log(sig, beta)[:2]
  free = sig == _CAP_FREE
  # rescale tiny w*u in log domain so det never underflows and d/dbeta stays
  # bounded under reverse-mode AD (avoids 1/wumax cotangent overflow on w*u)
  wmin = 1e-4 if dtype == jp.float32 else 1e-12
  wu_raw = w * u
  wumax = jp.max(wu_raw)
  scale_w = wumax < wmin
  has_w = w > zero
  use_log_w = scale_w & has_w
  log_wu = jp.where(
      use_log_w, jp.log(jp.where(use_log_w, w, one)) + log_u, -jp.inf
  )
  lw_max = jax.lax.stop_gradient(jp.max(log_wu))
  lw_ok = scale_w & jp.isfinite(lw_max)
  lw_safe = jp.where(lw_ok, lw_max, zero)
  wu_mask = lw_ok & has_w
  wu_log = jp.where(
      wu_mask, jp.exp(jp.where(wu_mask, log_wu - lw_safe, zero)), zero
  )
  q = jax.lax.stop_gradient(jp.exp(jp.where(lw_ok, -0.25 * lw_safe, zero)))
  wu = jp.where(scale_w, wu_log, wu_raw)
  cs = jp.where(lw_ok, (((c * q) * q) * q) * q, c)

  # linked jump f_k = d_k * tau with bounded |d_k| <= 1
  d_vec = jp.where(
      sig == _CAP_UP, -dn * u[1:], jp.where(sig == _CAP_LO, dn * u[:-1], zero)
  )

  # reverse single last-cluster weights (tensionref="last") so anchor sits at
  # cluster 0 with zero extra scans
  one_tail = jp.bool_(False)
  if force_rev:
    r_in, x_in, d_in = r[::-1], -x[::-1], -d_vec[::-1]
    fr_in, u_in, w_in, wu_in = free[::-1], u[::-1], w[::-1], wu[::-1]
  elif allow_tail:
    cid = jp.concatenate(
        [jp.zeros(1, dtype=jp.int32), jp.cumsum(free.astype(jp.int32))]
    )
    has_wu = wu > zero
    c_min = jp.min(jp.where(has_wu, cid, m_bends + 1))
    c_max = jp.max(jp.where(has_wu, cid, -1))
    one_tail = (c_min == c_max) & (c_min > 0) & (c_min == cid[-1])
    r_in = jp.where(one_tail, r[::-1], r)
    x_in = jp.where(one_tail, -x[::-1], x)
    d_in = jp.where(one_tail, -d_vec[::-1], d_vec)
    fr_in = jp.where(one_tail, free[::-1], free)
    u_in = jp.where(one_tail, u[::-1], u)
    w_in = jp.where(one_tail, w[::-1], w)
    wu_in = jp.where(one_tail, wu[::-1], wu)
  else:
    r_in, x_in, d_in, fr_in, u_in, w_in, wu_in = (
        r, x, d_vec, free, u, w, wu
    )

  def _bwd(carry, xs):
    a_val, b_val, e_val = carry
    rk, xk, dk, fk, wuk, uk, uk1 = xs
    den = rk * uk1 * uk1 + a_val
    den_ok = fk & (den > zero) & jp.isfinite(den)
    inv_r = one / jp.where(den_ok, den, one)
    use_inv = den_ok & jp.isfinite(inv_r)
    inv = jp.where(use_inv, inv_r, zero)
    rk_s = jp.where(use_inv, rk, zero)
    a_s = jp.where(use_inv, a_val, zero)
    b_fin_k = jp.isfinite(b_val)
    b_s = jp.where(use_inv & b_fin_k, b_val, rhs_zero)
    e_s = jp.where(use_inv, e_val, zero)
    x_s = jp.where(use_inv, xk, rhs_zero)
    phi = jp.where(use_inv, (rk_s * uk1) * uk * inv, zero)
    psi = jp.where(use_inv, -uk * a_s * inv, zero)
    rho_r = jp.where(use_inv, -(x_s * uk1 + b_s) * inv, rhs_zero)
    rho_ok = jp.isfinite(rho_r)
    rho = jp.where(rho_ok, rho_r, rhs_zero)
    eps_r = jp.where(use_inv, -e_s * inv, zero)
    eps_ok = jp.isfinite(eps_r)
    eps = jp.where(eps_ok, eps_r, zero)
    step_ok = use_inv & jp.all(b_fin_k) & jp.all(rho_ok) & eps_ok
    a_next_r = jp.where(fk, -rk_s * uk * psi, a_val + rk * dk * dk)
    b_next_r = jp.where(fk, phi * b_s + x_s * psi, b_val + xk * dk)
    e_next_r = jp.where(fk, phi * e_s, e_val) - wuk
    a_ok = jp.isfinite(a_next_r)
    b_ok = jp.isfinite(b_next_r)
    e_ok = jp.isfinite(e_next_r)
    bad = (fk & ~step_ok) | ~a_ok | ~jp.all(b_ok) | ~e_ok
    return (
        jp.where(a_ok, a_next_r, zero),
        jp.where(b_ok, b_next_r, rhs_zero),
        jp.where(e_ok, e_next_r, zero),
    ), (phi, psi, rho, eps, inv, bad)

  (a_val, b_val, e_val), (phis, psis, rhos, epss, invs, bad_dens) = (
      jax.lax.scan(
          _bwd,
          (zero, rhs_zero, -wu_in[m_bends]),
          (r_in, x_in, d_in, fr_in, wu_in[:-1], u_in[:-1], u_in[1:]),
          reverse=True,
      )
  )

  def _fwd(carry, xs):
    a, b, e, sa, samax, sb, se = carry
    phi, psi, rho, eps, fk, wuk1, uk, uk1 = xs
    unit = (uk == 1.0) & (uk1 == 1.0) & (jp.abs(psi) <= 0.5)
    a_f = jp.where(unit, a + (psi * a + rho), phi * a + rho)
    b_f = jp.where(unit, b + psi * b, phi * b)
    e_f = jp.where(unit, e + (psi * e + eps), phi * e + eps)
    a_r = jp.where(fk, a_f, a)
    b_r = jp.where(fk, b_f, b)
    e_r = jp.where(fk, e_f, e)
    a_ok = jp.isfinite(a_r)
    b_ok = jp.isfinite(b_r)
    e_ok = jp.isfinite(e_r)
    a_next = jp.where(a_ok, a_r, rhs_zero)
    b_next = jp.where(b_ok, b_r, zero)
    e_next = jp.where(e_ok, e_r, zero)
    term_a = wuk1 * a_next
    sa_r = sa + term_a
    # samax is a cancellation heuristic only: keep +inf on overflow so the
    # nu-shift still fires when sa stays finite (matches C capstanFace)
    sam_r = samax + jax.lax.stop_gradient(jp.abs(term_a))
    sb_r = sb + wuk1 * b_next
    se_r = se + wuk1 * e_next
    sa_ok = jp.isfinite(sa_r)
    sb_ok = jp.isfinite(sb_r)
    se_ok = jp.isfinite(se_r)
    bad_f = ~(
        jp.all(a_ok)
        & b_ok
        & e_ok
        & jp.all(sa_ok)
        & sb_ok
        & se_ok
    )
    return (
        a_next,
        b_next,
        e_next,
        jp.where(sa_ok, sa_r, rhs_zero),
        sam_r,
        jp.where(sb_ok, sb_r, zero),
        jp.where(se_ok, se_r, zero),
    ), (a, b, e, a_next, b_next, e_next, bad_f)

  (_, _, _, sa, samax, sb, se), (
      a_pre, b_pre, e_pre, a_post, b_post, e_post, bad_fwd
  ) = jax.lax.scan(
      _fwd,
      (rhs_zero, one, zero, rhs_zero, rhs_zero, wu_in[0], zero),
      (phis, psis, rhos, epss, fr_in, wu_in[1:], u_in[:-1], u_in[1:]),
  )
  # root: [A E; sb se] [tau0; nu] = [-B; cs - sa]; direct when se == 0,
  # row-scaled 2x2 when se > 0 (avoids det under/overflow; double-where
  # gated so reverse-mode jax.grad never evaluates 0 * inf = NaN)
  r2 = cs - sa
  r2_fin = jp.all(jp.isfinite(r2))
  b_fin = jp.all(jp.isfinite(b_val))
  no_se = se == zero
  sb_nz = no_se & (sb > zero) & jp.isfinite(sb) & r2_fin
  e_nz = (
      no_se
      & (e_val != zero)
      & jp.isfinite(e_val)
      & jp.isfinite(a_val)
      & b_fin
      & r2_fin
  )
  r2_dir = jp.where(sb_nz, r2, rhs_zero)
  sb_inv = jp.where(sb_nz, one / jp.where(sb_nz, sb, one), zero)
  t0_dr = r2_dir * sb_inv
  t0_dok = sb_nz & jp.all(jp.isfinite(t0_dr))
  tau0_dir = jp.where(t0_dok, t0_dr, rhs_zero)
  a_dir = jp.where(e_nz, a_val, zero)
  b_dir = jp.where(e_nz, b_val, rhs_zero)
  nu_num = -b_dir - a_dir * tau0_dir
  nu_nok = e_nz & t0_dok & jp.all(jp.isfinite(nu_num))
  e_inv = jp.where(nu_nok, one / jp.where(nu_nok, e_val, one), zero)
  nu_dir = jp.where(nu_nok, nu_num, rhs_zero) * e_inv
  s0 = jp.maximum(a_val, -e_val)
  s1 = jp.maximum(sb, se)
  s0_ok = ~no_se & (s0 > zero) & jp.isfinite(s0)
  s1_ok = ~no_se & (s1 > zero) & jp.isfinite(s1)
  s0_safe = jax.lax.stop_gradient(jp.where(s0_ok, s0, one))
  s1_safe = jax.lax.stop_gradient(jp.where(s1_ok, s1, one))
  a0 = jp.where(s0_ok, a_val, zero) / s0_safe
  e0 = jp.where(s0_ok, e_val, zero) / s0_safe
  b0_r = jp.where(s0_ok & b_fin, -b_val, rhs_zero) / s0_safe
  b0_ok = jp.all(jp.isfinite(b0_r))
  b0 = jp.where(b0_ok, b0_r, rhs_zero)
  b1 = jp.where(s1_ok, sb, zero) / s1_safe
  e1 = jp.where(s1_ok, se, zero) / s1_safe
  r1_r = jp.where(s1_ok & r2_fin, r2, rhs_zero) / s1_safe
  r1_ok = jp.all(jp.isfinite(r1_r))
  r1 = jp.where(r1_ok, r1_r, rhs_zero)
  dets = a0 * e1 - e0 * b1
  det_min = 1e-18 if dtype == jp.float32 else 1e-150
  dets_ok = (
      s0_ok
      & s1_ok
      & b0_ok
      & r1_ok
      & (dets > det_min)
      & jp.isfinite(dets)
  )
  dets_inv = jp.where(dets_ok, one / jp.where(dets_ok, dets, one), zero)
  t0_n = b0 * e1 - e0 * r1
  nu_n = a0 * r1 - b1 * b0
  rs_nok = (
      dets_ok & jp.all(jp.isfinite(t0_n)) & jp.all(jp.isfinite(nu_n))
  )
  tau0_rs = jp.where(rs_nok, t0_n, rhs_zero) * dets_inv
  nu_rs = jp.where(rs_nok, nu_n, rhs_zero) * dets_inv

  tau0 = jp.where(no_se, tau0_dir, tau0_rs)
  nu = jp.where(no_se, nu_dir, nu_rs)
  root_ok = jp.all(jp.isfinite(tau0)) & jp.all(jp.isfinite(nu))
  tau0 = jp.where(root_ok, tau0, rhs_zero)
  nu = jp.where(root_ok, nu, rhs_zero)

  # shift nu = nu0 + dnu once when large sliding x causes cancellation in
  # cs - sa or rho + nu * eps (stop_gradient on nu0 leaves AD exact)
  shift_gate = (
      (~no_se)
      & rs_nok
      & root_ok
      & ~jp.any(bad_dens)
      & ~jp.any(bad_fwd)
      & (nu != zero)
      & (samax > 4.0 * (jp.abs(cs) + jp.abs(sb * tau0)))
  )

  def _do_shift(_):
    nu0 = jax.lax.stop_gradient(jp.where(shift_gate, nu, rhs_zero))
    x_g = jp.where(shift_gate[None, :] if is_2d else shift_gate, x_in, zero)

    def _nu_wu(wk, uk, wuk):
      return jp.where(scale_w, nu0 * wuk, (nu0 * wk) * uk)

    def _bwd2(carry, xs):
      b2_val = carry
      xk, dk, fk, wk, uk, uk1, wuk, phi, psi, inv = xs
      b2_fin_k = jp.isfinite(b2_val)
      b2_s = jp.where(b2_fin_k, b2_val, rhs_zero)
      rho2_r = jp.where(fk, -(xk * uk1 + b2_s) * inv, rhs_zero)
      rho2_ok = jp.isfinite(rho2_r)
      rho2_k = jp.where(rho2_ok, rho2_r, rhs_zero)
      b2_r = jp.where(
          fk, phi * b2_s + xk * psi, b2_s + xk * dk
      ) - _nu_wu(wk, uk, wuk)
      b2_fin_next = jp.isfinite(b2_r)
      b2_ok = b2_fin_k & rho2_ok & b2_fin_next
      return jp.where(b2_fin_next, b2_r, rhs_zero), (rho2_k, ~b2_ok)

    b2_0 = -_nu_wu(w_in[m_bends], u_in[m_bends], wu_in[m_bends])
    b2_0_ok = jp.isfinite(b2_0)
    b2_val, (rho2, bad2) = jax.lax.scan(
        _bwd2,
        jp.where(b2_0_ok, b2_0, rhs_zero),
        (
            x_g,
            d_in,
            fr_in,
            w_in[:-1],
            u_in[:-1],
            u_in[1:],
            wu_in[:-1],
            phis,
            psis,
            invs,
        ),
        reverse=True,
    )

    def _fwd2(carry, xs):
      a2, sa2, samax2 = carry
      phi, psi, r2k, fk, wuk1, uk, uk1 = xs
      unit = (uk == 1.0) & (uk1 == 1.0) & (jp.abs(psi) <= 0.5)
      a2_f = jp.where(unit, a2 + (psi * a2 + r2k), phi * a2 + r2k)
      a2_r = jp.where(fk, a2_f, a2)
      a2_ok = jp.isfinite(a2_r)
      a2_n = jp.where(a2_ok, a2_r, rhs_zero)
      term = wuk1 * a2_n
      sa2_r = sa2 + term
      sam2_r = samax2 + jax.lax.stop_gradient(jp.abs(term))
      sa2_ok = jp.isfinite(sa2_r)
      step_ok = a2_ok & sa2_ok
      return (
          a2_n,
          jp.where(sa2_ok, sa2_r, rhs_zero),
          sam2_r,
      ), (a2, a2_n, ~step_ok)

    (_, sa2, samax2), (a2_pre, a2_post, bad2_f) = jax.lax.scan(
        _fwd2,
        (rhs_zero, rhs_zero, rhs_zero),
        (phis, psis, rho2, fr_in, wu_in[1:], u_in[:-1], u_in[1:]),
    )
    b2_r = jp.where(shift_gate, -b2_val, rhs_zero) / s0_safe
    b2_ok = jp.isfinite(b2_r)
    b2_0s = jp.where(b2_ok, b2_r, rhs_zero)
    r2_2 = cs - sa2
    r1_2r = (
        jp.where(shift_gate & jp.isfinite(r2_2), r2_2, rhs_zero) / s1_safe
    )
    r1_2ok = jp.isfinite(r1_2r)
    r1_2 = jp.where(r1_2ok, r1_2r, rhs_zero)
    t2_n = b2_0s * e1 - e0 * r1_2
    dn2_n = a0 * r1_2 - b1 * b2_0s
    s2_nok = (
        shift_gate & b2_ok & r1_2ok & jp.isfinite(t2_n) & jp.isfinite(dn2_n)
    )
    t2_r = jp.where(s2_nok, t2_n, rhs_zero) * dets_inv
    dn2_r = jp.where(s2_nok, dn2_n, rhs_zero) * dets_inv
    nu2_r = nu0 + dn2_r
    use2 = (
        s2_nok
        & b2_0_ok
        & ~jp.any(bad2, axis=0)
        & ~jp.any(bad2_f, axis=0)
        & (samax2 < samax)
        & jp.isfinite(t2_r)
        & jp.isfinite(dn2_r)
        & jp.isfinite(nu2_r)
    )
    m_use2 = use2[None, :] if is_2d else use2
    return (
        jp.where(use2, jp.where(use2, t2_r, rhs_zero), tau0),
        jp.where(use2, jp.where(use2, dn2_r, rhs_zero), nu),
        jp.where(use2, jp.where(use2, nu2_r, rhs_zero), nu),
        jp.where(m_use2, rho2, rhos),
        jp.where(m_use2, a2_pre, a_pre),
        jp.where(m_use2, a2_post, a_post),
    )

  if use_while_gate:
    # 1-iter while_loop skips _do_shift under nested vmaps when all lanes have
    # shift_gate == False (lax.cond lowers to select under vmap)
    def _shift_step(_):
      return (jp.bool_(False),) + _do_shift(None)

    _, tau0, dnu, nu, rhos, a_pre, a_post = jax.lax.while_loop(
        lambda s: s[0],
        _shift_step,
        (jp.any(shift_gate), tau0, nu, nu, rhos, a_pre, a_post),
    )
  else:
    tau0, dnu, nu, rhos, a_pre, a_post = jax.lax.cond(
        jp.any(shift_gate),
        _do_shift,
        lambda _: (tau0, nu, nu, rhos, a_pre, a_post),
        None,
    )

  _bc = (lambda v: v[:, None]) if is_2d else (lambda v: v)
  tp_r = a_pre + _bc(b_pre) * tau0 + _bc(e_pre) * dnu
  tq_r = a_post + _bc(b_post) * tau0 + _bc(e_post) * dnu
  rn_r = rhos + (_bc(epss) * dnu if is_2d else dnu * epss)
  rec_ok = (
      jp.all(jp.isfinite(tp_r))
      & jp.all(jp.isfinite(tq_r))
      & jp.all(jp.isfinite(rn_r))
  )
  tau_pre = jp.where(jp.isfinite(tp_r), tp_r, rhs_zero)
  tau_post = jp.where(jp.isfinite(tq_r), tq_r, rhs_zero)
  rn = jp.where(jp.isfinite(rn_r), rn_r, rhs_zero)
  f_in = jp.where(
      _bc(fr_in), _bc(psis) * tau_pre + _bc(u_in[1:]) * rn, _bc(d_in) * tau_pre
  )
  t_in = jp.concatenate(
      [
          (tau0 * u_in[0])[None, :] if is_2d else (tau0 * u_in[0])[None],
          tau_post * _bc(u_in[1:]),
      ],
      axis=0,
  )
  w_ok = (~scale_w & jp.isfinite(wumax)) | lw_ok
  solve_ok = jp.where(no_se, nu_nok, rs_nok) & root_ok & rec_ok
  t_fin = jp.isfinite(t_in)
  f_fin = jp.isfinite(f_in)
  ok = (
      w_ok
      & ~jp.any(bad_dens)
      & ~jp.any(bad_fwd)
      & solve_ok
      & jp.all(t_fin)
      & jp.all(f_fin)
  )
  t_in = jp.where(ok, jp.where(t_fin, t_in, zero), zero)
  f_in = jp.where(ok, jp.where(f_fin, f_in, zero), zero)
  nu = jp.where(ok, nu, rhs_zero)
  if force_rev:
    return t_in[::-1], -f_in[::-1], nu, wu, scale_w, ok
  if allow_tail:
    t = jp.where(one_tail, t_in[::-1], t_in)
    f = jp.where(one_tail, -f_in[::-1], f_in)
    return t, f, nu, wu, scale_w, ok
  return t_in, f_in, nu, wu, scale_w, ok


def _capstan_multipliers(
    sig: jax.Array,
    dn: jax.Array,
    w: jax.Array,
    wu: jax.Array,
    scale_w: jax.Array,
    r: jax.Array,
    x: jax.Array,
    f: jax.Array,
    t: jax.Array,
    nu: jax.Array,
    basis_w: Tuple[jax.Array, ...],
    use_fwd_in: Optional[Any] = None,
    base: Optional[jax.Array] = None,
) -> Tuple[jax.Array, jax.Array, jax.Array, Optional[Any]]:
  """Two-sided scaled dual sweep returning (mu, mag, s, use_fwd)."""
  m_bends = x.shape[0]
  dtype = x.dtype
  zero = jp.zeros((), dtype=dtype)
  base_val = zero if base is None else jax.lax.stop_gradient(base)

  def _mul_nz(a, b):
    nz = a != zero
    return jp.where(nz, a * jp.where(nz, b, zero), zero)

  tol_d = 1e-5 if dtype == jp.float32 else 1e-11
  # eps = 2*u bounds fl(T_{k+1} - T_k) cancellation error (1x, matching C)
  free_scale = jp.asarray(jp.finfo(dtype).eps, dtype=dtype) / jp.asarray(
      tol_d, dtype=dtype
  )
  free = sig == _CAP_FREE
  eq = sig == _CAP_EQ
  y = r * f + x
  rfa_lk = jp.abs(r * f)
  tmax = jp.maximum(jp.abs(t[:-1]), jp.abs(t[1:]))
  rfa = jp.where(
      free,
      jp.maximum(rfa_lk, _mul_nz(tmax, free_scale * r)),
      rfa_lk,
  )
  ya = rfa + jp.abs(x)

  if len(basis_w) == 2:
    u = basis_w[0]
    d_vec = jp.where(
        sig == _CAP_UP, -dn * u[1:], jp.where(sig == _CAP_LO, dn * u[:-1], zero)
    )
    nu_s = jp.where(w > zero, nu, zero)
    # unscaled: multiply (nu * w) before u so subnormal w*u does not lose bits
    nu_w = jp.where(scale_w, _mul_nz(wu, nu), _mul_nz(u, nu_s * w))
    nua_w = jp.abs(nu_w)
    q0 = nu_w[m_bends]
    qa0 = nua_w[m_bends]

    def _bwd_u(carry, xs):
      q, qa, sb = carry
      fk, dk, nuwk, nuwak, yk, yak, uk, uk1 = xs
      mu_k = q - _mul_nz(uk1, yk)
      mag_k = qa + _mul_nz(uk1, yak)
      s_k = sb
      q_next = jp.where(
          fk,
          _mul_nz(uk, yk) + nuwk,
          q - _mul_nz(dk, yk) + nuwk,
      )
      qa_next = jp.where(
          fk,
          _mul_nz(uk, yak) + nuwak,
          qa + _mul_nz(uk + uk1, yak) + nuwak,
      )
      sb_next = jp.where(fk, uk, jp.maximum(sb, uk))
      return (q_next, qa_next, sb_next), (mu_k, mag_k, s_k)

    _, (mu_bwd, mag_bwd, s_bwd) = jax.lax.scan(
        _bwd_u,
        (q0, qa0, u[m_bends]),
        (free, d_vec, nu_w[:-1], nua_w[:-1], y, ya, u[:-1], u[1:]),
        reverse=True,
    )

    def _fwd_u(carry, xs):
      p, pa, sf, yp, ypa = carry
      fk, nuwk, nuwak, yk, yak, uk = xs
      p_lk = p + _mul_nz(uk, yp - yk) - nuwk
      pa_lk = pa + _mul_nz(uk, ypa + yak) + nuwak
      sf_lk = jp.maximum(sf, uk)
      p_next = jp.where(fk, zero, p_lk)
      pa_next = jp.where(fk, zero, pa_lk)
      sf_next = jp.where(fk, zero, sf_lk)
      return (p_next, pa_next, sf_next, yk, yak), (p_lk, pa_lk, sf_lk)

    _, (p_fwd, pa_fwd, s_fwd) = jax.lax.scan(
        _fwd_u,
        (zero, zero, zero, zero, zero),
        (free, nu_w[:-1], nua_w[:-1], y, ya, u[:-1]),
    )

    use_fwd = (s_fwd > zero) & (
        (s_bwd == zero)
        | (
            pa_fwd + _mul_nz(s_fwd, base_val)
            < mag_bwd + _mul_nz(s_bwd, base_val)
        )
    )
    mu = jp.where(free | eq, zero, jp.where(use_fwd, p_fwd, mu_bwd))
    mag = jp.where(free | eq, zero, jp.where(use_fwd, pa_fwd, mag_bwd))
    s = jp.where(use_fwd, s_fwd, s_bwd)
    return mu, mag, s, None

  has_w = w > zero
  if use_fwd_in is None:
    _, _, lu, pre_max, suf_max, cmax, has_w_pre, has_w_suf = basis_w
    bref = jp.where(scale_w & has_w_suf, cmax, suf_max)
    ub1 = jp.exp(lu[1:] - bref[1:])
    sc_b = jp.exp(jp.minimum(zero, bref[1:] - bref[:-1]))
    ub_k = jp.exp(lu[:-1] - bref[:-1])
    ub_k1 = ub1 * sc_b
    dk_n = jp.where(
        sig == _CAP_UP, -dn * ub_k1, jp.where(sig == _CAP_LO, dn * ub_k, zero)
    )
    fref = jp.where(scale_w & has_w_pre, cmax, pre_max)
    fref_prev = jp.concatenate(
        [zero[None], jp.where(free[:-1], zero, fref[:-2])]
    )
    uf_k = jp.exp(lu[:-1] - fref[:-1])
    sc_f = jp.exp(jp.minimum(zero, fref_prev - fref[:-1]))
    w_fwd = jp.exp(fref[:-1] - cmax[:-1])
    w_bwd = jp.exp(bref[1:] - cmax[1:])
    sf_c = jp.exp(pre_max[:-1] - cmax[:-1])
    sb_c = jp.exp(suf_max[1:] - cmax[1:])
    sf_loc = jp.exp(pre_max[:-1] - fref[:-1])
    sb_loc = jp.exp(suf_max[1:] - bref[1:])
    use_fwd_cached = None
  else:
    ub1, sc_b, ub_k, ub_k1, dk_n, uf_k, sc_f, use_fwd_cached = use_fwd_in
    w_fwd = w_bwd = sf_c = sb_c = sf_loc = sb_loc = zero
  nu_m_s = jp.where(has_w[m_bends], nu, zero)
  nu_b_m = jp.where(
      scale_w, _mul_nz(wu[m_bends], nu_m_s), _mul_nz(w[m_bends], nu_m_s)
  )
  nu_s_b = jp.where(has_w[:-1], nu, zero)
  nu_b = jp.where(
      scale_w, _mul_nz(wu[:-1], nu_s_b), _mul_nz(ub_k, nu_s_b * w[:-1])
  )
  nua_b = jp.abs(nu_b)

  # backward sweep: normalized by bref[k+1] (no overflow or underflow)
  def _bwd(carry, xs):
    q, qa = carry
    fk, dkn, nubk, nuabk, yk, yak, uk1, sc, ukn, uk1n = xs
    mu_k = q - _mul_nz(uk1, yk)
    mag_k = qa + _mul_nz(uk1, yak)
    q_next = jp.where(
        fk,
        _mul_nz(ukn, yk) + nubk,
        _mul_nz(sc, q) - _mul_nz(dkn, yk) + nubk,
    )
    qa_next = jp.where(
        fk,
        _mul_nz(ukn, yak) + nuabk,
        _mul_nz(sc, qa) + _mul_nz(ukn + uk1n, yak) + nuabk,
    )
    return (q_next, qa_next), (mu_k, mag_k)

  _, (mu_bwd, mag_bwd) = jax.lax.scan(
      _bwd,
      (nu_b_m, jp.abs(nu_b_m)),
      (free, dk_n, nu_b, nua_b, y, ya, ub1, sc_b, ub_k, ub_k1),
      reverse=True,
  )

  # forward sweep: normalized by fref[k] (reset at free bends)
  nu_f = jp.where(
      scale_w, _mul_nz(wu[:-1], nu_s_b), _mul_nz(uf_k, nu_s_b * w[:-1])
  )
  nua_f = jp.abs(nu_f)

  def _fwd(carry, xs):
    p, pa, yp, ypa = carry
    fk, nufk, nuafk, yk, yak, uk, sc = xs
    p_lk = _mul_nz(sc, p) + _mul_nz(uk, yp - yk) - nufk
    pa_lk = _mul_nz(sc, pa) + _mul_nz(uk, ypa + yak) + nuafk
    p_next = jp.where(fk, zero, p_lk)
    pa_next = jp.where(fk, zero, pa_lk)
    return (p_next, pa_next, yk, yak), (p_lk, pa_lk)

  _, (p_fwd, pa_fwd) = jax.lax.scan(
      _fwd,
      (zero, zero, zero, zero),
      (free, nu_f, nua_f, y, ya, uf_k, sc_f),
  )

  if use_fwd_cached is None:
    pa_sc = jp.where(
        w_fwd > zero,
        _mul_nz(w_fwd, pa_fwd) + _mul_nz(sf_c, base_val),
        jp.where(jp.isfinite(pa_fwd), zero, jp.inf),
    )
    mb_sc = jp.where(
        w_bwd > zero,
        _mul_nz(w_bwd, mag_bwd) + _mul_nz(sb_c, base_val),
        jp.where(jp.isfinite(mag_bwd), zero, jp.inf),
    )
    use_fwd = (sf_loc > zero) & ((sb_loc == zero) | (pa_sc < mb_sc))
    s = jp.where(use_fwd, sf_loc, sb_loc)
    cache = (ub1, sc_b, ub_k, ub_k1, dk_n, uf_k, sc_f, use_fwd)
  else:
    use_fwd = use_fwd_cached
    s = jp.ones(m_bends, dtype=dtype)
    cache = None
  mu = jp.where(free | eq, zero, jp.where(use_fwd, p_fwd, mu_bwd))
  mag = jp.where(free | eq, zero, jp.where(use_fwd, pa_fwd, mag_bwd))
  return mu, mag, s, cache


def _capstan_valley(
    sig: jax.Array,
    w: jax.Array,
    wu: jax.Array,
    u: jax.Array,
    scale_w: jax.Array,
    y: jax.Array,
    ya: jax.Array,
    nu: jax.Array,
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array, jax.Array]:
  """Uncancelled valley residual y_lo - y_up - nu*sum(w_floor) for LO-EQ*-UP."""
  zero = jp.zeros((), dtype=y.dtype)
  one = jp.ones((), dtype=y.dtype)
  anu = jp.abs(nu)

  def _step(carry, xs):
    in_lo, idx_lo, y_lo, ya_lo, w_acc, wu_acc, u_fl = carry
    k, sk, wk1, wuk1, uk1, yk, yak = xs
    hit = in_lo & (sk == _CAP_UP)
    has_wf = w_acc > zero
    sc_v = scale_w & has_wf
    sv = jp.where(sc_v, u_fl, one)
    nu_wf = jp.where(has_wf, nu, zero)
    nua_wf = jp.where(has_wf, anu, zero)
    nu_term = jp.where(sc_v, nu_wf * wu_acc, nu_wf * w_acc)
    nua_term = jp.where(sc_v, nua_wf * wu_acc, nua_wf * w_acc)
    sv_nz = hit & (sv != zero)
    v = jp.where(
        hit,
        jp.where(sv_nz, sv * jp.where(sv_nz, y_lo - yk, zero), zero) - nu_term,
        zero,
    )
    va = jp.where(
        hit,
        jp.where(sv_nz, sv * jp.where(sv_nz, ya_lo + yak, zero), zero)
        + nua_term,
        zero,
    )
    is_lo = sk == _CAP_LO
    is_eq = sk == _CAP_EQ
    next_in = is_lo | (in_lo & is_eq)
    next_idx = jp.where(is_lo, k, idx_lo)
    next_y = jp.where(is_lo, yk, y_lo)
    next_ya = jp.where(is_lo, yak, ya_lo)
    next_w = jp.where(is_lo, wk1, jp.where(in_lo & is_eq, w_acc + wk1, zero))
    next_wu = jp.where(
        is_lo, wuk1, jp.where(in_lo & is_eq, wu_acc + wuk1, zero)
    )
    next_u = jp.where(is_lo, uk1, jp.where(in_lo & is_eq, u_fl, one))
    return (
        next_in,
        next_idx,
        next_y,
        next_ya,
        next_w,
        next_wu,
        next_u,
    ), (hit, idx_lo, v, va, sv)

  ks = jp.arange(sig.shape[0], dtype=jp.int32)
  _, (hit, idx_lo, v, va, sv) = jax.lax.scan(
      _step,
      (jp.bool_(False), jp.int32(0), zero, zero, zero, zero, one),
      (ks, sig, w[1:], wu[1:], u[1:], y, ya),
  )
  return hit, idx_lo, v, va, sv


def _capstan_slacks(
    t: jax.Array,
    f: jax.Array,
    dn: jax.Array,
    em: jax.Array,
    hi_b: jax.Array,
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array]:
  """Upper/lower slacks and local tolerance scales for free bends."""
  hp = jp.where(hi_b, t[:-1] - em * t[1:], -dn * t[:-1] - em * f)
  hm = jp.where(hi_b, t[1:] - em * t[:-1], f - dn * t[:-1])
  sp = jp.where(
      hi_b,
      jp.abs(t[:-1]) + em * jp.abs(t[1:]),
      (-dn) * jp.abs(t[:-1]) + em * jp.abs(f),
  )
  sm = jp.where(
      hi_b,
      jp.abs(t[1:]) + em * jp.abs(t[:-1]),
      jp.abs(f) + (-dn) * jp.abs(t[:-1]),
  )
  return hp, hm, sp, sm


def _capstan_find_active_set(
    beta: jax.Array,
    dn: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x: jax.Array,
    sig_guess: jax.Array,
    allow_tail: bool = True,
    force_rev: bool = False,
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array]:
  """Active-set search returning (sig, t_last, f_last, settled)."""
  m_bends = x.shape[0]
  dtype = x.dtype
  tol_p = 1e-5 if dtype == jp.float32 else 1e-12
  tol_d = 1e-5 if dtype == jp.float32 else 1e-11
  em = 1.0 / (1.0 + up)
  eq = ~(beta > 0.0)
  live0 = (c > 0.0) & jp.any(~eq)
  sig_cold = jp.where(eq, _CAP_EQ, _CAP_FREE).astype(jp.int8)
  xmax = jp.max(jp.where(eq, 0.0, jp.abs(x)))

  # seed warm-start guess if primal-feasible; body verifies optimality in 1 iter
  sg = jp.where(eq | (sig_guess == _CAP_EQ), sig_cold, sig_guess).astype(
      jp.int8
  )
  bw_g = _capstan_basis_log(sg, beta, w)
  t_g, f_g, _, _, _, ok_g = _capstan_face_solve(
      sg, dn, beta, w, c, r, x, bw_g[0], bw_g[1], allow_tail, force_rev, True
  )
  scale_g = jp.maximum(jp.max(jp.abs(t_g)), c)
  hi_b = beta > 0.5
  hp_g, hm_g, sp_g, sm_g = _capstan_slacks(t_g, f_g, dn, em, hi_b)
  fr_g = sg == _CAP_FREE
  primal_ok = (
      ok_g
      & (jp.min(t_g) >= -tol_p * scale_g)
      & ~jp.any(fr_g & ((hp_g < -tol_p * sp_g) | (hm_g < -tol_p * sm_g)))
  )
  no_vsig = jp.full(m_bends, -1, dtype=jp.int8)
  sig_init = jp.where(live0 & primal_ok, sg, sig_cold)
  t_init = jp.where(
      live0 & primal_ok, t_g, jp.full(m_bends + 1, c, dtype=dtype)
  )
  f_init = jp.where(live0 & primal_ok, f_g, jp.zeros(m_bends, dtype=dtype))
  maxit = 8 * m_bends + 20

  def cond(state):
    _, _, _, live, _, _, _, it = state
    return live & (it < maxit)

  def body(state):
    sig, t_c, f_c, live, failed, last_vsig, dbl_vsig, it = state
    bw_t = _capstan_basis_log(sig, beta, w)
    t_t, f_t, nu_t, wu_t, sw_t, ok_t = _capstan_face_solve(
        sig, dn, beta, w, c, r, x, bw_t[0], bw_t[1], allow_tail, force_rev,
        True,
    )
    scale = jp.maximum(
        jp.maximum(jp.max(jp.abs(t_c)), jp.max(jp.abs(t_t))), c
    )
    neg_t = jp.min(t_t) < -tol_p * scale
    fr = sig == _CAP_FREE
    # upper/lower slacks: direct T-em*T at large beta, f-based at small beta
    hp_t, hm_t, sp_t, sm_t = _capstan_slacks(t_t, f_t, dn, em, hi_b)
    # switch to strict slack thresholds if linked amplification makes T < 0
    thr_p = jp.where(neg_t, 0.0, -tol_p * sp_t)
    thr_m = jp.where(neg_t, 0.0, -tol_p * sm_t)
    hp_c, hm_c, _, _ = _capstan_slacks(t_c, f_c, dn, em, hi_b)
    hp_c = jp.maximum(0.0, hp_c)
    hm_c = jp.maximum(0.0, hm_c)
    viol_p = fr & (hp_t < thr_p)
    viol_m = fr & (hm_t < thr_m)
    ap = jp.where(viol_p, hp_c / jp.where(viol_p, hp_c - hp_t, 1.0), jp.inf)
    am = jp.where(viol_m, hm_c / jp.where(viol_m, hm_c - hm_t, 1.0), jp.inf)
    allv = jp.stack([ap, am], axis=1).reshape(2 * m_bends)
    j = jp.argmin(allv)
    amin = allv[j]
    blk = jp.isfinite(amin)
    a_step = jp.where(blk, jp.minimum(amin, 1.0), 0.0)

    # blocked step: add tightest bend
    t_blk = (1.0 - a_step) * t_c + a_step * t_t
    f_blk = (1.0 - a_step) * f_c + a_step * f_t
    sig_blk = sig.at[j // 2].set(
        jp.where(j % 2 == 0, _CAP_UP, _CAP_LO).astype(jp.int8)
    )

    # face minimizer: drop most negative multiplier, or finish
    rfa_t = jp.abs(r * f_t)
    rfmax = jp.max(jp.where(eq, 0.0, rfa_t))
    base = xmax + rfmax + mujoco.mjMINVAL
    mu, mag, ms, _ = _capstan_multipliers(
        sig, dn, w, wu_t, sw_t, r, x, f_t, t_t, nu_t, bw_t, base=base
    )
    bterm = jp.where(ms > 0.0, ms * jp.where(ms > 0.0, base, 0.0), 0.0)
    lam = jp.where(
        sig == _CAP_UP, mu, jp.where(sig == _CAP_LO, -mu, 0.0)
    ) + tol_d * (mag + bterm)
    jm = jp.argmin(lam)
    done = lam[jm] >= 0.0
    sig_drop = sig.at[jm].set(jp.int8(_CAP_FREE))
    last_vsig_next = last_vsig
    dbl_vsig_next = dbl_vsig
    v_stop = jp.bool_(False)
    if m_bends > 1:
      hit_v, lo_v, v_t, va_t, sv_t = _capstan_valley(
          sig, w, wu_t, bw_t[0], sw_t,
          r * f_t + x, rfa_t + jp.abs(x), nu_t,
      )
      bv_t = jp.where(sv_t > 0.0, sv_t * jp.where(sv_t > 0.0, base, 0.0), 0.0)
      vt = jp.where(hit_v, v_t + tol_d * (va_t + bv_t), 0.0)
      jv = jp.argmin(vt)
      v_bad = done & (vt[jv] < 0.0)
      jlo = lo_v[jv]
      dlo = -mu[jlo] < 0.0
      dup = mu[jv] < 0.0
      v_one = (dlo != dup) & ~jp.all(sig == last_vsig)
      v_dbl = ~v_one & ~jp.all(sig == dbl_vsig)
      v_act = v_bad & (v_one | v_dbl)
      v_stop = v_bad & ~(v_one | v_dbl)
      sig_v1 = sig.at[jp.where(dlo, jlo, jv)].set(jp.int8(_CAP_FREE))
      sig_v2 = sig.at[jv].set(jp.int8(_CAP_FREE)).at[jlo].set(
          jp.int8(_CAP_FREE)
      )
      sig_drop = jp.where(v_act, jp.where(v_one, sig_v1, sig_v2), sig_drop)
      v_fire = ok_t & ~blk & v_bad
      last_vsig_next = jp.where(v_fire & v_one, sig, last_vsig)
      dbl_vsig_next = jp.where(v_fire & v_dbl, sig, dbl_vsig)
      done = done & ~v_act
    sig_nb = jp.where(done, sig, sig_drop)

    sig_next = jp.where(ok_t, jp.where(blk, sig_blk, sig_nb), sig)
    t_next = jp.where(ok_t, jp.where(blk, t_blk, t_t), t_c)
    f_next = jp.where(ok_t, jp.where(blk, f_blk, f_t), f_c)
    live_next = ok_t & jp.where(blk, live, live & ~done)
    failed_next = failed | ~ok_t | (~blk & v_stop)
    return (
        sig_next,
        t_next,
        f_next,
        live_next,
        failed_next,
        last_vsig_next,
        dbl_vsig_next,
        it + 1,
    )

  sig_opt, t_last, f_last, live_end, failed_end, _, _, _ = jax.lax.while_loop(
      cond,
      body,
      (
          sig_init,
          t_init,
          f_init,
          live0,
          jp.bool_(False),
          no_vsig,
          no_vsig,
          jp.int32(0),
      ),
  )
  return sig_opt, t_last, f_last, (~live_end) & (~failed_end)


def _capstan_project_checked(
    beta: jax.Array,
    dn: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x: jax.Array,
    sig_guess: jax.Array,
    allow_tail: bool = True,
    force_rev: bool = False,
    use_while_gate: bool = False,
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array]:
  """Capstan projection returning (f, cost, sig, ok); mirrors C fallback."""
  # stop_gradient keeps while_loop out of reverse-mode autodiff; the final
  # face solve gives exact derivatives wrt (beta, w, c, r, x)
  sig, t_fb, f_fb, ok_as = _capstan_find_active_set(
      jax.lax.stop_gradient(beta),
      jax.lax.stop_gradient(dn),
      jax.lax.stop_gradient(up),
      jax.lax.stop_gradient(w),
      jax.lax.stop_gradient(c),
      jax.lax.stop_gradient(r),
      jax.lax.stop_gradient(x),
      sig_guess,
      allow_tail,
      force_rev,
  )
  live = (c > 0.0) & jp.any(beta > 0.0)
  sig_cold = jp.where(~(beta > 0.0), _CAP_EQ, _CAP_FREE).astype(jp.int8)
  # gate re-solve inputs on settled faces so reverse-mode AD avoids 0 * inf
  re_ok = live & ok_as
  sig_re = jp.where(re_ok, sig, jp.zeros_like(sig))
  dn_re = jp.where(re_ok, dn, jp.zeros_like(dn))
  beta_re = jp.where(re_ok, beta, jp.zeros_like(beta))
  w_re = jp.where(re_ok, w, jp.ones_like(w))
  c_re = jp.where(re_ok, c, jp.zeros_like(c))
  r_re = jp.where(re_ok, r, jp.ones_like(r))
  x_re = jp.where(re_ok, x, jp.zeros_like(x))
  _, f_sol, _, _, _, ok_face = _capstan_face_solve(
      sig_re, dn_re, beta_re, w_re, c_re, r_re, x_re,
      allow_tail=allow_tail, force_rev=force_rev,
      use_while_gate=use_while_gate,
  )
  ok_p = ok_as & ok_face
  f_safe = jp.where(live & ok_p, f_sol, 0.0)
  c_sol = -jp.dot(x, f_safe) - 0.5 * jp.dot(r * f_safe, f_safe)
  sol_use = live & ok_p & jp.isfinite(c_sol)
  fb_fin = jp.all(jp.isfinite(f_fb)) & jp.all(jp.isfinite(t_fb))
  f_fb_safe = jp.where(fb_fin, f_fb, 0.0)
  c_fb = -jp.dot(x, f_fb_safe) - 0.5 * jp.dot(r * f_fb_safe, f_fb_safe)
  fb_use = live & fb_fin & jp.isfinite(c_fb) & (c_fb >= 0.0)
  f = jp.where(sol_use, f_safe, jp.where(fb_use, f_fb_safe, 0.0))
  cost = jp.where(
      sol_use,
      jp.maximum(0.0, jp.where(sol_use, c_sol, 0.0)),
      jp.where(fb_use, jp.where(fb_use, c_fb, 0.0), 0.0),
  )
  sig_out = jp.where(sol_use, sig, sig_cold)
  return f, cost, sig_out, sol_use


def _capstan_hessian_one(
    sig: jax.Array,
    dn: jax.Array,
    beta: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    allow_tail: bool = True,
    force_rev: bool = False,
    use_while_gate: bool = False,
) -> jax.Array:
  """Generalized Hessian H = -df*/dx (M, M) on optimal face sig."""
  m_bends = r.shape[0]
  zero = jp.zeros((), dtype=r.dtype)
  live = c > 0.0
  sig_s = jp.where(live, sig, jp.zeros_like(sig))
  dn_s = jp.where(live, dn, jp.zeros_like(dn))
  beta_s = jp.where(live, beta, jp.zeros_like(beta))
  w_s = jp.where(live, w, jp.ones_like(w))
  r_s = jp.where(live, r, jp.ones_like(r))
  u, log_u = _capstan_basis_log(sig_s, beta_s)[:2]
  _, df, _, _, _, ok_h = jax.vmap(
      lambda e: _capstan_face_solve(
          sig_s, dn_s, beta_s, w_s, zero, r_s, e, u, log_u, allow_tail,
          force_rev, use_while_gate,
      )
  )(jp.eye(m_bends, dtype=r.dtype))
  h = -df.T
  h = 0.5 * (h + h.T)
  # zero the whole dense block if any column solve fails: unfactored H feeds
  # J^T H J directly, where zeroing a single column could be indefinite unlike
  # C's pivoted Cholesky factor
  h_ok = live & jp.all(ok_h) & jp.all(jp.isfinite(h))
  return jp.where(h_ok, jp.where(jp.isfinite(h), h, 0.0), 0.0)


def _capstan_solve_1(
    beta: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x: jax.Array,
) -> Tuple[jax.Array, jax.Array, jax.Array]:
  """Closed-form solution for M=1 capstan tendons: returns (f, cost, h)."""
  pos = (c > 0.0) & (beta[:, 0] > 0.0)
  w0, w1 = w[:, 0], w[:, 1]
  u1 = up[:, 0]
  f_hi = jp.where(pos, (u1 / (1.0 + u1 * w1)) * c, 0.0)
  f_lo = jp.where(pos, (-u1 / (1.0 + u1 * w0)) * c, 0.0)
  f_unc = -x[:, 0] / r[:, 0]
  f = jp.clip(f_unc, f_lo, f_hi)
  cost = jp.where(
      pos, jp.maximum(0.0, -x[:, 0] * f - 0.5 * r[:, 0] * f * f), 0.0
  )
  free = pos & (f_unc > f_lo) & (f_unc < f_hi)
  h = jp.where(free, 1.0 / r[:, 0], 0.0)[:, None, None]
  return f[:, None], cost, h


def _capstan_ls_1(
    beta: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x0: jax.Array,
    dx: jax.Array,
    f0: jax.Array,
    alpha: jax.Array,
) -> Tuple[jax.Array, jax.Array, jax.Array]:
  """Exact line-search increment (ds, sp, spp) for M=1 capstan tendons."""
  pos = (c > 0.0) & (beta[:, 0] > 0.0)
  w0, w1 = w[:, 0], w[:, 1]
  u1 = up[:, 0]
  f_hi = jp.where(pos, (u1 / (1.0 + u1 * w1)) * c, 0.0)
  f_lo = jp.where(pos, (-u1 / (1.0 + u1 * w0)) * c, 0.0)
  dx0 = dx[:, 0]
  x_a = x0[:, 0] + alpha * dx0
  f_unc = -x_a / r[:, 0]
  f_a = jp.clip(f_unc, f_lo, f_hi)
  df = f_a - f0[:, 0]
  f_dx = dx0 * f_a
  ds_fin = (
      -alpha * f_dx
      - (x0[:, 0] + r[:, 0] * f0[:, 0]) * df
      - 0.5 * r[:, 0] * df * df
  )
  ds = jp.where(pos, ds_fin, 0.0)
  sp = jp.where(pos, -f_dx, 0.0)
  free = pos & (f_unc > f_lo) & (f_unc < f_hi)
  spp = jp.where(free, dx0 * dx0 / r[:, 0], 0.0)
  return jp.sum(ds), jp.sum(sp), jp.sum(spp)


def _capstan_line_table_one(
    beta: jax.Array,
    dn: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x0: jax.Array,
    dx: jax.Array,
    sig0: jax.Array,
    allow_tail: bool = True,
    force_rev: bool = False,
    f0_ref: Optional[jax.Array] = None,
    ok0: Optional[jax.Array] = None,
    use_while_gate: bool = False,
) -> Tuple[jax.Array, jax.Array, jax.Array, jax.Array, jax.Array, jax.Array]:
  """Builds exact piecewise-quadratic table of s(a)-s(0) for a >= 0."""
  m_bends = x0.shape[0]
  dtype = x0.dtype
  tol_p = 1e-5 if dtype == jp.float32 else 1e-12
  tol_d = 1e-5 if dtype == jp.float32 else 1e-11
  zero = jp.zeros((), dtype=dtype)
  em = 1.0 / (1.0 + up)
  live0 = (c > 0.0) & jp.any(beta > 0.0)
  ok_start = jp.bool_(True) if ok0 is None else ok0
  start_bad = live0 & ~ok_start
  sig = jp.where(~(beta > 0.0), _CAP_EQ, sig0).astype(jp.int8)
  c2 = jp.stack([c, zero])

  def _piece(carry, _):
    a, ds, alive, failed, sig = carry
    sig_s = jp.where(alive, sig, jp.zeros_like(sig))
    dn_s = jp.where(alive, dn, jp.zeros_like(dn))
    beta_s = jp.where(alive, beta, jp.zeros_like(beta))
    w_s = jp.where(alive, w, jp.ones_like(w))
    c2_s = jp.where(alive, c2, jp.zeros_like(c2))
    r_s = jp.where(alive, r, jp.ones_like(r))
    dx_s = jp.where(alive, dx, jp.zeros_like(dx))
    xa_raw = jp.where(
        alive & (a != zero),
        x0 + jp.where(alive, a, zero) * dx_s,
        x0,
    )
    xa_s = jp.where(alive & jp.isfinite(xa_raw), xa_raw, jp.zeros_like(x0))
    bw = _capstan_basis_log(sig_s, beta_s, w_s)
    t2, f2, nu2, wu, sw, ok_f = _capstan_face_solve(
        sig_s, dn_s, beta_s, w_s, c2_s, r_s, jp.stack([xa_s, dx_s], axis=1),
        bw[0], bw[1], allow_tail, force_rev, use_while_gate,
    )
    ok_f = alive & ok_f & jp.all(jp.isfinite(xa_raw))
    t, dt = t2[:, 0], t2[:, 1]
    f, df = f2[:, 0], f2[:, 1]
    nu, d_nu = nu2[0], nu2[1]
    eq_s = ~(beta_s > 0.0)
    base_a = (
        jp.max(jp.where(eq_s, zero, jp.abs(xa_s)))
        + jp.max(jp.where(eq_s, zero, jp.abs(r_s * f)))
        + mujoco.mjMINVAL
    )
    mu, _, _, use_fwd = _capstan_multipliers(
        sig_s, dn_s, w_s, wu, sw, r_s, xa_s, f, t, nu, bw, base=base_a
    )
    dmu, dmag, _, _ = _capstan_multipliers(
        sig_s, dn_s, w_s, wu, sw, r_s, dx_s, df, dt, d_nu, bw, use_fwd
    )
    q1_raw = -jp.dot(dx_s, f)
    q2_raw = -jp.dot(dx_s, df)
    q1_fin = jp.isfinite(q1_raw)
    q2_fin = jp.isfinite(q2_raw)
    piece_ok = ok_f & q1_fin & q2_fin
    q1 = jp.where(live0 & piece_ok, jp.where(q1_fin, q1_raw, zero), zero)
    q2 = jp.where(
        live0 & piece_ok,
        jp.maximum(zero, jp.where(q2_fin, q2_raw, zero)),
        zero,
    )

    fr = sig_s == _CAP_FREE
    lk = (sig_s == _CAP_UP) | (sig_s == _CAP_LO)
    hi_b = beta_s > 0.5
    hp, hm, _, _ = _capstan_slacks(t, f, dn_s, em, hi_b)
    dhp, dhm, shp, shm = _capstan_slacks(dt, df, dn_s, em, hi_b)
    lam = jp.where(sig_s == _CAP_LO, -mu, mu)
    dlam = jp.where(sig_s == _CAP_LO, -dmu, dmu)
    c_tp = fr & jp.isfinite(hp) & jp.isfinite(dhp) & (dhp < -tol_p * shp)
    c_tm = fr & jp.isfinite(hm) & jp.isfinite(dhm) & (dhm < -tol_p * shm)
    c_td = lk & jp.isfinite(lam) & jp.isfinite(dlam) & (dlam < -tol_d * dmag)
    tiny = jp.finfo(x0.dtype).tiny

    def _cap_ratio(cond, num, den):
      num_pos = jp.maximum(zero, jp.where(cond, num, zero))
      ok_div = cond & (num_pos > zero) & (den >= tiny) & (num_pos < 1e10 * den)
      return jp.where(
          ok_div,
          num_pos / jp.where(ok_div, den, 1.0),
          jp.where(cond, jp.where(num_pos > zero, 1e10, zero), jp.inf),
      )

    tp = _cap_ratio(c_tp, hp, -dhp)
    tm = _cap_ratio(c_tm, hm, -dhm)
    td = _cap_ratio(c_td, lam, -dlam)
    y_a = r_s * f + xa_s
    dy_a = r_s * df + dx_s
    dya_a = jp.abs(r_s * df) + jp.abs(dx_s)
    hit_v, lo_v, vk, _, _ = _capstan_valley(
        sig_s, w_s, wu, bw[0], sw, y_a, jp.abs(r_s * f) + jp.abs(xa_s), nu
    )
    _, _, dvk, dvak, _ = _capstan_valley(
        sig_s, w_s, wu, bw[0], sw, dy_a, dya_a, d_nu
    )
    c_tv = (
        hit_v
        & ~c_td[lo_v]
        & ~c_td
        & jp.isfinite(vk)
        & jp.isfinite(dvk)
        & (dvk < -tol_d * dvak)
    )
    tv = _cap_ratio(c_tv, vk, -dvk)
    allt = jp.concatenate([tp, tm, td, tv])
    j = jp.argmin(allt)
    raw_step = allt[j]
    has_step = jp.isfinite(raw_step)
    tstep = jp.where(has_step, raw_step, 0.0)
    anew = a + tstep
    hit_cap = alive & piece_ok & has_step & (anew >= 1e10)
    step_go = alive & piece_ok & has_step & (anew < 1e10)
    st_c = jp.where(step_go, tstep, zero)
    ds_cand = ds + st_c * (q1 + 0.5 * st_c * q2)
    step_ok = piece_ok & (~step_go | jp.isfinite(ds_cand))
    failed_next = failed | (alive & ~step_ok) | hit_cap
    fin = step_go & step_ok
    a_out = jp.where(
        hit_cap,
        anew,
        jp.where(failed_next, a, jp.where(fin, anew, jp.inf)),
    )
    ds_next = jp.where(fin, ds_cand, ds)
    a_next = jp.where(fin | hit_cap, anew, a)
    jj = j % m_bends
    kind = j // m_bends
    new_code = jp.where(
        kind == 0, _CAP_UP, jp.where(kind == 1, _CAP_LO, _CAP_FREE)
    ).astype(jp.int8)
    sig_1 = sig.at[jj].set(new_code)
    sig_cand = jp.where(
        kind == 3, sig_1.at[lo_v[jj]].set(jp.int8(_CAP_FREE)), sig_1
    )
    sig_next = jp.where(fin, sig_cand, sig)
    return (
        a_next,
        ds_next,
        fin,
        failed_next,
        sig_next,
    ), (a_out, ds, q1, q2, sig, f, step_ok)

  _, (a_outs, ds_arr, q1_arr, q2_arr, sig_arr, f_arr, ok_arr) = jax.lax.scan(
      _piece,
      (zero, zero, live0 & ok_start, start_bad, sig),
      None,
      length=_CAP_LS_PIECES,
  )
  f0_base = jp.zeros_like(x0) if f0_ref is None else f0_ref
  tab_ok0 = ok_start & ok_arr[0]
  f0 = jp.where(live0, jp.where(tab_ok0, f_arr[0], f0_base), 0.0)
  q1_ref = -jp.dot(dx, f0_base)
  q1_arr = q1_arr.at[0].set(
      jp.where(live0, jp.where(tab_ok0, q1_arr[0], q1_ref), zero)
  )
  q2_arr = q2_arr.at[0].set(jp.where(live0 & tab_ok0, q2_arr[0], 0.0))
  a_arr = jp.concatenate([zero[None], a_outs])
  return a_arr, ds_arr, q1_arr, q2_arr, sig_arr, f0


def _capstan_line_eval_one(
    tab: Tuple[
        jax.Array, jax.Array, jax.Array, jax.Array, jax.Array, jax.Array
    ],
    beta: jax.Array,
    dn: jax.Array,
    up: jax.Array,
    w: jax.Array,
    c: jax.Array,
    r: jax.Array,
    x0: jax.Array,
    dx: jax.Array,
    alpha: jax.Array,
    use_while_gate: bool = False,
    allow_tail: bool = True,
    force_rev: bool = False,
) -> Tuple[jax.Array, jax.Array, jax.Array]:
  """Evaluates exact (s(alpha)-s(0), s', s'') from table with exact fallback."""
  a_arr, ds_arr, q1_arr, q2_arr, sig_arr, f0 = tab
  zero = jp.zeros((), dtype=x0.dtype)
  alpha_d = jp.asarray(alpha, dtype=x0.dtype)
  k = jp.minimum(jp.sum(a_arr[1:] <= alpha_d), _CAP_LS_PIECES - 1)
  ok = (alpha_d >= zero) & (alpha_d < a_arr[k + 1])
  a_s = jp.where(ok, alpha_d, zero)
  a_k = jp.where(ok, a_arr[k], zero)
  d_a = jp.where(ok, a_s - a_k, zero)
  ds_tab = jp.where(
      ok, ds_arr[k] + d_a * (q1_arr[k] + 0.5 * d_a * q2_arr[k]), zero
  )
  sp_tab = jp.where(ok, q1_arr[k] + d_a * q2_arr[k], zero)
  spp_tab = jp.where(ok, q2_arr[k], zero)

  def _fallback(c_val):
    live = (c_val > 0.0) & jp.any(beta > 0.0)
    sig_g = jp.where(alpha_d < 0.0, sig_arr[0], sig_arr[_CAP_LS_PIECES - 1])
    x_in = jp.where(live & (beta > 0.0), x0 + alpha_d * dx, zero)
    f_a, _, sig_a, ok_a = _capstan_project_checked(
        beta, dn, up, w, c_val, r, x_in, sig_g,
        allow_tail, force_rev, use_while_gate,
    )
    d = f_a - f0
    dot_df = jp.dot(dx, f_a)
    ds_raw = (
        -alpha_d * dot_df
        - jp.dot(x0 + r * f0, d)
        - 0.5 * jp.dot(r * d, d)
    )
    ds_fb = jp.where(live, ds_raw, zero)
    sp_fb = jp.where(live, -dot_df, zero)
    # gate df_a inputs on live settled face so reverse-mode AD avoids 0 * inf
    df_go = live & ok_a
    _, df_a, _, _, _, ok_df = _capstan_face_solve(
        jp.where(df_go, sig_a, jp.zeros_like(sig_a)),
        jp.where(df_go, dn, jp.zeros_like(dn)),
        jp.where(df_go, beta, jp.zeros_like(beta)),
        jp.where(df_go, w, jp.ones_like(w)),
        jp.zeros((), dtype=x0.dtype),
        jp.where(df_go, r, jp.ones_like(r)),
        jp.where(df_go, dx, jp.zeros_like(dx)),
        allow_tail=allow_tail,
        force_rev=force_rev,
        use_while_gate=use_while_gate,
    )
    spp_fb = jp.where(df_go & ok_df, jp.maximum(0.0, -jp.dot(dx, df_a)), 0.0)
    return ds_fb, sp_fb, spp_fb

  if use_while_gate:
    # 1-iter while_loop skips fallback under vmap whenever all lanes hit table;
    # zeroing c_fb on hit lanes avoids active-set iterations on mixed batches
    def _fb_step(state):
      need, ds_c, sp_c, spp_c = state
      c_fb = jp.where(need, c, jp.zeros_like(c))
      ds_fb, sp_fb, spp_fb = _fallback(c_fb)
      return (
          jp.bool_(False),
          jp.where(need, ds_fb, ds_c),
          jp.where(need, sp_fb, sp_c),
          jp.where(need, spp_fb, spp_c),
      )

    _, ds, sp, spp = jax.lax.while_loop(
        lambda s: s[0], _fb_step, (~ok, ds_tab, sp_tab, spp_tab)
    )
    return ds, sp, spp

  # reverse-mode AD path (iterations == 1): zero c_fb skips active-set loop
  c_fb = jp.where(ok, jp.zeros_like(c), c)
  return jax.lax.cond(
      ok, lambda _: (ds_tab, sp_tab, spp_tab), lambda _: _fallback(c_fb), None
  )


class Context(PyTreeNode):
  """Data updated during each solver iteration.

  Attributes:
    qacc: acceleration (from Data)                    (nv,)
    qfrc_constraint: constraint force (from Data)     (nv,)
    Jaref: Jac*qacc - aref                            (nefc,)
    efc_force: constraint force in constraint space   (nefc,)
    Ma: M*qacc                                        (nv,)
    grad: gradient of master cost                     (nv,)
    Mgrad: M / grad                                   (nv,)
    search: linesearch vector                         (nv,)
    gauss: gauss Cost
    cost: constraint + Gauss cost
    prev_cost: cost from previous iter
    solver_niter: number of solver iterations
    active: active (quadratic) constraints            (nefc,)
    fri: friction of regularized cone                 (num(con.dim > 1), 6)
    dm: regularized constraint mass                   (num(con.dim > 1))
    u: friction cone (normal and tangents)            (num(con.dim > 1), 6)
    h: cone hessian                                   (num(con.dim > 1), 6, 6)
  """

  qacc: jax.Array
  qfrc_constraint: jax.Array
  Jaref: jax.Array  # pylint: disable=invalid-name
  efc_force: jax.Array
  Ma: jax.Array  # pylint: disable=invalid-name
  grad: jax.Array
  Mgrad: jax.Array  # pylint: disable=invalid-name
  search: jax.Array
  gauss: jax.Array
  cost: jax.Array
  prev_cost: jax.Array
  solver_niter: jax.Array
  active: jax.Array
  fri: jax.Array
  dm: jax.Array
  u: jax.Array
  h: jax.Array
  cap_cost: jax.Array
  cap_sig: Tuple[jax.Array, ...]
  cap_ok: Tuple[jax.Array, ...]

  @classmethod
  def create(
      cls,
      m: Model,
      d: Data,
      grad: bool = True,
      use_while_gate: bool = False,
      shift_efficiency: bool = True,
  ) -> 'Context':
    if not isinstance(d._impl, DataJAX) or not isinstance(
        m.opt._impl, OptionJAX
    ):
      raise ValueError(
          'Constraint context requires JAX backend implementation.'
      )

    jaref = d._impl.efc_J @ d.qacc - d._impl.efc_aref
    jar_orig = jaref
    eff_shift = (
        constraint.efficiency_shift(m, d)
        if shift_efficiency and m.flg_efficiency
        else None
    )
    eff_r = None
    if eff_shift is not None:
      ne = d._impl.ne
      fri_end = ne + eff_shift.shape[0]
      eff_r, eff_shift = _efficiency_r_and_shift(
          d._impl.efc_D[ne:fri_end], eff_shift
      )
      jaref = jaref.at[ne:fri_end].add(-eff_r * eff_shift)
    # TODO(robotics-team): determine nv at which sparse mul is faster
    ma = support.mul_m(m, d, d.qacc)
    nv_0 = jp.zeros(m.nv)
    fri = 0.0
    if m.opt.cone == ConeType.ELLIPTIC:
      friction = d._impl.contact.friction[d._impl.contact.dim > 1]
      dim = d._impl.contact.dim[d._impl.contact.dim > 1]
      mu = friction[:, 0] / jp.sqrt(m.opt.impratio)
      fri = jp.concatenate((mu[:, None], friction), axis=1)
      for condim in (3, 4, 6):
        fri = fri.at[dim == condim, condim:].set(0)

    cap_sig = ()
    cap_ok = ()
    if _has_capstan(m, d):
      groups_gt1 = [
          (m_bends, cap_idx)
          for m_bends, _, cap_idx in _capstan_groups(m, d)
          if m_bends > 1
      ]
      cap_sig = tuple(
          jp.full((cap_idx.shape[0], m_bends), _CAP_FREE, dtype=jp.int8)
          for m_bends, cap_idx in groups_gt1
      )
      cap_ok = tuple(
          jp.ones((cap_idx.shape[0],), dtype=jp.bool_)
          for _, cap_idx in groups_gt1
      )

    ctx = Context(
        qacc=d.qacc,
        qfrc_constraint=d.qfrc_constraint,
        Jaref=jaref,
        efc_force=d._impl.efc_force,
        Ma=ma,
        grad=nv_0,
        Mgrad=nv_0,
        search=nv_0,
        gauss=0.0,
        cost=jp.inf,
        prev_cost=0.0,
        solver_niter=0,
        active=0.0,
        fri=fri,
        dm=0.0,
        u=0.0,
        h=0.0,
        cap_cost=0.0,
        cap_sig=cap_sig,
        cap_ok=cap_ok,
    )
    ctx = _update_constraint(m, d, ctx, use_while_gate)
    # map translated-box friction force and cost back so s_asym(0) = 0
    if eff_shift is not None and eff_r is not None:
      ne = d._impl.ne
      fri_end = ne + eff_shift.shape[0]
      efc_force = ctx.efc_force.at[ne:fri_end].add(-eff_shift)
      qfrc_constraint = d._impl.efc_J.T @ efc_force
      cost = ctx.cost + jp.sum(
          eff_shift * (jar_orig[ne:fri_end] - 0.5 * eff_r * eff_shift)
      )
      ctx = ctx.replace(
          Jaref=jar_orig,
          efc_force=efc_force,
          qfrc_constraint=qfrc_constraint,
          cost=cost,
      )
    if grad:
      ctx = _update_gradient(m, d, ctx, use_while_gate)
      ctx = ctx.replace(search=-ctx.Mgrad)  # start with preconditioned gradient

    return ctx


class _LSPoint(PyTreeNode):
  """Line search evaluation point.

  Attributes:
    alpha: step size that reduces f(x + alpha * p) given search direction p
    cost: line search cost
    deriv_0: first derivative of quadratic
    deriv_1: second derivative of quadratic
  """

  alpha: jax.Array
  cost: jax.Array
  deriv_0: jax.Array
  deriv_1: jax.Array

  @classmethod
  def create(
      cls,
      m: Model,
      d: Data,
      ctx: Context,
      alpha: jax.Array,
      jv: jax.Array,
      quad: jax.Array,
      quad_gauss: jax.Array,
      u_perp_sq: jax.Array,
      v0: jax.Array,
      u_par: jax.Array,
      v_norm: jax.Array,
      cap_ls: Optional[Tuple[Any, ...]] = None,
      cap_zero: bool = False,
  ) -> '_LSPoint':
    """Creates a linesearch point with first and second derivatives."""
    # roughly corresponds to CGEval in mujoco/src/engine/engine_solver.c
    if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
      raise ValueError('LSPoint requires JAX backend implementation.')

    cost, deriv_0, deriv_1 = 0.0, 0.0, 0.0
    shifted = cap_ls is not None
    quad_total = (
        quad_gauss.at[0].set(0.0) if shifted else quad_gauss
    )
    x = ctx.Jaref + alpha * jv
    active = (x < 0).at[: d._impl.ne + d._impl.nf].set(True)
    has_cap = _has_capstan(m, d)
    cap_adr, cap_end = 0, 0
    if has_cap:
      cap_adr = constraint.capstan_efc_adr(m, d)
      cap_end = cap_adr + m._impl.ncap
      active = active.at[cap_adr:cap_end].set(False)
    active0 = active
    q0_c0 = quad[:, 0]
    if shifted:
      active0 = (ctx.Jaref < 0).at[: d._impl.ne + d._impl.nf].set(True)
      if has_cap:
        active0 = active0.at[cap_adr:cap_end].set(False)

    dof_fl, ten_fl = m._impl.dof_hasfrictionloss, m._impl.tendon_hasfrictionloss
    if (dof_fl.any() or ten_fl.any()) and not (
        m.opt.disableflags & DisableBit.FRICTIONLOSS
    ):
      f = d._impl.efc_frictionloss
      if has_cap:
        f = f.at[cap_adr:cap_end].set(0.0)
      if m.flg_efficiency:
        # pre-instantiated zero-bound rows are inactive, not equality rows
        fri_end = cap_adr if has_cap else d._impl.ne + d._impl.nf
        fri_pos = f[d._impl.ne : fri_end] > 0
        active = active.at[d._impl.ne : fri_end].set(fri_pos)
        if shifted:
          active0 = active0.at[d._impl.ne : fri_end].set(fri_pos)
      r = 1.0 / (d._impl.efc_D + (d._impl.efc_D == 0.0) * mujoco.mjMINVAL)
      rf, z = r * f, jp.zeros_like(f)
      linear_neg = (x <= -rf)[:, None]
      linear_pos = (x >= rf)[:, None]
      qf = linear_neg * jp.array([f * (-0.5 * rf - ctx.Jaref), -f * jv, z]).T
      qf += linear_pos * jp.array([f * (-0.5 * rf + ctx.Jaref), f * jv, z]).T
      quad = jp.where((linear_neg | linear_pos) & (f[:, None] > 0), qf, quad)
      if shifted:
        ln0 = ctx.Jaref <= -rf
        lp0 = ctx.Jaref >= rf
        qf0 = ln0 * (f * (-0.5 * rf - ctx.Jaref)) + lp0 * (
            f * (-0.5 * rf + ctx.Jaref)
        )
        q0_c0 = jp.where((ln0 | lp0) & (f > 0), qf0, q0_c0)

    if m.opt.cone == ConeType.ELLIPTIC:
      mu, u0 = ctx.fri[:, 0], ctx.u[:, 0]
      n = u0 + alpha * v0
      w_par = u_par + alpha * v_norm
      tsqr = jp.square(w_par) + u_perp_sq
      # tangential force, gradient-safe at 0
      t = jp.where(tsqr > 0, jp.sqrt(jp.where(tsqr > 0, tsqr, 1.0)), 0.0)

      bottom_zone = ((tsqr <= 0) & (n < 0)) | ((tsqr > 0) & ((mu * n + t) <= 0))
      middle_zone = (tsqr > 0) & (n < (mu * t)) & ((mu * n + t) > 0)

      # quadratic cost for equality, friction, limits, frictionless contacts
      dim1 = d._impl.contact.efc_address[d._impl.contact.dim == 1]
      nefl = d._impl.ne + d._impl.nf + d._impl.nl
      active = active.at[nefl:].set(False).at[dim1].set(active[dim1])
      quad_efld = jax.vmap(jp.multiply)(quad, active)
      if shifted:
        active0 = active0.at[nefl:].set(False).at[dim1].set(active0[dim1])
        dc0_efld = jp.where(active, quad[:, 0], 0.0) - jp.where(
            active0, q0_c0, 0.0
        )
        quad_total += jp.array([
            jp.sum(dc0_efld),
            jp.sum(quad_efld[:, 1]),
            jp.sum(quad_efld[:, 2]),
        ])
      else:
        quad_total += jp.sum(quad_efld, axis=0)
      # elliptic bottom zone: quadratic cost
      efc_elliptic = d._impl.contact.efc_address[d._impl.contact.dim > 1]
      quad_c = jax.vmap(jp.multiply)(quad[efc_elliptic], bottom_zone)
      t0, middle_zone0 = t, middle_zone
      if shifted:
        tsqr0 = jp.square(u_par) + u_perp_sq
        t0 = jp.where(tsqr0 > 0, jp.sqrt(jp.where(tsqr0 > 0, tsqr0, 1.0)), 0.0)
        bottom_zone0 = ((tsqr0 <= 0) & (u0 < 0)) | (
            (tsqr0 > 0) & ((mu * u0 + t0) <= 0)
        )
        middle_zone0 = (tsqr0 > 0) & (u0 < (mu * t0)) & ((mu * u0 + t0) > 0)
        dc0_c = jp.where(bottom_zone, quad[efc_elliptic, 0], 0.0) - jp.where(
            bottom_zone0, quad[efc_elliptic, 0], 0.0
        )
        quad_total += jp.array([
            jp.sum(dc0_c),
            jp.sum(quad_c[:, 1]),
            jp.sum(quad_c[:, 2]),
        ])
      else:
        quad_total += jp.sum(quad_c, axis=0)
      # elliptic middle zone
      t += (t == 0) * mujoco.mjMINVAL
      tsqr += (tsqr == 0) * mujoco.mjMINVAL
      n1 = v0
      t1 = w_par * v_norm / t
      # squared norm of (unit tangent) ^ v, folded with 1/T into (N/T - mu)
      det = (u_perp_sq / tsqr) * jp.square(v_norm)
      dm = ctx.dm * middle_zone
      nmt = n - mu * t
      if shifted:
        nmt0 = u0 - mu * t0
        dm0 = ctx.dm * middle_zone0
        cost = 0.5 * jp.sum(
            jp.where(
                middle_zone & middle_zone0,
                ctx.dm * (nmt - nmt0) * (nmt + nmt0),
                dm * jp.square(nmt) - dm0 * jp.square(nmt0),
            )
        )
      else:
        cost = 0.5 * jp.sum(dm * jp.square(nmt))
      deriv_0 = jp.sum(dm * nmt * (n1 - mu * t1))
      deriv_1 = jp.sum(
          dm * (jp.square(n1 - mu * t1) + (n / t - mu) * (-mu * det))
      )
    elif m.opt.cone == ConeType.PYRAMIDAL:
      if shifted:
        dc0 = jp.where(active, quad[:, 0], 0.0) - jp.where(active0, q0_c0, 0.0)
        quad_total += jp.array([
            jp.sum(dc0),
            jp.sum(quad[:, 1] * active),
            jp.sum(quad[:, 2] * active),
        ])
      else:
        quad = jax.vmap(jp.multiply)(quad, active)  # only active
        quad_total += jp.sum(quad, axis=0)
    else:
      raise NotImplementedError(f'unsupported cone type: {m.opt.cone}')

    alpha_sq = alpha * alpha
    cost += alpha_sq * quad_total[2] + alpha * quad_total[1] + quad_total[0]
    deriv_0 += 2 * alpha * quad_total[2] + quad_total[1]
    deriv_1 += 2 * quad_total[2] + (quad_total[2] == 0) * mujoco.mjMINVAL

    if cap_ls:
      for entry in cap_ls:
        m_bends = entry[0]
        if m_bends == 1:
          _, beta, up, w, c, r_cap, x0_c, dx_c, f0_c = entry
          ds_c, sp_c, spp_c = _capstan_ls_1(
              beta, up, w, c, r_cap, x0_c, dx_c, f0_c, alpha
          )
        elif cap_zero:
          tab = entry[1]
          ds_c = jp.zeros((), dtype=alpha.dtype)
          sp_c = jp.sum(tab[2][:, 0])
          spp_c = jp.sum(tab[3][:, 0])
        else:
          _, tab, beta, dn, up, w, c, r_cap, x0_c, dx_c, ref_flags = entry
          allow_tail, all_last = ref_flags
          use_wg = m.opt.iterations != 1
          ds_b, sp_b, spp_b = jax.vmap(
              lambda t_, b_, d_, u_, w_, c_, r_, x_, dx_, a_: (
                  _capstan_line_eval_one(
                      t_, b_, d_, u_, w_, c_, r_, x_, dx_, a_, use_wg,
                      allow_tail, all_last,
                  )
              ),
              in_axes=(0, 0, 0, 0, 0, 0, 0, 0, 0, None),
          )(tab, beta, dn, up, w, c, r_cap, x0_c, dx_c, alpha)
          ds_c, sp_c, spp_c = jp.sum(ds_b), jp.sum(sp_b), jp.sum(spp_b)
        cost += ds_c
        deriv_0 += sp_c
        deriv_1 += spp_c

    return _LSPoint(alpha=alpha, cost=cost, deriv_0=deriv_0, deriv_1=deriv_1)


class _LSContext(PyTreeNode):
  """Data updated during each line search iteration.

  Attributes:
    lo: low point bounding the line search interval
    hi: high point bounding the line search interval
    swap: True if low or hi was swapped in the line search iteration
    ls_iter: number of linesearch iterations
  """

  lo: _LSPoint
  hi: _LSPoint
  swap: jax.Array
  ls_iter: jax.Array


def _while_loop_scan(cond_fun, body_fun, init_val, max_iter):
  """Scan-based implementation (jit ok, reverse-mode autodiff ok)."""

  def _iter(val):
    next_val = body_fun(val)
    next_cond = cond_fun(next_val)
    return next_val, next_cond

  def _fun(tup, it):
    val, cond = tup
    # When cond is met, we start doing no-ops.
    return jax.lax.cond(cond, _iter, lambda x: (x, False), val), it

  init = (init_val, cond_fun(init_val))
  return jax.lax.scan(_fun, init, None, length=max_iter)[0][0]


def _update_constraint(
    m: Model, d: Data, ctx: Context, use_while_gate: bool = False
) -> Context:
  """Updates constraint force and resulting cost given last solver iteration.

  Corresponds to CGupdateConstraint in mujoco/src/engine/engine_solver.c

  Args:
    m: model defining constraints
    d: data which contains latest qacc and smooth terms
    ctx: current solver context
    use_while_gate: use 1-iter while_loop to skip nu-shift under vmap

  Returns:
    context with new constraint force and costs
  """
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('_update_constraint requires JAX backend implementation.')

  # ne constraints are always active, nf are conditionally active, others are
  # non-negative constraints.
  active = (ctx.Jaref < 0).at[: d._impl.ne + d._impl.nf].set(True)
  has_cap = _has_capstan(m, d)
  cap_adr, cap_end = 0, 0
  if has_cap:
    cap_adr = constraint.capstan_efc_adr(m, d)
    cap_end = cap_adr + m._impl.ncap
    active = active.at[cap_adr:cap_end].set(False)

  floss_force, floss_cost = jp.zeros(d._impl.nefc), 0.0
  dof_fl, ten_fl = m._impl.dof_hasfrictionloss, m._impl.tendon_hasfrictionloss
  if (dof_fl.any() or ten_fl.any()) and not (
      m.opt.disableflags & DisableBit.FRICTIONLOSS
  ):
    f = d._impl.efc_frictionloss
    if has_cap:
      f = f.at[cap_adr:cap_end].set(0.0)
    if m.flg_efficiency:
      # pre-instantiated zero-bound rows are inactive, not equality rows
      fri_end = cap_adr if has_cap else d._impl.ne + d._impl.nf
      active = active.at[d._impl.ne : fri_end].set(f[d._impl.ne : fri_end] > 0)
    r = 1.0 / (d._impl.efc_D + (d._impl.efc_D == 0.0) * mujoco.mjMINVAL)
    linear_neg = (ctx.Jaref <= -r * f) * (f > 0)
    linear_pos = (ctx.Jaref >= r * f) * (f > 0)
    active = active & ~linear_neg & ~linear_pos
    floss_force = linear_neg * f + linear_pos * -f
    floss_cost = linear_neg * (-0.5 * r * f * f - f * ctx.Jaref)
    floss_cost += linear_pos * (-0.5 * r * f * f + f * ctx.Jaref)
    floss_cost = floss_cost.sum()

  if m.opt.cone == ConeType.PYRAMIDAL:
    efc_force = d._impl.efc_D * -ctx.Jaref * active + floss_force
    cost = 0.5 * jp.sum(d._impl.efc_D * ctx.Jaref * ctx.Jaref * active)
    dm, u, h = 0.0, 0.0, 0.0
  elif m.opt.cone == ConeType.ELLIPTIC:
    friction = d._impl.contact.friction[d._impl.contact.dim > 1]
    efc_address = d._impl.contact.efc_address[d._impl.contact.dim > 1]
    dim = d._impl.contact.dim[d._impl.contact.dim > 1]
    # to prevent out of range append zeros to ctx.Jaref
    slice_fn = jax.vmap(
        lambda x: jax.lax.dynamic_slice(
            jp.concatenate((ctx.Jaref, jp.zeros((3)))), (x,), (6,)
        )
    )
    u = slice_fn(efc_address) * ctx.fri
    mu, n = ctx.fri[:, 0], u[:, 0]
    # exact tangent norm, gradient-safe at 0 (math.norm flushes |x| <= 1e-8)
    tsqr = jp.sum(jp.square(u[:, 1:]), axis=1)
    t = jp.where(tsqr > 0, jp.sqrt(jp.where(tsqr > 0, tsqr, 1.0)), 0.0)

    # bottom zone: quadratic
    bottom_zone = ((t <= 0) & (n < 0)) | ((t > 0) & ((mu * n + t) <= 0))
    adr_i, adr_j = [], []
    for i, (condim, addr) in enumerate(zip(dim, efc_address)):
      adr_i.extend(range(addr, addr + condim))
      adr_j.extend([i] * condim)
    active = active.at[jp.array(adr_i)].set(bottom_zone[jp.array(adr_j)])
    efc_force = d._impl.efc_D * -ctx.Jaref * active + floss_force
    cost = 0.5 * jp.sum(d._impl.efc_D * ctx.Jaref * ctx.Jaref * active)

    # middle zone: cone
    middle_zone = (t > 0) & (n < (mu * t)) & ((mu * n + t) > 0)
    dm = d._impl.efc_D[efc_address] / jp.maximum(
        mu * mu * (1 + mu * mu), mujoco.mjMINVAL
    )
    nmt = n - mu * t
    cost += 0.5 * jp.sum(dm * nmt * nmt * middle_zone)
    # tangent and friction for middle zone:
    force = -dm * nmt * mu * middle_zone
    force_fri = -force / (t + ~middle_zone * mujoco.mjMINVAL)
    force_fri = force_fri[:, None] * u[:, 1:] * friction
    efc_force = efc_force.at[efc_address].add(force)
    efc_adr, adr_i, adr_j = [], [], []
    for i, (condim, addr) in enumerate(zip(dim, efc_address)):
      efc_adr.extend(range(addr + 1, addr + condim))
      adr_i.extend([i] * (condim - 1))
      adr_j.extend(range(condim - 1))
    efc_adr, adr_i, adr_j = jp.array(efc_adr), jp.array(adr_i), jp.array(adr_j)
    efc_force = efc_force.at[efc_adr].add(force_fri[(adr_i, adr_j)])

    # cone hessian
    h = 0.0
    if m.opt.solver == SolverType.NEWTON:
      t_safe = jp.where(middle_zone, t, 1.0)
      # unit tangent: normalize before forming products so T^3 never appears
      uhat = u / t_safe[:, None]
      # h = (mu*N/T) * Uhat*Uhat'
      h = jax.vmap(lambda x, y: x * jp.outer(y, y.T))(mu * n / t_safe, uhat)
      # add to diagonal: (mu^2 - mu*N/T) * I
      h += jax.vmap(lambda x: x * jp.eye(6, 6))(mu * mu - mu * n / t_safe)
      # set first row: (1, -mu * Uhat)
      h_0 = jax.vmap(lambda mu, uhat: jp.append(1, -mu * uhat[1:]))(mu, uhat)
      h = h.at[:, 0].set(h_0).at[:, :, 0].set(h_0)
      # pre and post multiply by diag(mu, friction), scale by Dm
      h *= jax.vmap(lambda d, f: d * jp.outer(f, f.T))(dm, ctx.fri)
      # only cone constraints
      h = jp.where(middle_zone[:, None, None], h, 0.0)
  else:
    raise NotImplementedError(f'unsupported cone type: {m.opt.cone}')

  cap_cost = 0.0
  cap_sig_list: List[jax.Array] = []
  cap_ok_list: List[jax.Array] = []
  if has_cap:
    sig_idx = 0
    for m_bends, row_idx, cap_idx in _capstan_groups(m, d):
      beta, dn, up, w, c, r_cap = _capstan_block_inputs(m, d, row_idx, cap_idx)
      x_blk = ctx.Jaref[row_idx]
      if m_bends == 1:
        f_blk, cost_blk, _ = _capstan_solve_1(
            beta, up, w, c, r_cap, x_blk
        )
      else:
        sig_guess = ctx.cap_sig[sig_idx]
        sig_idx += 1
        tref_g = m._impl.tendon_tensionref[m._impl.cap_tendonid[cap_idx[:, 0]]]
        all_last = bool(np.all(tref_g == TendonRef.LAST))
        allow_tail = not all_last and bool(np.any(tref_g == TendonRef.LAST))
        f_blk, cost_blk, sig_opt, ok_blk = jax.vmap(
            lambda b_, d_, u_, w_, c_, r_, x_, s_: _capstan_project_checked(
                b_, d_, u_, w_, c_, r_, x_, s_, allow_tail, all_last,
                use_while_gate,
            )
        )(beta, dn, up, w, c, r_cap, x_blk, sig_guess)
        cap_sig_list.append(sig_opt)
        cap_ok_list.append(ok_blk)
      efc_force = efc_force.at[row_idx.reshape(-1)].set(f_blk.reshape(-1))
      cap_cost = cap_cost + jp.sum(cost_blk)

  qfrc_constraint = d._impl.efc_J.T @ efc_force
  gauss = 0.5 * jp.dot(ctx.Ma - d.qfrc_smooth, ctx.qacc - d.qacc_smooth)
  ctx = ctx.replace(
      qfrc_constraint=qfrc_constraint,
      gauss=gauss,
      cost=cost + gauss + floss_cost + cap_cost,
      prev_cost=ctx.cost,
      efc_force=efc_force,
      active=active,
      dm=dm,
      u=u,
      h=h,
      cap_cost=cap_cost,
      cap_sig=tuple(cap_sig_list),
      cap_ok=tuple(cap_ok_list),
  )

  return ctx


def _update_gradient(
    m: Model, d: Data, ctx: Context, use_while_gate: bool = False
) -> Context:
  """Updates grad and M / grad given latest solver iteration.

  Corresponds to CGupdateGradient in mujoco/src/engine/engine_solver.c

  Args:
    m: model defining constraints
    d: data which contains latest smooth terms
    ctx: current solver context

  Returns:
    context with new grad and M / grad
  Raises:
    NotImplementedError: for unsupported solver type
  """
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('_update_gradient requires JAX backend implementation.')

  grad = ctx.Ma - d.qfrc_smooth - ctx.qfrc_constraint

  if m.opt.solver == SolverType.CG:
    mgrad = smooth.solve_m(m, d, grad)
  elif m.opt.solver == SolverType.NEWTON:
    if m.opt.cone == ConeType.ELLIPTIC:
      cm = jp.diag(d._impl.efc_D * ctx.active)
      efc_address = d._impl.contact.efc_address[d._impl.contact.dim > 1]
      dim = d._impl.contact.dim[d._impl.contact.dim > 1]
      # set efc of cone H along diagonal
      for i, (condim, addr) in enumerate(zip(dim, efc_address)):
        h_cone = ctx.h[i, :condim, :condim]
        cm = cm.at[addr : addr + condim, addr : addr + condim].add(h_cone)
      h = d._impl.efc_J.T @ cm @ d._impl.efc_J
    else:
      h = (d._impl.efc_J.T * d._impl.efc_D * ctx.active) @ d._impl.efc_J
    if _has_capstan(m, d):
      sig_idx = 0
      for m_bends, row_idx, cap_idx in _capstan_groups(m, d):
        beta, dn, up, w, c, r_cap = _capstan_block_inputs(
            m, d, row_idx, cap_idx
        )
        if m_bends == 1:
          _, _, h_blk = _capstan_solve_1(
              beta, up, w, c, r_cap, ctx.Jaref[row_idx]
          )
        else:
          sig_opt = ctx.cap_sig[sig_idx]
          ok_blk = ctx.cap_ok[sig_idx]
          sig_idx += 1
          tref_g = m._impl.tendon_tensionref[
              m._impl.cap_tendonid[cap_idx[:, 0]]
          ]
          all_last = bool(np.all(tref_g == TendonRef.LAST))
          allow_tail = not all_last and bool(np.any(tref_g == TendonRef.LAST))
          h_blk = jax.vmap(
              lambda s_, d_, b_, w_, c_, r_: _capstan_hessian_one(
                  s_, d_, b_, w_, c_, r_, allow_tail, all_last, use_while_gate
              )
          )(sig_opt, dn, beta, w, c, r_cap)
          h_blk = jp.where(ok_blk[:, None, None], h_blk, 0.0)
        j_blk = d._impl.efc_J[row_idx]
        hj = jp.einsum('bmn,bnj->bmj', h_blk, j_blk)
        h = h + jp.einsum('bmi,bmj->ij', j_blk, hj)
    h = support.full_m(m, d) + h
    # Symmetrize to reduce the chance of numerical issues in cholesky.
    h_sym = (h + h.T) * 0.5
    h_ = jax.scipy.linalg.cho_factor(h_sym)
    mgrad = jax.scipy.linalg.cho_solve(h_, grad)
  else:
    raise NotImplementedError(f'unsupported solver type: {m.opt.solver}')

  ctx = ctx.replace(grad=grad, Mgrad=mgrad)

  return ctx


def _trace_m(m: Model, d: Data) -> jax.Array:
  if not isinstance(d._impl, DataJAX):
    raise ValueError('_trace_m requires JAX backend implementation.')
  if not m.nv:
    return jp.array(mujoco.mjMINVAL)
  trace = (
      d._impl.M[m.M_rowadr + m.M_rownnz - 1].sum()
      if support.is_sparse(m)
      else jp.trace(d._impl.M)
  )
  return jp.maximum(mujoco.mjMINVAL, trace)


def _rescale(m: Model, d: Data, value: jax.Array) -> jax.Array:
  return value / _trace_m(m, d)


def _linesearch(m: Model, d: Data, ctx: Context) -> Context:
  """Performs a zoom linesearch to find optimal search step size.

  Args:
    m: model defining search options and other needed terms
    d: data with inertia matrix and other needed terms
    ctx: current solver context

  Returns:
    updated context with new qacc, Ma, Jaref
  """
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError('_lineasearch requires JAX backend implementation.')

  smag = math.norm(ctx.search) * _trace_m(m, d)
  gtol = m.opt.tolerance * m.opt.ls_tolerance * smag

  # compute Mv, Jv
  mv = support.mul_m(m, d, ctx.search)
  jv = d._impl.efc_J @ ctx.search

  # prepare quadratics
  quad_gauss = jp.stack((
      ctx.gauss,
      jp.dot(ctx.search, ctx.Ma) - jp.dot(ctx.search, d.qfrc_smooth),
      0.5 * jp.dot(ctx.search, mv),
  ))
  quad = jp.stack((0.5 * ctx.Jaref * ctx.Jaref, jv * ctx.Jaref, 0.5 * jv * jv))
  quad = (quad * d._impl.efc_D).T
  u_perp_sq, v0, u_par, v_norm = 0.0, 0.0, 0.0, 0.0
  if m.opt.cone == ConeType.ELLIPTIC:
    mask = d._impl.contact.dim > 1
    # complete vector quadratic (for bottom zone)
    efc_con, efc_fri = [], []
    for condim, addr in zip(
        d._impl.contact.dim[mask], d._impl.contact.efc_address[mask]
    ):
      efc_con.extend([addr] * (condim - 1))
      efc_fri.extend(range(addr + 1, addr + condim))
    quad = quad.at[jp.array(efc_con)].add(quad[jp.array(efc_fri)])

    # rescale to make primal cone circular
    # to prevent out of range append zeros to jv
    jv_fn = jax.vmap(
        lambda x: jax.lax.dynamic_slice(
            jp.concatenate((jv, jp.zeros(3))), (x,), (6,)
        )
    )
    efc_elliptic = d._impl.contact.efc_address[mask]
    v = jv_fn(efc_elliptic) * ctx.fri
    u_tan, v_tan = ctx.u[:, 1:], v[:, 1:]
    uu = jp.sum(u_tan * u_tan, axis=1)
    v0 = v[:, 0]
    uv = jp.sum(u_tan * v_tan, axis=1)
    vv = jp.sum(v_tan * v_tan, axis=1)

    # decompose tangential u into components parallel and orthogonal to v
    wedge = (
        u_tan[:, :, None] * v_tan[:, None, :]
        - u_tan[:, None, :] * v_tan[:, :, None]
    )
    det = 0.5 * jp.sum(jp.square(wedge), axis=(1, 2))
    v_pos = vv > 0
    vv_safe = jp.where(v_pos, vv, 1.0)
    v_norm = jp.where(v_pos, jp.sqrt(vv_safe), 0.0)
    v_norm_safe = jp.where(v_pos, v_norm, 1.0)
    u_par = jp.where(v_pos, uv / v_norm_safe, 0.0)
    u_perp_sq = jp.where(v_pos, det / vv_safe, uu)

  cap_ls_list = []
  if _has_capstan(m, d):
    sig_idx = 0
    for m_bends, row_idx, cap_idx in _capstan_groups(m, d):
      beta, dn, up, w, c, r_cap = _capstan_block_inputs(m, d, row_idx, cap_idx)
      x0_c = ctx.Jaref[row_idx]
      dx_c = jv[row_idx]
      if m_bends == 1:
        f0_c = ctx.efc_force[row_idx]
        cap_ls_list.append(
            (1, beta, up, w, c, r_cap, x0_c, dx_c, f0_c)
        )
      else:
        sig0_c = ctx.cap_sig[sig_idx]
        ok0_c = ctx.cap_ok[sig_idx]
        sig_idx += 1
        f0_c = ctx.efc_force[row_idx]
        tref_g = m._impl.tendon_tensionref[m._impl.cap_tendonid[cap_idx[:, 0]]]
        all_last = bool(np.all(tref_g == TendonRef.LAST))
        allow_tail = not all_last and bool(np.any(tref_g == TendonRef.LAST))
        use_wg = m.opt.iterations != 1
        tab = jax.vmap(
            lambda b_, d_, u_, w_, c_, r_, x_, dx_, s_, f0_, ok_: (
                _capstan_line_table_one(
                    b_, d_, u_, w_, c_, r_, x_, dx_, s_,
                    allow_tail, all_last, f0_, ok_, use_wg,
                )
            )
        )(beta, dn, up, w, c, r_cap, x0_c, dx_c, sig0_c, f0_c, ok0_c)
        ref_flags = (allow_tail, all_last)
        cap_ls_list.append(
            (m_bends, tab, beta, dn, up, w, c, r_cap, x0_c, dx_c, ref_flags)
        )
  cap_ls = tuple(cap_ls_list) if cap_ls_list else None

  point_fn = lambda a, cap_zero=False: _LSPoint.create(
      m, d, ctx, a, jv, quad, quad_gauss, u_perp_sq, v0, u_par, v_norm, cap_ls, cap_zero  # pyrefly: ignore[bad-argument-type]
  )
  # initialize interval
  p0 = point_fn(jp.array(0.0), bool(cap_ls))

  # set acceptance tolerance to avoid exceeding gtol in f32: Cauchy-Schwarz
  # bound on the derivative magnitude of the active constraint rows at alpha = 0
  rows_0 = jp.maximum(
      ctx.cost - ctx.gauss if cap_ls else p0.cost - quad_gauss[0] + ctx.cap_cost,
      0.0,
  )
  rows_2 = jp.maximum(0.5 * p0.deriv_1 - quad_gauss[2], 0.0)
  dmag = 2.0 * jp.sqrt(rows_0 * rows_2) + jp.abs(quad_gauss[1])
  gtol_accept = jp.maximum(gtol, 8 * jp.finfo(dmag.dtype).eps * dmag)

  def cond(ctx: _LSContext) -> jax.Array:
    done = ctx.ls_iter >= m.opt.ls_iterations
    done |= ~ctx.swap  # if we did not adjust the interval
    done |= (jp.abs(ctx.lo.deriv_0) < gtol_accept) & (ctx.lo.cost < p0.cost)
    done |= (jp.abs(ctx.hi.deriv_0) < gtol_accept) & (ctx.hi.cost < p0.cost)

    return ~done

  def body(ctx: _LSContext) -> _LSContext:
    # always compute new bracket boundaries and a midpoint
    lo, hi = ctx.lo, ctx.hi
    if cap_ls:
      cand = jax.vmap(point_fn)(
          jp.stack([
              lo.alpha - lo.deriv_0 / lo.deriv_1,
              hi.alpha - hi.deriv_0 / hi.deriv_1,
              0.5 * (lo.alpha + hi.alpha),
          ])
      )
      lo_next = jax.tree_util.tree_map(lambda x: x[0], cand)
      hi_next = jax.tree_util.tree_map(lambda x: x[1], cand)
      mid = jax.tree_util.tree_map(lambda x: x[2], cand)
    else:
      lo_next = point_fn(lo.alpha - lo.deriv_0 / lo.deriv_1)
      hi_next = point_fn(hi.alpha - hi.deriv_0 / hi.deriv_1)
      mid = point_fn(0.5 * (lo.alpha + hi.alpha))

    # swap lo/hi if the derivative points to a narrower bracket width
    in_bracket = lambda x, y: ((x < y) & (y < 0) | (x > y) & (y > 0))
    swap_lo_next = in_bracket(lo.deriv_0, lo_next.deriv_0)
    lo = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_lo_next, y, x), lo, lo_next
    )
    swap_lo_mid = in_bracket(lo.deriv_0, mid.deriv_0)
    lo = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_lo_mid, y, x), lo, mid
    )
    swap_lo_hi_next = in_bracket(lo.deriv_0, hi_next.deriv_0)
    lo = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_lo_hi_next, y, x), lo, hi_next
    )
    # also accept a Newton step that crosses the minimizer from an undershooting
    # hi, turning the one-sided search into an opposite-sign bracket
    swap_hi_next = in_bracket(hi.deriv_0, hi_next.deriv_0) | (
        (hi.deriv_0 < 0) & (hi_next.deriv_0 > 0)
    )
    hi = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_hi_next, y, x), hi, hi_next
    )
    swap_hi_mid = in_bracket(hi.deriv_0, mid.deriv_0)
    hi = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_hi_mid, y, x), hi, mid
    )
    swap_hi_lo_next = in_bracket(hi.deriv_0, lo_next.deriv_0)
    hi = jax.tree_util.tree_map(
        lambda x, y: jp.where(swap_hi_lo_next, y, x), hi, lo_next
    )
    swap = swap_lo_next | swap_lo_mid | swap_lo_hi_next
    swap = swap | swap_hi_next | swap_hi_mid | swap_hi_lo_next

    # accept the lowest-cost converged candidate regardless of derivative sign
    cand = jax.tree_util.tree_map(lambda *x: jp.stack(x), lo_next, hi_next, mid)
    converged = (jp.abs(cand.deriv_0) < gtol_accept) & (cand.cost < p0.cost)
    best = jp.argmin(jp.where(converged, cand.cost, jp.inf))
    best = jax.tree_util.tree_map(lambda x: x[best], cand)
    done = converged.any()
    lo = jax.tree_util.tree_map(lambda x, y: jp.where(done, y, x), lo, best)
    hi = jax.tree_util.tree_map(lambda x, y: jp.where(done, y, x), hi, best)
    swap = swap & ~done

    ctx = ctx.replace(lo=lo, hi=hi, swap=swap, ls_iter=ctx.ls_iter + 1)

    return ctx

  lo = point_fn(p0.alpha - p0.deriv_0 / p0.deriv_1)
  lesser_fn = lambda x, y: jp.where(lo.deriv_0 < p0.deriv_0, x, y)
  hi = jax.tree_util.tree_map(lesser_fn, p0, lo)
  lo = jax.tree_util.tree_map(lesser_fn, lo, p0)
  ls_ctx = _LSContext(lo=lo, hi=hi, swap=jp.array(True), ls_iter=0)
  ls_ctx = _while_loop_scan(cond, body, ls_ctx, m.opt.ls_iterations)

  # move to new solution if improved
  lo, hi = ls_ctx.lo, ls_ctx.hi
  improved = (lo.cost < p0.cost) | (hi.cost < p0.cost)
  alpha = jp.where(lo.cost < hi.cost, lo.alpha, hi.alpha)
  qacc = ctx.qacc + improved * ctx.search * alpha
  ma = ctx.Ma + improved * mv * alpha
  jaref = ctx.Jaref + improved * jv * alpha

  # warm-start next projection from the line-table face at the accepted step
  cap_sig = ctx.cap_sig
  if cap_ls:
    next_sigs = []
    for entry in cap_ls:
      if entry[0] > 1:
        a_arr, _, _, _, sig_arr, _ = entry[1]
        k = jp.minimum(
            jp.sum(a_arr[:, 1:] <= alpha, axis=1), _CAP_LS_PIECES - 1
        )
        b_idx = jp.arange(a_arr.shape[0])
        sig_at_a = sig_arr[b_idx, k]
        ok = improved & (alpha >= 0.0) & (alpha < a_arr[b_idx, k + 1])
        next_sigs.append(jp.where(ok[:, None], sig_at_a, sig_arr[:, 0]))
    cap_sig = tuple(next_sigs)

  ctx = ctx.replace(qacc=qacc, Ma=ma, Jaref=jaref, cap_sig=cap_sig)

  return ctx


def solve(m: Model, d: Data) -> Data:
  """Finds forces that satisfy constraints using conjugate gradient descent."""
  if not isinstance(m.opt._impl, OptionJAX) or not isinstance(
      d._impl, DataJAX
  ):
    raise ValueError('solve requires JAX backend implementation.')

  d = constraint.capstan_refresh_tref(m, d)
  d, eff_shift = constraint.efficiency_refresh(m, d)
  save_d = d
  qfrc_shift = None
  if eff_shift is not None:
    assert isinstance(d._impl, DataJAX)
    ne = d._impl.ne
    fri_end = ne + eff_shift.shape[0]
    eff_r, eff_shift = _efficiency_r_and_shift(
        d._impl.efc_D[ne:fri_end], eff_shift
    )
    qfrc_shift = d._impl.efc_J[ne:fri_end].T @ eff_shift
    qfrc_smooth = d.qfrc_smooth - qfrc_shift
    qacc_smooth = smooth.solve_m(m, d, qfrc_smooth)
    efc_aref = d._impl.efc_aref.at[ne:fri_end].add(eff_r * eff_shift)
    d = d.tree_replace({  # pyrefly: ignore[bad-assignment]
        'qfrc_smooth': qfrc_smooth,
        'qacc_smooth': qacc_smooth,
        '_impl.efc_aref': efc_aref,
    })

  def cond(ctx: Context) -> jax.Array:
    improvement = _rescale(m, d, ctx.prev_cost - ctx.cost)
    gradient = _rescale(m, d, math.norm(ctx.grad))

    done = ctx.solver_niter >= m.opt.iterations
    done |= improvement < m.opt.tolerance
    done |= gradient < m.opt.tolerance

    return ~done

  use_wg = m.opt.iterations != 1

  def body(ctx: Context) -> Context:
    ctx = _linesearch(m, d, ctx)
    prev_grad, prev_Mgrad = ctx.grad, ctx.Mgrad  # pylint: disable=invalid-name
    ctx = _update_constraint(m, d, ctx, use_wg)
    ctx = _update_gradient(m, d, ctx, use_wg)

    if m.opt.solver == SolverType.NEWTON:
      search = -ctx.Mgrad
    else:
      # polak-ribiere:
      beta = jp.dot(ctx.grad, ctx.Mgrad - prev_Mgrad)
      beta = beta / jp.maximum(mujoco.mjMINVAL, jp.dot(prev_grad, prev_Mgrad))
      beta = jp.maximum(0, beta)
      search = -ctx.Mgrad + beta * ctx.search
    ctx = ctx.replace(search=search, solver_niter=ctx.solver_niter + 1)

    return ctx

  # warmstart:
  qacc = d.qacc_smooth
  if not m.opt.disableflags & DisableBit.WARMSTART:
    warm = Context.create(
        m,
        d.replace(qacc=d.qacc_warmstart),
        grad=False,
        use_while_gate=use_wg,
        shift_efficiency=False,
    )
    smth = Context.create(
        m,
        d.replace(qacc=d.qacc_smooth),
        grad=False,
        use_while_gate=use_wg,
        shift_efficiency=False,
    )
    qacc = jp.where(warm.cost < smth.cost, d.qacc_warmstart, d.qacc_smooth)
  d = d.replace(qacc=qacc)

  ctx = Context.create(m, d, use_while_gate=use_wg, shift_efficiency=False)
  if m.opt.iterations == 1:
    ctx = body(ctx)

  elif hasattr(m.opt, 'fixed_iterations') and m.opt.fixed_iterations is not None:
  # Use fori_loop with static bounds for gradient compatibility
   def fixed_body_fn(i, ctx):
    return body(ctx)
  
  # This loop runs exactly fixed_iterations times
   ctx = jax.lax.fori_loop(
      0, m.opt.fixed_iterations,
      fixed_body_fn,
      ctx
  )  
    
  else:
    ctx = jax.lax.while_loop(cond, body, ctx)

  efc_force = ctx.efc_force
  qfrc_constraint = ctx.qfrc_constraint
  if eff_shift is not None and qfrc_shift is not None:
    assert isinstance(save_d._impl, DataJAX)
    ne = save_d._impl.ne
    fri_end = ne + eff_shift.shape[0]
    efc_force = efc_force.at[ne:fri_end].add(-eff_shift)
    qfrc_constraint = qfrc_constraint - qfrc_shift
    d = save_d

  d = d.tree_replace({  # pyrefly: ignore[bad-assignment]
      'qfrc_constraint': qfrc_constraint,
      'qacc': ctx.qacc,
      '_impl.efc_force': efc_force,
  })

  return d
