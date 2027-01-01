# Copyright 2026 The Newton Developers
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

"""Exact projection onto the coupled capstan polytope, by dynamic programming along the chain.

Block problem: tensions T_0..T_M, jumps f_m = T_{m+1} - T_m, minimize
  sum_m x_m f_m + R_m f_m^2 / 2  s.t.  e^-beta_m T_m <= T_{m+1} <= e^beta_m T_m,  w.T = c
(beta_m = 0: T_{m+1} = T_m).  s(x) = -min, grad s = -f, Hessian -df/dx on the optimal face.

Active set: 2 bits per bend packed in one int (FREE, UP, LO, EQ); a linked bend holds
T_{m+1} = r_m T_m.  Bends M..7 are padded as inert zero-angle bends (x = 0, R = 1, w = 0), which
leave every recursion unchanged, so all loops run over the static bend count without masks or
branches and per-bend arrays stay in registers.
"""

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import types

MAX_CAP_BENDS = types.MAX_CAPBEND
MAX_CAP_PIECES = 8
MAX_CAP_WALK = 8

# bend exponents are clamped at about -log(float32 epsilon), so that e^beta cannot overflow; this is
# exact to rounding for tensionref "mean", and caps the tension ratio across a bend at e^BETA_MAX
# for "first" and "last" (MuJoCo uses 36 in double precision, mjCAPBETAMAX)
BETA_MAX = 16.0
# smallest max(w * u) kept unscaled in _face_solve before rescaling wu and c
# (matches C single-precision wmin)
_WMIN = 1.0e-4
# primal / dual stopping tolerances for _project and capstan_line_piece (single precision)
_TOL_P = 1.0e-5
_TOL_D = 1.0e-5
_DTOL_L = 1.0e-6
# free-bend rounding scale in f[k] = T[k+1] - T[k]: eps = 2^-23 (= 2 * unit roundoff)
_FREE_T_EPS = 2.0**-23


_FREE = 0
_UP = 1
_LO = 2
_EQ = 3


@wp.func
def _expm1(b: float) -> float:
  return wp.where(wp.abs(b) < 1.0e-2, b * (1.0 + 0.5 * b * (1.0 + b / 3.0 * (1.0 + 0.25 * b))), wp.exp(b) - 1.0)


@wp.func
def _code(sig: int, m: int) -> int:
  return (sig >> (2 * m)) & 3


@wp.func
def _setcode(sig: int, m: int, code: int) -> int:
  return (sig & ~(3 << (2 * m))) | (code << (2 * m))


@wp.func
def capstan_pad(
  # In:
  nbend: int,
  beta: types.vec8,
  w: types.vec9,
  R: types.vec8,
  x: types.vec8,
) -> tuple[types.vec8, types.vec8, types.vec8, int, types.vec9, types.vec8, types.vec8]:
  """(u - 1, l - 1, e^-beta, EQ codes, w, R, x) with bends >= nbend made inert."""
  up = types.vec8(0.0)
  dn = types.vec8(0.0)
  em = types.vec8(1.0)
  eq = int(0)
  wq = types.vec9(0.0)
  Rp = types.vec8(1.0)
  xp = types.vec8(0.0)
  wq[0] = w[0]
  for k in range(MAX_CAP_BENDS):
    on = k < nbend
    bk = beta[k]
    b = wp.where(on and bk > 0.0, wp.min(bk, BETA_MAX), 0.0)
    pos = b > 0.0
    upk = wp.where(pos, _expm1(b), 0.0)
    up[k] = upk
    dn[k] = wp.where(pos, _expm1(-b), 0.0)
    em[k] = 1.0 / (1.0 + upk)
    eq = eq | wp.where(pos, 0, _EQ << (2 * k))
    wq[k + 1] = wp.where(on, w[k + 1], 0.0)
    Rp[k] = wp.where(on, R[k], 1.0)
    xp[k] = wp.where(on, x[k], 0.0)
  return up, dn, em, eq, wq, Rp, xp


@wp.func
def _gain(code: int, up: float, dn: float) -> float:
  """Gain r - 1 of a linked bend (0 for EQ and FREE)."""
  return wp.where(code == _UP, up, wp.where(code == _LO, dn, 0.0))


@wp.func
def _slacks(dn: float, em: float, Ta: float, Tb: float, f: float) -> tuple[float, float, float, float]:
  """Capstan slacks (hp, hm) and scales (sp, sm) without Ta - Ta cancellation when em <= 0.5."""
  hp = wp.where(em <= 0.5, Ta - em * Tb, -dn * Ta - em * f)
  hm = wp.where(em <= 0.5, Tb - em * Ta, f - dn * Ta)
  sp = wp.where(em <= 0.5, wp.abs(Ta) + em * wp.abs(Tb), (-dn) * wp.abs(Ta) + em * wp.abs(f))
  sm = wp.where(em <= 0.5, wp.abs(Tb) + em * wp.abs(Ta), wp.abs(f) + (-dn) * wp.abs(Ta))
  return hp, hm, sp, sm


@wp.func
def _basis(sig: int, up: types.vec8, em: types.vec8) -> types.vec9:
  """Scaled tension basis u in (0, 1] per cluster, so T_g = tau_c * u_g."""
  u = types.vec9(1.0)
  g0 = int(0)
  for k in range(MAX_CAP_BENDS):
    code = _code(sig, k)
    if code == _FREE:
      u[k + 1] = 1.0
      g0 = k + 1
    else:
      r = wp.where(code == _UP, 1.0 + up[k], wp.where(code == _LO, em[k], 1.0))
      un = u[k] * r
      if un > 1.0e28:
        for g in range(MAX_CAP_BENDS + 1):
          if g >= g0 and g <= k:
            u[g] = u[g] * 1.0e-28
        un = un * 1.0e-28
      u[k + 1] = un
  top = u
  for k in range(MAX_CAP_BENDS):
    if _code(sig, k) != _FREE:
      top[k + 1] = wp.max(top[k], u[k + 1])
  for k in range(MAX_CAP_BENDS - 1, -1, -1):
    if _code(sig, k) != _FREE:
      top[k] = top[k + 1]
  for g in range(MAX_CAP_BENDS + 1):
    u[g] = u[g] / top[g]
  return u


@wp.func
def _scaled_weights(w: types.vec9, u: types.vec9) -> tuple[types.vec9, float, float]:
  """Basis-weighted group weights wu = w * u / wscale, wscale, and unscaled max(w * u)."""
  wu = types.vec9(0.0)
  wumax = float(0.0)
  for g in range(MAX_CAP_BENDS + 1):
    v = w[g] * u[g]
    wu[g] = v
    wumax = wp.max(wumax, v)
  wscale = float(1.0)
  if wumax > 0.0 and wumax < _WMIN:
    wscale = wumax
    for g in range(MAX_CAP_BENDS + 1):
      wu[g] = wu[g] / wumax
  return wu, wscale, wumax


@wp.func
def _face_anchor(
  # In:
  sig: int,
  up: types.vec8,
  dn: types.vec8,
  u: types.vec9,
  wu: types.vec9,
  cs: float,
  R: types.vec8,
  x: types.vec8,
  g0: int,
  g1: int,
) -> tuple[types.vec9, types.vec8, float, bool]:
  """Solve a single non-root weight cluster anchored at [g0..g1], sweeping both tails outward."""
  zero_T = types.vec9(0.0)
  zero_f = types.vec8(0.0)
  wsum = float(0.0)
  for g in range(MAX_CAP_BENDS + 1):
    if g >= g0 and g <= g1:
      wsum += wu[g]
  tauc = cs / wsum
  if not wp.isfinite(tauc):
    return zero_T, zero_f, 0.0, False

  phi = types.vec8(0.0)
  psi = types.vec8(0.0)
  rho = types.vec8(0.0)
  T = types.vec9(0.0)
  f = types.vec8(0.0)

  # left side 0..g0-1: forward sweep toward cluster g0
  Al = float(0.0)
  Bl = float(0.0)
  for k in range(MAX_CAP_BENDS):
    if k < g0:
      Rk = R[k]
      xk = x[k]
      code = _code(sig, k)
      if code == _FREE:
        ak = u[k]
        bk = u[k + 1]
        D = Rk * ak * ak + Al
        inv = math.safe_div(1.0, D)
        phi[k] = Rk * ak * bk * inv
        psi[k] = bk * Al * inv
        rho[k] = (xk * ak - Bl) * inv
        An = Rk * bk * bk * Al * inv
        Bn = bk * (Rk * ak * Bl + xk * Al) * inv
        Al = An
        Bl = Bn
      else:
        d = _gain(code, up[k], dn[k]) * u[k]
        Al += Rk * d * d
        Bl += xk * d

  # anchor cluster g0..g1
  Ac = float(0.0)
  Bc = float(0.0)
  ok = bool(True)
  for g in range(MAX_CAP_BENDS + 1):
    if g >= g0 and g <= g1:
      T[g] = tauc * u[g]
  for k in range(MAX_CAP_BENDS):
    if k >= g0 and k < g1:
      d = _gain(_code(sig, k), up[k], dn[k]) * u[k]
      fk = d * tauc
      f[k] = fk
      # up[k]*u[k] can round to 1 + 2^-23 in f32 after _basis's 1e-28 rescaling (tauc == FLT_MAX)
      if not wp.isfinite(fk):
        ok = False
      Ac += R[k] * d * d
      Bc += x[k] * d
  if not ok:
    return zero_T, zero_f, 0.0, False

  # right side g1..MAX_CAP_BENDS-1: backward sweep toward cluster g1
  Ar = float(0.0)
  Br = float(0.0)
  for k in range(MAX_CAP_BENDS - 1, -1, -1):
    if k >= g1:
      Rk = R[k]
      xk = x[k]
      code = _code(sig, k)
      if code == _FREE:
        ak = u[k + 1]
        bk = u[k]
        D = Rk * ak * ak + Ar
        inv = math.safe_div(1.0, D)
        phi[k] = Rk * ak * bk * inv
        psi[k] = -bk * Ar * inv
        rho[k] = -(xk * ak + Br) * inv
        An = Rk * bk * bk * Ar * inv
        Bn = bk * (Rk * ak * Br - xk * Ar) * inv
        Ar = An
        Br = Bn
      else:
        d = _gain(code, up[k], dn[k]) * u[k]
        Ar += Rk * d * d
        Br += xk * d

  lam = ((Al + Ac + Ar) * tauc + (Bl + Bc + Br)) / wsum
  if not wp.isfinite(lam):
    return zero_T, zero_f, 0.0, False

  # outward left sweep from g0 down to 0
  tau = tauc
  for k in range(MAX_CAP_BENDS - 1, -1, -1):
    if k < g0:
      code = _code(sig, k)
      if code == _FREE:
        fk = psi[k] * tau - u[k] * rho[k]
        f[k] = fk
        tau = wp.where(u[k] == 1.0 and u[k + 1] == 1.0 and wp.abs(psi[k]) <= 0.5, tau - fk, phi[k] * tau + rho[k])
      else:
        fk = _gain(code, up[k], dn[k]) * u[k] * tau
        f[k] = fk
      tk = tau * u[k]
      T[k] = tk
      if not wp.isfinite(fk) or not wp.isfinite(tk):
        ok = False

  # outward right sweep from g1 up to MAX_CAP_BENDS-1
  tau = tauc
  for k in range(MAX_CAP_BENDS):
    if k >= g1:
      code = _code(sig, k)
      if code == _FREE:
        fk = psi[k] * tau + u[k + 1] * rho[k]
        f[k] = fk
        tau = wp.where(u[k] == 1.0 and u[k + 1] == 1.0 and wp.abs(psi[k]) <= 0.5, tau + fk, phi[k] * tau + rho[k])
      else:
        fk = _gain(code, up[k], dn[k]) * u[k] * tau
        f[k] = fk
      tk = tau * u[k + 1]
      T[k + 1] = tk
      if not wp.isfinite(fk) or not wp.isfinite(tk):
        ok = False

  if not ok:
    return zero_T, zero_f, 0.0, False
  return T, f, lam, True


@wp.func
def _face_root(
  # In:
  A: float,
  B: float,
  E: float,
  sb: float,
  se: float,
  r2: float,
  det: float,
) -> tuple[float, float, bool]:
  """Solve 2x2 face root system A*tau + E*lam = -B, sb*tau + se*lam = r2."""
  tau = float(0.0)
  lam = float(0.0)
  if se == 0.0:
    tau = r2 / sb
    lam = (-B - A * tau) / E
  else:
    need_scale = not (det > 0.0 and wp.isfinite(det))
    if not need_scale:
      tau = (-B * se - E * r2) / det
      lam = (A * r2 + sb * B) / det
      need_scale = not (wp.isfinite(tau) and wp.isfinite(lam))
    if need_scale:
      # row-scaled 2x2 solve when A*se - E*sb or a numerator underflows or overflows
      s0 = wp.max(A, -E)
      s1 = wp.max(sb, se)
      a0 = A / s0
      e0 = E / s0
      b0 = -B / s0
      b1 = sb / s1
      e1 = se / s1
      r1 = r2 / s1
      dets = a0 * e1 - e0 * b1
      tau = (b0 * e1 - e0 * r1) / dets
      lam = (a0 * r1 - b1 * b0) / dets
  if not wp.isfinite(tau) or not wp.isfinite(lam):
    return 0.0, 0.0, False
  return tau, lam, True


@wp.func
def _face_solve(
  # In:
  sig: int,
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  w: types.vec9,
  c: float,
  R: types.vec8,
  x: types.vec8,
) -> tuple[types.vec9, types.vec8, float, types.vec9, types.vec9, float, bool]:
  """Minimizer on face sig with tiny-weight rescaling: (T, f, lam, u, wu, wscale, ok)."""
  zero_T = types.vec9(0.0)
  zero_f = types.vec8(0.0)
  if sig < 0:
    return zero_T, zero_f, 0.0, types.vec9(1.0), types.vec9(0.0), 1.0, False
  u = _basis(sig, up, em)
  wu, wscale, wumax = _scaled_weights(w, u)
  if wumax <= 0.0:
    return zero_T, zero_f, 0.0, u, wu, 1.0, False
  cs = c / wscale
  if not wp.isfinite(cs):
    return zero_T, zero_f, 0.0, u, wu, wscale, False
  wlo = int(MAX_CAP_BENDS + 1)
  whi = int(-1)
  for g in range(MAX_CAP_BENDS + 1):
    if wu[g] > 0.0:
      if g < wlo:
        wlo = g
      whi = g

  # all nonzero weights in a single non-root cluster: anchor tau there directly to avoid
  # cancellation from sweeping down a long free tail when |x| >> c (e.g. tensionref="last")
  one_cluster = wlo > 0
  if one_cluster:
    for k in range(MAX_CAP_BENDS):
      if k >= wlo and k < whi and _code(sig, k) == _FREE:
        one_cluster = False
  if one_cluster:
    g0 = wlo
    g1 = whi
    for k in range(MAX_CAP_BENDS - 1, -1, -1):
      if k == g0 - 1 and _code(sig, k) != _FREE:
        g0 = k
    for k in range(MAX_CAP_BENDS):
      if k == g1 and _code(sig, k) != _FREE:
        g1 = k + 1
    if g0 > 0:
      T_a, f_a, lam_a, ok_a = _face_anchor(sig, up, dn, u, wu, cs, R, x, g0, g1)
      return T_a, f_a, lam_a, u, wu, wscale, ok_a

  A = float(0.0)
  B = float(0.0)
  E = -wu[MAX_CAP_BENDS]
  phi = types.vec8(0.0)
  psi = types.vec8(0.0)
  rho = types.vec8(0.0)
  eps = types.vec8(0.0)
  inva = types.vec8(0.0)
  for k in range(MAX_CAP_BENDS - 1, -1, -1):
    Rk = R[k]
    xk = x[k]
    code = _code(sig, k)
    free = code == _FREE
    ak = u[k + 1]
    bk = u[k]
    D = Rk * ak * ak + A
    inv = math.safe_div(1.0, D)
    d = _gain(code, up[k], dn[k]) * bk
    inva[k] = wp.where(free, inv, 0.0)
    phi[k] = wp.where(free, Rk * ak * bk * inv, 0.0)
    psi[k] = wp.where(free, -bk * A * inv, 0.0)
    rho[k] = wp.where(free, -(xk * ak + B) * inv, 0.0)
    eps[k] = wp.where(free, -E * inv, 0.0)
    An = wp.where(free, Rk * bk * bk * A * inv, A + Rk * d * d)
    Bn = wp.where(free, bk * (Rk * ak * B - xk * A) * inv, B + xk * d)
    En = wp.where(free, Rk * ak * bk * E * inv, E)
    A = An
    B = Bn
    E = En - wu[k]
  a = float(0.0)
  b = float(1.0)
  e = float(0.0)
  sa = float(0.0)
  samax = float(0.0)
  sb = wu[0]
  se = float(0.0)
  for k in range(MAX_CAP_BENDS):
    free = _code(sig, k) == _FREE
    same = u[k] == 1.0 and u[k + 1] == 1.0 and wp.abs(psi[k]) <= 0.5
    an = wp.where(free, wp.where(same, a + (psi[k] * a + rho[k]), phi[k] * a + rho[k]), a)
    bn = wp.where(free, wp.where(same, b + psi[k] * b, phi[k] * b), b)
    en = wp.where(free, wp.where(same, e + (psi[k] * e + eps[k]), phi[k] * e + eps[k]), e)
    a = an
    b = bn
    e = en
    wuk = wu[k + 1]
    sa += wuk * a
    samax += wp.abs(wuk * a)
    sb += wuk * b
    se += wuk * e
  det = A * se - E * sb
  tau, lam, ok_root = _face_root(A, B, E, sb, se, cs - sa, det)
  if not ok_root:
    return zero_T, zero_f, 0.0, u, wu, wscale, False

  # shift lam = lam0 + dlam once when large sliding x cancels in cs - sa or rho + lam * eps
  dlam = lam
  if se > 0.0 and lam != 0.0 and samax > 4.0 * (wp.abs(cs) + wp.abs(sb * tau)):
    lam0 = lam
    unscaled = wscale == 1.0
    rho2 = types.vec8(0.0)
    B2 = float(0.0)
    if unscaled:
      B2 = -(lam0 * w[MAX_CAP_BENDS] * u[MAX_CAP_BENDS])
    else:
      B2 = -(lam0 * wu[MAX_CAP_BENDS])
    ok2 = bool(wp.isfinite(B2))
    for k in range(MAX_CAP_BENDS - 1, -1, -1):
      if ok2:
        code = _code(sig, k)
        if code == _FREE:
          r2k = -(x[k] * u[k + 1] + B2) * inva[k]
          rho2[k] = r2k
          B2 = phi[k] * B2 + psi[k] * x[k]
          if not wp.isfinite(r2k) or not wp.isfinite(B2):
            ok2 = False
        else:
          d = _gain(code, up[k], dn[k]) * u[k]
          B2 += x[k] * d
          if not wp.isfinite(B2):
            ok2 = False
        if ok2:
          if unscaled:
            B2 -= lam0 * w[k] * u[k]
          else:
            B2 -= lam0 * wu[k]
          if not wp.isfinite(B2):
            ok2 = False
    if ok2:
      a2 = float(0.0)
      sa2 = float(0.0)
      samax2 = float(0.0)
      for k in range(MAX_CAP_BENDS):
        if _code(sig, k) == _FREE:
          same = u[k] == 1.0 and u[k + 1] == 1.0 and wp.abs(psi[k]) <= 0.5
          a2 = wp.where(same, a2 + (psi[k] * a2 + rho2[k]), phi[k] * a2 + rho2[k])
        wuk = wu[k + 1]
        sa2 += wuk * a2
        samax2 += wp.abs(wuk * a2)
      if wp.isfinite(sa2) and samax2 < samax:
        t2, dl2, ok_r2 = _face_root(A, B2, E, sb, se, cs - sa2, det)
        if ok_r2 and wp.isfinite(lam0 + dl2):
          tau = t2
          dlam = dl2
          lam = lam0 + dl2
          rho = rho2

  T = types.vec9(0.0)
  f = types.vec8(0.0)
  T[0] = tau * u[0]
  ok = bool(True)
  for k in range(MAX_CAP_BENDS):
    code = _code(sig, k)
    free = code == _FREE
    f_free = psi[k] * tau + u[k + 1] * (rho[k] + dlam * eps[k])
    f_link = _gain(code, up[k], dn[k]) * u[k] * tau
    fk = wp.where(free, f_free, f_link)
    f[k] = fk
    tau_free = wp.where(
      u[k] == 1.0 and u[k + 1] == 1.0 and wp.abs(psi[k]) <= 0.5, tau + f_free, phi[k] * tau + rho[k] + dlam * eps[k]
    )
    tau = wp.where(free, tau_free, tau)
    tk = tau * u[k + 1]
    T[k + 1] = tk
    if not wp.isfinite(fk) or not wp.isfinite(tk):
      ok = False
  if not ok:
    return zero_T, zero_f, 0.0, u, wu, wscale, False
  return T, f, lam, u, wu, wscale, True


@wp.func
def _dual_base(mask_sig: int, R: types.vec8, x: types.vec8, f: types.vec8) -> float:
  """Dual tolerance floor base = max|x| + max|R*f| + 1e-30 over non-_EQ bends."""
  xmax = float(0.0)
  rfmax = float(0.0)
  for k in range(MAX_CAP_BENDS):
    xmax = wp.max(xmax, wp.abs(x[k]))
    rfmax = wp.max(rfmax, wp.where(_code(mask_sig, k) != _EQ, wp.abs(R[k] * f[k]), 0.0))
  return xmax + rfmax + 1.0e-30


@wp.func
def _multipliers_wu(
  # In:
  sig: int,
  up: types.vec8,
  dn: types.vec8,
  w: types.vec9,
  wu: types.vec9,
  wscale: float,
  R: types.vec8,
  x: types.vec8,
  T: types.vec9,
  f: types.vec8,
  lam: float,
  u: types.vec9,
  base: float,
  tol_d: float,
) -> tuple[types.vec8, types.vec8, types.vec8]:
  """Signed multipliers of linked bends with tiny-weight scaling wu = w * u / wscale."""
  mu = types.vec8(0.0)
  mag = types.vec8(0.0)
  ms = types.vec8(0.0)
  free_scale = float(0.0)
  if tol_d > 0.0:
    free_scale = _FREE_T_EPS / tol_d
  unscaled = wscale == 1.0
  q = wp.where(unscaled, lam * w[MAX_CAP_BENDS] * u[MAX_CAP_BENDS], lam * wu[MAX_CAP_BENDS])
  qa = wp.abs(q)
  qb_s = u[MAX_CAP_BENDS]
  alam = wp.abs(lam)
  for k in range(MAX_CAP_BENDS - 1, -1, -1):
    code = _code(sig, k)
    free = code == _FREE
    rf = R[k] * f[k]
    y = rf + x[k]
    rfa = wp.abs(rf)
    if free and free_scale > 0.0:
      tmax = wp.max(wp.abs(T[k]), wp.abs(T[k + 1]))
      if tmax > 0.0:
        rfa = wp.max(rfa, (free_scale * R[k]) * tmax)
    ya = rfa + wp.abs(x[k])
    uk = u[k]
    unext = u[k + 1]
    d = _gain(code, up[k], dn[k]) * uk
    qb_s = wp.max(qb_s, unext)
    unext_y = float(0.0)
    unext_ya = float(0.0)
    if unext > 0.0:
      unext_y = unext * y
      unext_ya = unext * ya
    mu[k] = wp.where(free, 0.0, q - unext_y)
    mag[k] = wp.where(free, 0.0, qa + unext_ya)
    ms[k] = qb_s
    q_lw = wp.where(unscaled, lam * w[k] * uk, lam * wu[k])
    qa_lw = wp.where(unscaled, alam * w[k] * uk, alam * wu[k])
    q_free = wp.where(unscaled, 0.0, lam * wu[k])
    uk_ya = float(0.0)
    d_y = float(0.0)
    if uk > 0.0:
      q_free = wp.where(unscaled, uk * (y + lam * w[k]), uk * y + lam * wu[k])
      uk_ya = uk * ya
      d_y = d * y
    qa_free = uk_ya + qa_lw
    q = wp.where(free, q_free, q - d_y + q_lw)
    qa = wp.where(free, qa_free, qa + uk_ya + unext_ya + qa_lw)
    qb_s = wp.where(free, uk, qb_s)
  p = float(0.0)
  pa = float(0.0)
  pf_s = float(0.0)
  yp = float(0.0)
  ypa = float(0.0)
  for k in range(MAX_CAP_BENDS):
    code = _code(sig, k)
    free = code == _FREE
    rf = R[k] * f[k]
    y = rf + x[k]
    rfa = wp.abs(rf)
    if free and free_scale > 0.0:
      tmax = wp.max(wp.abs(T[k]), wp.abs(T[k + 1]))
      if tmax > 0.0:
        rfa = wp.max(rfa, (free_scale * R[k]) * tmax)
    ya = rfa + wp.abs(x[k])
    uk = u[k]
    p_step = wp.where(unscaled, 0.0, -lam * wu[k])
    u_ypa = float(0.0)
    if uk > 0.0:
      p_step = wp.where(unscaled, uk * (yp - y - lam * w[k]), uk * (yp - y) - lam * wu[k])
      u_ypa = uk * (ypa + ya)
    pa_step = wp.where(unscaled, u_ypa + alam * w[k] * uk, u_ypa + alam * wu[k])
    pn = wp.where(free, 0.0, p + p_step)
    pan = wp.where(free, 0.0, pa + pa_step)
    pf_sn = wp.where(free, 0.0, wp.max(pf_s, uk))
    bf_term = float(0.0)
    if pf_sn > 0.0:
      bf_term = base * pf_sn
    bb_term = float(0.0)
    if ms[k] > 0.0:
      bb_term = base * ms[k]
    use_fwd = (not free) and pf_sn > 0.0 and (ms[k] == 0.0 or pan + bf_term < mag[k] + bb_term)
    mu[k] = wp.where(use_fwd, pn, mu[k])
    mag[k] = wp.where(use_fwd, pan, mag[k])
    ms[k] = wp.where(use_fwd, pf_sn, ms[k])
    p = pn
    pa = pan
    pf_s = pf_sn
    yp = y
    ypa = ya
  return mu, mag, ms


@wp.func
def _primal_ok(sig: int, dn: types.vec8, em: types.vec8, T: types.vec9, f: types.vec8, tol: float) -> bool:
  tmin = T[0]
  for g in range(MAX_CAP_BENDS + 1):
    tmin = wp.min(tmin, T[g])
  bad = int(0)
  for k in range(MAX_CAP_BENDS):
    free = _code(sig, k) == _FREE
    hp, hm, sp, sm = _slacks(dn[k], em[k], T[k], T[k + 1], f[k])
    thr_p = -tol * sp
    thr_m = -tol * sm
    viol = (hp < thr_p) or (hm < thr_m)
    bad = bad | wp.where(free and viol, 1, 0)
  return bad == 0 and tmin > 0.0


@wp.func
def _project(
  # In:
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  eq: int,
  w: types.vec9,
  c: float,
  R: types.vec8,
  x: types.vec8,
  guess: int,
  use_guess: bool,
  tol_p: float,
  tol_d: float,
) -> tuple[types.vec8, types.vec9, float, int, bool]:
  """Exact projection by the primal active-set method with O(M) face solves (padded inputs).

  Returns (f, T, lam, packed active set, settled).  A primal feasible guess face is the
  start (a correct guess costs one face solve and one multiplier sweep); else the start is
  T = c with all bends free, as in the C reference.
  """
  sig = eq
  Tc = types.vec9(c)
  fc = types.vec8(0.0)
  lam = float(0.0)
  Tt = types.vec9(c)
  ft = types.vec8(0.0)
  lamt = float(0.0)
  ut = types.vec9(1.0)
  wut = types.vec9(0.0)
  wst = float(1.0)
  have = bool(False)
  if c <= 0.0:
    return fc, types.vec9(0.0), 0.0, sig, True
  if use_guess and guess >= 0:
    # guess codes on non-EQ bends only (EQ is fixed by the angle)
    sg = eq
    for k in range(MAX_CAP_BENDS):
      code = _code(guess, k)
      ok = _code(eq, k) != _EQ and code != _EQ
      sg = sg | wp.where(ok, code << (2 * k), 0)
    Tg, fg, lamg, ug, wug, wsg, okg = _face_solve(sg, up, dn, em, w, c, R, x)
    if okg and _primal_ok(sg, dn, em, Tg, fg, tol_p):
      sig = sg
      Tc = Tg
      fc = fg
      Tt = Tg
      ft = fg
      lamt = lamg
      ut = ug
      wut = wug
      wst = wsg
      have = True
  nb = int(0)
  for k in range(MAX_CAP_BENDS):
    nb += wp.where(_code(eq, k) != _EQ, 1, 0)
  maxit = 8 * nb + 20
  it = int(0)
  done = bool(False)
  last_vsig = int(-1)
  dbl_vsig = int(-1)
  while it < maxit and not done:
    it += 1
    if not have:
      Tt, ft, lamt, ut, wut, wst, okt = _face_solve(sig, up, dn, em, w, c, R, x)
      if not okt:
        break
    have = False
    scale = c
    tmin = Tt[0]
    for g in range(MAX_CAP_BENDS + 1):
      scale = wp.max(scale, wp.max(wp.abs(Tc[g]), wp.abs(Tt[g])))
      tmin = wp.min(tmin, Tt[g])
    # a clearly negative tension means slack violations below the tolerance were amplified by
    # linked bends: then test the slacks strictly
    strict = tmin < -tol_p * scale
    # ratio test over free bends (first minimum, upper before lower, as in C)
    amin = float(1.0)
    bm = int(-1)
    bs = int(0)
    for k in range(MAX_CAP_BENDS):
      free = _code(sig, k) == _FREE
      hp_t, hm_t, sp_t, sm_t = _slacks(dn[k], em[k], Tt[k], Tt[k + 1], ft[k])
      thr_p = wp.where(strict, 0.0, -tol_p * sp_t)
      thr_m = wp.where(strict, 0.0, -tol_p * sm_t)
      hp_c, hm_c, _sp_c, _sm_c = _slacks(dn[k], em[k], Tc[k], Tc[k + 1], fc[k])
      hp_c = wp.max(0.0, hp_c)
      hm_c = wp.max(0.0, hm_c)
      viol_p = free and hp_t < thr_p
      viol_m = free and hm_t < thr_m
      ap = wp.where(viol_p, math.safe_div(hp_c, hp_c - hp_t), 2.0)
      am = wp.where(viol_m, math.safe_div(hm_c, hm_c - hm_t), 2.0)
      bu = viol_p and (ap < amin or bm < 0)
      amin = wp.where(bu, ap, amin)
      bm = wp.where(bu, k, bm)
      bs = wp.where(bu, _UP, bs)
      bl = viol_m and (am < amin or bm < 0)
      amin = wp.where(bl, am, amin)
      bm = wp.where(bl, k, bm)
      bs = wp.where(bl, _LO, bs)
    if bm >= 0:
      Tc = (1.0 - amin) * Tc + amin * Tt
      fc = (1.0 - amin) * fc + amin * ft
      sig = _setcode(sig, bm, bs)
    else:
      Tc = Tt
      fc = ft
      lam = lamt
      base = _dual_base(eq, R, x, fc)
      mu, mag, ms = _multipliers_wu(sig, up, dn, w, wut, wst, R, x, Tc, fc, lam, ut, base, tol_d)
      lmin = float(0.0)
      jm = int(-1)
      for k in range(MAX_CAP_BENDS):
        code = _code(sig, k)
        bterm = float(0.0)
        if ms[k] > 0.0:
          bterm = base * ms[k]
        lam_k = wp.where(code == _LO, -mu[k], mu[k]) + tol_d * (mag[k] + bterm)
        drop = (code == _UP or code == _LO) and lam_k < lmin
        lmin = wp.where(drop, lam_k, lmin)
        jm = wp.where(drop, k, jm)
      if jm < 0:
        # an LO bend followed, through EQ bends, by an UP bend can pass the single-bend test by
        # cancellation: test the pair residual y_lo - y_up - lam * w; try single-drop first when
        # only one wall has negative multiplier, else double-drop (stops if already tried).
        vmin = float(0.0)
        jv = int(-1)
        jlo = int(-1)
        in_lo = bool(False)
        klo = int(0)
        ylo = float(0.0)
        yalo = float(0.0)
        umid = float(0.0)
        wacc = float(0.0)
        wuacc = float(0.0)
        for k in range(MAX_CAP_BENDS):
          code = _code(sig, k)
          rf = R[k] * fc[k]
          y = rf + x[k]
          ya = wp.abs(rf) + wp.abs(x[k])
          if in_lo and code == _UP:
            if wst == 1.0:
              v = ylo - y - lam * wacc + tol_d * (yalo + ya + wp.abs(lam) * wacc + base)
            elif wacc == 0.0:
              v = ylo - y + tol_d * (yalo + ya + base)
            else:
              v = umid * (ylo - y) - lam * wuacc + tol_d * (umid * (yalo + ya + base) + wp.abs(lam) * wuacc)
            if v < vmin:
              vmin = v
              jv = k
              jlo = klo
          if code == _LO:
            in_lo = True
            klo = k
            ylo = y
            yalo = ya
            umid = ut[k + 1]
            wacc = w[k + 1]
            wuacc = wut[k + 1]
          elif in_lo and code == _EQ:
            wacc += w[k + 1]
            wuacc += wut[k + 1]
          else:
            in_lo = False
        if jv < 0:
          done = True
        else:
          dlo = -mu[jlo] < 0.0
          dup = mu[jv] < 0.0
          if dlo != dup and sig != last_vsig:
            last_vsig = sig
            if dlo:
              sig = _setcode(sig, jlo, _FREE)
            else:
              sig = _setcode(sig, jv, _FREE)
          elif sig != dbl_vsig:
            dbl_vsig = sig
            sig = _setcode(_setcode(sig, jv, _FREE), jlo, _FREE)
          else:
            break
      else:
        sig = _setcode(sig, jm, _FREE)
  return fc, Tc, lam, sig, done


@wp.func
def capstan_cost(R: types.vec8, x: types.vec8, f: types.vec8) -> float:
  s = float(0.0)
  for k in range(MAX_CAP_BENDS):
    s -= x[k] * f[k] + 0.5 * R[k] * f[k] * f[k]
  return s


@wp.func
def capstan_project_padded(
  # In:
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  eq: int,
  w: types.vec9,
  c: float,
  R: types.vec8,
  x: types.vec8,
  guess: int,
  use_guess: bool,
) -> tuple[types.vec8, float, int, int]:
  """Exact projection on padded inputs: (f, cost, packed active set, face rank).

  Matches C capstanSolveBlock on failure (unsettled active set or non-finite solve): keeps the
  last finite passive iterate when cost is finite and >= 0 (else zero force, cost = 0), clamps
  cost to >= 0, forces rank = 0, and returns sig = -1 so callers do not treat the face as settled.
  """
  if c <= 0.0:
    return types.vec8(0.0), 0.0, eq, 0
  f, T, _nu, sig, ok = _project(up, dn, em, eq, w, c, R, x, guess, use_guess, _TOL_P, _TOL_D)
  cost = capstan_cost(R, x, f)
  fok = wp.isfinite(cost)
  for k in range(MAX_CAP_BENDS):
    fok = fok and wp.isfinite(f[k])
  for g in range(MAX_CAP_BENDS + 1):
    fok = fok and wp.isfinite(T[g])
  if not ok or not fok:
    if not fok or cost < 0.0:
      return types.vec8(0.0), 0.0, -1, 0
    return f, wp.max(0.0, cost), -1, 0
  nfree = int(0)
  for k in range(MAX_CAP_BENDS):
    nfree += wp.where(_code(sig, k) == _FREE and _code(eq, k) != _EQ, 1, 0)
  return f, wp.max(0.0, cost), sig, nfree


@wp.func
def capstan_face(
  # In:
  sig: int,
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  w: types.vec9,
  c: float,
  R: types.vec8,
  x: types.vec8,
) -> tuple[types.vec9, types.vec8, float, types.vec9, bool]:
  """Minimizer (T, f, lam, u, ok) on the face sig (padded inputs)."""
  T, f, lam, u, _wu, _ws, ok = _face_solve(sig, up, dn, em, w, c, R, x)
  return T, f, lam, u, ok


@wp.func
def capstan_multipliers(
  # In:
  sig: int,
  up: types.vec8,
  dn: types.vec8,
  w: types.vec9,
  R: types.vec8,
  x: types.vec8,
  T: types.vec9,
  f: types.vec8,
  lam: float,
  u: types.vec9,
) -> types.vec8:
  """Signed multipliers of the linked bends at the face solution."""
  wu, ws, _wm = _scaled_weights(w, u)
  base = _dual_base(sig, R, x, f)
  mu, _mag, _ms = _multipliers_wu(sig, up, dn, w, wu, ws, R, x, T, f, lam, u, base, _TOL_D)
  return mu


@wp.func
def capstan_tref(
  # Data in:
  ten_tref_in: wp.array2d[float],
  # In:
  worldid: int,
  tenid: int,
) -> float:
  """Reference tension of frictional tendon tenid.

  Every read of the reference tension goes through this function.
  """
  t = ten_tref_in[worldid, tenid]
  return wp.where(t > 0.0 and wp.isfinite(t), t, 0.0)


@wp.func
def capstan_line_walk(
  # In:
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  eq: int,
  w: types.vec9,
  c: float,
  R: types.vec8,
  x0: types.vec8,
  dx: types.vec8,
  a_s: float,
  ds_s: float,
  guess: int,
  alpha: float,
) -> wp.vec3:
  """(s(alpha) - s(0), s', s'') off the line table, walking exact pieces from a_s (ds_s known).

  The increment is integrated from the slopes as in the table, never formed as a difference of
  two costs; if alpha is not reached within MAX_CAP_WALK pieces, the rest is closed at the
  projection by the exact quadratic identity around the last walked point.
  """
  if not (c > 0.0 and wp.isfinite(c)):
    return wp.vec3(ds_s, 0.0, 0.0)
  sgn = wp.where(alpha < a_s, -1.0, 1.0)
  e = sgn * dx
  r = wp.abs(alpha - a_s)
  a = a_s
  xc = x0 + a * dx
  fc_s, _cost_s, sig, _rank = capstan_project_padded(up, dn, em, eq, w, c, R, xc, guess, guess >= 0)
  T = types.vec9(0.0)
  f = fc_s
  lam = float(0.0)
  u = types.vec9(1.0)
  wu = types.vec9(0.0)
  wscale = float(1.0)
  face_ok = bool(False)
  if sig >= 0:
    T_s, f_s, lam_s, u_s, wu_s, wscale_s, face_ok = _face_solve(sig, up, dn, em, w, c, R, xc)
    if face_ok:
      T, f, lam, u, wu, wscale = T_s, f_s, lam_s, u_s, wu_s, wscale_s
  ds = ds_s
  sp = float(0.0)
  spp = float(0.0)
  done = bool(False)
  if face_ok:
    base_c = _dual_base(sig, R, xc, f)
    mu, _mag, _ms = _multipliers_wu(sig, up, dn, w, wu, wscale, R, xc, T, f, lam, u, base_c, _TOL_D)
    it = int(0)
    while it < MAX_CAP_WALK and not done:  # not unrolled: one copy of the piece code
      it += 1
      tstep, sig_n, T_n, f_n, lam_n, mu_n, u_n, df = capstan_line_piece(up, dn, em, w, c, R, xc, e, sig, T, f, lam, mu, u)
      if tstep < 0.0:
        break
      q1 = -wp.dot(e, f)
      q2 = wp.max(0.0, -wp.dot(e, df))
      if tstep >= r:
        ds += r * (q1 + 0.5 * r * q2)
        fn = f + r * df
        sp = -wp.dot(dx, fn)
        spp = q2
        done = True
      elif sig_n < 0:
        break
      else:
        ds += tstep * (q1 + 0.5 * tstep * q2)
        r -= tstep
        a += sgn * tstep
        xc = x0 + a * dx
        sig = sig_n
        T = T_n
        f = f_n
        lam = lam_n
        mu = mu_n
        u = u_n
  if not done:
    # s(alpha) - s(a) = -r e.fa - (xc + R f).d - d.R.d / 2, with d = fa - f
    xa = x0 + alpha * dx
    guess_a = sig if face_ok else eq
    fa, _ca, siga, ranka = capstan_project_padded(up, dn, em, eq, w, c, R, xa, guess_a, face_ok and sig >= 0)
    d = fa - f
    ds += -r * wp.dot(e, fa) - wp.dot(xc + wp.cw_mul(R, f), d) - 0.5 * wp.dot(wp.cw_mul(R, d), d)
    dfa = types.vec8(0.0)
    if siga >= 0 and ranka > 0:
      _t, dfa_t, _n, _du, _dwu, _dws, ok_df = _face_solve(siga, up, dn, em, w, 0.0, R, dx)
      if ok_df:
        dfa = dfa_t
    sp = -wp.dot(dx, fa)
    spp = wp.max(0.0, -wp.dot(dx, dfa))
  return wp.vec3(ds, sp, spp)


@wp.func
def capstan_line_piece(
  # In:
  up: types.vec8,
  dn: types.vec8,
  em: types.vec8,
  w: types.vec9,
  c: float,
  R: types.vec8,
  xa: types.vec8,
  dx: types.vec8,
  sig: int,
  T: types.vec9,
  f: types.vec8,
  lam: float,
  mu: types.vec8,
  u: types.vec9,
) -> tuple[float, int, types.vec9, types.vec8, float, types.vec8, types.vec9, types.vec8]:
  """One exact piece of the line x(a) = xa + (a - a_k) dx from the optimal point (T, f, lam, mu, u).

  Returns (step to the next breakpoint (1e30 if none, -1.0 if the directional face solve fails),
  next active set, T, f, lam, mu, u at the breakpoint, and df on this piece).  The ratio tests
  keep the free slacks and the linked multipliers nonnegative, so KKT holds on the whole piece.
  """
  dT, df, dlam, _du, wu, wscale, ok = _face_solve(sig, up, dn, em, w, 0.0, R, dx)
  if not ok:
    return -1.0, sig, T, f, lam, mu, u, types.vec8(0.0)
  dmu, dmag, _dms = _multipliers_wu(sig, up, dn, w, wu, wscale, R, dx, dT, df, dlam, u, 0.0, _DTOL_L)
  # a piece ends where a slack or multiplier crosses the acceptance threshold of _project, so
  # the projection at any step on the piece returns the piece's face
  base = _dual_base(sig, R, xa, f)
  _mu0, mag, ms = _multipliers_wu(sig, up, dn, w, wu, wscale, R, xa, T, f, lam, u, base, _TOL_D)
  tmin = float(1.0e30)
  jm = int(-1)
  jc = int(0)
  for k in range(MAX_CAP_BENDS):
    code = _code(sig, k)
    free = code == _FREE
    linked = code == _UP or code == _LO
    dhp, dhm, dsp, dsm = _slacks(dn[k], em[k], dT[k], dT[k + 1], df[k])
    hp0, hm0, _sp0, _sm0 = _slacks(dn[k], em[k], T[k], T[k + 1], f[k])
    dtol_p = -1.0e-6 * dsp
    dtol_m = -1.0e-6 * dsm
    tp = wp.where(free and dhp < dtol_p, math.safe_div(wp.max(0.0, hp0), -dhp), 1.0e30)
    tm = wp.where(free and dhm < dtol_m, math.safe_div(wp.max(0.0, hm0), -dhm), 1.0e30)
    lam_k = wp.where(code == _LO, -mu[k], mu[k])
    dlam_k = wp.where(code == _LO, -dmu[k], dmu[k])
    dtol_l = -_DTOL_L * dmag[k]
    bterm = float(0.0)
    if ms[k] > 0.0:
      bterm = base * ms[k]
    td = wp.where(
      linked and dlam_k < dtol_l,
      math.safe_div(wp.max(0.0, lam_k + _TOL_D * (mag[k] + bterm)), -dlam_k),
      1.0e30,
    )
    bu = tp < tmin
    tmin = wp.where(bu, tp, tmin)
    jm = wp.where(bu, k, jm)
    jc = wp.where(bu, _UP, jc)
    bl = tm < tmin
    tmin = wp.where(bl, tm, tmin)
    jm = wp.where(bl, k, jm)
    jc = wp.where(bl, _LO, jc)
    bd = td < tmin
    tmin = wp.where(bd, td, tmin)
    jm = wp.where(bd, k, jm)
    jc = wp.where(bd, _FREE, jc)
  # LO-EQ*-UP valley residual of _project crossing zero: both ends become free
  jlo = int(-1)
  in_lo = bool(False)
  klo = int(0)
  vlo = float(0.0)
  valo = float(0.0)
  dvlo = float(0.0)
  dvalo = float(0.0)
  umid = float(0.0)
  wacc = float(0.0)
  wuacc = float(0.0)
  for k in range(MAX_CAP_BENDS):
    code = _code(sig, k)
    rf = R[k] * f[k]
    y = rf + xa[k]
    ya = wp.abs(rf) + wp.abs(xa[k])
    drf = R[k] * df[k]
    dy = drf + dx[k]
    dya = wp.abs(drf) + wp.abs(dx[k])
    if in_lo and code == _UP:
      if wscale == 1.0:
        dv = dvlo - dy - dlam * wacc
        dva = dvalo + dya + wp.abs(dlam) * wacc
        v = vlo - y - lam * wacc
        va = valo + ya + wp.abs(lam) * wacc
        vtol = _TOL_D * (va + base)
      elif wacc == 0.0:
        dv = dvlo - dy
        dva = dvalo + dya
        v = vlo - y
        va = valo + ya
        vtol = _TOL_D * (va + base)
      else:
        dv = umid * (dvlo - dy) - dlam * wuacc
        dva = umid * (dvalo + dya) + wp.abs(dlam) * wuacc
        v = umid * (vlo - y) - lam * wuacc
        va = umid * (valo + ya) + wp.abs(lam) * wuacc
        vtol = _TOL_D * (va + umid * base)
      if dv < -_TOL_D * dva:
        tv = math.safe_div(wp.max(0.0, v + vtol), -dv)
        if tv < tmin:
          tmin = tv
          jm = k
          jc = _FREE
          jlo = klo
    if code == _LO:
      in_lo = True
      klo = k
      vlo = y
      valo = ya
      dvlo = dy
      dvalo = dya
      umid = u[k + 1]
      wacc = w[k + 1]
      wuacc = wu[k + 1]
    elif in_lo and code == _EQ:
      wacc += w[k + 1]
      wuacc += wu[k + 1]
    else:
      in_lo = False
  sig_next = sig
  T_next = T
  f_next = f
  lam_next = lam
  mu_next = mu
  u_next = u
  if jm >= 0:
    sig_next = _setcode(sig, jm, jc)
    if jlo >= 0:
      sig_next = _setcode(sig_next, jlo, _FREE)
    xa_next = xa + tmin * dx
    u_next = _basis(sig_next, up, em)
    wu_next, wscale_next, wm_next = _scaled_weights(w, u_next)
    ok_next = bool(True)
    if wscale_next != wscale or wm_next <= 0.0:
      T_next, f_next, lam_next, u_next, wu_next, wscale_next, ok_next = _face_solve(sig_next, up, dn, em, w, c, R, xa_next)
    else:
      T_next = T + tmin * dT
      f_next = f + tmin * df
      lam_next = lam + tmin * dlam
    if ok_next:
      base_next = _dual_base(sig_next, R, xa_next, f_next)
      mu_next, _mag, _ms = _multipliers_wu(
        sig_next, up, dn, w, wu_next, wscale_next, R, xa_next, T_next, f_next, lam_next, u_next, base_next, _TOL_D
      )
      for k in range(MAX_CAP_BENDS):
        mu_next[k] = wp.where(k == jm or k == jlo, 0.0, mu_next[k])
    else:
      sig_next = -1
  return tmin, sig_next, T_next, f_next, lam_next, mu_next, u_next, df
