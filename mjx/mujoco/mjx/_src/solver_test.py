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
"""Tests for constraint functions."""

from absl.testing import absltest
from absl.testing import parameterized
import jax
from jax import numpy as jp
import mujoco
from mujoco import mjx
from mujoco.mjx._src import inverse
from mujoco.mjx._src import solver
from mujoco.mjx._src import test_util
from mujoco.mjx._src.types import ConeType
import numpy as np


# tolerance for difference between MuJoCo and MJX solver calculations,
# mostly due to float precision
_TOLERANCE = 5e-3


def _assert_eq(a, b, name, tol=_TOLERANCE):
  tol = tol * 10  # avoid test noise
  err_msg = f'mismatch: {name}'
  np.testing.assert_allclose(a, b, err_msg=err_msg, atol=tol, rtol=tol)


def _assert_attr_eq(a, b, attr, tol=_TOLERANCE):
  _assert_eq(getattr(a, attr), getattr(b, attr), attr, tol=tol)


class SolverTest(parameterized.TestCase):

  @parameterized.parameters(
      # these scene challenges the solver, with CG you need to crank up
      # the iterations, otherwise it diverges
      (mujoco.mjtSolver.mjSOL_CG, mujoco.mjtCone.mjCONE_PYRAMIDAL, 100),
      (mujoco.mjtSolver.mjSOL_CG, mujoco.mjtCone.mjCONE_ELLIPTIC, 100),
      # Newton converges much more quickly, lower iterations to demonstrate
      # mgrad is being calculated optimally
      (mujoco.mjtSolver.mjSOL_NEWTON, mujoco.mjtCone.mjCONE_PYRAMIDAL, 2),
      (mujoco.mjtSolver.mjSOL_NEWTON, mujoco.mjtCone.mjCONE_ELLIPTIC, 2),
  )
  def test_solver(self, solver_, cone, iterations):
    """Test newton, CG solver with pyramidal, elliptic cones."""
    m = test_util.load_test_file('constraints.xml')
    m.opt.solver = solver_
    m.opt.cone = cone
    m.opt.iterations = iterations

    # with islanding on, MuJoCo CG converges *much* faster,
    # too fast for the low-iteration comparison to be meaningful,
    # so we disable islanding at low iteration count
    if iterations < 5:
      m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ISLAND

    d = mujoco.MjData(m)

    def cost(qacc):
      jaref = np.zeros(d.nefc, dtype=float)
      cost = np.zeros(1)
      mujoco.mj_mulJacVec(m, d, jaref, qacc)
      mujoco.mj_constraintUpdate(m, d, jaref - d.efc_aref, cost)
      return cost

    # sample a mix of active/inactive constraints at different timesteps
    for key in range(0, 3):
      mujoco.mj_resetDataKeyframe(m, d, key)
      mujoco.mj_step(m, d)  # step to generate warmstart

      # compare costs
      mj_cost = cost(d.qacc)
      ctx = solver.Context.create(mjx.put_model(m), mjx.put_data(m, d))
      mjx_cost = ctx.cost - ctx.gauss
      _assert_eq(mj_cost, mjx_cost, 'cost')

      mujoco.mj_forward(m, d)
      dx = jax.jit(mjx.solve)(mjx.put_model(m), mjx.put_data(m, d))

      # MJX finds very similar solutions with the newton solver
      if solver_ == mujoco.mjtSolver.mjSOL_NEWTON:
        nnz = dx._impl.efc_J.any(axis=1)
        _assert_eq(d.efc_force, dx._impl.efc_force[nnz], 'efc_force')
        _assert_attr_eq(d, dx, 'qfrc_constraint')
        _assert_attr_eq(d, dx, 'qacc')

      # both CG and Newton find costs that are nearly the same as MuJoCo, often
      # lower (due to slight differences in the MJX linsearch algorithm)
      mj_cost = cost(d.qacc)
      mjx_cost = cost(dx.qacc)
      self.assertLess(mjx_cost, mj_cost * 1.015)

  def test_no_warmstart(self):
    """Test no warmstart."""
    m = test_util.load_test_file('constraints.xml')
    d = mujoco.MjData(m)
    # significant constraint forces keyframe 2
    mujoco.mj_resetDataKeyframe(m, d, 2)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_WARMSTART
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = jax.jit(mjx.solve)(mx, mjx.put_data(m, d))
    nnz = dx._impl.efc_J.any(axis=1)
    # even without warmstart, newton converges quickly
    _assert_eq(d.efc_force, dx._impl.efc_force[nnz], 'efc_force', tol=2e-4)

  @parameterized.parameters(*ConeType)
  def test_single_iteration(self, cone):
    """Test one Newton iteration matches MuJoCo C on a perturbed state."""
    m = test_util.load_test_file('constraints.xml')
    m.opt.cone = cone
    m.opt.iterations = 1
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ISLAND
    mx = mjx.put_model(m)
    d = mujoco.MjData(m)
    solve = jax.jit(mjx.solve)
    free = 7 if m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE else 0
    mujoco.mj_resetDataKeyframe(m, d, 1)
    d.qpos[free:] += 0.05 * np.sin(248 * np.arange(m.nq - free))
    d.qvel += 0.5 * np.cos(152 * np.arange(m.nv))
    # step to generate warmstart
    mujoco.mj_step(m, d)
    mujoco.mj_forward(m, d)
    dx = solve(mx, mjx.put_data(m, d))
    # linesearch must accept a converged candidate
    # regardless of its derivative's sign
    _assert_eq(d.qacc, dx.qacc, 'qacc')

  def test_sparse(self):
    """Test solver works with sparse mass matrices."""
    m = test_util.load_test_file('constraints.xml')
    m.opt.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
    d = mujoco.MjData(m)
    # significant constraint forces keyframe 2
    mujoco.mj_resetDataKeyframe(m, d, 2)

    mujoco.mj_forward(m, d)

    dx = jax.jit(mjx.solve)(mjx.put_model(m), mjx.put_data(m, d))

    _assert_attr_eq(d, dx, 'qacc')
    _assert_attr_eq(d, dx, 'qfrc_constraint')
    nnz = dx._impl.efc_J.any(axis=1)
    _assert_eq(d.efc_force, dx._impl.efc_force[nnz], 'efc_force')

  def test_quad_frictionloss(self):
    """Test a case with quadratic frictionloss constraints."""
    m = test_util.load_test_file('quadratic_frictionloss.xml')
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)

    dx = jax.jit(mjx.solve)(mjx.put_model(m), mjx.put_data(m, d))

    _assert_attr_eq(d, dx, 'qacc')
    _assert_attr_eq(d, dx, 'qfrc_constraint')
    nnz = dx._impl.efc_J.any(axis=1)
    _assert_eq(d.efc_force, dx._impl.efc_force[nnz], 'efc_force')

  # TODO(taylorhowell): condim=1 with ConeType.ELLIPTIC
  @parameterized.product(condim=(3, 4, 6), cone=tuple(ConeType))
  def test_condim(self, condim, cone):
    """Test contact dimension."""
    m = mujoco.MjModel.from_xml_string(f"""
       <mujoco>
          <worldbody>
            <geom size="0 0 1e-5" type="plane" condim="1"/>
            <body pos="0 0 0.09">
              <freejoint/>
              <geom size="0.1" condim="{condim}"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    m.opt.cone = cone
    solver.solve(mjx.put_model(m), mjx.put_data(m, mujoco.MjData(m)))

  def test_elliptic_no_contacts(self):
    """Elliptic cone with other constraints active but no contacts."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option cone="elliptic"/>
        <worldbody>
          <body>
            <joint type="hinge" range="-1 1" frictionloss="0.1"/>
            <geom size="0.1" contype="0" conaffinity="0"/>
          </body>
        </worldbody>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.qpos[0] = 1.1  # past the limit, so the limit constraint is active
    mujoco.mj_forward(m, d)

    dx = jax.jit(mjx.solve)(mjx.put_model(m), mjx.put_data(m, d))

    _assert_attr_eq(d, dx, 'qacc')
    _assert_attr_eq(d, dx, 'qfrc_constraint')

  def test_elliptic_linesearch_cancellation(self):
    """Elliptic linesearch preserves orthogonal tangential curvature under cancellation."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option cone="elliptic"/>
        <worldbody>
          <geom type="plane" size="1 1 1"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom type="sphere" size="0.1" friction="1 1 1"/>
          </body>
        </worldbody>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    ctx = solver.Context.create(mx, dx)

    # Set u = [0, 1, 2^-13, 0, 0, 0] and search so jv = [0, -1, 0].
    # In float32, 1 + 2^-26 rounds to 1.0, so naive uu + alpha*(2*uv + alpha*vv)
    # vanishes at alpha = 1 and loses the middle-zone curvature.
    eps_perp = np.float32(2.0**-13)
    u = jax.numpy.array([[0.0, 1.0, eps_perp, 0.0, 0.0, 0.0]])
    fri = jax.numpy.ones((1, 6))
    dm = jax.numpy.array([1.0])
    ctx = ctx.replace(
        Jaref=jax.numpy.array([0.0, 1.0, eps_perp]),
        u=u,
        fri=fri,
        dm=dm,
    )
    jv = jax.numpy.array([0.0, -1.0, 0.0])
    quad = jax.numpy.zeros((3, 3))
    quad_gauss = jax.numpy.zeros(3)

    u_tan = u[:, 1:]
    v_tan = jax.numpy.array([[-1.0, 0.0, 0.0, 0.0, 0.0]])
    wedge = (
        u_tan[:, :, None] * v_tan[:, None, :]
        - u_tan[:, None, :] * v_tan[:, :, None]
    )
    det = 0.5 * jax.numpy.sum(jax.numpy.square(wedge), axis=(1, 2))
    vv = jax.numpy.sum(v_tan * v_tan, axis=1)
    v_norm = jax.numpy.sqrt(vv)
    u_par = jax.numpy.sum(u_tan * v_tan, axis=1) / v_norm
    u_perp_sq = det / vv

    pt = solver._LSPoint.create(
        mx,
        dx,
        ctx,
        jax.numpy.array(1.0),
        jv,
        quad,
        quad_gauss,
        u_perp_sq,
        jax.numpy.array([0.0]),
        u_par,
        v_norm,
    )
    np.testing.assert_allclose(pt.cost, 0.5 * eps_perp**2, rtol=1e-5)
    np.testing.assert_allclose(pt.deriv_0, 0.0, atol=1e-7)
    np.testing.assert_allclose(pt.deriv_1, 1.0, rtol=1e-5)

  @parameterized.parameters(1e-6, 1e-12, 1e-17)
  def test_elliptic_hessian_small_tangent(self, t):
    """Elliptic cone Hessian is exact when T^3 < mjMINVAL."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option cone="elliptic" solver="Newton"/>
        <worldbody>
          <geom type="plane" size="1 1 1"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom type="sphere" size="0.1" friction="1 1 1"/>
          </body>
        </worldbody>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    ctx = solver.Context.create(mx, dx)

    # middle zone with tiny tangent t along the first tangent direction
    fri = np.asarray(ctx.fri[0])
    mu = fri[0]
    n = -0.5 * t / mu
    jaref = jax.numpy.array([n / mu, t / fri[1], 0.0])
    ctx = solver._update_constraint(mx, dx, ctx.replace(Jaref=jaref))

    # H = Dm * F * [[1, -mu, 0], [-mu, mu^2, 0], [0, 0, mu^2 - mu*n/t]] * F
    h = np.zeros((3, 3))
    h[0, 0] = 1.0
    h[0, 1] = h[1, 0] = -mu
    h[1, 1] = mu * mu
    h[2, 2] = mu * mu - mu * n / t
    h *= float(ctx.dm[0]) * np.outer(fri[:3], fri[:3])
    np.testing.assert_allclose(ctx.h[0, :3, :3], h, rtol=1e-5, atol=1e-6)

  def test_elliptic_linesearch_zero_tangent_grad(self):
    """Tests finite grad of shifted elliptic line search at zero tangent."""
    mc = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option cone="elliptic" solver="Newton" iterations="1" ls_iterations="2"
                gravity="0 0 -10"/>
        <worldbody>
          <geom type="plane" size="2 2 1"/>
          <body pos="0 0 0.09">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1" friction="1 1 1"/>
          </body>
          <body pos="1 0 0.2">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.02" mass="1" contype="0" conaffinity="0"/>
            <site name="s0"/>
          </body>
          <site name="peg" pos="1.5 0 0.5"/>
          <body pos="2 0 0.2">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.02" mass="1" contype="0" conaffinity="0"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial stiffness="100" springlength="0.1">
            <site site="s0"/>
            <site site="peg" capstan="0.4"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    mxc = mjx.put_model(mc)
    dc = mujoco.MjData(mc)
    mujoco.mj_forward(mc, dc)
    dxc = mjx.put_data(mc, dc)

    def _solve_loss(qf):
      return jp.sum(
          jp.square(mjx.solve(mxc, dxc.replace(qfrc_smooth=qf)).qacc)
      )

    grad_fn = jax.jit(jax.grad(_solve_loss))
    for lat in (0.0, 1.0):
      g_qf = grad_fn(dxc.qfrc_smooth.at[0].set(lat))
      self.assertTrue(
          np.all(np.isfinite(g_qf)), f'lat={lat} grad qfrc_smooth: {g_qf}'
      )

  def test_capstan_block_standalone(self):
    """Tests chain DP projection, Hessian, line table/fallback, and x-AD."""
    rng = np.random.default_rng(123)
    solve1 = jax.jit(solver._capstan_solve_1)
    proj = jax.jit(lambda *a: solver._capstan_project_checked(*a)[:3])
    hess = jax.jit(solver._capstan_hessian_one)
    line_tab = jax.jit(solver._capstan_line_table_one)
    line_ev = jax.jit(solver._capstan_line_eval_one)
    line_ev_wg = jax.jit(
        lambda *a: solver._capstan_line_eval_one(*a, use_while_gate=True)
    )

    # M=1 closed form matches general chain solver
    beta1 = jp.array([0.35])
    up1, dn1 = jp.expm1(beta1), jp.expm1(-beta1)
    w1, c1, r1 = jp.array([0.4, 0.6]), jp.array(25.0), jp.array([0.05])
    sig1 = jp.array([solver._CAP_FREE], dtype=jp.int8)
    for xv in (-10.0, -0.2, 0.3, 12.0):
      x1 = jp.array([xv])
      f_c, cost_c, h_c = solve1(
          beta1[None], up1[None], w1[None], c1[None], r1[None], x1[None]
      )
      f_g, cost_g, sig_g = proj(beta1, dn1, up1, w1, c1, r1, x1, sig1)
      h_g = hess(sig_g, dn1, beta1, w1, c1, r1)
      np.testing.assert_allclose(f_c[0], f_g, atol=1e-5, rtol=1e-5)
      np.testing.assert_allclose(cost_c[0], cost_g, atol=1e-5, rtol=1e-5)
      np.testing.assert_allclose(h_c[0], h_g, atol=1e-5, rtol=1e-5)

    # M=4 (with EQ bend at index 2): Hessian, grad(cost)==-f*, line table
    beta = jp.array([0.25, 0.4, 0.0, 0.3])
    up = jp.where(beta > 0, jp.expm1(beta), 0.0)
    dn = jp.where(beta > 0, jp.expm1(-beta), 0.0)
    w = jp.array([0.15, 0.25, 0.2, 0.15, 0.25])
    c = jp.array(50.0)
    r = jp.array([0.02, 0.05, 0.01, 0.08])
    x0 = jp.array(rng.normal(size=4), dtype=jp.float32) * 2.0
    dx = jp.array(rng.normal(size=4), dtype=jp.float32) * 5.0
    sig0 = jp.zeros(4, dtype=jp.int8)

    f0, s0, sig = proj(beta, dn, up, w, c, r, x0, sig0)
    self.assertEqual(float(f0[2]), 0.0)
    h = hess(sig, dn, beta, w, c, r)
    np.testing.assert_allclose(h, h.T, atol=1e-5)
    self.assertGreaterEqual(
        float(np.linalg.eigvalsh(np.asarray(h)).min()), -1e-5
    )
    grad_s = jax.jit(
        jax.grad(lambda x: proj(beta, dn, up, w, c, r, x, sig0)[1])
    )(x0)
    jf_f = jax.jit(
        jax.jacfwd(lambda x: proj(beta, dn, up, w, c, r, x, sig0)[0])
    )(x0)
    np.testing.assert_allclose(grad_s, -f0, atol=1e-4, rtol=1e-4)
    np.testing.assert_allclose(-jf_f, h, atol=1e-4, rtol=1e-4)

    tab = line_tab(beta, dn, up, w, c, r, x0, dx, sig)
    for alpha in (-1.5, 0.0, 0.1, 0.5, 2.0, 25.0):
      a_j = jp.array(alpha, dtype=jp.float32)
      ds, sp, spp = line_ev(tab, beta, dn, up, w, c, r, x0, dx, a_j)
      ds_w, sp_w, spp_w = line_ev_wg(tab, beta, dn, up, w, c, r, x0, dx, a_j)
      np.testing.assert_array_equal(ds_w, ds)
      np.testing.assert_array_equal(sp_w, sp)
      np.testing.assert_array_equal(spp_w, spp)
      fa, sa, siga = proj(beta, dn, up, w, c, r, x0 + alpha * dx, sig0)
      ha = hess(siga, dn, beta, w, c, r)
      np.testing.assert_allclose(ds, sa - s0, atol=5e-4, rtol=5e-4)
      np.testing.assert_allclose(sp, -jp.dot(dx, fa), atol=5e-4, rtol=5e-4)
      np.testing.assert_allclose(spp, dx @ ha @ dx, atol=5e-4, rtol=5e-4)

  def test_capstan_block_ad(self):
    """Tests clamped-beta grad finiteness and (beta, c, x) AD vs FD."""
    # M=8 at f32 clamp (sum beta = 128), both all-UP (-x8) and all-LO (+x8)
    b8 = jp.full(8, 16.0, dtype=jp.float32)
    w8 = jp.full(9, 1.0 / 9.0, dtype=jp.float32)
    c8 = jp.array(5.0, dtype=jp.float32)
    r8 = jp.ones(8, dtype=jp.float32)
    x8 = jp.array([-120.0, -80.0, -40.0, -20.0, -10.0, -5.0, -2.0, -1.0])
    sig8 = jp.zeros(8, dtype=jp.int8)

    def _cost(b_, w_, c_, r_, x_, s_):
      return solver._capstan_project_checked(
          b_, jp.expm1(-b_), jp.expm1(b_), w_, c_, r_, x_, s_
      )[1]

    grad8 = jax.jit(jax.grad(_cost, argnums=(0, 1, 2, 3, 4)))
    for xv in (x8, -x8):
      for g in grad8(b8, w8, c8, r8, xv, sig8):
        self.assertTrue(np.all(np.isfinite(g)))

    # M=6 f32 log-rescaled face d/dbeta stays finite
    sig_f = jp.array([0, 2, 2, 2, 2, 2], dtype=jp.int8)
    bf = jp.full(6, 14.0, dtype=jp.float32)
    wf = jp.zeros(7, dtype=jp.float32).at[6].set(1.0)
    cf = jp.array(np.exp(-50.0), dtype=jp.float32)
    rf = jp.ones(6, dtype=jp.float32)
    xf = jp.array([-0.5, 0.2, -0.3, 0.4, -0.1, 0.6], dtype=jp.float32)
    gb_f = jax.jit(
        jax.grad(
            lambda b_: jp.sum(
                solver._capstan_face_solve(
                    sig_f, jp.expm1(-b_), b_, wf, cf, rf, xf
                )[1]
            )
        )
    )(bf)
    self.assertTrue(np.all(np.isfinite(gb_f)))

    # M=6 x64 AD matches -f* and central FD wrt (beta, c)
    with jax.enable_x64():
      s_p = jp.zeros(6, dtype=jp.int8)
      bp = jp.full(6, 4.0, dtype=jp.float64)
      wp = jp.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0], dtype=jp.float64)
      cp = jp.array(1e-2, dtype=jp.float64)
      rp = jp.array([1.0, 1.3, 1.6, 1.9, 2.2, 2.5], dtype=jp.float64)
      xp = jp.array([1.0, 50.0, 50.0, -50.0, -50.0, -1.0], dtype=jp.float64)
      cost_jit = jax.jit(_cost)
      gb, _, gc, _, gx = jax.jit(jax.grad(_cost, argnums=(0, 1, 2, 3, 4)))(
          bp, wp, cp, rp, xp, s_p
      )
      fp64 = solver._capstan_project_checked(
          bp, jp.expm1(-bp), jp.expm1(bp), wp, cp, rp, xp, s_p
      )[0]
      np.testing.assert_allclose(gx, -fp64, rtol=1e-10, atol=1e-10)
      dc, db = 1e-7, 1e-6
      fd_c = (
          float(cost_jit(bp, wp, cp + dc, rp, xp, s_p))
          - float(cost_jit(bp, wp, cp - dc, rp, xp, s_p))
      ) / (2.0 * dc)
      np.testing.assert_allclose(float(gc), fd_c, rtol=1e-6)
      fd_b = np.array([
          (
              float(cost_jit(bp.at[k].add(db), wp, cp, rp, xp, s_p))
              - float(cost_jit(bp.at[k].add(-db), wp, cp, rp, xp, s_p))
          )
          / (2.0 * db)
          for k in range(6)
      ])
      np.testing.assert_allclose(gb, fd_b, rtol=1e-5, atol=1e-8)

  @parameterized.parameters('projection', 'hessian', 'line_table')
  def test_capstan_failing_face_ad(self, kind):
    """Tests finite jax.grad on failing faces for projection, Hessian, table."""
    b = jp.array([1.0, 1.0], dtype=jp.float32)
    w = jp.array([1e-3, 0.0, 1.0 - 1e-3], dtype=jp.float32)
    c = jp.array(100.0, dtype=jp.float32)
    x = jp.array([0.0, -1e19], dtype=jp.float32)
    dx = jp.array([0.0, -1e19], dtype=jp.float32)
    sig = jp.array([solver._CAP_LO, solver._CAP_FREE], dtype=jp.int8)
    r_det = jp.array([1e22, 1e20], dtype=jp.float32)
    r_zero = jp.zeros(2, dtype=jp.float32)

    if kind == 'projection':
      def _cost(b_, w_, c_, r_, x_):
        return solver._capstan_project_checked(
            b_, jp.expm1(-b_), jp.expm1(b_), w_, c_, r_, x_, sig
        )[1]
      grad_fn = jax.jit(jax.grad(_cost, argnums=(0, 1, 2, 3, 4)))
      for r, exp_ok in ((r_det, True), (r_zero, False)):
        *_, ok_f = solver._capstan_face_solve(
            sig, jp.expm1(-b), b, w, c, r, x
        )
        self.assertFalse(bool(ok_f))
        *_, ok_p = solver._capstan_project_checked(
            b, jp.expm1(-b), jp.expm1(b), w, c, r, x, sig
        )
        self.assertEqual(bool(ok_p), exp_ok)
        for g in grad_fn(b, w, c, r, x):
          self.assertTrue(np.all(np.isfinite(g)), (r, g))
    elif kind == 'hessian':
      def _hsum(b_, w_, c_, r_):
        return jp.sum(
            solver._capstan_hessian_one(
                sig, jp.expm1(-b_), b_, w_, c_, r_
            )
        )
      grad_fn = jax.jit(jax.grad(_hsum, argnums=(0, 1, 2, 3)))
      for r in (r_det, r_zero):
        h = solver._capstan_hessian_one(
            sig, jp.expm1(-b), b, w, c, r
        )
        np.testing.assert_array_equal(h, 0.0)
        for g in grad_fn(b, w, c, r):
          self.assertTrue(np.all(np.isfinite(g)), (r, g))
    else:
      def _tsum(b_, w_, c_, r_, x_, dx_):
        tab = solver._capstan_line_table_one(
            b_, jp.expm1(-b_), jp.expm1(b_), w_, c_, r_, x_, dx_, sig
        )
        return sum(jp.sum(a) for a in tab[:4])
      grad_fn = jax.jit(jax.grad(_tsum, argnums=(0, 1, 2, 3, 4, 5)))
      for r in (r_det, r_zero):
        tab = solver._capstan_line_table_one(
            b, jp.expm1(-b), jp.expm1(b), w, c, r, x, dx, sig
        )
        self.assertEqual(float(tab[0][1]), 0.0)
        for g in grad_fn(b, w, c, r, x, dx):
          self.assertTrue(np.all(np.isfinite(g)), (r, g))

  @parameterized.product(
      solver_=(mujoco.mjtSolver.mjSOL_NEWTON, mujoco.mjtSolver.mjSOL_CG),
      cone=(mujoco.mjtCone.mjCONE_PYRAMIDAL, mujoco.mjtCone.mjCONE_ELLIPTIC),
  )
  def test_capstan_multi_tendon_contacts(self, solver_, cone):
    """Tests multiple capstan tendons + contacts + scalar frictionloss vs C."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep="0.002" iterations="200" tolerance="1e-10"/>
        <worldbody>
          <geom type="plane" size="5 5 0.1"/>
          <body name="base" pos="0 0 0.25">
            <freejoint/>
            <geom type="box" size="0.2 0.2 0.25" mass="2"/>
            <site name="p_flex" pos="0.15 0 0.15"/>
            <site name="p_ext" pos="-0.15 0 0.15"/>
            <body name="arm" pos="0 0 0.25">
              <joint name="elbow" type="hinge" axis="0 1 0" frictionloss="0.5"/>
              <geom type="capsule" fromto="0 0 0 0 0 0.4" size="0.04" mass="0.5"/>
              <site name="a_flex" pos="0.05 0 0.3"/>
              <site name="a_ext" pos="-0.05 0 0.3"/>
            </body>
          </body>
          <site name="w_flex" pos="0.5 0 0.2"/>
          <site name="w_ext" pos="-0.5 0 0.2"/>
        </worldbody>
        <tendon>
          <spatial name="flexor" stiffness="200" springlength="0.4">
            <site site="w_flex"/>
            <site site="p_flex" capstan="0.4"/>
            <site site="a_flex"/>
          </spatial>
          <spatial name="extensor" stiffness="200" springlength="0.4">
            <site site="w_ext"/>
            <site site="p_ext" capstan="0.3"/>
            <site site="a_ext"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    m.opt.solver = solver_
    m.opt.cone = cone
    d = mujoco.MjData(m)
    d.qpos[2] = 0.245
    d.qvel[6] = 1.2
    mujoco.mj_forward(m, d)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    dx = jax.jit(mjx.forward)(mx, dx)

    if (
        solver_ == mujoco.mjtSolver.mjSOL_CG
        and cone == mujoco.mjtCone.mjCONE_ELLIPTIC
    ):
      # c cg's 3-tier elliptic line search converges tighter than mjx float32 cg
      def total_cost(qacc):
        qacc = np.asarray(qacc, dtype=np.float64)
        dq = qacc - d.qacc_smooth
        mdq = np.zeros(m.nv)
        mujoco.mj_mulM(m, d, mdq, dq)
        jaref = np.zeros(d.nefc)
        mujoco.mj_mulJacVec(m, d, jaref, qacc)
        c_cost = np.zeros(1)
        mujoco.mj_constraintUpdate(m, d, jaref - d.efc_aref, c_cost)
        return float(0.5 * np.dot(dq, mdq) + c_cost[0])

      mj_cost = total_cost(d.qacc)
      mjx_cost = total_cost(dx.qacc)
      self.assertLess(mjx_cost, mj_cost * 1.015)
    else:
      tol = 2e-3 if solver_ == mujoco.mjtSolver.mjSOL_CG else 5e-4
      _assert_attr_eq(d, dx, 'qacc', tol=tol)
      if solver_ == mujoco.mjtSolver.mjSOL_CG:
        # load-scaled floor for zero-valued symmetric axes under f32 cg
        atol = 3e-4 * float(np.max(np.abs(d.qfrc_constraint)))
        np.testing.assert_allclose(
            dx.qfrc_constraint,
            d.qfrc_constraint,
            err_msg='mismatch: qfrc_constraint',
            rtol=tol * 10,
            atol=atol,
        )
      else:
        _assert_attr_eq(d, dx, 'qfrc_constraint', tol=tol)

  @parameterized.parameters(3, 5, 8)
  def test_capstan_multibend_parity(self, m_bends):
    """Tests M=3, 5, 8 multi-bend chains vs C in +, -, and rest regimes."""
    mu = 0.1 if m_bends == 8 else 0.15
    sites_xml = []
    path_xml = ['<site site="s0"/>']
    for i in range(1, m_bends + 1):
      x = 0.2 * i
      y = 0.1 if i % 2 == 1 else 0.0
      sites_xml.append(f'<site name="p{i}" pos="{x} {y} 0"/>')
      path_xml.append(f'<site site="p{i}" capstan="{mu}"/>')
    path_xml.append('<site site="s1"/>')
    xend = 0.2 * (m_bends + 1)
    yend = 0.1 if (m_bends + 1) % 2 == 1 else 0.0
    l0 = (m_bends + 1) * np.hypot(0.2, 0.1)
    springlen = l0 - 0.2
    xml = f"""
      <mujoco>
        <option timestep="0.001" gravity="0 0 0" iterations="100"
                tolerance="1e-10"/>
        <worldbody>
          <body name="b0" pos="0 0 0">
            <joint name="j0" type="slide" axis="-1 0 0"/>
            <geom size="0.02" mass="1"/>
            <site name="s0" pos="0 0 0"/>
          </body>
          {''.join(sites_xml)}
          <body name="b1" pos="{xend} {yend} 0">
            <joint name="j1" type="slide" axis="1 0 0"/>
            <geom size="0.02" mass="1"/>
            <site name="s1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="{springlen}"
                   solreffriction="0.002 1"
                   solimpfriction="0.99 0.999 0.0001">
            {''.join(path_xml)}
          </spatial>
        </tendon>
      </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    mx = mjx.put_model(m)
    fwd = jax.jit(mjx.forward)
    d = mujoco.MjData(m)

    for direction in (1, -1, 0):
      mujoco.mj_resetData(m, d)
      if direction != 0:
        d.qvel[:] = [-2.0 * direction, 2.0 * direction]
        d.qfrc_applied[:] = [-1000.0 * direction, 1000.0 * direction]
      dx = mjx.put_data(m, d)
      mujoco.mj_forward(m, d)
      dx = fwd(mx, dx)
      tol = 5e-4
      _assert_attr_eq(d, dx, 'qacc', tol=tol)
      _assert_attr_eq(d, dx, 'qfrc_constraint', tol=tol)

  def _make_capstan_ref_xml(self, reversed_path: bool, ref: str) -> str:
    path = [
        '<site site="s0"/>',
        '<site site="p1" capstan="0.25"/>',
        '<site site="p2" capstan="0.35"/>',
        '<site site="s1"/>',
    ]
    if reversed_path:
      path.reverse()
    return f"""
      <mujoco>
        <option gravity="0 0 0" tolerance="1e-10"/>
        <worldbody>
          <body pos="-1 0 0">
            <joint type="slide" axis="-1 0 0"/>
            <geom size="0.05" mass="1"/>
            <site name="s0"/>
          </body>
          <site name="p1" pos="-0.3 0.5 0"/>
          <site name="p2" pos="0.4 -0.4 0"/>
          <body pos="1.2 0.2 0">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.05" mass="1.5"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial stiffness="400" springlength="1.0" tensionref="{ref}">
            {chr(10).join('            ' + s for s in path).lstrip()}
          </spatial>
        </tendon>
      </mujoco>
    """

  @parameterized.parameters('mean', 'first', 'last')
  def test_capstan_tensionref(self, ref):
    """Tests tensionref modes (mean, first, last) vs C and mean reversal."""
    m = mujoco.MjModel.from_xml_string(self._make_capstan_ref_xml(False, ref))
    d = mujoco.MjData(m)
    d.qvel[:] = [-0.8, 1.1]
    d.qfrc_applied[:] = [-50.0, 120.0]
    dx = jax.jit(mjx.forward)(mjx.put_model(m), mjx.put_data(m, d))
    mujoco.mj_forward(m, d)
    _assert_attr_eq(d, dx, 'qacc', tol=5e-4)

    if ref == 'mean':
      m_rev = mujoco.MjModel.from_xml_string(
          self._make_capstan_ref_xml(True, 'mean')
      )
      d_rev = mujoco.MjData(m_rev)
      d_rev.qvel[:] = [-0.8, 1.1]
      d_rev.qfrc_applied[:] = [-50.0, 120.0]
      dx_rev = jax.jit(mjx.forward)(
          mjx.put_model(m_rev), mjx.put_data(m_rev, d_rev)
      )
      np.testing.assert_allclose(dx.qacc, dx_rev.qacc, atol=1e-4, rtol=1e-4)

  def test_capstan_zeroslip_cable_and_vmap(self):
    """Tests zero-slip bend, cable slack/taut, vmap, and runtime edits."""
    def _one_peg_xml(left_xml, gravity, s1_axis, spatial_attrs):
      return f"""
        <mujoco>
          <option gravity="{gravity}"/>
          <worldbody>
            {left_xml}
            <site name="peg" pos="0 0 1"/>
            <body pos="1 0 0">
              <joint type="slide" axis="{s1_axis}"/>
              <geom size="0.05" mass="1"/>
              <site name="s1"/>
            </body>
          </worldbody>
          <tendon>
            <spatial {spatial_attrs}>
              <site site="s0"/>
              <site site="peg" capstan="0.5"/>
              <site site="s1"/>
            </spatial>
          </tendon>
        </mujoco>
      """

    # Zero-slip bend inside a single-bend tendon matches C dropping the row
    m_zs = mujoco.MjModel.from_xml_string(
        _one_peg_xml(
            '<site name="s0" pos="-1 0 0"/>',
            '0 0 -10',
            '0 0 -1',
            'stiffness="500" springlength="2.0" tensionref="last"',
        )
    )
    d_zs = mujoco.MjData(m_zs)
    dx_zs = jax.jit(mjx.forward)(mjx.put_model(m_zs), mjx.put_data(m_zs, d_zs))
    mujoco.mj_forward(m_zs, d_zs)
    _assert_attr_eq(d_zs, dx_zs, 'qacc', tol=1e-4)
    np.testing.assert_array_equal(dx_zs._impl.efc_force, 0.0)

    # Cable slack -> Tref=0 (zero friction), taut -> active, plus vmap
    body0 = (
        '<body pos="-1 0 0">'
        '<joint type="slide" axis="-1 0 0"/>'
        '<geom size="0.05" mass="1"/>'
        '<site name="s0"/>'
        '</body>'
    )
    m_cab = mujoco.MjModel.from_xml_string(
        _one_peg_xml(
            body0,
            '0 0 0',
            '1 0 0',
            'stiffness="500" damping="5" springlength="0 3.0"',
        )
    )
    mx_cab = mjx.put_model(m_cab)
    dx_base = mjx.make_data(m_cab)
    qpos_batch = jp.array([[0.0, 0.0], [0.0, 0.5]])
    qvel_batch = jp.array([[0.0, 1.0], [0.0, 1.0]])
    dx_batch = jax.vmap(
        lambda qp, qv: dx_base.replace(qpos=qp, qvel=qv)
    )(qpos_batch, qvel_batch)
    fwd_batch = jax.jit(jax.vmap(mjx.forward, in_axes=(None, 0)))
    dx_out = fwd_batch(mx_cab, dx_batch)
    np.testing.assert_allclose(dx_out._impl.efc_force[0], 0.0, atol=1e-7)
    self.assertGreater(float(jp.abs(dx_out._impl.efc_force[1, 0])), 1.0)

    # Runtime wrap_capstan edit to 0 disables friction without recompiling
    mx_zero = mx_cab.tree_replace(
        {'_impl.wrap_capstan': jp.zeros_like(mx_cab._impl.wrap_capstan)}
    )
    dx_zero = fwd_batch(mx_zero, dx_batch)
    np.testing.assert_allclose(dx_zero._impl.efc_force, 0.0, atol=1e-7)

  def test_capstan_while_gate_vmap(self):
    """Tests use_while_gate vmap and jacfwd parity on mixed shifted lanes."""
    bv = jp.array([0.25 * np.pi, 0.25 * np.pi], dtype=jp.float32)
    dnv = jp.expm1(-bv)
    wv = jp.array([0.32137443, 0.35725114, 0.32137443], dtype=jp.float32)
    rv = jp.array([1e-4, 1e-4], dtype=jp.float32)
    sigv = jp.array([solver._CAP_FREE, solver._CAP_LO], dtype=jp.int8)
    cv = jp.array(100.0, dtype=jp.float32)
    eb = float(np.exp(0.25 * np.pi))
    sl = (
        float(wv[0]) * (1.0 - 1.0 / eb)
        / float(wv[0] + wv[1] + wv[2] / eb)
    )

    def _run(xs_, wg, dt=jp.float32):
      b, w, c, r = (v.astype(dt) for v in (bv, wv, cv, rv))
      return jax.vmap(
          lambda x_: solver._capstan_face_solve(
              sigv, jp.expm1(-b), b, w, c, r, x_.astype(dt), use_while_gate=wg
          )
      )(xs_)

    xs_shift = jp.array(
        [[0.1, 0.1], [sl * 1e3, 1e3], [sl * 1e5, 1e5], [sl * 1e6, 1e6]],
        jp.float32,
    )
    xs_plain = jp.array([[0.1, 0.1], [0.2, -0.3], [-0.4, 0.5]], jp.float32)
    out_c = jax.jit(lambda x_: _run(x_, False))(xs_plain)
    out_w = jax.jit(lambda x_: _run(x_, True))(xs_plain)
    for a_c, a_w in zip(out_c[:4], out_w[:4]):
      np.testing.assert_allclose(a_w, a_c, rtol=1e-6, atol=1e-5)
    for a_c, a_w in zip(out_c[4:], out_w[4:]):
      np.testing.assert_array_equal(a_w, a_c)

    # Shifted lanes run _do_shift behind a while_loop barrier (vs inlined cond
    # under vmap); 1-ULP XLA differences scale as 1/r (~50 N at 1e6), so verify
    # unshifted/1e3 parity, f64 parity across all lanes, and equilibrium.
    out_c = jax.jit(lambda x_: _run(x_, False))(xs_shift)
    out_w = jax.jit(lambda x_: _run(x_, True))(xs_shift)
    for a_c, a_w in zip(out_c[:4], out_w[:4]):
      np.testing.assert_allclose(a_w[0], a_c[0], rtol=1e-6, atol=1e-5)
      np.testing.assert_allclose(a_w[:2], a_c[:2], atol=1.0)
    for a_c, a_w in zip(out_c[4:], out_w[4:]):
      np.testing.assert_array_equal(a_w, a_c)
    np.testing.assert_allclose(out_w[2], out_c[2], rtol=1e-5, atol=1e-5)
    for out in (out_c, out_w):
      t, f, nu = out[0], out[1], out[2]
      np.testing.assert_allclose(t @ wv, cv, atol=1e-2)
      np.testing.assert_allclose(f, t[:, 1:] - t[:, :-1], atol=1e-2)
      np.testing.assert_allclose(f[:, 1], dnv[1] * t[:, 1], atol=1e-2)
      g = rv * f + xs_shift
      np.testing.assert_allclose(g[:, 0], -nu * wv[0], rtol=1e-6, atol=1e-6)
      np.testing.assert_allclose(
          g[:, 0] + dnv[1] * g[:, 1],
          nu * (wv[1] + wv[2] / eb),
          rtol=1e-6,
          atol=1e-6,
      )
    with jax.enable_x64():
      o64_c = jax.jit(lambda x_: _run(x_, False, jp.float64))(xs_shift)
      o64_w = jax.jit(lambda x_: _run(x_, True, jp.float64))(xs_shift)
      self.assertTrue(np.all(o64_c[5]))
      for a_c, a_w in zip(o64_c[:4], o64_w[:4]):
        np.testing.assert_allclose(a_w, a_c, rtol=1e-7, atol=1e-4)
      for a_c, a_w in zip(o64_c[4:], o64_w[4:]):
        np.testing.assert_array_equal(a_w, a_c)

    x_mix = jp.array([[0.1, 0.1], [sl * 1e3, 1e3]], dtype=jp.float32)
    j_fn = lambda wg: jax.jit(
        jax.jacfwd(lambda xs_: sum(jp.sum(z) for z in _run(xs_, wg)[:3]))
    )(x_mix)
    np.testing.assert_allclose(j_fn(True), j_fn(False), rtol=1e-5, atol=1e-5)

  def test_capstan_zeroslip_multibend(self):
    """Zero-slip bend inside an active multi-bend tendon stays coupled."""
    # V-path: at q=0 peg0 has Jslip[0]=0 (strict min of L1+L2), theta0=pi/4,
    # theta1=pi/2. With beta=[2.0, 0.5] and Tref=100 ("first"), peg0 still
    # boosts T_1 <= e^2 * T_0 so 100 N (+x) is held continuous across q=0
    # (~-90 N) instead of slipping at -27.8 N. In 1D, 1 Newton step with exact
    # capstan line search reaches the minimum and enables reverse-mode AD.
    mu0 = 2.0 / (np.pi / 4.0)
    mu1 = 0.5 / (np.pi / 2.0)
    m = mujoco.MjModel.from_xml_string(f"""
      <mujoco>
        <option gravity="0 0 0" solver="Newton" integrator="Euler"
                iterations="1">
          <flag warmstart="disable"/>
        </option>
        <worldbody>
          <site name="site0" pos="0 1 0"/>
          <site name="peg0" pos="0 0 0"/>
          <site name="site1" pos="2 0 0"/>
          <body name="peg1_body" pos="1 -1 0">
            <joint name="jx" type="slide" axis="1 0 0"/>
            <geom type="sphere" size="0.05" mass="1"/>
            <site name="peg1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="ten" tensionref="first">
            <site site="site0"/>
            <site site="peg0" capstan="{mu0:.12f}"/>
            <site site="peg1" capstan="{mu1:.12f}"/>
            <site site="site1"/>
          </spatial>
        </tendon>
        <actuator>
          <motor tendon="ten" gear="1"/>
        </actuator>
      </mujoco>
    """)
    mx = mjx.put_model(m)
    d0 = mjx.make_data(mx)

    def _fwd(qpos):
      d_c = d0.replace(
          qpos=qpos,
          ctrl=jp.array([-100.0]),
          qfrc_applied=jp.array([100.0]),
      )
      return mjx.forward(mx, d_c)

    fwd_fn = jax.jit(_fwd)
    dx0 = fwd_fn(jp.array([0.0]))
    dx_p = fwd_fn(jp.array([1e-4]))
    self.assertEqual(float(dx0._impl.ten_Jslip[0, 0]), 0.0)
    np.testing.assert_allclose(
        float(dx0.qfrc_constraint[0]),
        float(dx_p.qfrc_constraint[0]),
        atol=0.5,
    )
    self.assertAlmostEqual(float(dx0.qfrc_constraint[0]), -90.0, delta=0.5)

    # Share one jitted value_and_grad at q=0 for AD and all-zero-slip checks
    def _ctx_loss(cap_beta, efc_j, qacc):
      d_c = dx0.tree_replace({
          '_impl.cap_beta': cap_beta,
          '_impl.efc_J': efc_j,
          'qacc': qacc,
      })
      ctx = solver.Context.create(mx, d_c, grad=False)
      return jp.sum(jp.square(ctx.qfrc_constraint)), ctx.efc_force

    ctx_vg = jax.jit(
        jax.value_and_grad(_ctx_loss, argnums=(0, 1, 2), has_aux=True)
    )
    (_, f_act), grads_act = ctx_vg(
        dx0._impl.cap_beta, dx0._impl.efc_J, dx0.qacc
    )
    self.assertTrue(np.all(np.isfinite(f_act)))
    for g in grads_act:
      self.assertTrue(np.all(np.isfinite(g)), g)
    (_, f_zero), grads_zero = ctx_vg(
        dx0._impl.cap_beta, jp.zeros_like(dx0._impl.efc_J), dx0.qacc_smooth
    )
    np.testing.assert_array_equal(f_zero, 0.0)
    for g in grads_zero:
      self.assertTrue(np.all(np.isfinite(g)), g)

  def test_capstan_mean_fast_slip_cancellation(self):
    """Gated nu-shift removes f32 cancellation on tensionref='mean'."""
    b_val = 0.25 * np.pi
    e_b = np.exp(b_val)
    w_np = np.array([0.32137443, 0.35725114, 0.32137443], dtype=np.float32)
    b2 = jp.array([b_val, b_val], dtype=jp.float32)
    w2 = jp.array(w_np, dtype=jp.float32)
    c2 = jp.array(100.0, dtype=jp.float32)
    r_eq = jp.array([1e-4, 1e-4], dtype=jp.float32)
    sig_lo = jp.array([0, 2], dtype=jp.int8)
    slope_lo = (
        float(w_np[0]) * (1.0 - 1.0 / e_b)
        / float(w_np[0] + w_np[1] + w_np[2] / e_b)
    )

    # Reverse-mode jax.grad through active nu0 shift matches central FD
    def _face_loss(beta_a, w_a, c_a, r_a, x_a):
      _, f_s, nu_s, _, _, _ = solver._capstan_face_solve(
          sig_lo, jp.expm1(-beta_a), beta_a, w_a, c_a, r_a, x_a
      )
      return f_s[0] + 0.1 * f_s[1] + 1e-6 * nu_s

    x_g = jp.array([slope_lo * 1e3, 1e3], dtype=jp.float32)
    grads = jax.jit(jax.grad(_face_loss, argnums=(0, 1, 2, 3, 4)))(
        b2, w2, c2, r_eq, x_g
    )
    for g in grads:
      self.assertTrue(np.all(np.isfinite(g)), g)

    def _loss_c(beta1, c_val):
      u2 = np.exp(-beta1)
      r0, d1 = 1e-4, u2 - 1.0
      a_m = np.array([
          [r0, -r0, w_np[0]],
          [-r0, r0 * (1.0 + d1 * d1), w_np[1] + w_np[2] * u2],
          [w_np[0], w_np[1] + w_np[2] * u2, 0.0],
      ])
      rhs = np.array([x_g[0], -x_g[0] - x_g[1] * d1, c_val], dtype=np.float64)
      t0_e, t1_e, nu_e = np.linalg.solve(a_m, rhs)
      return (t1_e - t0_e) + 0.1 * d1 * t1_e - 1e-6 * nu_e

    eps_b = 1e-3
    fd_b1 = (_loss_c(b_val + eps_b, 100.0) - _loss_c(b_val - eps_b, 100.0)) / (
        2.0 * eps_b
    )
    fd_c = (_loss_c(b_val, 101.0) - _loss_c(b_val, 99.0)) / 2.0
    np.testing.assert_allclose(float(grads[0][1]), fd_b1, rtol=1e-2)
    np.testing.assert_allclose(float(grads[2]), fd_c, rtol=1e-3)

    # End-to-end 2-cylinder repro at qv2=100, 2000, 5000 rad/s (Euler, Newton)
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option integrator="Euler" solver="Newton" gravity="0 0 0"/>
        <worldbody>
          <site name="a" pos="0 0 0"/>
          <body name="m1" pos="0.08 0 0.5">
            <joint type="hinge" axis="0 1 0"/>
            <geom name="g1" type="cylinder" size="0.08 0.02" euler="90 0 0"
                  mass="1" contype="0" conaffinity="0"/>
          </body>
          <site name="ss1" pos="0.08 0 0.65"/>
          <body name="m2" pos="0.58 0 0.5">
            <joint type="hinge" axis="0 1 0"/>
            <geom name="g2" type="cylinder" size="0.08 0.02" euler="90 0 0"
                  mass="1" contype="0" conaffinity="0"/>
          </body>
          <site name="ss2" pos="0.58 0 0.65"/>
          <site name="c" pos="0.66 0 0"/>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="2000"
                   springlength="0 1.7013274122871834" tensionref="mean"
                   solreffriction="0.004 1"
                   solimpfriction="0.999 0.999 0.001">
            <site site="a"/>
            <geom geom="g1" sidesite="ss1" capstan="0.5"/>
            <geom geom="g2" sidesite="ss2" capstan="0.5"/>
            <site site="c"/>
          </spatial>
        </tendon>
      </mujoco>
    """)
    d_ref = mujoco.MjData(m)
    mujoco.mj_forward(m, d_ref)
    eb_m = float(np.exp(d_ref.cap_beta[1]))
    wm2 = float(d_ref.cap_weight[1])
    wm1 = float(d_ref.cap_weight[0]) - wm2
    wm0 = 1.0 - float(d_ref.cap_weight[0])
    sl = wm0 * (1.0 - 1.0 / eb_m) / (wm0 + wm1 + wm2 / eb_m)
    mx = mjx.put_model(m)
    d0 = mjx.make_data(mx)
    fwd = jax.jit(lambda qv: mjx.forward(mx, d0.replace(qvel=qv)))
    for qv2 in (100.0, 2000.0, 5000.0):
      dx = fwd(jp.array([sl * qv2, qv2], dtype=jp.float32))
      f0, f1 = float(dx._impl.efc_force[0]), float(dx._impl.efc_force[1])
      tref = float(dx._impl.ten_tref[0])
      wf = (
          float(dx._impl.cap_weight[0]) * f0
          + float(dx._impl.cap_weight[1]) * f1
      )
      t1, t2 = tref - wf + f0, tref - wf + f0 + f1
      rv = max(t1 / (eb_m * t2) - 1.0, t2 / (eb_m * t1) - 1.0)
      self.assertLess(rv, 1e-5, f'qv2={qv2} f=[{f0},{f1}] rv={rv}')

  @parameterized.parameters('first', 'last')
  def test_capstan_cg_large_cost_linesearch(self, tr):
    """Shifted line-search cost avoids f32 ULP loss on large-cost CG steps."""
    wb = [
        '<body pos="0 0 0.3"><joint type="slide" axis="1 0 0"/>'
        '<geom type="box" size="0.04 0.04 0.04" mass="0.5"/>'
        '<site name="s0"/></body>'
    ]
    path = ['<site site="s0"/>']
    mu_list = [10.0, 12.0, 14.0, 16.0, 16.0, 14.0, 12.0, 10.0]
    for k in range(8):
      x = 0.25 * (k + 1)
      y = 0.15 if k % 2 == 0 else -0.15
      wb.append(
          f'<body pos="{x:.3f} {y:.3f} 0.3">'
          '<joint type="slide" axis="0 1 0" stiffness="80" damping="1"/>'
          '<geom type="sphere" size="0.02" mass="0.2"/>'
          f'<site name="sb{k}"/></body>'
      )
      path.append(f'<site site="sb{k}" capstan="{mu_list[k]}"/>')
    wb.append(
        '<body pos="2.250 0 0.3"><joint type="slide" axis="1 0 0"/>'
        '<geom type="box" size="0.04 0.04 0.04" mass="0.5"/>'
        '<site name="s1"/></body>'
    )
    path.append('<site site="s1"/>')
    xml = f"""<mujoco>
      <option timestep="0.002" integrator="Euler" solver="CG"
              iterations="50" ls_iterations="15" tolerance="1e-6">
        <flag contact="disable"/>
      </option>
      <worldbody>{''.join(wb)}</worldbody>
      <tendon>
        <spatial stiffness="150" damping="1" springlength="0.1"
                 tensionref="{tr}">{''.join(path)}</spatial>
      </tendon>
    </mujoco>"""
    mjm = mujoco.MjModel.from_xml_string(xml)
    mjd = mujoco.MjData(mjm)
    mjd.qfrc_applied[0] = -250.0
    mjd.qfrc_applied[9] = 80.0
    mx = mjx.put_model(mjm)
    dx = mjx.make_data(mjm)
    qf = np.zeros(mjm.nv, dtype=np.float32)
    qf[0], qf[9] = -250.0, 80.0
    dx = dx.replace(qfrc_applied=jp.array(qf))
    step_fn = jax.jit(mjx.step)
    for _ in range(15):
      mujoco.mj_step(mjm, mjd)
      dx = step_fn(mx, dx)
    np.testing.assert_allclose(dx.qpos, mjd.qpos, atol=1e-3, rtol=1e-3)
    np.testing.assert_allclose(dx.qacc, mjd.qacc, atol=1.0, rtol=5e-3)

  def test_capstan_geom_hold_slip_sheave(self):
    """Tests fixed cylinder hold/slip and hinged sheave parity vs C."""
    mu, r = 0.5, 0.2
    exact_ratio = float(np.exp(mu * np.pi))

    def _cyl_xml(
        cyl_xml, gravity, integ, axis, m1, stiff, damp, rest, mu_v, act=''
    ):
      return f"""
        <mujoco>
          <option timestep="0.001" gravity="{gravity}" integrator="{integ}"
                  solver="Newton" iterations="50"/>
          <worldbody>
            {cyl_xml}
            <site name="side" pos="0 0.5 0"/>
            <body name="b0" pos="{-r} -1 0">
              <joint name="j0" type="slide" axis="{axis}"/>
              <geom size="0.02" mass="1"/>
              <site name="s0"/>
            </body>
            <body name="b1" pos="{r} -1 0">
              <joint name="j1" type="slide" axis="{axis}"/>
              <geom size="0.02" mass="{m1}"/>
              <site name="s1"/>
            </body>
          </worldbody>
          <tendon>
            <spatial stiffness="{stiff}" damping="{damp}"
                     springlength="0 {rest}" solreffriction="0.004 1"
                     solimpfriction="0.99 0.999 0.0001">
              <site site="s0"/>
              <geom geom="cyl" sidesite="side" capstan="{mu_v}"/>
              <site site="s1"/>
            </spatial>
          </tendon>
          {act}
        </mujoco>
      """

    m_cyl = mujoco.MjModel.from_xml_string(
        _cyl_xml(
            f'<geom name="cyl" type="cylinder" size="{r} 0.2"/>',
            '0 0 0', 'implicitfast', '0 -1 0', 1, 5000, 20,
            2.0 + r * np.pi - 0.005, mu,
            '<actuator><general joint="j0"/><general joint="j1"/></actuator>',
        )
    )
    mx_cyl = mjx.put_model(m_cyl)
    step_cyl = jax.jit(mjx.step)
    for ratio in (0.95 * exact_ratio, 1.15 * exact_ratio):
      d = mujoco.MjData(m_cyl)
      d.ctrl[:] = [10.0, 10.0 * ratio]
      dx = mjx.put_data(m_cyl, d)
      for _ in range(35):
        mujoco.mj_step(m_cyl, d)
        dx = step_cyl(mx_cyl, dx)
      _assert_attr_eq(d, dx, 'qpos', tol=2e-3)
      _assert_attr_eq(d, dx, 'qvel', tol=2e-2)

    # Runtime wrap_capstan zeroing on a geom disables friction cleanly
    mx_zero = mx_cyl.tree_replace(
        {'_impl.wrap_capstan': jp.zeros_like(mx_cyl._impl.wrap_capstan)}
    )
    dx_zero = jax.jit(mjx.forward)(mx_zero, dx)
    np.testing.assert_allclose(dx_zero._impl.efc_force, 0.0, atol=1e-7)

    # Hinged sheave: free, dragging, and braked bearing parity vs C
    for bear_floss, mu_s in ((0.0, 0.5), (0.6, 0.5), (50.0, 0.15)):
      sheave = (
          '<body name="sheave">'
          '<inertial pos="0 0 0" mass="1" diaginertia="0.025 0.025 0.04"/>'
          f'<joint type="hinge" axis="0 0 1" frictionloss="{bear_floss}" '
          'solreffriction="0.004 1" solimpfriction="0.99 0.999 0.0001"/>'
          f'<geom name="cyl" type="cylinder" size="{r} 0.1"/>'
          '</body>'
      )
      m_sh = mujoco.MjModel.from_xml_string(
          _cyl_xml(
              sheave, '0 -9.81 0', 'Euler', '0 1 0', 2, 10000, 10,
              2.0 + r * np.pi, mu_s,
          )
      )
      d_sh = mujoco.MjData(m_sh)
      mx_sh = mjx.put_model(m_sh)
      dx_sh = mjx.put_data(m_sh, d_sh)
      step_sh = jax.jit(mjx.step)
      for _ in range(35):
        mujoco.mj_step(m_sh, d_sh)
        dx_sh = step_sh(mx_sh, dx_sh)
      _assert_attr_eq(d_sh, dx_sh, 'qpos', tol=3e-3)
      _assert_attr_eq(d_sh, dx_sh, 'qvel', tol=3e-2)

  def test_capstan_geom_liftoff_and_vmap(self):
    """Tests 3-idler wrapping-chain lift-off parity, mixed vmap, and rollout."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option timestep="0.002" gravity="0 0 0" integrator="implicitfast"
                solver="Newton" tolerance="1e-8" iterations="50"/>
        <worldbody>
          <body name="b0" pos="-1.0 0 0">
            <joint type="slide" axis="-1 0 0"/>
            <geom size="0.03" mass="1"/>
            <site name="s0"/>
          </body>
          <geom name="id0" type="cylinder" pos="-0.4 0.25 0" size="0.1 0.2"/>
          <site name="side0" pos="-0.4 0.45 0"/>
          <body name="mid" pos="0 0.25 0">
            <joint name="mid_y" type="slide" axis="0 1 0"/>
            <geom name="id1" type="cylinder" size="0.1 0.2" mass="1"/>
          </body>
          <site name="side1" pos="0 0.55 0"/>
          <geom name="id2" type="cylinder" pos="0.4 0.25 0" size="0.1 0.2"/>
          <site name="side2" pos="0.4 0.45 0"/>
          <body name="b1" pos="1.0 0 0">
            <joint type="slide" axis="1 0 0"/>
            <geom size="0.03" mass="1"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="2000" damping="10"
                   springlength="0 2.0"
                   solreffriction="0.004 1"
                   solimpfriction="0.99 0.999 0.0001 0.5 2">
            <site site="s0"/>
            <geom geom="id0" sidesite="side0" capstan="0.3"/>
            <geom geom="id1" sidesite="side1" capstan="0.4"/>
            <geom geom="id2" sidesite="side2" capstan="0.3"/>
            <site site="s1"/>
          </spatial>
        </tendon>
        <actuator>
          <general joint="mid_y" gear="1"/>
        </actuator>
      </mujoco>
    """)
    mx = mjx.put_model(m)
    dx_base = mjx.make_data(m)

    # Mixed batch: world 0 all wrapped, world 1 middle lifted off,
    # world 2 middle strongly wrapped, world 3 middle far lifted off
    mid_ys = [0.12, -0.35, 0.20, -0.50]
    qpos_b = np.zeros((len(mid_ys), m.nq))
    qvel_b = np.zeros((len(mid_ys), m.nv))
    qfrc_b = np.zeros((len(mid_ys), m.nv))
    for i, y in enumerate(mid_ys):
      qpos_b[i, 1] = y
      qvel_b[i] = [-0.2, 0.0, 0.6]
      qfrc_b[i] = [10.0, 0.0, 40.0]

    dx_b = jax.vmap(
        lambda qp, qv, qf: dx_base.replace(
            qpos=qp, qvel=qv, qfrc_applied=qf
        )
    )(jp.array(qpos_b), jp.array(qvel_b), jp.array(qfrc_b))
    dx_out = jax.jit(jax.vmap(mjx.forward, in_axes=(None, 0)))(mx, dx_b)

    for i in range(len(mid_ys)):
      d = mujoco.MjData(m)
      d.qpos[:] = qpos_b[i]
      d.qvel[:] = qvel_b[i]
      d.qfrc_applied[:] = qfrc_b[i]
      mujoco.mj_forward(m, d)
      _assert_eq(d.qacc, dx_out.qacc[i], f'qacc[{i}]', tol=5e-3)
      _assert_eq(d.cap_beta, dx_out._impl.cap_beta[i], f'cap_beta[{i}]', tol=5e-4)
      if mid_ys[i] < 0:
        self.assertEqual(float(dx_out._impl.cap_beta[i, 1]), 0.0)
        self.assertEqual(float(dx_out._impl.efc_force[i, 1]), 0.0)
        np.testing.assert_array_equal(dx_out._impl.efc_J[i, 1], 0.0)

    # Dynamic lift-off -> re-wrap multi-step rollout matches C
    d = mujoco.MjData(m)
    d.qpos[1] = 0.08
    d.qvel[1] = -2.0
    d.qfrc_applied[:] = [10.0, 0.0, 35.0]
    dx = mjx.put_data(m, d)
    step_fn = jax.jit(mjx.step)
    saw_wrapped, saw_lifted = False, False
    for s in range(60):
      ctrl = 25.0 if s >= 25 else -15.0
      d.ctrl[0] = ctrl
      dx = dx.replace(ctrl=jp.array([ctrl]))
      mujoco.mj_step(m, d)
      dx = step_fn(mx, dx)
      b1 = float(dx._impl.cap_beta[1])
      saw_wrapped |= b1 > 0.01
      saw_lifted |= b1 == 0.0
    self.assertTrue(saw_wrapped and saw_lifted)
    _assert_attr_eq(d, dx, 'qpos', tol=3e-3)
    _assert_attr_eq(d, dx, 'qvel', tol=3e-2)

  def test_capstan_staged_solve(self):
    m = mujoco.MjModel.from_xml_string("""<mujoco><default><geom size=".05"
      contype="0" conaffinity="0"/></default><worldbody><body pos="-.5 0 .5">
      <joint type="slide" axis="0 0 1"/><geom mass="1"/><site name="s0"/></body>
      <site name="p0" pos="0 0 1"/><body pos=".5 0 .5"><joint type="slide"
      axis="0 0 1"/><geom mass=".2"/><site name="s1"/></body></worldbody><tendon
      ><spatial stiffness="200" damping="5" springlength=".1"><site site="s0"/>
      <site site="p0" capstan=".4"/><site site="s1"/></spatial></tendon>
      </mujoco>""")
    mx, d0 = mjx.put_model(m), mjx.make_data(m)
    dx_b = jax.vmap(lambda q, v: d0.replace(qpos=q, qvel=v, qacc_warmstart=(
        jp.zeros_like(d0.qacc))).tree_replace({'_impl.ten_tref': jp.full(
        m.ntendon, -999.0)}))(jp.array([[0.0, 0.0], [0.15, -0.1]]),
        jp.array([[0.0, 0.0], [1.2, -0.8]]))
    df = jax.jit(jax.vmap(mjx.forward, in_axes=(None, 0)))(mx, dx_b)
    ds = jax.jit(jax.vmap(lambda d: mjx.solve(mx, mjx.fwd_acceleration(
        mx, mjx.fwd_actuation(mx, mjx.fwd_velocity(mx, mjx.fwd_position(mx, d)))
    ))))(dx_b)
    self.assertTrue(np.all(np.asarray(df._impl.ten_tref) > 1.0))
    self.assertGreater(float(np.min(np.abs(ds._impl.efc_force))), 1.0)
    for xs, xf in ((ds._impl.ten_tref, df._impl.ten_tref),
                   (ds._impl.efc_force, df._impl.efc_force),
                   (ds.qacc, df.qacc)):
      np.testing.assert_allclose(xs, xf, atol=1e-5)

  def test_capstan_line_table_ratio_ad(self):
    m = mujoco.MjModel.from_xml_string("""<mujoco><option iterations="1"
      solver="Newton" gravity="0 0 0"/><worldbody><site name="s0" pos="-1 0 0"
      /><site name="s3" pos="2 1 0"/><body pos="0 1 0"><joint type="slide"
      axis="1 0 0"/><geom size=".05" mass="1"/><site name="s1"/></body><body
      pos="1 0 0"><joint type="slide" axis="1 0 0"/><geom size=".05" mass="1"/>
      <site name="s2"/></body></worldbody><tendon><spatial stiffness="1000"
      springlength=".1" tensionref="first"><site site="s0"/><site site="s1"
      capstan="1"/><site site="s2" capstan="1"/><site site="s3"/></spatial>
      </tendon></mujoco>""")
    mx, d0 = mjx.put_model(m), mjx.make_data(m)
    gq, gv = jax.jit(jax.grad(
        lambda q, v: jp.sum(mjx.forward(mx, d0.replace(qpos=q, qvel=v)).qacc),
        argnums=(0, 1)))(jp.zeros(2), jp.array([1.0, 1e-37]))
    self.assertTrue(np.all(np.isfinite(gq)) and np.all(np.isfinite(gv)))

  def test_actuator_efficiency_context_cost(self):
    """Tests Context.create matches mj_constraintUpdate across all branches."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 0"><flag contact="disable"/></option>
        <worldbody>
          <body><joint name="j0" type="slide" axis="1 0 0"/>
                <geom size="0.1" mass="1"/></body>
          <body><joint name="j1" type="slide" axis="1 0 0"/>
                <geom size="0.1" mass="1"/></body>
          <body><joint name="j2" type="slide" axis="1 0 0"/>
                <geom size="0.1" mass="1"/></body>
          <body><joint name="j3" type="slide" axis="1 0 0"/>
                <geom size="0.1" mass="1"/></body>
        </worldbody>
        <actuator>
          <motor joint="j0" efficiency="0.7 0.5"/>
          <motor joint="j1" efficiency="0.7 1.0"/>
          <motor joint="j2" efficiency="1.0 0.5"/>
          <motor joint="j3" efficiency="0.6 0.4"/>
        </actuator>
      </mujoco>
    """)
    d = mujoco.MjData(m)
    d.ctrl[:] = [10.0, 10.0, 10.0, 0.0]
    mujoco.mj_forward(m, d)
    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)

    def cnstr_cost(qacc):
      ctx = solver.Context.create(mx, dx.replace(qacc=qacc), grad=False)
      return ctx.cost - ctx.gauss, (ctx.efc_force, ctx.qfrc_constraint)

    vg_fn = jax.jit(jax.value_and_grad(cnstr_cost, has_aux=True))
    # qvel == 0 => efc_aref == 0 and J == I, so jar == qacc.
    for r0 in (0.0, -50.0, -0.2, 0.2, 50.0):
      jar = np.full(m.nv, r0)
      c_cost = np.zeros(1)
      mujoco.mj_constraintUpdate(m, d, jar, c_cost)
      (cost, (efc_f, qfrc_c)), grad = vg_fn(jp.array(jar))
      np.testing.assert_allclose(cost, c_cost[0], atol=1e-4, rtol=1e-4)
      np.testing.assert_allclose(efc_f, d.efc_force, atol=1e-4, rtol=1e-4)
      np.testing.assert_allclose(qfrc_c, d.qfrc_constraint, atol=1e-4)
      if r0 == 0.0:
        np.testing.assert_allclose(cost, 0.0, atol=1e-5)
        np.testing.assert_allclose(efc_f, 0.0, atol=1e-5)
      else:
        np.testing.assert_allclose(grad, -d.qfrc_constraint, atol=1e-4)

  @parameterized.product(
      solver_=(mujoco.mjtSolver.mjSOL_NEWTON, mujoco.mjtSolver.mjSOL_CG),
      cone=(mujoco.mjtCone.mjCONE_PYRAMIDAL, mujoco.mjtCone.mjCONE_ELLIPTIC),
  )
  def test_actuator_efficiency_with_contact(self, solver_, cone):
    """Tests efficiency (active and zero-bound) with pyramidal/elliptic cone."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 -10" iterations="200" tolerance="1e-10"/>
        <worldbody>
          <geom type="plane" size="5 5 0.1" condim="3"/>
          <body pos="0 0 0.09">
            <joint name="jx" type="slide" axis="1 0 0"/>
            <joint name="jz" type="slide" axis="0 0 1"/>
            <geom type="sphere" size="0.1" mass="1" friction="0.5" condim="3"/>
          </body>
        </worldbody>
        <actuator>
          <motor joint="jx" efficiency="0.7 0.4"/>
          <motor joint="jz" efficiency="0.6 0.5"/>
        </actuator>
      </mujoco>
    """)
    m.opt.solver = solver_
    m.opt.cone = cone
    d = mujoco.MjData(m)
    d.qvel[:] = [-1.0, 0.0]
    d.ctrl[:] = [10.0, 0.0]
    mujoco.mj_forward(m, d)
    dx = jax.jit(mjx.solve)(mjx.put_model(m), mjx.put_data(m, d))
    _assert_attr_eq(d, dx, 'qacc', tol=1e-3)
    _assert_attr_eq(d, dx, 'qfrc_constraint', tol=1e-3)
    self.assertEqual(float(dx._impl.efc_force[1]), 0.0)

  def test_actuator_efficiency_dropped_tendon_row(self):
    """Tests zero-padded (efc_D == 0) dropped tendon rows with ncap == 0."""
    m = mujoco.MjModel.from_xml_string("""
      <mujoco>
        <option gravity="0 0 0" iterations="100" tolerance="1e-10">
          <flag contact="disable"/>
        </option>
        <worldbody>
          <site name="s0" pos="0 0 0"/>
          <site name="s1" pos="1 0 0"/>
          <body pos="0.5 -0.4 0">
            <joint name="j0" type="slide" axis="1 0 0"/>
            <geom size="0.05" mass="1"/>
            <site name="p1"/>
          </body>
          <body pos="2 0 0">
            <joint name="j1" type="slide" axis="1 0 0"/>
            <geom size="0.05" mass="1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t_drop" frictionloss="0.3">
            <site site="s0"/><site site="p1"/><site site="s1"/>
          </spatial>
          <spatial name="t_drop_onesided">
            <site site="s0"/><site site="p1"/><site site="s1"/>
          </spatial>
          <fixed name="t_act">
            <joint joint="j1" coef="1.5"/>
          </fixed>
        </tendon>
        <actuator>
          <motor tendon="t_drop" efficiency="0.7 0.4"/>
          <motor tendon="t_drop_onesided" efficiency="0.7 1.0"/>
          <motor tendon="t_act" efficiency="0.6 0.4"/>
        </actuator>
      </mujoco>
    """)
    self.assertEqual(m.ncap, 0)
    d = mujoco.MjData(m)
    d.qvel[:] = [0.5, -2.0]
    d.ctrl[:] = [10.0, 10.0, 8.0]
    mujoco.mj_forward(m, d)
    # At qpos[0] == 0, both spatial tendons have ten_J == 0 and C drops them.
    self.assertEqual(d.nf, 1)

    mx = mjx.put_model(m)
    dx = mjx.put_data(m, d)
    self.assertEqual(dx._impl.nf, 3)
    np.testing.assert_array_equal(dx._impl.efc_D[:2], [0.0, 0.0])
    self.assertGreater(float(dx._impl.efc_D[2]), 0.0)

    jar = np.zeros(d.nefc)
    c_cost = np.zeros(1)
    mujoco.mj_mulJacVec(m, d, jar, d.qacc)
    mujoco.mj_constraintUpdate(m, d, jar - d.efc_aref, c_cost)

    def cnstr_cost(qacc, eta, efc_d):
      ctx = solver.Context.create(
          mx.replace(actuator_efficiency=eta),
          dx.tree_replace({'qacc': qacc, '_impl.efc_D': efc_d}),
          grad=False,
      )
      return ctx.cost - ctx.gauss, (ctx.efc_force, ctx.qfrc_constraint)

    (cost, (efc_f, qfrc_c)), grads = jax.jit(
        jax.value_and_grad(cnstr_cost, argnums=(0, 1, 2), has_aux=True)
    )(dx.qacc, mx.actuator_efficiency, dx._impl.efc_D)
    self.assertTrue(np.isfinite(float(cost)))
    np.testing.assert_allclose(cost, c_cost[0], atol=1e-4, rtol=1e-4)
    np.testing.assert_array_equal(efc_f[:2], [0.0, 0.0])
    np.testing.assert_allclose(efc_f[2], d.efc_force[0], atol=1e-4, rtol=1e-4)
    np.testing.assert_allclose(qfrc_c, d.qfrc_constraint, atol=1e-4, rtol=1e-4)
    for g in grads:
      self.assertTrue(np.all(np.isfinite(g)), g)

    # Stale efc_frictionloss on dropped rows is reset to 0 by solve and
    # inv_constraint, while the active row at slot 2 matches C.
    dx_stale = dx.tree_replace({
        '_impl.efc_frictionloss': dx._impl.efc_frictionloss.at[:2].set(99.0)
    })
    for out in (
        jax.jit(mjx.solve)(mx, dx_stale),
        jax.jit(inverse.inv_constraint)(mx, dx_stale),
    ):
      np.testing.assert_array_equal(out._impl.efc_frictionloss[:2], [0.0, 0.0])
      np.testing.assert_allclose(
          out._impl.efc_frictionloss[2], d.efc_frictionloss[0], atol=1e-4
      )
      np.testing.assert_array_equal(out._impl.efc_force[:2], [0.0, 0.0])
      np.testing.assert_allclose(
          out._impl.efc_force[2], d.efc_force[0], atol=1e-4, rtol=1e-4
      )
      np.testing.assert_array_equal(out._impl.efc_aref[:2], [0.0, 0.0])
      np.testing.assert_allclose(
          out.qfrc_constraint, d.qfrc_constraint, atol=1e-4, rtol=1e-4
      )
      np.testing.assert_allclose(out.qacc, d.qacc, atol=1e-4, rtol=1e-4)

    # Uninitialized make_data (all efc_D == 0) stays finite and zero-force.
    d_make = mjx.make_data(mx).replace(actuator_force=jp.array([10., 10., 8.]))
    ctx_m = solver.Context.create(mx, d_make, grad=False)
    self.assertEqual(float(ctx_m.cost), 0.0)
    np.testing.assert_array_equal(ctx_m.efc_force, [0.0, 0.0, 0.0])
    d_inv_m = inverse.inv_constraint(mx, d_make)
    np.testing.assert_array_equal(d_inv_m._impl.efc_frictionloss, [0., 0., 0.])
    np.testing.assert_array_equal(d_inv_m._impl.efc_force, [0.0, 0.0, 0.0])

    # After make_constraint (via forward), efc_D > 0 and dropped rows stay 0.
    dx_fwd = jax.jit(mjx.forward)(mx, dx)
    self.assertTrue(np.all(np.asarray(dx_fwd._impl.efc_D) > 0.0))
    np.testing.assert_allclose(dx_fwd._impl.efc_force[:2], 0.0, atol=1e-5)
    np.testing.assert_allclose(dx_fwd.qacc, d.qacc, atol=1e-4, rtol=1e-4)


if __name__ == '__main__':
  absltest.main()
