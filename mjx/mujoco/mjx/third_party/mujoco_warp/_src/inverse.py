# Copyright 2025 The Newton Developers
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

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import constraint
from mujoco.mjx.third_party.mujoco_warp._src import derivative
from mujoco.mjx.third_party.mujoco_warp._src import forward
from mujoco.mjx.third_party.mujoco_warp._src import sensor
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import solver
from mujoco.mjx.third_party.mujoco_warp._src import sph
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.support import mul_m
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import mat66

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


@wp.kernel
def _qfrc_eulerdamp(
  # Model:
  opt_timestep: wp.array[float],
  jnt_actuatorid: wp.array[int],
  dof_jntid: wp.array[int],
  dof_damping: wp.array2d[float],
  dof_dampingpoly: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_in: wp.array2d[float],
  # Out:
  qfrc_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  timestep = opt_timestep[worldid % opt_timestep.shape[0]]

  damping, dpoly = util_misc.dof_damping_total(
    jnt_actuatorid,
    dof_jntid,
    dof_damping,
    dof_dampingpoly,
    actuator_trntype,
    actuator_trnid,
    actuator_damping,
    actuator_dampingpoly,
    actuator_gear,
    worldid,
    dofid,
  )
  v = qvel_in[worldid, dofid]

  damp_deriv = util_misc._poly_force_deriv(damping, dpoly, v, 1)
  qfrc_out[worldid, dofid] += timestep * damp_deriv * qacc_in[worldid, dofid]


@wp.kernel
def _mul_qLU(
  # Model:
  D_rownnz: wp.array[int],
  D_rowadr: wp.array[int],
  D_colind: wp.array[int],
  # Data in:
  qLU_in: wp.array2d[float],
  # In:
  vec: wp.array2d[float],
  # Out:
  res: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  rowadr = D_rowadr[dofid]
  val = float(0.0)
  for k in range(D_rownnz[dofid]):
    adr = rowadr + k
    val += qLU_in[worldid, adr] * vec[worldid, D_colind[adr]]
  res[worldid, dofid] = val


@wp.kernel
def _qfrc_inverse(
  # Data in:
  qfrc_bias_in: wp.array2d[float],
  qfrc_passive_in: wp.array2d[float],
  qfrc_constraint_in: wp.array2d[float],
  # In:
  Ma: wp.array2d[float],
  # Data out:
  qfrc_inverse_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()

  qfrc_inverse = qfrc_bias_in[worldid, dofid]
  qfrc_inverse += Ma[worldid, dofid]
  qfrc_inverse -= qfrc_passive_in[worldid, dofid]
  qfrc_inverse -= qfrc_constraint_in[worldid, dofid]

  qfrc_inverse_out[worldid, dofid] = qfrc_inverse


def discrete_acc(m: Model, d: Data, qacc: wp.array2d[float]):
  """Convert discrete-time qacc to continuous-time qacc.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    qacc: Acceleration.
  """
  if (m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc:
    raise ValueError("discrete inverse dynamics is not supported with flag ipc")

  qfrc = wp.empty((d.nworld, m.nv), dtype=float)

  if m.opt.integrator == IntegratorType.RK4:
    raise NotImplementedError("discrete inverse dynamics is not supported by RK4 integrator")
  elif m.opt.integrator == IntegratorType.EULER:
    if m.opt.disableflags & (DisableBit.EULERDAMP | DisableBit.DAMPER):
      wp.copy(qacc, d.qacc)
      return

    # TODO(team): qacc = d.qacc if (m.dof_damping == 0.0).all()

    # set qfrc = (d.M + m.opt.timestep * diag(m.dof_damping)) * d.qacc

    # d.M @ d.qacc
    support.mul_m(m, d, qfrc, d.qacc)

    # qfrc += m.opt.timestep * damp_deriv * d.qacc
    wp.launch(
      _qfrc_eulerdamp,
      dim=(d.nworld, m.nv),
      inputs=[
        m.opt.timestep,
        m.jnt_actuatorid,
        m.dof_jntid,
        m.dof_damping,
        m.dof_dampingpoly,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_damping,
        m.actuator_dampingpoly,
        m.actuator_gear,
        d.qvel,
        d.qacc,
      ],
      outputs=[qfrc],
    )
  elif m.opt.integrator == IntegratorType.IMPLICIT:
    # set qLU = M - dt * qDeriv, in scratch: d.qLU holds the forward factorization
    qLU = wp.empty((d.nworld, m.nD), dtype=float)
    free_block = wp.empty((d.nworld, m.body_freeadr.size), dtype=mat66)
    forward.implicit_qlu(m, d, qLU, free_block)

    # set qfrc = qLU * qacc
    wp.launch(
      _mul_qLU,
      dim=(d.nworld, m.nv),
      inputs=[m.D_rownnz, m.D_rowadr, m.D_colind, qLU, d.qacc],
      outputs=[qfrc],
    )
    forward.implicit_free_body(m, d, free_block, d.qacc, qfrc, solve=False)
  elif m.opt.integrator == IntegratorType.IMPLICITFAST:
    qDeriv = wp.empty((d.nworld, m.nC), dtype=float)
    free_block = wp.empty((d.nworld, m.body_freeadr.size), dtype=mat66)
    derivative.deriv_implicit_vel(m, d, qDeriv, free_block)
    mul_m(m, d, qfrc, d.qacc, M=qDeriv)

    # standalone free bodies: overwrite block rows with the unsymmetric local product,
    # including the bias (gyroscopic) derivative
    forward.implicit_free_body(m, d, free_block, d.qacc, qfrc, solve=False)
  elif m.opt.integrator == IntegratorType.DISCRETE:
    # Under discrete, qacc is already the discrete step map: INVDISCRETE is implied.
    wp.copy(qacc, d.qacc)
    return
  else:
    raise NotImplementedError(f"integrator {m.opt.integrator} not implemented.")

  # solve for qacc: qfrc = d.M @ d.qacc
  smooth.solve_m(m, d, qacc, qfrc)


@wp.kernel
def _qfrc_inverse_discrete(
  # Data in:
  qfrc_bias_in: wp.array2d[float],
  qfrc_passive_in: wp.array2d[float],
  qfrc_constraint_in: wp.array2d[float],
  efm_c_in: wp.array2d[float],
  efm_ca_in: wp.array2d[float],
  # In:
  Ma: wp.array2d[float],
  # Data out:
  qfrc_inverse_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()

  qfrc_inverse = qfrc_bias_in[worldid, dofid]
  qfrc_inverse += Ma[worldid, dofid]
  qfrc_inverse -= efm_c_in[worldid, dofid]
  qfrc_inverse -= efm_ca_in[worldid, dofid]
  qfrc_inverse -= qfrc_passive_in[worldid, dofid]
  qfrc_inverse -= qfrc_constraint_in[worldid, dofid]

  qfrc_inverse_out[worldid, dofid] = qfrc_inverse


@wp.kernel
def _zero_qfrc_constraint_nefc(nefc_in: wp.array[int], qfrc_constraint_out: wp.array2d[float]):
  worldid, dofid = wp.tid()
  if nefc_in[worldid] == 0:
    qfrc_constraint_out[worldid, dofid] = 0.0


def inv_constraint(m: Model, d: Data, sph_state: sph.SphState | None = None):
  """Inverse constraint solver."""
  constraint.capstan_tref_refresh(m, d)

  # no efc constraints
  if d.njmax == 0:
    d.qfrc_constraint.zero_()
  else:
    if m.is_sparse:
      wp.launch(
        _zero_qfrc_constraint_nefc,
        dim=(d.nworld, m.nv),
        inputs=[d.nefc],
        outputs=[d.qfrc_constraint],
      )

    eff_state = constraint.efficiency_shift(m, d, shift_qfrc=False)
    ctx = solver.create_inverse_context(m, d)
    solver.init_context(m, d, ctx, grad=False)
    if eff_state is not None:
      constraint.efficiency_restore(m, d, eff_state)

  if m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT):
    solver.inv_constraint_pressure(m, d, sph_state=sph_state)


def inverse(m: Model, d: Data):
  """Inverse dynamics."""
  forward.check_discrete(m)
  energy = bool(m.opt.enableflags & EnableBit.ENERGY)
  e_kinetic_in_pos = energy and not (m.opt.disableflags & DisableBit.SENSOR) and m.sensor_e_kinetic

  # inv_constraint reads the rows in world order
  forward.fwd_position_rows(m, d, True, False)
  if energy:
    sensor.energy_pos(m, d)
    if e_kinetic_in_pos:
      sensor.energy_vel(m, d)
  sensor.sensor_pos(m, d, skip_energy_pos=energy, skip_energy_vel=e_kinetic_in_pos)

  is_discrete = m.opt.integrator == IntegratorType.DISCRETE
  sph_state = (
    sph.sph_build_state(m, d)
    if (
      (m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER))
      or (m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT))
    )
    else None
  )
  forward.fwd_velocity(
    m,
    d,
    skip_com_vel=forward.needs_eq_com_vel(m) and not bool(m.opt.enableflags & EnableBit.SLEEP),
    sph_state=sph_state,
  )
  sensor.sensor_vel(m, d)
  if energy and not e_kinetic_in_pos:
    sensor.energy_vel(m, d)

  invdiscrete = (m.opt.enableflags & EnableBit.INVDISCRETE) or is_discrete
  if invdiscrete:
    # save discrete-time qacc and compute continuous-time qacc
    qacc_discrete = wp.clone(d.qacc)
    discrete_acc(m, d, d.qacc)

  if is_discrete:
    derivative.eff_actuation(m, d, sph_state=sph_state)
    constraint.regularize_constraint(m, d)

  inv_constraint(m, d, sph_state=sph_state)
  smooth.rne(m, d)
  smooth.tendon_bias(m, d, d.qfrc_bias)
  sensor.sensor_acc(m, d)

  if is_discrete:
    derivative.eff_mul_m(m, d, d.qfrc_inverse, d.qacc, sph_state=sph_state)
    forward.launch_discrete_free_gyro(m, d, d.qfrc_inverse, d.qacc, True)
    wp.launch(
      _qfrc_inverse_discrete,
      dim=(d.nworld, m.nv),
      inputs=[
        d.qfrc_bias,
        d.qfrc_passive,
        d.qfrc_constraint,
        d.efm_c,
        d.efm_ca,
        d.qfrc_inverse,
      ],
      outputs=[d.qfrc_inverse],
    )
  else:
    support.mul_m(m, d, d.qfrc_inverse, d.qacc)
    wp.launch(
      _qfrc_inverse,
      dim=(d.nworld, m.nv),
      inputs=[
        d.qfrc_bias,
        d.qfrc_passive,
        d.qfrc_constraint,
        d.qfrc_inverse,
      ],
      outputs=[d.qfrc_inverse],
    )

  if invdiscrete:
    # restore discrete-time qacc
    wp.copy(d.qacc, qacc_discrete)
