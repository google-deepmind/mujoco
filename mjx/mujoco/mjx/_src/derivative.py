# Copyright 2025 DeepMind Technologies Limited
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
"""Derivative functions."""

from typing import Optional

import jax
from jax import numpy as jp
from mujoco.mjx._src import passive
from mujoco.mjx._src import support
# pylint: disable=g-importing-member
from mujoco.mjx._src.types import BiasType
from mujoco.mjx._src.types import Data
from mujoco.mjx._src.types import DataJAX
from mujoco.mjx._src.types import DisableBit
from mujoco.mjx._src.types import DynType
from mujoco.mjx._src.types import GainType
from mujoco.mjx._src.types import Model
from mujoco.mjx._src.types import ModelJAX
from mujoco.mjx._src.types import OptionJAX
# pylint: enable=g-importing-member
import numpy as np


def _actuator_vel_deriv(m: Model, d: Data) -> jax.Array:
  """Returns per-actuator d(force)/d(velocity) for affine and muscle types."""
  affine_bias = m.actuator_biastype == BiasType.AFFINE
  bias_vel = m.actuator_biasprm[:, 2] * affine_bias
  affine_gain = m.actuator_gaintype == GainType.AFFINE
  gain_vel = m.actuator_gainprm[:, 2] * affine_gain

  # muscle gain: derivative of the force-velocity curve
  (muscle_id,) = np.nonzero(m.actuator_gaintype == GainType.MUSCLE)
  if muscle_id.size:
    muscle_gain_vel = jax.vmap(jax.grad(support.muscle_gain, argnums=1))(
        d.actuator_length[muscle_id],
        d._impl.actuator_velocity[muscle_id],  # pyrefly: ignore[missing-attribute]
        jp.array(m.actuator_lengthrange)[muscle_id],
        jp.array(m.actuator_acc0)[muscle_id],
        m.actuator_gainprm[muscle_id],
    )
    gain_vel = gain_vel.at[muscle_id].set(muscle_gain_vel)

  ctrl = d.ctrl.at[m.actuator_dyntype != DynType.NONE].set(d.act)
  return bias_vel + gain_vel * ctrl


def deriv_actuator_efficiency_vel(m: Model, d: Data) -> Optional[jax.Array]:
  """Returns asymmetric actuator-efficiency midpoint damping for implicit."""
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError(
        'deriv_actuator_efficiency_vel requires JAX MJX implementation.'
    )

  if (
      not m.flg_efficiency
      or not m.nu
      or m.opt.disableflags
      & (DisableBit.ACTUATION | DisableBit.FRICTIONLOSS | DisableBit.CONSTRAINT)
  ):
    return None

  enabled = ~support.actuator_disabled(m)
  if not enabled.any():
    return None

  eta = m.actuator_efficiency
  has_eff = (eta[:, 0] < 1.0) | (eta[:, 1] < 1.0)
  _, mu_dif = support.actuator_efficiency_mu(eta)
  # kept dense (no single-chain filter) to match deriv_smooth_vel
  vel = jp.where(has_eff & enabled, -mu_dif, 0.0) * _actuator_vel_deriv(m, d)
  return d._impl.actuator_moment.T @ jax.vmap(jp.multiply)(
      d._impl.actuator_moment, vel
  )


def deriv_smooth_vel(m: Model, d: Data) -> Optional[jax.Array]:
  """Analytical derivative of smooth forces w.r.t. velocities."""
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError('deriv_smooth_vel requires JAX MJX implementation.')

  qderiv = None

  # qDeriv += d qfrc_actuator / d qvel
  if not m.opt.disableflags & DisableBit.ACTUATION:
    vel = _actuator_vel_deriv(m, d)
    qderiv = d._impl.actuator_moment.T @ jax.vmap(jp.multiply)(
        d._impl.actuator_moment, vel
    )

  # qDeriv += d qfrc_passive / d qvel
  if not m.opt.disableflags & DisableBit.DAMPER:
    if qderiv is None:
      qderiv = -jp.diag(m.dof_damping)
    else:
      qderiv -= jp.diag(m.dof_damping)
    if m.ntendon:
      tendon_damping = m.tendon_damping
      # cables: derivative of the pull-only tension
      if m._impl.tendon_iscable.any():
        _, dtdv, iscable = passive.cable(m, d)
        tendon_damping = jp.where(iscable, dtdv, tendon_damping)
      qderiv -= d._impl.ten_J.T @ jp.diag(tendon_damping) @ d._impl.ten_J

  if not m.opt.disableflags & (DisableBit.DAMPER | DisableBit.SPRING):
    # TODO(robotics-simulation): fluid drag model
    if m.opt._impl.has_fluid_params:
      raise NotImplementedError('fluid drag not supported for implicitfast')

  # TODO(team): rne derivative

  return qderiv
