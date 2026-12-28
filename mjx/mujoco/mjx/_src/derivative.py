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
from mujoco.mjx._src.types import TrnType
# pylint: enable=g-importing-member
import numpy as np


def _actuator_force_clamped(m: Model, d: Data) -> jax.Array:
  """Returns a mask of actuators whose force is clamped by a force limit."""

  def at_limit(force, frcrange, limited, tol=0.0):
    lower, upper = frcrange.T
    lower, upper = lower + tol * jp.abs(lower), upper - tol * jp.abs(upper)
    return limited & ((force <= lower) | (force >= upper))

  # force clamped by forcerange
  force = d.actuator_force
  clamped = at_limit(force, m.actuator_forcerange, m.actuator_forcelimited)

  # tendon total actuator force clamped by actfrcrange
  if np.any(m.tendon_actfrclimited):
    (act_id,) = np.nonzero(m.actuator_trntype == TrnType.TENDON)
    ten_id = m.actuator_trnid[act_id, 0]
    ten_force = jp.zeros(m.ntendon, dtype=force.dtype)
    ten_force = ten_force.at[ten_id].add(force[act_id])
    # relative tolerance for rounding in proportional force scaling
    tol = 1e-5 if force.dtype == jp.float32 else 1e-10
    ten_clamped = at_limit(
        ten_force, m.tendon_actfrcrange, m.tendon_actfrclimited, tol
    )
    clamped = clamped.at[act_id].set(clamped[act_id] | ten_clamped[ten_id])

  # joint total actuator force clamped by actfrcrange
  if np.any(m.jnt_actfrclimited):
    is_joint = np.isin(
        m.actuator_trntype, (TrnType.JOINT, TrnType.JOINTINPARENT)
    )
    (act_id,) = np.nonzero(is_joint)
    jnt_id = m.actuator_trnid[act_id, 0]
    jnt_clamped = at_limit(
        d.qfrc_actuator[m.jnt_dofadr], m.jnt_actfrcrange, m.jnt_actfrclimited
    )
    clamped = clamped.at[act_id].set(clamped[act_id] | jnt_clamped[jnt_id])

  return clamped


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
    affine_bias = m.actuator_biastype == BiasType.AFFINE
    bias_vel = m.actuator_biasprm[:, 2] * affine_bias
    affine_gain = m.actuator_gaintype == GainType.AFFINE
    gain_vel = m.actuator_gainprm[:, 2] * affine_gain
    ctrl = d.ctrl.at[m.actuator_dyntype != DynType.NONE].set(d.act)
    vel = bias_vel + gain_vel * ctrl
    # a clamped force does not depend on velocity
    vel = jp.where(_actuator_force_clamped(m, d), 0.0, vel)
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
