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
"""Passive forces."""

from typing import Tuple

import jax
from jax import numpy as jp
from mujoco.mjx._src import math
from mujoco.mjx._src import scan
from mujoco.mjx._src import support
import numpy as np
# pylint: disable=g-importing-member
from mujoco.mjx._src.types import Data
from mujoco.mjx._src.types import DataJAX
from mujoco.mjx._src.types import DisableBit
from mujoco.mjx._src.types import JointType
from mujoco.mjx._src.types import Model
from mujoco.mjx._src.types import ModelJAX
from mujoco.mjx._src.types import OptionJAX
from mujoco.mjx._src.types import TrnType
# pylint: enable=g-importing-member


def cable_tension(
    x: jax.Array, s: jax.Array, dmp: jax.Array
) -> Tuple[jax.Array, jax.Array]:
  """Pull-only cable tension and its derivative w.r.t. the damper force.

  T = S * (1 + g * phi(D / (g * S))), phi(z) = z / sqrt(1 + z^2), g = 1 if
  D < 0, g = 2 if D >= 0, and T = 0 if x <= 0 or S <= 0. Finite with finite
  gradients everywhere, including x = 0, S = 0 and D = 0, in float32 and
  float64.

  Args:
    x: stretch beyond the spring length
    s: spring force magnitude S
    dmp: damper force D, positive when the cable lengthens

  Returns:
    tension: T
    dtdd: derivative of T w.r.t. D
  """
  active = (x > 0) & (s > 0)
  nonneg = dmp >= 0
  g = jp.where(nonneg, 2.0, 1.0)
  s_safe = jp.where(active, s, 1.0)
  z_max = 4096.0 if jp.asarray(s).dtype == jp.float32 else 1e8
  in_band = active & (jp.abs(dmp / s_safe) < z_max * g)
  z = (jp.where(in_band, dmp, 0.0) / jp.where(in_band, s, 1.0)) / g
  inv_r = jax.lax.rsqrt(1.0 + z * z)
  u = z * inv_r

  # D < 0: 1 + u = inv_r^2 / (1 - u), without cancellation
  one_plus_gu = jp.where(
      nonneg, 1.0 + 2.0 * u, inv_r * inv_r / (1.0 - jp.minimum(u, 0.0))
  )
  t_sat = jp.where(nonneg, 3.0 * s, 0.0)
  t = jp.where(active, jp.where(in_band, s * one_plus_gu, t_sat), 0.0)
  dtdd = jp.where(in_band, inv_r * inv_r * inv_r, 0.0)
  return t, dtdd


def cable(m: Model, d: Data) -> Tuple[jax.Array, jax.Array, np.ndarray]:
  """Pull-only spring-damper of cables: spatial tendons with springlength 0 L.

  Args:
    m: model
    d: data

  Returns:
    frc: -T, per tendon
    dtdv: derivative of the tension T w.r.t. tendon velocity, per tendon
    iscable: whether the tendon is a cable
  """
  if not isinstance(d._impl, DataJAX) or not isinstance(m._impl, ModelJAX):
    raise ValueError('cable requires JAX backend implementation.')

  x = d.ten_length - m.tendon_lengthspring[:, 1]
  s = jp.zeros(m.ntendon)
  if not m.opt.disableflags & DisableBit.SPRING:
    s = m.tendon_stiffness * x
  b = jp.zeros(m.ntendon)
  dmp = jp.zeros(m.ntendon)
  if not m.opt.disableflags & DisableBit.DAMPER:
    b = m.tendon_damping
    # guard 0 * inf = NaN when damping is zero (finite value and jax.grad)
    v = jp.where(
        (b != 0.0) | jp.isfinite(d._impl.ten_velocity),
        d._impl.ten_velocity,
        0.0,
    )
    dmp = b * v

  t, dtdd = cable_tension(x, s, dmp)
  dtdv = jp.where(dtdd > 0.0, dtdd * b, 0.0)
  return -t, dtdv, m._impl.tendon_iscable


def tendon_force(m: Model, d: Data) -> jax.Array:
  """Smooth spring-damper force per tendon (pull-only law for cables)."""
  if not isinstance(d._impl, DataJAX) or not isinstance(m._impl, ModelJAX):
    raise ValueError('tendon_force requires JAX backend implementation.')

  # tendon-level springs
  if not m.opt.disableflags & DisableBit.SPRING:
    below, above = m.tendon_lengthspring.T - d.ten_length
    frc_spring = jp.where(below > 0, m.tendon_stiffness * below, 0)
    frc_spring = jp.where(above < 0, m.tendon_stiffness * above, frc_spring)
  else:
    frc_spring = jp.zeros(m.ntendon)

  # tendon-level dampers
  if not m.opt.disableflags & DisableBit.DAMPER:
    ten_vel = (
        jp.where(m._impl.tendon_iscable, 0.0, d._impl.ten_velocity)
        if m._impl.tendon_iscable.any()
        else d._impl.ten_velocity
    )
    frc_damper = -m.tendon_damping * ten_vel
  else:
    frc_damper = jp.zeros(m.ntendon)

  frc = frc_spring + frc_damper

  # cables: pull-only spring-damper (direct -T avoids -S + (S - T) cancellation)
  if m._impl.tendon_iscable.any():
    cable_frc, _, iscable = cable(m, d)
    frc = jp.where(iscable, cable_frc, frc)

  return frc


def _spring_damper(m: Model, d: Data) -> jax.Array:
  """Applies joint level spring and damping forces."""
  if not isinstance(d._impl, DataJAX) and not isinstance(m._impl, ModelJAX):
    raise ValueError('_spring_damper requires JAX backend implementation.')
  assert isinstance(d._impl, DataJAX) and isinstance(m._impl, ModelJAX)

  def fn(jnt_typs, stiffness, qpos_spring, qpos):
    qpos_i = 0
    qfrcs = []
    for i in range(len(jnt_typs)):
      jnt_typ = JointType(jnt_typs[i])
      q = qpos[qpos_i : qpos_i + jnt_typ.qpos_width()]
      qs = qpos_spring[qpos_i : qpos_i + jnt_typ.qpos_width()]
      qfrc = jp.zeros(jnt_typ.dof_width())
      if jnt_typ == JointType.FREE:
        qfrc = qfrc.at[:3].set(-stiffness[i] * (q[:3] - qs[:3]))
        qfrc = qfrc.at[3:6].set(-stiffness[i] * math.quat_sub(q[3:7], qs[3:7]))
      elif jnt_typ == JointType.BALL:
        qfrc = -stiffness[i] * math.quat_sub(q, qs)
      elif jnt_typ in (
          JointType.SLIDE,
          JointType.HINGE,
      ):
        qfrc = -stiffness[i] * (q - qs)
      else:
        raise RuntimeError(f'unrecognized joint type: {jnt_typ}')
      qfrcs.append(qfrc)
      qpos_i += jnt_typ.qpos_width()
    return jp.concatenate(qfrcs)

  # dof-level springs
  qfrc = jp.zeros(m.nv)
  if not m.opt.disableflags & DisableBit.SPRING:
    qfrc = scan.flat(
        m,
        fn,
        'jjqq',
        'v',
        m.jnt_type,
        m.jnt_stiffness,
        m.qpos_spring,
        d.qpos,
    )

  # dof-level dampers
  if not m.opt.disableflags & DisableBit.DAMPER:
    qfrc -= m.dof_damping * d.qvel

  qfrc += d._impl.ten_J.T @ tendon_force(m, d)

  return qfrc


def _gravcomp(m: Model, d: Data) -> jax.Array:
  """Applies body-level gravity compensation."""
  force = -m.opt.gravity * (m.body_mass * m.body_gravcomp)[:, None]

  apply_f = lambda f, pos, body_id: support.jac(m, d, pos, body_id)[0] @ f
  qfrc = jax.vmap(apply_f)(force, d.xipos, jp.arange(m.nbody)).sum(axis=0)

  return qfrc


def _fluid(m: Model, d: Data) -> jax.Array:
  """Applies body-level viscosity, lift and drag."""
  force, torque = jax.vmap(
      _inertia_box_fluid_model, in_axes=(None, 0, 0, 0, 0, 0, 0)
  )(
      m,
      m.body_inertia,
      m.body_mass,
      d.subtree_com[jp.array(m.body_rootid)],
      d.xipos,
      d.ximat,
      d.cvel,
  )
  qfrc = jax.vmap(support.apply_ft, in_axes=(None, None, 0, 0, 0, 0))(
      m, d, force, torque, d.xipos, jp.arange(m.nbody)
  )

  return jp.sum(qfrc, axis=0)


def passive(m: Model, d: Data) -> Data:
  """Adds all passive forces."""
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError('passive requires JAX backend implementation.')

  if (m.opt.disableflags & DisableBit.SPRING) and (
      m.opt.disableflags & DisableBit.DAMPER
  ):
    return d.replace(qfrc_passive=jp.zeros(m.nv), qfrc_gravcomp=jp.zeros(m.nv))

  qfrc_passive = _spring_damper(m, d)
  qfrc_gravcomp = jp.zeros(m.nv)

  if m.flg_gravcomp and not m.opt.disableflags & DisableBit.GRAVITY:
    qfrc_gravcomp = _gravcomp(m, d)
    # add gravcomp unless added via actuators
    act_gravcomp = m.jnt_actgravcomp.astype(bool)
    if np.any(m.actuator_gravcomp):
      is_joint = np.isin(
          m.actuator_trntype, (TrnType.JOINT, TrnType.JOINTINPARENT)
      )
      gc_jnts = m.actuator_trnid[m.actuator_gravcomp.astype(bool) & is_joint, 0]
      act_gravcomp = act_gravcomp.copy()
      act_gravcomp[gc_jnts] = True
    qfrc_passive += qfrc_gravcomp * (~act_gravcomp[m.dof_jntid])

  if m.opt._impl.has_fluid_params:
    qfrc_passive += _fluid(m, d)

  d = d.replace(qfrc_passive=qfrc_passive, qfrc_gravcomp=qfrc_gravcomp)
  return d


def _inertia_box_fluid_model(
    m: Model,
    inertia: jax.Array,
    mass: jax.Array,
    root_com: jax.Array,
    xipos: jax.Array,
    ximat: jax.Array,
    cvel: jax.Array,
) -> Tuple[jax.Array, jax.Array]:
  """Fluid forces based on inertia-box approximation."""
  if not isinstance(m.opt._impl, OptionJAX):
    raise ValueError(
        '_inertia_box_fluid_model requires JAX backend implementation.'
    )

  box = jp.repeat(inertia[None, :], 3, axis=0)
  box *= jp.ones((3, 3)) - 2 * jp.eye(3)
  box = 6.0 * jp.clip(jp.sum(box, axis=-1), min=1e-12)
  box = jp.sqrt(box / jp.maximum(mass, 1e-12)) * (mass > 0.0)

  # transform to local coordinate frame
  offset = xipos - root_com
  lvel = math.transform_motion(cvel, offset, ximat)
  lwind = ximat.T @ m.opt.wind
  lvel = lvel.at[3:].add(-lwind)

  # set viscous force and torque
  diam = jp.mean(box, axis=-1)
  lfrc_ang = lvel[:3] * -jp.pi * diam**3 * m.opt.viscosity
  lfrc_vel = lvel[3:] * -3.0 * jp.pi * diam * m.opt.viscosity

  # add lift and drag force and torque
  scale_vel = jp.array([box[1] * box[2], box[0] * box[2], box[0] * box[1]])
  scale_ang = jp.array([
      box[0] * (box[1] ** 4 + box[2] ** 4),
      box[1] * (box[0] ** 4 + box[2] ** 4),
      box[2] * (box[0] ** 4 + box[1] ** 4),
  ])
  lfrc_vel -= 0.5 * m.opt.density * scale_vel * jp.abs(lvel[3:]) * lvel[3:]
  lfrc_ang -= (
      1.0 * m.opt.density * scale_ang * jp.abs(lvel[:3]) * lvel[:3] / 64.0
  )

  # rotate to global orientation: lfrc -> bfrc
  force, torque = ximat @ lfrc_vel, ximat @ lfrc_ang

  return force, torque
