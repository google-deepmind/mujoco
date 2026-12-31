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
"""Core non-smooth constraint functions."""

from typing import Optional, Tuple, Union

import jax
from jax import numpy as jp
import mujoco
from mujoco.mjx._src import collision_driver
from mujoco.mjx._src import math
from mujoco.mjx._src import passive
from mujoco.mjx._src import smooth
from mujoco.mjx._src import support
# pylint: disable=g-importing-member
from mujoco.mjx._src.dataclasses import PyTreeNode
from mujoco.mjx._src.types import ConeType
from mujoco.mjx._src.types import ConstraintType
from mujoco.mjx._src.types import Contact
from mujoco.mjx._src.types import Data
from mujoco.mjx._src.types import DataJAX
from mujoco.mjx._src.types import DisableBit
from mujoco.mjx._src.types import EqType
from mujoco.mjx._src.types import JointType
from mujoco.mjx._src.types import Model
from mujoco.mjx._src.types import ModelJAX
from mujoco.mjx._src.types import ObjType
from mujoco.mjx._src.types import OptionJAX
from mujoco.mjx._src.types import TrnType
# pylint: enable=g-importing-member
import numpy as np


class _Efc(PyTreeNode):
  """Support data for creating constraint matrices."""

  J: jax.Array
  pos_aref: jax.Array
  pos_imp: jax.Array
  invweight: jax.Array
  solref: jax.Array
  solimp: jax.Array
  margin: jax.Array
  frictionloss: jax.Array
  jdotv: jax.Array  # Jdot * qvel, subtracted from the reference acceleration


def _kbi(
    m: Model,
    solref: jax.Array,
    solimp: jax.Array,
    pos: jax.Array,
) -> Tuple[jax.Array, jax.Array, jax.Array]:
  """Calculates stiffness, damping, and impedance of a constraint."""
  timeconst, dampratio = solref

  if not m.opt.disableflags & DisableBit.REFSAFE:
    timeconst = jp.maximum(timeconst, 2 * m.opt.timestep)

  dmin, dmax, width, mid, power = solimp

  dmin = jp.clip(dmin, mujoco.mjMINIMP, mujoco.mjMAXIMP)
  dmax = jp.clip(dmax, mujoco.mjMINIMP, mujoco.mjMAXIMP)
  width = jp.maximum(mujoco.mjMINVAL, width)
  mid = jp.clip(mid, mujoco.mjMINIMP, mujoco.mjMAXIMP)
  power = jp.maximum(1, power)

  # See https://mujoco.readthedocs.io/en/latest/modeling.html#solver-parameters
  k = 1 / (dmax * dmax * timeconst * timeconst * dampratio * dampratio)
  b = 2 / (dmax * timeconst)
  # TODO(robotics-simulation): check various solparam settings in model gen test
  k = jp.where(solref[0] <= 0, -solref[0] / (dmax * dmax), k)
  b = jp.where(solref[1] <= 0, -solref[1] / dmax, b)

  imp_x = jp.abs(pos) / width
  imp_a = (1.0 / jp.power(mid, power - 1)) * jp.power(imp_x, power)
  imp_b = 1 - (1.0 / jp.power(1 - mid, power - 1)) * jp.power(1 - imp_x, power)
  imp_y = jp.where(imp_x < mid, imp_a, imp_b)
  imp = dmin + imp_y * (dmax - dmin)
  imp = jp.clip(imp, dmin, dmax)
  imp = jp.where(imp_x > 1.0, dmax, imp)

  return k, b, imp  # corresponds to K, B, I of efc_KBIP


def _row(j: jax.Array, *args, jdotv: Optional[jax.Array] = None) -> _Efc:
  """Creates an efc row, ensuring args all have same row count."""
  if len(j.shape) < 2:
    jdotv = jp.zeros(()) if jdotv is None else jdotv
    return _Efc(j, *args, jdotv)  # if j isn't batched, ignore

  jdotv = jp.zeros(j.shape[0]) if jdotv is None else jdotv
  args = list(args)
  for i, arg in enumerate(args):
    if not arg.shape or arg.shape[0] != j.shape[0]:
      args[i] = jp.tile(arg, (j.shape[0],) + (1,) * (len(arg.shape)))
  return _Efc(j, *args, jdotv)


def _efc_equality_connect(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for connect equality constraints."""

  eq_id = np.nonzero(m.eq_type == EqType.CONNECT)[0]
  if (m.opt.disableflags & DisableBit.EQUALITY) or eq_id.size == 0:
    return None

  @jax.vmap
  def rows(
      is_site, obj1id, obj2id, body1id, body2id, data, solref, solimp, active
  ):
    anchor1, anchor2 = data[0:3], data[3:6]

    pos1 = d.xmat[body1id] @ anchor1 + d.xpos[body1id]
    pos2 = d.xmat[body2id] @ anchor2 + d.xpos[body2id]

    if m.nsite:
      pos1 = jp.where(is_site, d.site_xpos[obj1id], pos1)
      pos2 = jp.where(is_site, d.site_xpos[obj2id], pos2)

    # error is difference in global positions
    pos = pos1 - pos2

    # compute Jacobian difference (opposite of contact: 0 - 1)
    jacp1, _ = support.jac(m, d, pos1, body1id)
    jacp2, _ = support.jac(m, d, pos2, body2id)
    j = (jacp1 - jacp2).T
    pos_imp = math.norm(pos)
    invweight = m.body_invweight0[body1id, 0] + m.body_invweight0[body2id, 0]
    zero = jp.zeros_like(pos)

    # Jdot * qvel of the constraint, as in mj_Jdotv
    jdotp1, _ = support.jac_dot(m, d, pos1, body1id)
    jdotp2, _ = support.jac_dot(m, d, pos2, body2id)
    jdotv = (jdotp1 - jdotp2).T @ d.qvel

    efc = _row(
        j, pos, pos_imp, invweight, solref, solimp, zero, zero, jdotv=jdotv
    )
    return jax.tree_util.tree_map(lambda x: x * active, efc)

  is_site = m.eq_objtype == ObjType.SITE
  body1id = np.copy(m.eq_obj1id)
  body2id = np.copy(m.eq_obj2id)

  if m.nsite:
    body1id[is_site] = m.site_bodyid[m.eq_obj1id[is_site]]
    body2id[is_site] = m.site_bodyid[m.eq_obj2id[is_site]]

  args = (
      is_site,
      m.eq_obj1id,
      m.eq_obj2id,
      body1id,
      body2id,
      m.eq_data,
      m.eq_solref,
      m.eq_solimp,
      d.eq_active,
  )
  args = jax.tree_util.tree_map(lambda x: x[eq_id], args)
  # concatenate to drop row grouping
  return jax.tree_util.tree_map(jp.concatenate, rows(*args))


def _efc_equality_weld(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for weld equality constraints."""

  eq_id = np.nonzero(m.eq_type == EqType.WELD)[0]
  if (m.opt.disableflags & DisableBit.EQUALITY) or eq_id.size == 0:
    return None

  @jax.vmap
  def rows(
      is_site, obj1id, obj2id, body1id, body2id, data, solref, solimp, active
  ):
    anchor1, anchor2 = data[0:3], data[3:6]
    relpose, torquescale = data[6:10], data[10]

    # error is difference in global position and orientation
    pos1 = d.xmat[body1id] @ anchor2 + d.xpos[body1id]
    pos2 = d.xmat[body2id] @ anchor1 + d.xpos[body2id]

    if m.nsite:
      pos1 = jp.where(is_site, d.site_xpos[obj1id], pos1)
      pos2 = jp.where(is_site, d.site_xpos[obj2id], pos2)

    cpos = pos1 - pos2

    # compute Jacobian difference (opposite of contact: 0 - 1)
    jacp1, jacr1 = support.jac(m, d, pos1, body1id)
    jacp2, jacr2 = support.jac(m, d, pos2, body2id)
    jacdifp = jacp1 - jacp2
    jacdifr = (jacr1 - jacr2) * torquescale

    # compute orientation error: neg(q1) * q0 * relpose (axis components only)
    quat = math.quat_mul(d.xquat[body1id], relpose)
    quat1 = math.quat_inv(d.xquat[body2id])

    if m.nsite:
      quat = jp.where(
          is_site, math.quat_mul(d.xquat[body1id], m.site_quat[obj1id]), quat
      )
      quat1 = jp.where(
          is_site,
          math.quat_inv(math.quat_mul(d.xquat[body2id], m.site_quat[obj2id])),
          quat1,
      )

    crot = math.quat_mul(quat1, quat)[1:]  # copy axis components

    pos = jp.concatenate((cpos, crot * torquescale))

    # correct rotation Jacobian: 0.5 * neg(q1) * (jac0-jac1) * q0 * relpose
    jac_fn = lambda j: math.quat_mul(math.quat_mul_axis(quat1, j), quat)[1:]
    jacdifr = 0.5 * jax.vmap(jac_fn)(jacdifr)
    j = jp.concatenate((jacdifp.T, jacdifr.T))
    pos_imp = math.norm(pos)
    invweight = m.body_invweight0[body1id] + m.body_invweight0[body2id]
    invweight = jp.repeat(invweight, 3, axis=0)
    zero = jp.zeros_like(pos)

    # Jdot * qvel of the constraint, as in mj_Jdotv
    jdotp1, jdotr1 = support.jac_dot(m, d, pos1, body1id)
    jdotp2, jdotr2 = support.jac_dot(m, d, pos2, body2id)
    jdotv_pos = (jdotp1 - jdotp2).T @ d.qvel
    djrdv = (jdotr1 - jdotr2).T @ d.qvel

    # time derivative of the rotation error: product rule on
    # neg(q1) * (jac0 - jac1) * q0 * relpose, with world-frame angular velocity
    quat0_full = d.xquat[body1id]
    quat1_full = d.xquat[body2id]
    quat_dot0r_relpose = relpose
    if m.nsite:
      quat0_full = jp.where(
          is_site, math.quat_mul(quat0_full, m.site_quat[obj1id]), quat0_full
      )
      quat1_full = jp.where(
          is_site, math.quat_mul(quat1_full, m.site_quat[obj2id]), quat1_full
      )
      quat_dot0r_relpose = jp.where(
          is_site, jp.array([1.0, 0.0, 0.0, 0.0]), relpose
      )
    omega1, omega2 = d.cvel[body1id][:3], d.cvel[body2id][:3]
    domega = omega1 - omega2

    def deriv(q, w):
      return 0.5 * math.quat_mul(jp.concatenate((jp.zeros(1), w)), q)

    quat_dot0r = math.quat_mul(deriv(quat0_full, omega1), quat_dot0r_relpose)
    quat_dot1 = deriv(quat1_full, omega2)
    neg_quat_dot1 = quat_dot1 * jp.array([1.0, -1.0, -1.0, -1.0])
    term1 = math.quat_mul(math.quat_mul_axis(neg_quat_dot1, domega), quat)
    term2 = math.quat_mul(math.quat_mul_axis(quat1, djrdv), quat)
    term3 = math.quat_mul(math.quat_mul_axis(quat1, domega), quat_dot0r)
    jdotv_rot = 0.5 * (term1 + term2 + term3)[1:] * torquescale
    jdotv = jp.concatenate((jdotv_pos, jdotv_rot))

    efc = _row(
        j, pos, pos_imp, invweight, solref, solimp, zero, zero, jdotv=jdotv
    )
    return jax.tree_util.tree_map(lambda x: x * active, efc)

  is_site = m.eq_objtype == ObjType.SITE
  body1id = np.copy(m.eq_obj1id)
  body2id = np.copy(m.eq_obj2id)

  if m.nsite:
    body1id[is_site] = m.site_bodyid[m.eq_obj1id[is_site]]
    body2id[is_site] = m.site_bodyid[m.eq_obj2id[is_site]]

  args = (
      is_site,
      m.eq_obj1id,
      m.eq_obj2id,
      body1id,
      body2id,
      m.eq_data,
      m.eq_solref,
      m.eq_solimp,
      d.eq_active,
  )
  args = jax.tree_util.tree_map(lambda x: x[eq_id], args)
  # concatenate to drop row grouping
  return jax.tree_util.tree_map(jp.concatenate, rows(*args))


def _efc_equality_joint(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for joint equality constraints."""

  eq_id = np.nonzero(m.eq_type == EqType.JOINT)[0]

  if (m.opt.disableflags & DisableBit.EQUALITY) or eq_id.size == 0:
    return None

  @jax.vmap
  def rows(
      obj2id, data, solref, solimp, active, dofadr1, dofadr2, qposadr1, qposadr2
  ):
    pos1, pos2 = d.qpos[qposadr1], d.qpos[qposadr2]
    ref1, ref2 = m.qpos0[qposadr1], m.qpos0[qposadr2]
    dif = (pos2 - ref2) * (obj2id > -1)
    dif_power = jp.power(dif, jp.arange(0, 5))
    pos = pos1 - ref1 - jp.dot(data[:5], dif_power)
    deriv = jp.dot(data[1:5], dif_power[:4] * jp.arange(1, 5)) * (obj2id > -1)

    j = jp.zeros((m.nv)).at[dofadr2].set(-deriv).at[dofadr1].set(1.0)
    invweight = m.dof_invweight0[dofadr1]
    invweight += m.dof_invweight0[dofadr2] * (obj2id > -1)
    zero = jp.zeros_like(pos)

    efc = _row(j, pos, pos, invweight, solref, solimp, zero, zero)
    return jax.tree_util.tree_map(lambda x: x * active, efc)

  args = (m.eq_obj1id, m.eq_obj2id, m.eq_data, m.eq_solref, m.eq_solimp)
  args += (d.eq_active,)
  args = jax.tree_util.tree_map(lambda x: x[eq_id], args)
  dofadr1, dofadr2 = m.jnt_dofadr[args[0]], m.jnt_dofadr[args[1]]
  qposadr1, qposadr2 = m.jnt_qposadr[args[0]], m.jnt_qposadr[args[1]]
  args = args[1:] + (dofadr1, dofadr2, qposadr1, qposadr2)

  return rows(*args)


def _efc_equality_tendon(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for tendon equality constraints."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError(
        '_efc_equality_tendon requires JAX backend implementation.'
    )

  eq_id = np.nonzero(m.eq_type == EqType.TENDON)[0]

  if (m.opt.disableflags & DisableBit.EQUALITY) or eq_id.size == 0:
    return None

  obj1id, obj2id, data, solref, solimp, active = jax.tree_util.tree_map(
      lambda x: x[eq_id],
      (
          m.eq_obj1id,
          m.eq_obj2id,
          m.eq_data,
          m.eq_solref,
          m.eq_solimp,
          d.eq_active,
      ),
  )

  @jax.vmap
  def rows(
      obj2id, data, solref, solimp, invweight, jac1, jac2, pos1, pos2, active
  ):
    dif = pos2 * (obj2id > -1)
    dif_power = jp.power(dif, jp.arange(0, 5))
    pos = pos1 - jp.dot(data[:5], dif_power)
    deriv = jp.dot(data[1:5], dif_power[:4] * jp.arange(1, 5)) * (obj2id > -1)
    j = jac1 + jac2 * -deriv
    zero = jp.zeros_like(pos)

    efc = _row(j, pos, pos, invweight, solref, solimp, zero, zero)
    return jax.tree_util.tree_map(lambda x: x * active, efc)

  inv1, inv2 = m.tendon_invweight0[obj1id], m.tendon_invweight0[obj2id]
  jac1, jac2 = d._impl.ten_J[obj1id], d._impl.ten_J[obj2id]
  pos1 = d.ten_length[obj1id] - m.tendon_length0[obj1id]
  pos2 = d.ten_length[obj2id] - m.tendon_length0[obj2id]
  invweight = inv1 + inv2 * (obj2id > -1)

  return rows(
      obj2id, data, solref, solimp, invweight, jac1, jac2, pos1, pos2, active
  )


def _efc_friction(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for dof frictionloss."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('_efc_friction requires JAX backend implementation.')

  dof_id = np.nonzero(m._impl.dof_hasfrictionloss)[0]
  tendon_id = np.nonzero(m._impl.tendon_hasfrictionloss)[0]

  size = dof_id.size + tendon_id.size
  if (m.opt.disableflags & DisableBit.FRICTIONLOSS) or (size == 0):
    return None

  args_dof = (jp.eye(m.nv), m.dof_frictionloss, m.dof_invweight0, m.dof_solref)
  args_dof += (m.dof_solimp,)
  args_dof = jax.tree_util.tree_map(lambda x: x[dof_id], args_dof)

  args_ten = (d._impl.ten_J, m.tendon_frictionloss, m.tendon_invweight0)
  args_ten += (m.tendon_solref_fri, m.tendon_solimp_fri)
  args_ten = jax.tree_util.tree_map(lambda x: x[tendon_id], args_ten)

  args = jax.tree_util.tree_map(
      lambda *x: jp.concatenate(x), args_dof, args_ten
  )

  @jax.vmap
  def rows(j, frictionloss, invweight, solref, solimp):
    z = jp.zeros_like(frictionloss)
    return _row(j, z, z, invweight, solref, solimp, z, frictionloss)

  return rows(*args)


def _efc_friction_capstan(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for tendon capstan friction."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError(
        '_efc_friction_capstan requires JAX backend implementation.'
    )

  if (m.opt.disableflags & DisableBit.FRICTIONLOSS) or not m._impl.ncap:
    return None

  @jax.vmap
  def rows(j_slip, beta, solref, solimp):
    j = jp.where(beta > 0, j_slip, jp.zeros_like(j_slip))
    invweight = jp.maximum(mujoco.mjMINVAL, jp.sum(j * j * m.dof_invweight0))
    z = jp.zeros((), dtype=beta.dtype)
    return _row(j, z, z, invweight, solref, solimp, z, z)

  tid = m._impl.cap_tendonid
  return rows(
      d._impl.ten_Jslip,
      d._impl.cap_beta,
      m.tendon_solref_fri[tid],
      m.tendon_solimp_fri[tid],
  )


def capstan_efc_adr(m: Model, d: Data) -> int:
  """Returns the starting efc row index of capstan friction rows."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('capstan_efc_adr requires JAX backend implementation.')
  return int(
      d._impl.ne
      + m._impl.dof_hasfrictionloss.sum()
      + m._impl.tendon_hasfrictionloss.sum()
  )


def capstan_tref(m: Model, d: Data) -> jax.Array:
  """Returns per-bend reference tension Tref (single read accessor)."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('capstan_tref requires JAX backend implementation.')
  return d._impl.ten_tref[m._impl.cap_tendonid]


def capstan_refresh_tref(m: Model, d: Data) -> Data:
  """Refreshes start-of-step per-tendon reference tension ten_tref."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError(
        'capstan_refresh_tref requires JAX backend implementation.'
    )
  if not m._impl.ncap:
    return d

  ten_f = jp.zeros(m.ntendon, dtype=d.ten_length.dtype)
  if m.nu and not (m.opt.disableflags & DisableBit.ACTUATION):
    (act_ten,) = np.nonzero(m.actuator_trntype == TrnType.TENDON)
    if act_ten.size:
      act_ids = act_ten[
          m._impl.tendon_capnum[m.actuator_trnid[act_ten, 0]] > 0
      ]
      if act_ids.size:
        ten_ids = m.actuator_trnid[act_ids, 0]
        ten_f = ten_f.at[ten_ids].add(
            d.actuator_force[act_ids] * m.actuator_gear[act_ids, 0]
        )

  val = -(ten_f + passive.tendon_force(m, d))
  ok = (m._impl.tendon_capnum > 0) & (val > 0.0) & jp.isfinite(val)
  tref = jp.where(ok, jp.where(ok, val, 0.0), 0.0)
  return d.tree_replace({'_impl.ten_tref': tref})  # pyrefly: ignore[bad-return]


def has_frictionloss(
    m: Union[Model, mujoco.MjModel],
) -> Tuple[np.ndarray, np.ndarray]:
  """Returns boolean masks of DOFs and tendons with frictionloss rows."""
  if isinstance(m, Model) and isinstance(m._impl, ModelJAX):
    return m._impl.dof_hasfrictionloss, m._impl.tendon_hasfrictionloss

  dof_fl = np.asarray(m.dof_frictionloss) > 0
  ten_fl = np.asarray(m.tendon_frictionloss) > 0
  if not m.flg_efficiency:
    return dof_fl, ten_fl

  has_eff = np.any(np.asarray(m.actuator_efficiency) < 1, axis=1)
  if not has_eff.any():
    return dof_fl, ten_fl

  trntype = m.actuator_trntype
  trnid = m.actuator_trnid[:, 0]
  is_jnt = has_eff & (
      (trntype == TrnType.JOINT) | (trntype == TrnType.JOINTINPARENT)
  )
  if is_jnt.any():
    jnt_ids = trnid[is_jnt]
    is_1dof = (m.jnt_type[jnt_ids] == JointType.HINGE) | (
        m.jnt_type[jnt_ids] == JointType.SLIDE
    )
    dof_fl[m.jnt_dofadr[jnt_ids[is_1dof]]] = True

  is_ten = has_eff & (trntype == TrnType.TENDON)
  if is_ten.any():
    ten_fl[trnid[is_ten]] = True

  return dof_fl, ten_fl


def _efficiency_actuators(m: Model) -> Tuple[np.ndarray, np.ndarray]:
  """Returns (act_ids, row_offsets) into scalar friction rows."""
  assert isinstance(m._impl, ModelJAX)
  if not m.nu or (m.opt.disableflags & DisableBit.ACTUATION):
    empty = np.empty(0, dtype=np.int32)
    return empty, empty

  enabled = ~support.actuator_disabled(m)
  trntype = m.actuator_trntype
  trnid = m.actuator_trnid[:, 0]
  act_parts, row_parts = [], []

  dof_fl = m._impl.dof_hasfrictionloss
  nf_dof = int(dof_fl.sum())
  if nf_dof:
    (jnt_act,) = np.nonzero(
        enabled
        & ((trntype == TrnType.JOINT) | (trntype == TrnType.JOINTINPARENT))
    )
    if jnt_act.size:
      jnt_ids = trnid[jnt_act]
      is_1dof = (m.jnt_type[jnt_ids] == JointType.HINGE) | (
          m.jnt_type[jnt_ids] == JointType.SLIDE
      )
      jnt_act = jnt_act[is_1dof]
      dof_ids = m.jnt_dofadr[trnid[jnt_act]]
      keep = dof_fl[dof_ids]
      if keep.any():
        dof_rank = np.cumsum(dof_fl) - 1
        act_parts.append(jnt_act[keep])
        row_parts.append(dof_rank[dof_ids[keep]])

  ten_fl = m._impl.tendon_hasfrictionloss
  if ten_fl.any():
    (ten_act,) = np.nonzero(enabled & (trntype == TrnType.TENDON))
    if ten_act.size:
      ten_ids = trnid[ten_act]
      keep = ten_fl[ten_ids]
      if keep.any():
        ten_rank = np.cumsum(ten_fl) - 1
        act_parts.append(ten_act[keep])
        row_parts.append(nf_dof + ten_rank[ten_ids[keep]])

  if not act_parts:
    empty = np.empty(0, dtype=np.int32)
    return empty, empty
  return np.concatenate(act_parts), np.concatenate(row_parts)


def _efficiency_terms(
    m: Model, d: Data
) -> Tuple[Optional[jax.Array], Optional[jax.Array]]:
  """Returns (floss_add, shift) for scalar friction rows, or (None, None)."""
  assert isinstance(m._impl, ModelJAX) and isinstance(d._impl, DataJAX)
  if (
      not m.flg_efficiency
      or d._impl.nf <= 0
      or d._impl.efc_frictionloss.size == 0
      or (m.opt.disableflags & DisableBit.FRICTIONLOSS)
  ):
    return None, None

  act_ids, row_ids = _efficiency_actuators(m)
  if not act_ids.size:
    return None, None

  nf_scalar = int(
      m._impl.dof_hasfrictionloss.sum() + m._impl.tendon_hasfrictionloss.sum()
  )
  eta = m.actuator_efficiency[act_ids]
  has_eff = (eta[:, 0] < 1.0) | (eta[:, 1] < 1.0)
  mu_avg, mu_dif = support.actuator_efficiency_mu(eta)
  tau_m = d.actuator_force[act_ids] * m.actuator_gear[act_ids, 0]
  dtype = d._impl.efc_frictionloss.dtype
  floss_i = jp.where(has_eff, mu_avg * jp.abs(tau_m), 0.0)
  shift_i = jp.where(has_eff, mu_dif * tau_m, 0.0)
  floss_add = jp.zeros(nf_scalar, dtype=dtype).at[row_ids].add(floss_i)
  shift = jp.zeros(nf_scalar, dtype=dtype).at[row_ids].add(shift_i)
  # ignore zero-padded dropped or uninitialized rows (efc_D == 0)
  ne = d._impl.ne
  valid = d._impl.efc_D[ne : ne + nf_scalar] > 0.0
  return jp.where(valid, floss_add, 0.0), jp.where(valid, shift, 0.0)


def efficiency_shift(m: Model, d: Data) -> Optional[jax.Array]:
  """Returns midpoint shift for scalar friction rows, or None if inactive."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('efficiency_shift requires JAX backend implementation.')
  _, shift = _efficiency_terms(m, d)
  return shift


def efficiency_refresh(m: Model, d: Data) -> Tuple[Data, Optional[jax.Array]]:
  """Overwrites scalar efc_frictionloss with base + loss; returns (d, shift)."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('efficiency_refresh requires JAX backend implementation.')
  if (
      not m.flg_efficiency
      or d._impl.nf <= 0
      or d._impl.efc_frictionloss.size == 0
      or (m.opt.disableflags & DisableBit.FRICTIONLOSS)
  ):
    return d, None

  dof_id = np.nonzero(m._impl.dof_hasfrictionloss)[0]
  tendon_id = np.nonzero(m._impl.tendon_hasfrictionloss)[0]
  nf_scalar = dof_id.size + tendon_id.size
  if not nf_scalar:
    return d, None

  base = jp.concatenate(
      (m.dof_frictionloss[dof_id], m.tendon_frictionloss[tendon_id])
  )
  floss_add, shift = _efficiency_terms(m, d)
  floss = base if floss_add is None else base + floss_add
  ne = d._impl.ne
  # keep zero-padded dropped or uninitialized rows (efc_D == 0) at zero bound
  valid = d._impl.efc_D[ne : ne + nf_scalar] > 0.0
  floss = jp.where(valid, floss, 0.0)
  efc_fl = d._impl.efc_frictionloss.at[ne : ne + nf_scalar].set(floss)
  return d.tree_replace({'_impl.efc_frictionloss': efc_fl}), shift  # pyrefly: ignore[bad-return]


def _efc_limit_ball(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for ball joint limits."""

  jnt_id = np.nonzero((m.jnt_type == JointType.BALL) & m.jnt_limited)[0]

  if (m.opt.disableflags & DisableBit.LIMIT) or jnt_id.size == 0:
    return None

  @jax.vmap
  def rows(qposadr, dofadr, jnt_range, jnt_margin, solref, solimp):
    axis, angle = math.quat_to_axis_angle(d.qpos[jp.arange(4) + qposadr])
    # ball rotation angle is always positive
    axis, angle = math.normalize_with_norm(axis * angle)
    pos = jp.amax(jnt_range) - angle - jnt_margin
    active = pos < 0
    j = jp.zeros(m.nv).at[jp.arange(3) + dofadr].set(-axis)
    invweight = m.dof_invweight0[dofadr]
    z = jp.zeros_like(pos)

    return _row(
        j * active, pos * active, pos, invweight, solref, solimp, jnt_margin, z
    )

  args = (m.jnt_qposadr, m.jnt_dofadr, m.jnt_range, m.jnt_margin, m.jnt_solref)
  args += (m.jnt_solimp,)
  args = jax.tree_util.tree_map(lambda x: x[jnt_id], args)

  return rows(*args)


def _efc_limit_slide_hinge(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for slide and hinge joint limits."""

  slide_hinge = np.isin(m.jnt_type, (JointType.SLIDE, JointType.HINGE))
  jnt_id = np.nonzero(slide_hinge & m.jnt_limited)[0]

  if (m.opt.disableflags & DisableBit.LIMIT) or jnt_id.size == 0:
    return None

  @jax.vmap
  def rows(qposadr, dofadr, jnt_range, jnt_margin, solref, solimp):
    qpos = d.qpos[qposadr]
    dist_min, dist_max = qpos - jnt_range[0], jnt_range[1] - qpos
    pos = jp.minimum(dist_min, dist_max) - jnt_margin
    active = pos < 0
    j = jp.zeros(m.nv).at[dofadr].set((dist_min < dist_max) * 2 - 1)
    invweight = m.dof_invweight0[dofadr]
    z = jp.zeros_like(pos)

    return _row(
        j * active, pos * active, pos, invweight, solref, solimp, jnt_margin, z
    )

  args = (m.jnt_qposadr, m.jnt_dofadr, m.jnt_range, m.jnt_margin, m.jnt_solref)
  args += (m.jnt_solimp,)
  args = jax.tree_util.tree_map(lambda x: x[jnt_id], args)

  return rows(*args)


def _efc_limit_tendon(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for tendon limits."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError('_efc_limit_tendon requires JAX backend implementation.')

  tendon_id = np.nonzero(m.tendon_limited)[0]

  if (m.opt.disableflags & DisableBit.LIMIT) or tendon_id.size == 0:
    return None

  length, j, range_, margin, invweight, solref, solimp = jax.tree_util.tree_map(
      lambda x: x[tendon_id],
      (
          d.ten_length,
          d._impl.ten_J,
          m.tendon_range,
          m.tendon_margin,
          m.tendon_invweight0,
          m.tendon_solref_lim,
          m.tendon_solimp_lim,
      ),
  )

  dist_min, dist_max = length - range_[:, 0], range_[:, 1] - length
  pos = jp.minimum(dist_min, dist_max) - margin
  active = pos < 0
  j = jax.vmap(jp.multiply)(j, ((dist_min < dist_max) * 2 - 1) * active)
  zero = jp.zeros_like(pos)

  return jax.vmap(_row)(
      j, pos * active, pos, invweight, solref, solimp, margin, zero
  )


def _efc_contact_frictionless(m: Model, d: Data) -> Optional[_Efc]:
  """Calculates constraint rows for frictionless contacts."""
  if not isinstance(m._impl, ModelJAX) or not isinstance(d._impl, DataJAX):
    raise ValueError(
        '_efc_contact_frictionless requires JAX backend implementation.'
    )

  con_id = np.nonzero(d._impl.contact.dim == 1)[0]

  if con_id.size == 0:
    return None

  @jax.vmap
  def rows(c: Contact):
    pos = c.dist - c.includemargin
    active = pos < 0
    body1, body2 = jp.array(m.geom_bodyid)[c.geom]
    jac1p, _ = support.jac(m, d, c.pos, body1)
    jac2p, _ = support.jac(m, d, c.pos, body2)
    j = (c.frame @ (jac2p - jac1p).T)[0]
    invweight = m.body_invweight0[body1, 0] + m.body_invweight0[body2, 0]

    return _row(
        j * active,
        pos * active,
        pos,
        invweight,
        c.solref,
        c.solimp,
        c.includemargin,
        jp.zeros_like(pos),
    )

  contact = jax.tree_util.tree_map(lambda x: x[con_id], d._impl.contact)

  return rows(contact)


def _efc_contact_pyramidal(m: Model, d: Data, condim: int) -> Optional[_Efc]:
  """Calculates constraint rows for frictional pyramidal contacts."""
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError(
        '_efc_contact_pyramidal requires JAX backend implementation.'
    )

  con_id = np.nonzero(d._impl.contact.dim == condim)[0]

  if con_id.size == 0:
    return None

  @jax.vmap
  def rows(c: Contact):
    pos = c.dist - c.includemargin
    active = pos < 0
    body1, body2 = jp.array(m.geom_bodyid)[c.geom]
    jac1p, jac1r = support.jac(m, d, c.pos, body1)
    jac2p, jac2r = support.jac(m, d, c.pos, body2)
    diff = c.frame @ (jac2p - jac1p).T
    if condim > 3:
      diff = jp.concatenate((diff, (c.frame @ (jac2r - jac1r).T)), axis=0)
    # a pair of opposing pyramid edges per friction dimension
    # repeat friction directions with positive and negative sign
    fri = jp.repeat(c.friction[: condim - 1], 2, axis=0).at[1::2].mul(-1)
    # repeat condims of jacdiff to match +/- friction directions
    j = diff[0] + jp.repeat(diff[1:condim], 2, axis=0) * fri[:, None]

    # pyramidal has common invweight across all edges
    invweight = m.body_invweight0[body1, 0] + m.body_invweight0[body2, 0]
    invweight = invweight + fri[0] * fri[0] * invweight
    invweight = invweight * 2 * fri[0] * fri[0] / m.opt.impratio

    return _row(
        j * active,
        pos * active,
        pos,
        invweight,
        c.solref,
        c.solimp,
        c.includemargin,
        jp.zeros_like(pos),
    )

  contact = jax.tree_util.tree_map(lambda x: x[con_id], d._impl.contact)
  # concatenate to drop row grouping
  return jax.tree_util.tree_map(jp.concatenate, rows(contact))


def _efc_contact_elliptic(m: Model, d: Data, condim: int) -> Optional[_Efc]:
  """Calculates constraint rows for frictional elliptic contacts."""
  if (
      not isinstance(m._impl, ModelJAX)
      or not isinstance(d._impl, DataJAX)
      or not isinstance(m.opt._impl, OptionJAX)
  ):
    raise ValueError(
        '_efc_contact_elliptic requires JAX backend implementation.'
    )

  con_id = np.nonzero(d._impl.contact.dim == condim)[0]

  if con_id.size == 0:
    return None

  @jax.vmap
  def rows(c: Contact):
    pos = c.dist - c.includemargin
    active = pos < 0
    obj1id, obj2id = jp.array(m.geom_bodyid)[c.geom]
    jac1p, jac1r = support.jac(m, d, c.pos, obj1id)
    jac2p, jac2r = support.jac(m, d, c.pos, obj2id)
    j = c.frame @ (jac2p - jac1p).T
    if condim > 3:
      j = jp.concatenate((j, (c.frame @ (jac2r - jac1r).T)[: condim - 3]))
    invweight = m.body_invweight0[obj1id, 0] + m.body_invweight0[obj2id, 0]

    # normal row comes from solref, remaining rows from solreffriction
    solreffriction = c.solreffriction + c.solref * ~c.solreffriction.any()
    solreffriction = jp.tile(solreffriction, (condim - 1, 1))
    solref = jp.concatenate((c.solref[None], solreffriction))
    fri = jp.square(c.friction[0]) / jp.square(c.friction[1 : condim - 1])
    invweight = jp.array([invweight, invweight / m.opt.impratio])
    invweight = jp.concatenate((invweight, invweight[1] * fri))
    pos_aref = jp.zeros(condim).at[0].set(pos)

    return _row(
        j * active,
        pos_aref * active,
        pos,
        invweight,
        solref,
        c.solimp,
        c.includemargin,
        jp.zeros_like(pos),
    )

  contact = jax.tree_util.tree_map(lambda x: x[con_id], d._impl.contact)
  # concatenate to drop row grouping
  return jax.tree_util.tree_map(jp.concatenate, rows(contact))


def counts(efc_type: np.ndarray) -> Tuple[int, int, int, int]:
  """Returns equality, friction, limit, and contact constraint counts."""
  ne = (efc_type == ConstraintType.EQUALITY).sum()
  nf = (efc_type == ConstraintType.FRICTION_DOF).sum()
  nf += (efc_type == ConstraintType.FRICTION_TENDON).sum()
  nf += (efc_type == ConstraintType.FRICTION_CAPSTAN).sum()
  nl = (efc_type == ConstraintType.LIMIT_JOINT).sum()
  nl += (efc_type == ConstraintType.LIMIT_TENDON).sum()
  nc_f = (efc_type == ConstraintType.CONTACT_FRICTIONLESS).sum()
  nc_p = (efc_type == ConstraintType.CONTACT_PYRAMIDAL).sum()
  nc_e = (efc_type == ConstraintType.CONTACT_ELLIPTIC).sum()
  nc = nc_f + nc_p + nc_e

  return ne, nf, nl, nc  # pyrefly: ignore[bad-return]


def make_efc_type(
    m: Union[Model, mujoco.MjModel], dim: Optional[np.ndarray] = None
) -> np.ndarray:
  """Returns efc_type that outlines the type of each constraint row."""
  if m.opt.disableflags & DisableBit.CONSTRAINT:
    return np.empty(0, dtype=int)

  dim = collision_driver.make_condim(m) if dim is None else dim
  efc_types = []

  if not m.opt.disableflags & DisableBit.EQUALITY:
    num_rows = (m.eq_type == EqType.CONNECT).sum() * 3
    num_rows += (m.eq_type == EqType.WELD).sum() * 6
    num_rows += (m.eq_type == EqType.JOINT).sum()
    num_rows += (m.eq_type == EqType.TENDON).sum()
    efc_types += [ConstraintType.EQUALITY] * num_rows

  if not m.opt.disableflags & DisableBit.FRICTIONLOSS:
    dof_fl, ten_fl = has_frictionloss(m)
    efc_types += [ConstraintType.FRICTION_DOF] * int(dof_fl.sum())
    efc_types += [ConstraintType.FRICTION_TENDON] * int(ten_fl.sum())
    nf_cap = (
        m._impl.ncap
        if isinstance(m, Model) and isinstance(m._impl, ModelJAX)
        else int(m.ncap)
    )
    efc_types += [ConstraintType.FRICTION_CAPSTAN] * nf_cap

  if not m.opt.disableflags & DisableBit.LIMIT:
    efc_types += [ConstraintType.LIMIT_JOINT] * m.jnt_limited.sum()
    efc_types += [ConstraintType.LIMIT_TENDON] * m.tendon_limited.sum()

  if not m.opt.disableflags & DisableBit.CONTACT:
    for condim in (1, 3, 4, 6):
      n = (dim == condim).sum()
      if condim == 1:
        efc_types += [ConstraintType.CONTACT_FRICTIONLESS] * n
      elif m.opt.cone == ConeType.PYRAMIDAL:
        efc_types += [ConstraintType.CONTACT_PYRAMIDAL] * (condim - 1) * 2 * n
      elif m.opt.cone == ConeType.ELLIPTIC:
        efc_types += [ConstraintType.CONTACT_ELLIPTIC] * condim * n
      else:
        raise ValueError(f'Unknown cone: {m.opt.cone}')

  return np.array(efc_types)


def make_efc_address(
    m: Union[Model, mujoco.MjModel], dim: np.ndarray, efc_type: np.ndarray
) -> np.ndarray:
  """Returns efc_address that maps contacts to constraint row address."""
  _, _, _, nc = counts(efc_type)
  if nc == 0:
    return np.full(dim.size, -1, dtype=int)

  offsets = np.array([0], dtype=int)
  for condim in (1, 3, 4, 6):
    n = (dim == condim).sum()
    if n == 0:
      continue
    if condim == 1:
      offsets = np.concatenate((offsets, [1] * n))
    elif m.opt.cone == ConeType.PYRAMIDAL:
      offsets = np.concatenate((offsets, [(condim - 1) * 2] * n))
    elif m.opt.cone == ConeType.ELLIPTIC:
      offsets = np.concatenate((offsets, [condim] * n))
    else:
      raise ValueError(f'Unknown cone: {m.opt.cone}')

  address = efc_type.size - nc + np.cumsum(offsets)[:-1]

  return address


def make_constraint(m: Model, d: Data) -> Data:
  """Creates constraint jacobians and other supporting data."""

  if m.opt.disableflags & DisableBit.CONSTRAINT:
    efcs = ()
  else:
    # Jdot * qvel of connect and weld needs cvel and cdof_dot at this qvel
    d_vel = smooth.com_vel(m, d)
    efcs = (
        _efc_equality_connect(m, d_vel),
        _efc_equality_weld(m, d_vel),
        _efc_equality_joint(m, d),
        _efc_equality_tendon(m, d),
        _efc_friction(m, d),
        _efc_friction_capstan(m, d),
        _efc_limit_ball(m, d),
        _efc_limit_slide_hinge(m, d),
        _efc_limit_tendon(m, d),
        _efc_contact_frictionless(m, d),
    )
    if m.opt.cone == ConeType.ELLIPTIC:
      con_fn = _efc_contact_elliptic
    else:
      con_fn = _efc_contact_pyramidal
    efcs += tuple(con_fn(m, d, dim) for dim in (3, 4, 6))
    efcs = tuple(efc for efc in efcs if efc is not None)

  if not efcs:
    z = jp.empty(0)
    d = d.tree_replace({'_impl.efc_J': jp.empty((0, m.nv))})  # pyrefly: ignore[bad-assignment]
    d = d.tree_replace({  # pyrefly: ignore[bad-assignment]
        '_impl.efc_D': z,
        '_impl.efc_aref': z,
        '_impl.efc_frictionloss': z,
        '_impl.efc_pos': z,
        '_impl.efc_margin': z,
    })
    return d

  efc = jax.tree_util.tree_map(lambda *x: jp.concatenate(x), *efcs)

  @jax.vmap
  def fn(efc):
    k, b, imp = _kbi(m, efc.solref, efc.solimp, efc.pos_imp)
    r = jp.maximum(efc.invweight * (1 - imp) / imp, mujoco.mjMINVAL)
    aref = -b * (efc.J @ d.qvel) - k * imp * efc.pos_aref - efc.jdotv
    return aref, r, efc.pos_aref + efc.margin, efc.margin, efc.frictionloss

  aref, r, pos, margin, frictionloss = fn(efc)
  d = d.tree_replace({  # pyrefly: ignore[bad-assignment]
      '_impl.efc_J': efc.J,
      '_impl.efc_D': 1 / r,
      '_impl.efc_aref': aref,
      '_impl.efc_pos': pos,
      '_impl.efc_margin': margin,
  })
  d = d.tree_replace({'_impl.efc_frictionloss': frictionloss})  # pyrefly: ignore[bad-assignment]

  return d
