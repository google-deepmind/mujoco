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

from typing import NamedTuple, Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.types import FLEX_INTERP_MAX_NODES
from mujoco.mjx.third_party.mujoco_warp._src.types import FLEX_STIFFNESS_3D
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import ROD_HINGE_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import SHELL_BEND_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import JointType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import TendonType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import mat66
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6i
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False})


@wp.func
def _pow2(val: float) -> float:
  return val * val


@wp.func
def _pow4(val: float) -> float:
  sq = val * val
  return sq * sq


@wp.func
def geom_semiaxes(size: wp.vec3, geom_type: int) -> wp.vec3:  # kernel_analyzer: ignore
  if geom_type == GeomType.SPHERE:
    r = size[0]
    return wp.vec3(r, r, r)

  if geom_type == GeomType.CAPSULE:
    radius = size[0]
    half_length = size[1]
    return wp.vec3(radius, radius, half_length + radius)

  if geom_type == GeomType.CYLINDER:
    radius = size[0]
    half_length = size[1]
    return wp.vec3(radius, radius, half_length)

  # ellipsoid, box, mesh, sdf -> use size directly
  return size


@wp.func
def ellipsoid_max_moment(size: wp.vec3, dir: int) -> float:
  d0 = size[dir]
  d1 = size[(dir + 1) % 3]
  d2 = size[(dir + 2) % 3]
  return wp.static(8.0 / 15.0 * wp.pi) * d0 * _pow4(wp.max(d1, d2))


@wp.func
def wrap_angle(a: float) -> float:
  """Wrap an angle into [-pi, pi]."""
  if a > wp.pi or a < -wp.pi:
    a -= wp.static(2.0 * wp.pi) * wp.floor((a + wp.pi) / wp.static(2.0 * wp.pi))
  return a


@wp.func
def dihedral_angle_grad(x0: wp.vec3, x1: wp.vec3, x2: wp.vec3, x3: wp.vec3) -> tuple[bool, float, mat43]:
  """Signed dihedral angle in [-pi, pi] and regularized gradient w.r.t.

  (x0, x1, x2, x3).
  """
  e0 = x1 - x0
  e1 = x2 - x0
  e2 = x3 - x0
  e3 = x2 - x1
  e4 = x3 - x1

  n1 = wp.cross(e0, e1)
  n2 = wp.cross(e2, e0)

  L2 = wp.dot(e0, e0)
  n1_sq = wp.dot(n1, n1)
  n2_sq = wp.dot(n2, n2)
  min_sq = wp.static(MJ_MINVAL * MJ_MINVAL)
  if L2 <= min_sq or n1_sq <= min_sq or n2_sq <= min_sq:
    return False, 0.0, mat43()
  L = wp.sqrt(L2)

  # shared aspect-ratio floor (altitude/edge >= 1e-3) bounds 1/|n|^2 on collapsed flaps while
  # scaling both flaps equally so exact torque cancellation (rigid-rotation invariance) holds
  floor = 1.0e-6 * L2 * L2
  inv1 = float(0.0)
  inv2 = float(0.0)
  if n1_sq < floor and n1_sq <= n2_sq:
    denom = L * floor
    if denom <= 0.0:
      return False, 0.0, mat43()
    inv1 = 1.0 / denom
    inv2 = (n1_sq / n2_sq) / denom
  elif n2_sq < floor:
    denom = L * floor
    if denom <= 0.0:
      return False, 0.0, mat43()
    inv1 = (n2_sq / n1_sq) / denom
    inv2 = 1.0 / denom
  else:
    denom1 = L * n1_sq
    denom2 = L * n2_sq
    if denom1 <= 0.0 or denom2 <= 0.0:
      return False, 0.0, mat43()
    inv1 = 1.0 / denom1
    inv2 = 1.0 / denom2

  s = wp.dot(wp.cross(n1, n2), e0) / L
  c = wp.dot(n1, n2)
  theta = wp.atan2(s, c)

  u1 = n1 * inv1
  u2 = n2 * inv2
  c01 = -wp.dot(e0, e3)
  c02 = -wp.dot(e0, e4)
  c11 = wp.dot(e0, e1)
  c12 = wp.dot(e0, e2)

  grad = mat43()
  grad[0] = c01 * u1 + c02 * u2
  grad[1] = c11 * u1 + c12 * u2
  grad[2] = -L2 * u1
  grad[3] = -L2 * u2
  return True, theta, grad


@wp.func
def _patch_index(patch: vec6i, np_: int, vid: int) -> int:
  for p in range(6):
    if p < np_ and patch[p] == vid:
      return p
  return -1


@wp.func
def shell_bend_patch(
  elem: wp.vec3i,
  eedge: wp.vec3i,
  edgeadr: int,
  flex_edgeflap: wp.array[wp.vec2i],
) -> tuple[int, vec6i]:
  """Collect up to 6 unique local vertex ids of triangle's 2D bending patch."""
  patch = vec6i(elem[0], elem[1], elem[2], -1, -1, -1)
  np_ = int(3)
  for k in range(3):
    flap = flex_edgeflap[edgeadr + eedge[k]]
    if flap[1] < 0:
      continue
    opp = int(-1)
    if flap[0] == elem[k]:
      opp = flap[1]
    elif flap[1] == elem[k]:
      opp = flap[0]
    else:
      continue
    found = False
    for i in range(6):
      if i < np_ and patch[i] == opp:
        found = True
    if not found and np_ < 6:
      patch[np_] = opp
      np_ += 1
  return np_, patch


@wp.func
def shell_bend_edge_grad(
  vpos: mat63,
  np_: int,
  patch: vec6i,
  edge: wp.vec2i,
  flap: wp.vec2i,
  opp_expected: int,
) -> tuple[bool, float, mat63]:
  """Dihedral angle and patch-indexed gradient matrix for one triangle edge."""
  if flap[1] < 0 or (flap[0] != opp_expected and flap[1] != opp_expected):
    return False, 0.0, mat63()
  p0 = _patch_index(patch, np_, edge[0])
  p1 = _patch_index(patch, np_, edge[1])
  p2 = _patch_index(patch, np_, flap[0])
  p3 = _patch_index(patch, np_, flap[1])
  if p0 < 0 or p1 < 0 or p2 < 0 or p3 < 0:
    return False, 0.0, mat63()
  ok, theta, g = dihedral_angle_grad(vpos[p0], vpos[p1], vpos[p2], vpos[p3])
  if not ok:
    return False, 0.0, mat63()
  gk = mat63()
  gk[p0] = gk[p0] + g[0]
  gk[p1] = gk[p1] + g[1]
  gk[p2] = gk[p2] + g[2]
  gk[p3] = gk[p3] + g[3]
  return True, theta, gk


@wp.kernel
def _spring_damper_dof_passive(
  # Model:
  opt_disableflags: int,
  qpos_spring: wp.array2d[float],
  jnt_type: wp.array[int],
  jnt_qposadr: wp.array[int],
  jnt_dofadr: wp.array[int],
  jnt_actuatorid: wp.array[int],
  jnt_plasticadr: wp.array[int],
  jnt_stiffness: wp.array2d[float],
  jnt_stiffnesspoly: wp.array2d[wp.vec2],
  dof_damping: wp.array2d[float],
  dof_dampingpoly: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # Data in:
  qpos_in: wp.array2d[float],
  qvel_in: wp.array2d[float],
  plastic_in: wp.array2d[float],
  # Data out:
  qfrc_spring_out: wp.array2d[float],
  qfrc_damper_out: wp.array2d[float],
):
  worldid, jntid = wp.tid()
  dofid = jnt_dofadr[jntid]
  jnttype = jnt_type[jntid]
  stiffness = jnt_stiffness[worldid % jnt_stiffness.shape[0], jntid]
  spoly = jnt_stiffnesspoly[worldid % jnt_stiffnesspoly.shape[0], jntid]
  has_stiffness = (stiffness != 0.0 or spoly[0] != 0.0 or spoly[1] != 0.0) and not (opt_disableflags & DisableBit.SPRING)

  ndof = 1
  if jnttype == JointType.FREE:
    ndof = 6
  elif jnttype == JointType.BALL:
    ndof = 3
  if opt_disableflags & DisableBit.DAMPER:
    for i in range(ndof):
      qfrc_damper_out[worldid, dofid + i] = 0.0
  else:
    dof_damping_id = worldid % dof_damping.shape[0]
    dof_dampingpoly_id = worldid % dof_dampingpoly.shape[0]
    act_damping, act_dpoly = util_misc.actuator_target_damping(
      actuator_trntype,
      actuator_trnid,
      actuator_damping,
      actuator_dampingpoly,
      actuator_gear,
      worldid,
      ObjType.JOINT,
      jntid,
      jnt_actuatorid[jntid],
    )
    for i in range(ndof):
      damping = dof_damping[dof_damping_id, dofid + i] + act_damping
      dpoly = dof_dampingpoly[dof_dampingpoly_id, dofid + i] + act_dpoly
      if damping != 0.0 or dpoly[0] != 0.0 or dpoly[1] != 0.0:
        v = qvel_in[worldid, dofid + i]
        qfrc_damper_out[worldid, dofid + i] = -v * util_misc._poly_force(damping, dpoly, v, 1)
      else:
        qfrc_damper_out[worldid, dofid + i] = 0.0

  if not has_stiffness:
    for i in range(ndof):
      qfrc_spring_out[worldid, dofid + i] = 0.0
    return
  qposid = jnt_qposadr[jntid]
  qpos_spring_id = worldid % qpos_spring.shape[0]
  padr = jnt_plasticadr[jntid]

  if jnttype == JointType.FREE:
    # spring
    ref_pos = wp.vec3(
      qpos_spring[qpos_spring_id, qposid + 0],
      qpos_spring[qpos_spring_id, qposid + 1],
      qpos_spring[qpos_spring_id, qposid + 2],
    )
    ref = wp.quat(
      qpos_spring[qpos_spring_id, qposid + 3],
      qpos_spring[qpos_spring_id, qposid + 4],
      qpos_spring[qpos_spring_id, qposid + 5],
      qpos_spring[qpos_spring_id, qposid + 6],
    )
    dif = wp.vec3(
      qpos_in[worldid, qposid + 0] - ref_pos[0],
      qpos_in[worldid, qposid + 1] - ref_pos[1],
      qpos_in[worldid, qposid + 2] - ref_pos[2],
    )
    r = wp.length(dif)
    k = util_misc._poly_force(stiffness, spoly, r, 0)
    qfrc_spring_out[worldid, dofid + 0] = -k * dif[0]
    qfrc_spring_out[worldid, dofid + 1] = -k * dif[1]
    qfrc_spring_out[worldid, dofid + 2] = -k * dif[2]

    rot = wp.quat(
      qpos_in[worldid, qposid + 3],
      qpos_in[worldid, qposid + 4],
      qpos_in[worldid, qposid + 5],
      qpos_in[worldid, qposid + 6],
    )
    rot = wp.normalize(rot)
    dif = math.quat_sub(rot, ref)
    r_rot = wp.length(dif)
    k_rot = util_misc._poly_force(stiffness, spoly, r_rot, 0)
    qfrc_spring_out[worldid, dofid + 3] = -k_rot * dif[0]
    qfrc_spring_out[worldid, dofid + 4] = -k_rot * dif[1]
    qfrc_spring_out[worldid, dofid + 5] = -k_rot * dif[2]

  elif jnttype == JointType.BALL:
    # spring
    rot = wp.quat(
      qpos_in[worldid, qposid + 0],
      qpos_in[worldid, qposid + 1],
      qpos_in[worldid, qposid + 2],
      qpos_in[worldid, qposid + 3],
    )
    rot = wp.normalize(rot)
    if padr >= 0:
      ref = wp.quat(
        plastic_in[worldid, padr + 0],
        plastic_in[worldid, padr + 1],
        plastic_in[worldid, padr + 2],
        plastic_in[worldid, padr + 3],
      )
    else:
      ref = wp.quat(
        qpos_spring[qpos_spring_id, qposid + 0],
        qpos_spring[qpos_spring_id, qposid + 1],
        qpos_spring[qpos_spring_id, qposid + 2],
        qpos_spring[qpos_spring_id, qposid + 3],
      )
    dif = math.quat_sub(rot, ref)
    r = wp.length(dif)
    k = util_misc._poly_force(stiffness, spoly, r, 0)
    qfrc_spring_out[worldid, dofid + 0] = -k * dif[0]
    qfrc_spring_out[worldid, dofid + 1] = -k * dif[1]
    qfrc_spring_out[worldid, dofid + 2] = -k * dif[2]

  else:  # mjJNT_SLIDE, mjJNT_HINGE
    # spring
    ref_scalar = plastic_in[worldid, padr] if padr >= 0 else qpos_spring[qpos_spring_id, qposid]
    fdif = qpos_in[worldid, qposid] - ref_scalar
    qfrc_spring_out[worldid, dofid] = -fdif * util_misc._poly_force(stiffness, spoly, fdif, 0)


@cache_kernel
def _spring_damper_tendon_passive(max_ten_J_rownnz: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 2 * max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tendon_type: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_plasticadr: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_lengthspring: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    plastic_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    ten_velocity_in: wp.array2d[float],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Data out:
    qfrc_spring_out: wp.array2d[float],
    qfrc_damper_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()

    has_stiffness = False
    stiffness = float(0.0)
    spoly = wp.vec2(0.0)
    if not dsbl_spring:
      stiffness = tendon_stiffness[worldid % tendon_stiffness.shape[0], tenid]
      spoly = tendon_stiffnesspoly[worldid % tendon_stiffnesspoly.shape[0], tenid]
      has_stiffness = stiffness != 0.0 or spoly[0] != 0.0 or spoly[1] != 0.0

    has_damping = False
    damping = float(0.0)
    dpoly = wp.vec2(0.0)
    if not dsbl_damper:
      damping, dpoly = util_misc.tendon_damping_total(
        tendon_actuatorid,
        tendon_damping,
        tendon_dampingpoly,
        actuator_trntype,
        actuator_trnid,
        actuator_damping,
        actuator_dampingpoly,
        actuator_gear,
        worldid,
        tenid,
      )
      has_damping = damping != 0.0 or dpoly[0] != 0.0 or dpoly[1] != 0.0

    if not has_stiffness and not has_damping:
      return

    length = ten_length_in[worldid, tenid]
    v = ten_velocity_in[worldid, tenid]
    padr = tendon_plasticadr[tenid]
    if padr >= 0:
      lower = plastic_in[worldid, padr + 0]
      upper = plastic_in[worldid, padr + 1]
    else:
      lengthspring = tendon_lengthspring[worldid % tendon_lengthspring.shape[0], tenid]
      lower = lengthspring[0]
      upper = lengthspring[1]

    frc_spring = float(0.0)
    frc_damper = float(0.0)

    # cable: pull-only spring-damper
    if tendon_type[tenid] == TendonType.SPATIAL and lower == 0.0 and upper > 0.0:
      if has_stiffness:
        _is_cable, _frc, cable_spring, cable_damper, _dTdx, _dTdv = util_misc.tendon_cable(
          TendonType.SPATIAL, lower, upper, length, v, stiffness, spoly, damping, dpoly, dsbl_spring, dsbl_damper
        )
        frc_spring = cable_spring
        frc_damper = cable_damper
      has_stiffness = False
      has_damping = False

    if has_stiffness:
      # compute spring force along tendon
      x = wp.where(
        length > upper,
        length - upper,
        wp.where(length < lower, length - lower, 0.0),
      )
      frc_spring = -x * util_misc._poly_force(stiffness, spoly, x, 0)

    if has_damping:
      # compute damper force along tendon
      frc_damper = -v * util_misc._poly_force(damping, dpoly, v, 1)

    if frc_spring == 0.0 and frc_damper == 0.0:
      return

    # scatter tendon spring and damper forces to joint torques
    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]
    for dofid_sparse in range(rownnz):
      sparseid = rowadr + dofid_sparse
      J = ten_J_in[worldid, sparseid]
      if J == 0.0:
        continue
      dofid = ten_J_colind[sparseid]
      if frc_spring != 0.0:
        wp.atomic_add(qfrc_spring_out[worldid], dofid, J * frc_spring)
      if frc_damper != 0.0:
        wp.atomic_add(qfrc_damper_out[worldid], dofid, J * frc_damper)

  return kernel


@cache_kernel
def _spring_damper_flexedge_passive(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    flexedge_length0: wp.array[float],
    flex_edgestiffness: wp.array[float],
    flex_edgedamping: wp.array[float],
    flexedge_rigid: wp.array[bool],
    flexedge_J_rownnz: wp.array[int],
    flexedge_J_rowadr: wp.array[int],
    flexedge_J_colind: wp.array[int],
    flex_edgeflexid: wp.array[int],
    # Data in:
    flexedge_J_in: wp.array2d[float],
    flexedge_length_in: wp.array2d[float],
    flexedge_velocity_in: wp.array2d[float],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Data out:
    qfrc_spring_out: wp.array2d[float],
    qfrc_damper_out: wp.array2d[float],
  ):
    worldid, edgeid = wp.tid()

    if flexedge_rigid[edgeid]:
      return

    f = flex_edgeflexid[edgeid]

    stiffness = float(0.0)
    if not dsbl_spring:
      stiffness = flex_edgestiffness[f]

    damping = float(0.0)
    if not dsbl_damper:
      damping = flex_edgedamping[f]

    if stiffness == 0.0 and damping == 0.0:
      return

    rownnz = flexedge_J_rownnz[edgeid]
    if rownnz == 0:
      return

    frc_spring = float(0.0)
    if stiffness != 0.0:
      frc_spring = stiffness * (flexedge_length0[edgeid] - flexedge_length_in[worldid, edgeid])

    frc_damper = float(0.0)
    if damping != 0.0:
      frc_damper = -damping * flexedge_velocity_in[worldid, edgeid]

    if frc_spring == 0.0 and frc_damper == 0.0:
      return

    rowadr = flexedge_J_rowadr[edgeid]
    for k in range(rownnz):
      sparseid = rowadr + k
      colind = flexedge_J_colind[sparseid]
      J = flexedge_J_in[worldid, sparseid]
      if frc_spring != 0.0:
        wp.atomic_add(qfrc_spring_out[worldid], colind, J * frc_spring)
      if frc_damper != 0.0:
        wp.atomic_add(qfrc_damper_out[worldid], colind, J * frc_damper)

  return kernel


@wp.kernel
def _gravity_force(
  # Model:
  opt_gravity: wp.array[wp.vec3],
  body_parentid: wp.array[int],
  body_rootid: wp.array[int],
  body_mass: wp.array2d[float],
  body_gravcomp: wp.array2d[float],
  dof_bodyid: wp.array[int],
  body_subtreenum: wp.array[int],
  body_isdofancestor: wp.array2d[int],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # Data out:
  qfrc_gravcomp_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  gravity = opt_gravity[worldid % opt_gravity.shape[0]]

  # the dof's subtree is the contiguous body range [b, b + body_subtreenum[b])
  dofbodyid = dof_bodyid[dofid]
  qfrc = float(0.0)
  for bodyid in range(dofbodyid, dofbodyid + body_subtreenum[dofbodyid]):
    gravcomp = body_gravcomp[worldid % body_gravcomp.shape[0], bodyid]
    if gravcomp != 0.0:
      force = -gravity * body_mass[worldid % body_mass.shape[0], bodyid] * gravcomp
      pos = xipos_in[worldid, bodyid]
      jac, _ = support.jac_dof(
        body_parentid,
        body_rootid,
        dof_bodyid,
        body_isdofancestor,
        subtree_com_in,
        cdof_in,
        pos,
        bodyid,
        dofid,
        worldid,
      )
      qfrc += wp.dot(jac, force)

  qfrc_gravcomp_out[worldid, dofid] = qfrc


@wp.kernel
def _fluid_force(
  # Model:
  opt_wind: wp.array[wp.vec3],
  opt_density: wp.array[float],
  opt_viscosity: wp.array[float],
  body_rootid: wp.array[int],
  body_geomnum: wp.array[int],
  body_geomadr: wp.array[int],
  body_mass: wp.array2d[float],
  body_inertia: wp.array2d[wp.vec3],
  geom_type: wp.array[int],
  geom_size: wp.array2d[wp.vec3],
  geom_fluid: wp.array3d[float],
  body_fluid_ellipsoid: wp.array[bool],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # Out:
  fluid_applied_out: wp.array2d[wp.spatial_vector],
):
  """Computes body-space fluid forces for both inertia-box and ellipsoid models."""
  worldid, bodyid = wp.tid()
  zero_force = wp.spatial_vector(wp.vec3(0.0), wp.vec3(0.0))

  if bodyid == 0:
    fluid_applied_out[worldid, bodyid] = zero_force
    return

  # skip bodies with negligible mass
  mass = body_mass[worldid % body_mass.shape[0], bodyid]
  if mass < MJ_MINVAL:
    fluid_applied_out[worldid, bodyid] = zero_force
    return

  wind = opt_wind[worldid % opt_wind.shape[0]]
  density = opt_density[worldid % opt_density.shape[0]]
  viscosity = opt_viscosity[worldid % opt_viscosity.shape[0]]

  # Body kinematics
  xipos = xipos_in[worldid, bodyid]
  rot = math.quat_to_mat(xiquat_in[worldid, bodyid])
  rotT = wp.transpose(rot)
  cvel = cvel_in[worldid, bodyid]
  ang_global = wp.spatial_top(cvel)
  lin_global = wp.spatial_bottom(cvel)
  subtree_root = subtree_com_in[worldid, body_rootid[bodyid]]
  lin_com = lin_global - wp.cross(xipos - subtree_root, ang_global)

  if body_fluid_ellipsoid[bodyid]:
    force_global = wp.vec3(0.0)
    torque_global = wp.vec3(0.0)

    start = body_geomadr[bodyid]
    count = body_geomnum[bodyid]
    geom_fluid_id = worldid % geom_fluid.shape[0]

    for i in range(count):
      geomid = start + i
      coef = geom_fluid[geom_fluid_id, geomid, 0]
      if coef <= 0.0:
        continue

      size = geom_size[worldid % geom_size.shape[0], geomid]
      semiaxes = geom_semiaxes(size, geom_type[geomid])
      geom_rot = math.quat_to_mat(geom_xquat_in[worldid, geomid])
      geom_rotT = wp.transpose(geom_rot)
      geom_pos = geom_xpos_in[worldid, geomid]

      lin_point = lin_com + wp.cross(ang_global, geom_pos - xipos)

      l_ang = geom_rotT @ ang_global
      l_lin = geom_rotT @ lin_point

      if wind[0] or wind[1] or wind[2]:
        l_lin -= geom_rotT @ wind

      lfrc_torque = wp.vec3(0.0)
      lfrc_force = wp.vec3(0.0)

      if density > 0.0:
        # added-mass forces and torques
        virtual_mass = wp.vec3(
          geom_fluid[geom_fluid_id, geomid, 6],
          geom_fluid[geom_fluid_id, geomid, 7],
          geom_fluid[geom_fluid_id, geomid, 8],
        )
        virtual_inertia = wp.vec3(
          geom_fluid[geom_fluid_id, geomid, 9],
          geom_fluid[geom_fluid_id, geomid, 10],
          geom_fluid[geom_fluid_id, geomid, 11],
        )

        virtual_lin_mom = wp.vec3(
          density * virtual_mass[0] * l_lin[0],
          density * virtual_mass[1] * l_lin[1],
          density * virtual_mass[2] * l_lin[2],
        )
        virtual_ang_mom = wp.vec3(
          density * virtual_inertia[0] * l_ang[0],
          density * virtual_inertia[1] * l_ang[1],
          density * virtual_inertia[2] * l_ang[2],
        )

        added_mass_force = wp.cross(virtual_lin_mom, l_ang)
        added_mass_torque = wp.cross(virtual_lin_mom, l_lin) + wp.cross(virtual_ang_mom, l_ang)

        lfrc_force += added_mass_force
        lfrc_torque += added_mass_torque

      # lift force orthogonal to velocity from Kutta-Joukowski theorem
      magnus_coef = geom_fluid[geom_fluid_id, geomid, 5]
      kutta_coef = geom_fluid[geom_fluid_id, geomid, 4]
      blunt_drag_coef = geom_fluid[geom_fluid_id, geomid, 1]
      slender_drag_coef = geom_fluid[geom_fluid_id, geomid, 2]
      ang_drag_coef = geom_fluid[geom_fluid_id, geomid, 3]

      volume = wp.static(4.0 / 3.0 * wp.pi) * semiaxes[0] * semiaxes[1] * semiaxes[2]
      d_max = wp.max(wp.max(semiaxes[0], semiaxes[1]), semiaxes[2])
      d_min = wp.min(wp.min(semiaxes[0], semiaxes[1]), semiaxes[2])
      d_mid = semiaxes[0] + semiaxes[1] + semiaxes[2] - d_max - d_min
      A_max = wp.pi * d_max * d_mid

      lin_speed = wp.length(l_lin)
      inv_speed = wp.where(lin_speed > MJ_MINVAL, 1.0 / lin_speed, 0.0)
      v = l_lin * inv_speed
      inv_dmax = wp.where(d_max > MJ_MINVAL, 1.0 / d_max, 0.0)
      s = semiaxes * inv_dmax

      magnus_force = wp.cross(l_ang, l_lin) * (magnus_coef * density * volume)

      s12_sq = _pow2(s[1] * s[2])
      s20_sq = _pow2(s[2] * s[0])
      s01_sq = _pow2(s[0] * s[1])

      proj_num = s12_sq * _pow2(v[0]) + s20_sq * _pow2(v[1]) + s01_sq * _pow2(v[2])
      inv_proj_num = wp.where(proj_num > MJ_MINVAL, 1.0 / proj_num, 0.0)
      a = s12_sq * inv_proj_num
      b = s20_sq * inv_proj_num
      c = s01_sq * inv_proj_num
      proj_denom = a * a * v[0] * v[0] + b * b * v[1] * v[1] + c * c * v[2] * v[2]

      A_proj = wp.pi * d_max * d_max * wp.sqrt(proj_num * proj_denom)
      cos_alpha = wp.where(proj_denom > MJ_MINVAL, 1.0 / proj_denom, 0.0)

      norm = wp.vec3(a * v[0], b * v[1], c * v[2])

      kutta_force = wp.vec3(0.0)
      if density > 0.0 and kutta_coef != 0.0 and lin_speed > MJ_MINVAL:
        kutta_circ = wp.cross(norm, l_lin) * (kutta_coef * density * cos_alpha * A_proj)
        kutta_force = wp.cross(kutta_circ, l_lin)

      eq_sphere_D = wp.static(2.0 / 3.0) * (semiaxes[0] + semiaxes[1] + semiaxes[2])
      lin_visc_force_coef = wp.static(3.0 * wp.pi) * eq_sphere_D
      lin_visc_torq_coef = wp.pi * eq_sphere_D * eq_sphere_D * eq_sphere_D

      I_max = wp.static(8.0 / 15.0 * wp.pi) * d_mid * _pow4(d_max)
      II0 = ellipsoid_max_moment(semiaxes, 0)
      II1 = ellipsoid_max_moment(semiaxes, 1)
      II2 = ellipsoid_max_moment(semiaxes, 2)

      mom_visc = wp.vec3(
        l_ang[0] * (ang_drag_coef * II0 + slender_drag_coef * (I_max - II0)),
        l_ang[1] * (ang_drag_coef * II1 + slender_drag_coef * (I_max - II1)),
        l_ang[2] * (ang_drag_coef * II2 + slender_drag_coef * (I_max - II2)),
      )

      drag_lin_coef = viscosity * lin_visc_force_coef + density * lin_speed * (
        A_proj * blunt_drag_coef + slender_drag_coef * (A_max - A_proj)
      )
      drag_ang_coef = viscosity * lin_visc_torq_coef + density * wp.length(mom_visc)

      lfrc_torque -= drag_ang_coef * l_ang
      lfrc_force += magnus_force + kutta_force - drag_lin_coef * l_lin

      lfrc_torque *= coef
      lfrc_force *= coef

      # map force/torque from local to world frame: lfrc -> bfrc
      geom_force = geom_rot @ lfrc_force
      force_global += geom_force
      torque_global += geom_rot @ lfrc_torque + wp.cross(geom_pos - xipos, geom_force)

    fluid_applied_out[worldid, bodyid] = wp.spatial_vector(force_global, torque_global)
    return

  l_ang = rotT @ ang_global
  l_lin = rotT @ lin_com

  if wind[0] or wind[1] or wind[2]:
    l_lin -= rotT @ wind

  lfrc_torque = wp.vec3(0.0)
  lfrc_force = wp.vec3(0.0)

  has_viscosity = viscosity > 0.0
  has_density = density > 0.0

  if has_viscosity or has_density:
    inertia = body_inertia[worldid % body_inertia.shape[0], bodyid]
    mass = body_mass[worldid % body_mass.shape[0], bodyid]
    scl = 6.0 / mass
    box0 = wp.sqrt(wp.max(MJ_MINVAL, inertia[1] + inertia[2] - inertia[0]) * scl)
    box1 = wp.sqrt(wp.max(MJ_MINVAL, inertia[0] + inertia[2] - inertia[1]) * scl)
    box2 = wp.sqrt(wp.max(MJ_MINVAL, inertia[0] + inertia[1] - inertia[2]) * scl)

  if has_viscosity:
    diam = (box0 + box1 + box2) / 3.0
    lfrc_torque = -l_ang * wp.pow(diam, 3.0) * wp.pi * viscosity
    lfrc_force = -3.0 * l_lin * diam * wp.pi * viscosity

  if has_density:
    lfrc_force -= wp.vec3(
      0.5 * density * box1 * box2 * wp.abs(l_lin[0]) * l_lin[0],
      0.5 * density * box0 * box2 * wp.abs(l_lin[1]) * l_lin[1],
      0.5 * density * box0 * box1 * wp.abs(l_lin[2]) * l_lin[2],
    )

    scl = density / 64.0
    box0_pow4 = wp.pow(box0, 4.0)
    box1_pow4 = wp.pow(box1, 4.0)
    box2_pow4 = wp.pow(box2, 4.0)
    lfrc_torque -= wp.vec3(
      box0 * (box1_pow4 + box2_pow4) * wp.abs(l_ang[0]) * l_ang[0] * scl,
      box1 * (box0_pow4 + box2_pow4) * wp.abs(l_ang[1]) * l_ang[1] * scl,
      box2 * (box0_pow4 + box1_pow4) * wp.abs(l_ang[2]) * l_ang[2] * scl,
    )

  torque_global = rot @ lfrc_torque
  force_global = rot @ lfrc_force

  fluid_applied_out[worldid, bodyid] = wp.spatial_vector(force_global, torque_global)


def _fluid(m: Model, d: Data):
  fluid_applied = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector)

  wp.launch(
    _fluid_force,
    dim=(d.nworld, m.nbody),
    inputs=[
      m.opt.wind,
      m.opt.density,
      m.opt.viscosity,
      m.body_rootid,
      m.body_geomnum,
      m.body_geomadr,
      m.body_mass,
      m.body_inertia,
      m.geom_type,
      m.geom_size,
      m.geom_fluid,
      m.body_fluid_ellipsoid,
      d.xipos,
      d.xiquat,
      d.geom_xpos,
      d.geom_xquat,
      d.subtree_com,
      d.cvel,
    ],
    outputs=[fluid_applied],
  )

  support.apply_ft(m, d, fluid_applied, d.qfrc_fluid, False)


@cache_kernel
def _qfrc_adhesion(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 2 * nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_bodyid: wp.array[int],
    geom_bodyid: wp.array[int],
    body_isdofancestor: wp.array2d[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_geom_in: wp.array[wp.vec2i],
    contact_worldid_in: wp.array[int],
    contact_adhesion_in: wp.array[float],
    nacon_in: wp.array[int],
    # Data out:
    qfrc_adhesion_out: wp.array2d[float],
  ):
    cid = wp.tid()
    if cid >= nacon_in[0]:
      return

    adhesion = contact_adhesion_in[cid]
    if adhesion == 0.0:
      return

    worldid = contact_worldid_in[cid]
    geoms = contact_geom_in[cid]
    g1 = geoms[0]
    g2 = geoms[1]
    body1 = body_weldid[geom_bodyid[g1]] if g1 >= 0 else -1
    body2 = body_weldid[geom_bodyid[g2]] if g2 >= 0 else -1

    pos = contact_pos_in[cid]
    frame = contact_frame_in[cid]
    normal = wp.vec3(frame[0, 0], frame[0, 1], frame[0, 2])
    force = adhesion * normal

    if body1 > 0:
      b = body1
      while b > 0:
        dofadr = body_dofadr[b]
        dofnum = body_dofnum[b]
        for dofid in range(dofadr, dofadr + dofnum):
          jacp, _ = support.jac_dof(
            body_parentid,
            body_rootid,
            dof_bodyid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            pos,
            body1,
            dofid,
            worldid,
          )
          wp.atomic_add(qfrc_adhesion_out, worldid, dofid, wp.dot(jacp, force))
        b = body_parentid[b]

    if body2 > 0:
      b = body2
      while b > 0:
        dofadr = body_dofadr[b]
        dofnum = body_dofnum[b]
        for dofid in range(dofadr, dofadr + dofnum):
          jacp, _ = support.jac_dof(
            body_parentid,
            body_rootid,
            dof_bodyid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            pos,
            body2,
            dofid,
            worldid,
          )
          wp.atomic_add(qfrc_adhesion_out, worldid, dofid, wp.dot(jacp, -force))
        b = body_parentid[b]

  return kernel


@cache_kernel
def _qfrc_passive_kernel(has_fluid: bool, flg_adhesion: bool, gravity_enabled: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    jnt_actgravcomp: wp.array[int],
    dof_jntid: wp.array[int],
    # Data in:
    qfrc_spring_in: wp.array2d[float],
    qfrc_damper_in: wp.array2d[float],
    qfrc_gravcomp_in: wp.array2d[float],
    qfrc_fluid_in: wp.array2d[float],
    qfrc_adhesion_in: wp.array2d[float],
    # Data out:
    qfrc_passive_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    qfrc_passive = qfrc_spring_in[worldid, dofid]
    qfrc_passive += qfrc_damper_in[worldid, dofid]

    # add gravcomp unless added by actuators
    if wp.static(gravity_enabled):
      if not jnt_actgravcomp[dof_jntid[dofid]]:
        qfrc_passive += qfrc_gravcomp_in[worldid, dofid]

    # add fluid force
    if wp.static(has_fluid):
      qfrc_passive += qfrc_fluid_in[worldid, dofid]

    # add adhesion force
    if wp.static(flg_adhesion):
      qfrc_passive += qfrc_adhesion_in[worldid, dofid]

    qfrc_passive_out[worldid, dofid] = qfrc_passive

  return kernel


@wp.func
def _snh_cubic(tension: vec6, s: vec6, gamma: float) -> vec6:
  a = s[0]
  b = s[2]
  c = s[4]
  d = 0.5 * (s[0] + s[2] - s[1])
  e = 0.5 * (s[0] + s[4] - s[5])
  f = 0.5 * (s[2] + s[4] - s[3])
  cof0 = b * c - f * f
  cof1 = a * c - e * e
  cof2 = a * b - d * d
  cof3 = e * f - c * d
  cof4 = d * f - b * e
  cof5 = d * e - a * f
  scale = 2.0 * gamma
  return vec6(
    tension[0] + scale * (cof0 + cof3 + cof4),
    tension[1] - scale * cof3,
    tension[2] + scale * (cof1 + cof3 + cof5),
    tension[3] - scale * cof5,
    tension[4] + scale * (cof2 + cof4 + cof5),
    tension[5] - scale * cof4,
  )


@wp.func
def _snh_volume(edgevec: mat63, inv_det_dm: float) -> tuple[float, mat43]:
  a = -edgevec[0]
  b = edgevec[2]
  c = -edgevec[4]
  bxc = wp.cross(b, c)
  cxa = wp.cross(c, a)
  axb = wp.cross(a, b)
  g1 = bxc * inv_det_dm
  g2 = cxa * inv_det_dm
  g3 = axb * inv_det_dm
  g0 = -(g1 + g2 + g3)
  grad = mat43()
  grad[0] = g0
  grad[1] = g1
  grad[2] = g2
  grad[3] = g3
  return wp.dot(a, bxc) * inv_det_dm, grad


@wp.func
def _snh_cubic_metric(metric: mat66, s: vec6, gamma: float) -> mat66:
  a = s[0]
  b = s[2]
  c = s[4]
  d = 0.5 * (s[0] + s[2] - s[1])
  e = 0.5 * (s[0] + s[4] - s[5])
  f = 0.5 * (s[2] + s[4] - s[3])

  basis = wp.matrix(
    1.0,
    0.0,
    0.0,
    0.5,
    0.5,
    0.0,
    0.0,
    0.0,
    0.0,
    -0.5,
    0.0,
    0.0,
    0.0,
    1.0,
    0.0,
    0.5,
    0.0,
    0.5,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    -0.5,
    0.0,
    0.0,
    1.0,
    0.0,
    0.5,
    0.5,
    0.0,
    0.0,
    0.0,
    0.0,
    -0.5,
    0.0,
    shape=(6, 6),
    dtype=float,
  )
  for j in range(6):
    h0 = basis[j, 0]
    h1 = basis[j, 1]
    h2 = basis[j, 2]
    h3 = basis[j, 3]
    h4 = basis[j, 4]
    h5 = basis[j, 5]
    dc0 = h1 * c + b * h2 - 2.0 * f * h5
    dc1 = h0 * c + a * h2 - 2.0 * e * h4
    dc2 = h0 * b + a * h1 - 2.0 * d * h3
    dc3 = h4 * f + e * h5 - h2 * d - c * h3
    dc4 = h3 * f + d * h5 - h1 * e - b * h4
    dc5 = h3 * e + d * h4 - h0 * f - a * h5
    dg = vec6(dc0 + dc3 + dc4, -dc3, dc1 + dc3 + dc5, -dc5, dc2 + dc4 + dc5, -dc4)
    for i in range(j + 1):
      value = 2.0 * gamma * dg[i]
      metric[i, j] += value
      if i != j:
        metric[j, i] += value
  return metric


@wp.func
def _snh_positive3(A: wp.mat33) -> bool:
  scale = float(0.0)
  for row in range(3):
    for col in range(3):
      scale = wp.max(scale, wp.abs(A[row, col]))
  tol = 1.0e-5 * scale
  if A[0, 0] <= tol:
    return False
  pivot = A[1, 1] - A[0, 1] * (A[0, 1] / A[0, 0])
  if pivot <= tol:
    return False
  cross = A[1, 2] - A[0, 1] * (A[0, 2] / A[0, 0])
  return A[2, 2] - A[0, 2] * (A[0, 2] / A[0, 0]) - cross * (cross / pivot) > tol


@wp.func
def _snh_eigen3(A: wp.mat33) -> tuple[wp.vec3, wp.mat33]:
  scale = float(0.0)
  for row in range(3):
    for col in range(3):
      scale = wp.max(scale, wp.abs(A[row, col]))
  Q = wp.identity(3, dtype=float)
  if scale == 0.0:
    return wp.vec3(0.0, 0.0, 0.0), Q
  D = A * (1.0 / scale)
  if D[0, 1] == 0.0 and D[0, 2] == 0.0 and D[1, 2] == 0.0:
    return wp.vec3(A[0, 0], A[1, 1], A[2, 2]), Q

  mean = (D[0, 0] + D[1, 1] + D[2, 2]) * (1.0 / 3.0)
  B = D
  B[0, 0] -= mean
  B[1, 1] -= mean
  B[2, 2] -= mean
  bscale = float(0.0)
  for row in range(3):
    for col in range(3):
      bscale = wp.max(bscale, wp.abs(B[row, col]))
  B = B * (1.0 / bscale)
  p = wp.sqrt(
    (
      B[0, 0] * B[0, 0]
      + B[1, 1] * B[1, 1]
      + B[2, 2] * B[2, 2]
      + 2.0 * (B[0, 1] * B[0, 1] + B[0, 2] * B[0, 2] + B[1, 2] * B[1, 2])
    )
    * (1.0 / 6.0)
  )
  B = B * (1.0 / p)
  determinant = (
    B[0, 0] * (B[1, 1] * B[2, 2] - B[1, 2] * B[1, 2])
    - B[0, 1] * (B[0, 1] * B[2, 2] - B[0, 2] * B[1, 2])
    + B[0, 2] * (B[0, 1] * B[1, 2] - B[0, 2] * B[1, 1])
  )
  r_val = 0.5 * determinant

  root = 2.0 * wp.cos(wp.acos(wp.min(1.0, wp.abs(r_val))) * (1.0 / 3.0))
  if r_val < 0.0:
    root = -root
  B[0, 0] -= root
  B[1, 1] -= root
  B[2, 2] -= root

  row0 = B[0]
  row1 = B[1]
  row2 = B[2]
  cr0 = wp.cross(row0, row1)
  cr1 = wp.cross(row0, row2)
  cr2 = wp.cross(row1, row2)
  n0 = wp.dot(cr0, cr0)
  n1 = wp.dot(cr1, cr1)
  n2 = wp.dot(cr2, cr2)
  best_cr = cr0
  best_n = n0
  if n1 > best_n:
    best_cr = cr1
    best_n = n1
  if n2 > best_n:
    best_cr = cr2
    best_n = n2
  q = best_cr * (1.0 / wp.sqrt(best_n))

  if wp.abs(q[0]) > wp.abs(q[1]):
    inv = 1.0 / wp.sqrt(q[0] * q[0] + q[2] * q[2])
    u = wp.vec3(-q[2] * inv, 0.0, q[0] * inv)
  else:
    inv = 1.0 / wp.sqrt(q[1] * q[1] + q[2] * q[2])
    u = wp.vec3(0.0, q[2] * inv, -q[1] * inv)
  v = wp.cross(q, u)
  Du = D * u
  Dv = D * v
  Dq = D * q

  a = wp.dot(u, Du)
  b = wp.dot(u, Dv)
  c = wp.dot(v, Dv)
  cosine = 1.0
  sine = 0.0
  t = 0.0
  if b != 0.0:
    delta = 0.5 * (c - a)
    wscale = wp.max(wp.abs(delta), wp.abs(b))
    x = delta / wscale
    y = b / wscale
    t = (y if x >= 0.0 else -y) / (wp.abs(x) + wp.sqrt(x * x + y * y))
    cosine = 1.0 / wp.sqrt(1.0 + t * t)
    sine = t * cosine

  value = wp.vec3(wp.dot(q, Dq) * scale, (a - t * b) * scale, (c + t * b) * scale)
  c1 = cosine * u - sine * v
  c2 = sine * u + cosine * v
  Q = wp.mat33(q[0], c1[0], c2[0], q[1], c1[1], c2[1], q[2], c1[2], c2[2])
  return value, Q


@wp.func
def _snh_jacobi_rot(A: wp.mat33, V: wp.mat33, p: int, q: int) -> tuple[wp.mat33, wp.mat33, bool]:
  pp = A[0, p] * A[0, p] + A[1, p] * A[1, p] + A[2, p] * A[2, p]
  qq = A[0, q] * A[0, q] + A[1, q] * A[1, q] + A[2, q] * A[2, q]
  pq = A[0, p] * A[0, q] + A[1, p] * A[1, q] + A[2, p] * A[2, q]
  if wp.abs(pq) <= 2.0e-6 * wp.sqrt(pp) * wp.sqrt(qq):
    return A, V, True
  delta = 0.5 * (qq - pp)
  t = (pq if delta >= 0.0 else -pq) / (wp.abs(delta) + wp.sqrt(delta * delta + pq * pq))
  c = 1.0 / wp.sqrt(1.0 + t * t)
  s = t * c
  for row in range(3):
    arp = A[row, p]
    arq = A[row, q]
    A[row, p] = c * arp - s * arq
    A[row, q] = s * arp + c * arq
    vrp = V[row, p]
    vrq = V[row, q]
    V[row, p] = c * vrp - s * vrq
    V[row, q] = s * vrp + c * vrq
  return A, V, False


@wp.func
def _snh_swap_cols(A: wp.mat33, V: wp.mat33, s: wp.vec3, p: int, q: int) -> tuple[wp.mat33, wp.mat33, wp.vec3]:
  if s[q] > s[p]:
    sp = s[p]
    s[p] = s[q]
    s[q] = sp
    for row in range(3):
      arp = A[row, p]
      A[row, p] = A[row, q]
      A[row, q] = arp
      vrp = V[row, p]
      V[row, p] = V[row, q]
      V[row, q] = vrp
  return A, V, s


@wp.func
def _snh_svd(F: wp.mat33) -> tuple[wp.mat33, wp.vec3, wp.mat33]:
  scale = float(0.0)
  for row in range(3):
    for col in range(3):
      scale = wp.max(scale, wp.abs(F[row, col]))
  A = F * (1.0 / scale) if scale > 0.0 else wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  V = wp.identity(3, dtype=float)
  for _ in range(24):
    A, V, d01 = _snh_jacobi_rot(A, V, 0, 1)
    A, V, d02 = _snh_jacobi_rot(A, V, 0, 2)
    A, V, d12 = _snh_jacobi_rot(A, V, 1, 2)
    if d01 and d02 and d12:
      break

  s = wp.vec3(
    A[0, 0] * A[0, 0] + A[1, 0] * A[1, 0] + A[2, 0] * A[2, 0],
    A[0, 1] * A[0, 1] + A[1, 1] * A[1, 1] + A[2, 1] * A[2, 1],
    A[0, 2] * A[0, 2] + A[1, 2] * A[1, 2] + A[2, 2] * A[2, 2],
  )
  A, V, s = _snh_swap_cols(A, V, s, 0, 1)
  A, V, s = _snh_swap_cols(A, V, s, 0, 2)
  A, V, s = _snh_swap_cols(A, V, s, 1, 2)

  if wp.determinant(V) < 0.0:
    for r in range(3):
      V[r, 2] = -V[r, 2]
      A[r, 2] = -A[r, 2]

  u0 = wp.vec3(A[0, 0], A[1, 0], A[2, 0])
  u1 = wp.vec3(A[0, 1], A[1, 1], A[2, 1])
  u2 = wp.vec3(A[0, 2], A[1, 2], A[2, 2])
  s0 = wp.length(u0)
  if s0 == 0.0:
    return wp.identity(3, dtype=float), wp.vec3(0.0, 0.0, 0.0), V

  u0 = u0 * (1.0 / s0)
  u1 = u1 - wp.dot(u0, u1) * u0
  norm = wp.length(u1)
  if norm > 1.0e-6 * s0:
    u1 = u1 * (1.0 / norm)
  else:
    axis = int(0)
    if wp.abs(u0[1]) < wp.abs(u0[axis]):
      axis = 1
    if wp.abs(u0[2]) < wp.abs(u0[axis]):
      axis = 2
    u1 = wp.vec3(
      (1.0 if axis == 0 else 0.0) - u0[axis] * u0[0],
      (1.0 if axis == 1 else 0.0) - u0[axis] * u0[1],
      (1.0 if axis == 2 else 0.0) - u0[axis] * u0[2],
    )
    u1 = wp.normalize(u1)

  u2 = wp.cross(u0, u1)
  a1 = wp.vec3(A[0, 1], A[1, 1], A[2, 1])
  a2 = wp.vec3(A[0, 2], A[1, 2], A[2, 2])
  sigma = wp.vec3(s0, wp.dot(u1, a1), wp.dot(u2, a2)) * scale
  U = wp.mat33(u0[0], u1[0], u2[0], u0[1], u1[1], u2[1], u0[2], u1[2], u2[2])
  return U, sigma, V


@wp.func
def stretch_edge_endpoints(dim: int):
  return wp.where(
    dim == 3,
    wp.matrix(0, 1, 1, 2, 2, 0, 2, 3, 0, 3, 1, 3, shape=(6, 2), dtype=int),
    wp.matrix(1, 2, 2, 0, 0, 1, 0, 0, 0, 0, 0, 0, shape=(6, 2), dtype=int),
  )


@wp.func
def stretch_edge_vectors(vert_xpos: mat43, dim: int) -> mat63:
  nedge = 3 if dim == 2 else 6
  edges = stretch_edge_endpoints(dim)
  edgevec = mat63()
  for e in range(nedge):
    edgevec[e] = vert_xpos[edges[e, 0]] - vert_xpos[edges[e, 1]]
  return edgevec


@wp.func
def stretch_elongation(
  # Model:
  flex_elemedge: wp.array[int],
  flexedge_length0: wp.array[float],
  # Data in:
  plastic_in: wp.array2d[float],
  flexedge_length_in: wp.array2d[float],
  # In:
  worldid: int,
  elemedge_adr: int,
  edge_adr: int,
  padr: int,
  nedge: int,
) -> vec6:
  elongation = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  for e in range(nedge):
    e_idx = edge_adr + flex_elemedge[elemedge_adr + e]
    deformed = flexedge_length_in[worldid, e_idx]
    reference = flexedge_length0[e_idx]
    val = deformed * deformed - reference * reference
    if padr >= 0:
      val -= plastic_in[worldid, padr + e]
    elongation[e] = val
  return elongation


@wp.func
def stretch_metric(
  # Model:
  flex_stiffness: wp.array[float],
  # In:
  stiffness_adr: int,
  nedge: int,
) -> mat66:
  metric = mat66(0.0)
  idx = int(0)
  for e1 in range(nedge):
    for e2 in range(e1, nedge):
      val = flex_stiffness[stiffness_adr + idx]
      metric[e1, e2] = val
      metric[e2, e1] = val
      idx += 1
  return metric


@wp.func
def stretch_tension(metric: mat66, elongation: vec6, nedge: int) -> vec6:
  tension = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  for e1 in range(nedge):
    t_val = float(0.0)
    for e2 in range(nedge):
      t_val += metric[e1, e2] * elongation[e2]
    tension[e1] = t_val
  return tension


@wp.func
def stretch_elasticity(
  # Model:
  flex_stiffness: wp.array[float],
  # In:
  stiffness_adr: int,
  elongation: vec6,
  nedge: int,
) -> tuple[mat66, vec6]:
  metric = stretch_metric(flex_stiffness, stiffness_adr, nedge)
  tension = stretch_tension(metric, elongation, nedge)
  return metric, tension


@wp.func
def stretch_stiffness(
  # Model:
  flex_elemedge: wp.array[int],
  flexedge_length0: wp.array[float],
  flex_stiffness: wp.array[float],
  # Data in:
  plastic_in: wp.array2d[float],
  flexedge_length_in: wp.array2d[float],
  # In:
  worldid: int,
  stiffness_adr: int,
  elemedge_adr: int,
  edge_adr: int,
  padr: int,
  nedge: int,
) -> tuple[mat66, vec6]:
  elongation = stretch_elongation(
    flex_elemedge,
    flexedge_length0,
    plastic_in,
    flexedge_length_in,
    worldid,
    elemedge_adr,
    edge_adr,
    padr,
    nedge,
  )
  metric, tension = stretch_elasticity(flex_stiffness, stiffness_adr, elongation, nedge)
  for e in range(nedge):
    tension[e] = wp.max(tension[e], 0.0)
  return metric, tension


@wp.func
def cage_stretch_stiffness(
  # Model:
  flex_stiffness: wp.array[float],
  flex_cageedgelen0: wp.array[float],
  # Data in:
  plastic_in: wp.array2d[float],
  # In:
  vert_xpos: mat43,
  te: wp.vec3i,
  worldid: int,
  stiffness_adr: int,
  edge_adr: int,
  padr: int,
) -> tuple[mat63, mat66, vec6]:
  """StVK edge vectors, metric, and clamped tension for one shell cage triangle."""
  edgevec = stretch_edge_vectors(vert_xpos, 2)
  elongation = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  for e in range(3):
    deformed = wp.length(edgevec[e])
    reference = flex_cageedgelen0[edge_adr + te[e]]
    val = deformed * deformed - reference * reference
    if padr >= 0:
      val -= plastic_in[worldid, padr + e]
    elongation[e] = val
  metric, tension = stretch_elasticity(flex_stiffness, stiffness_adr, elongation, 3)
  for e in range(3):
    tension[e] = wp.max(tension[e], 0.0)
  return edgevec, metric, tension


@wp.func
def stretch_stiffness_block(
  # In:
  metric: mat66,
  tension: vec6,
  edgevec: mat63,
  dim: int,
  i: int,
  j: int,
  scale: float,
) -> wp.mat33:
  nedge = 3 if dim == 2 else 6
  edges = stretch_edge_endpoints(dim)
  blk = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  for a in range(nedge):
    sa = 1.0 if i == edges[a, 0] else (-1.0 if i == edges[a, 1] else 0.0)
    if sa == 0.0:
      continue
    for b in range(nedge):
      sb = 1.0 if j == edges[b, 0] else (-1.0 if j == edges[b, 1] else 0.0)
      if sb == 0.0:
        continue
      w = 2.0 * scale * metric[a, b] * sa * sb
      for r in range(3):
        for c in range(3):
          blk[r, c] += w * edgevec[a, r] * edgevec[b, c]
  geo = float(0.0)
  for a in range(nedge):
    sa = 1.0 if i == edges[a, 0] else (-1.0 if i == edges[a, 1] else 0.0)
    sb = 1.0 if j == edges[a, 0] else (-1.0 if j == edges[a, 1] else 0.0)
    if sa != 0.0 and sb != 0.0:
      geo += tension[a] * sa * sb
  geo *= scale
  blk[0, 0] += geo
  blk[1, 1] += geo
  blk[2, 2] += geo
  return blk


@wp.func
def snh_project(
  # Model:
  flex_vert0: wp.array[wp.vec3],
  flex_stiffness: wp.array[float],
  # In:
  stiffness_adr: int,
  vbase: int,
  vert: wp.vec4i,
  size: wp.vec3,
  edgevec: mat63,
  elongation: vec6,
) -> tuple[bool, wp.mat33, mat43, wp.mat33, wp.vec3, wp.vec3]:
  v0 = flex_vert0[vbase + vert[0]]
  v1 = flex_vert0[vbase + vert[1]] - v0
  v2 = flex_vert0[vbase + vert[2]] - v0
  v3 = flex_vert0[vbase + vert[3]] - v0
  rest0 = wp.vec3(2.0 * size[0] * v1[0], 2.0 * size[1] * v1[1], 2.0 * size[2] * v1[2])
  rest1 = wp.vec3(2.0 * size[0] * v2[0], 2.0 * size[1] * v2[1], 2.0 * size[2] * v2[2])
  rest2 = wp.vec3(2.0 * size[0] * v3[0], 2.0 * size[1] * v3[1], 2.0 * size[2] * v3[2])

  k21 = flex_stiffness[stiffness_adr + 21]
  k22 = flex_stiffness[stiffness_adr + 22]
  k23 = flex_stiffness[stiffness_adr + 23]

  grad0 = wp.cross(rest1, rest2) * k23
  grad1 = wp.cross(rest2, rest0) * k23
  grad2 = wp.cross(rest0, rest1) * k23

  F = -wp.outer(edgevec[0], grad0) + wp.outer(edgevec[2], grad1) - wp.outer(edgevec[4], grad2)
  rotation, sigma, V = _snh_svd(F)
  VT = wp.transpose(V)

  hg1 = VT * grad0
  hg2 = VT * grad1
  hg3 = VT * grad2
  hg0 = -(hg1 + hg2 + hg3)
  gradient = mat43()
  gradient[0] = hg0
  gradient[1] = hg1
  gradient[2] = hg2
  gradient[3] = hg3

  metric, tension = stretch_elasticity(flex_stiffness, stiffness_adr, elongation, 6)
  tension = _snh_cubic(tension, elongation, k21)
  metric = _snh_cubic_metric(metric, elongation, k21)

  vertex = mat43()
  vertex[0] = wp.vec3(0.0, 0.0, 0.0)
  vertex[1] = VT * rest0
  vertex[2] = VT * rest1
  vertex[3] = VT * rest2

  edges = stretch_edge_endpoints(3)
  reference = mat63()
  sq0 = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  sq1 = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  sq2 = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  for e in range(6):
    ref_e = vertex[edges[e, 0]] - vertex[edges[e, 1]]
    reference[e] = ref_e
    sq0[e] = ref_e[0] * ref_e[0]
    sq1[e] = ref_e[1] * ref_e[1]
    sq2[e] = ref_e[2] * ref_e[2]

  prod0 = metric * sq0
  prod1 = metric * sq1
  prod2 = metric * sq2
  geo = wp.vec3(wp.dot(tension, sq0), wp.dot(tension, sq1), wp.dot(tension, sq2))

  J = sigma[0] * sigma[1] * sigma[2]
  volume_stiffness = 2.0 * k22
  pressure = volume_stiffness * (J - 1.0)
  cof = wp.vec3(sigma[1] * sigma[2], sigma[0] * sigma[2], sigma[0] * sigma[1])

  a00 = 2.0 * sigma[0] * sigma[0] * wp.dot(sq0, prod0) + volume_stiffness * cof[0] * cof[0] + geo[0]
  a11 = 2.0 * sigma[1] * sigma[1] * wp.dot(sq1, prod1) + volume_stiffness * cof[1] * cof[1] + geo[1]
  a22 = 2.0 * sigma[2] * sigma[2] * wp.dot(sq2, prod2) + volume_stiffness * cof[2] * cof[2] + geo[2]
  a01 = 2.0 * sigma[0] * sigma[1] * wp.dot(sq0, prod1) + volume_stiffness * cof[0] * cof[1] + pressure * sigma[2]
  a02 = 2.0 * sigma[0] * sigma[2] * wp.dot(sq0, prod2) + volume_stiffness * cof[0] * cof[2] + pressure * sigma[1]
  a12 = 2.0 * sigma[1] * sigma[2] * wp.dot(sq1, prod2) + volume_stiffness * cof[1] * cof[2] + pressure * sigma[0]
  A = wp.mat33(a00, a01, a02, a01, a11, a12, a02, a12, a22)

  if _snh_positive3(A):
    stretch = A
  else:
    eig, Q = _snh_eigen3(A)
    ev0 = wp.max(0.0, eig[0])
    ev1 = wp.max(0.0, eig[1])
    ev2 = wp.max(0.0, eig[2])
    QD = wp.mat33(
      Q[0, 0] * ev0,
      Q[0, 1] * ev1,
      Q[0, 2] * ev2,
      Q[1, 0] * ev0,
      Q[1, 1] * ev1,
      Q[1, 2] * ev2,
      Q[2, 0] * ev0,
      Q[2, 1] * ev1,
      Q[2, 2] * ev2,
    )
    stretch = QD * wp.transpose(Q)

  symmetric = wp.vec3(0.0, 0.0, 0.0)
  skew = wp.vec3(0.0, 0.0, 0.0)
  pair_i = wp.vec3i(0, 0, 1)
  pair_j = wp.vec3i(1, 2, 2)
  for mode in range(3):
    ii = pair_i[mode]
    jj = pair_j[mode]
    direction = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for e in range(6):
      direction[e] = reference[e, ii] * reference[e, jj]
    response = metric * direction
    material = wp.dot(direction, response)
    geometric = 0.5 * (geo[ii] + geo[jj])
    sum_s = sigma[ii] + sigma[jj]
    diff_s = sigma[ii] - sigma[jj]
    cross_s = pressure * sigma[3 - ii - jj]
    symmetric[mode] = wp.max(0.0, sum_s * sum_s * material + geometric - cross_s)
    skew[mode] = wp.max(0.0, diff_s * diff_s * material + geometric + cross_s)

  active = (
    stretch[0, 0] > 0.0
    or stretch[1, 1] > 0.0
    or stretch[2, 2] > 0.0
    or symmetric[0] > 0.0
    or symmetric[1] > 0.0
    or symmetric[2] > 0.0
    or skew[0] > 0.0
    or skew[1] > 0.0
    or skew[2] > 0.0
  )
  return active, rotation, gradient, stretch, symmetric, skew


@wp.func
def snh_projected_block(
  # In:
  rotation: wp.mat33,
  gradient: mat43,
  stretch: wp.mat33,
  symmetric: wp.vec3,
  skew: wp.vec3,
  i: int,
  j: int,
) -> wp.mat33:
  a = gradient[i]
  b = gradient[j]
  s0 = 0.5 * (symmetric[0] + skew[0])
  d0 = 0.5 * (symmetric[0] - skew[0])
  s1 = 0.5 * (symmetric[1] + skew[1])
  d1 = 0.5 * (symmetric[1] - skew[1])
  s2 = 0.5 * (symmetric[2] + skew[2])
  d2 = 0.5 * (symmetric[2] - skew[2])

  local = wp.mat33(
    stretch[0, 0] * a[0] * b[0] + s0 * a[1] * b[1] + s1 * a[2] * b[2],
    stretch[0, 1] * a[0] * b[1] + d0 * a[1] * b[0],
    stretch[0, 2] * a[0] * b[2] + d1 * a[2] * b[0],
    stretch[1, 0] * a[1] * b[0] + d0 * a[0] * b[1],
    stretch[1, 1] * a[1] * b[1] + s0 * a[0] * b[0] + s2 * a[2] * b[2],
    stretch[1, 2] * a[1] * b[2] + d2 * a[2] * b[1],
    stretch[2, 0] * a[2] * b[0] + d1 * a[0] * b[2],
    stretch[2, 1] * a[2] * b[1] + d2 * a[1] * b[2],
    stretch[2, 2] * a[2] * b[2] + s1 * a[0] * b[0] + s2 * a[1] * b[1],
  )
  return rotation * local * wp.transpose(rotation)


@wp.func
def flex_gather_vert(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  vec_in: wp.array2d[float],
  worldid: int,
  gvert: int,
) -> wp.vec3:
  res = wp.vec3(0.0, 0.0, 0.0)
  bodyid = flex_vertbodyid[gvert]
  if bodyid < 0:
    return res
  body = body_weldid[bodyid]
  dofnum = body_dofnum[body]
  if dofnum == 0:
    return res
  da = body_dofadr[body]
  if body_simple[body] == 2:
    for j in range(dofnum):
      axis = wp.spatial_bottom(cdof_in[worldid, da + j])
      res += axis * vec_in[worldid, da + j]
    return res
  offset = flexvert_xpos_in[worldid, gvert] - subtree_com_in[worldid, body_rootid[body]]
  i = da + dofnum - 1
  while i >= 0:
    cdof = cdof_in[worldid, i]
    column = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset)
    res += column * vec_in[worldid, i]
    i = dof_parentid[i]
  return res


@wp.func
def flex_scatter_vert(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  gvert: int,
  f_world: wp.vec3,
  scale: float,
  # Out:
  res_out: wp.array2d[float],
):
  if f_world[0] == 0.0 and f_world[1] == 0.0 and f_world[2] == 0.0:
    return
  bodyid = flex_vertbodyid[gvert]
  if bodyid < 0:
    return
  body = body_weldid[bodyid]
  dofnum = body_dofnum[body]
  if dofnum == 0:
    return
  da = body_dofadr[body]
  if body_simple[body] == 2:
    for j in range(dofnum):
      axis = wp.spatial_bottom(cdof_in[worldid, da + j])
      wp.atomic_add(res_out, worldid, da + j, scale * wp.dot(axis, f_world))
    return
  offset = flexvert_xpos_in[worldid, gvert] - subtree_com_in[worldid, body_rootid[body]]
  i = da + dofnum - 1
  while i >= 0:
    cdof = cdof_in[worldid, i]
    column = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset)
    wp.atomic_add(res_out, worldid, i, scale * wp.dot(column, f_world))
    i = dof_parentid[i]


@wp.func
def _rod_hinge(xa: wp.vec3, xv: wp.vec3, xb: wp.vec3) -> tuple[bool, wp.vec3, wp.mat33, wp.mat33]:
  """Curvature binormal of a 1D rod hinge and its derivatives, see Bergou et al. 2008.

  kb = 2 e0 x e1 / (|e0||e1| + e0.e1), with e0 = xv - xa and e1 = xb - xv. Returns whether the
  hinge is valid, kb, A0 = d(kb)/d(e0) and A1 = d(kb)/d(e1); the Jacobian with respect to
  (xa, xv, xb) is [-A0, A0 - A1, A1], see rod_stencil.
  """
  e0 = xv - xa
  e1 = xb - xv
  l0 = wp.length(e0)
  l1 = wp.length(e1)
  denom = l0 * l1 + wp.dot(e0, e1)
  if l0 < MJ_MINVAL or l1 < MJ_MINVAL or denom < MJ_MINVAL:
    return False, wp.vec3(0.0), wp.mat33(0.0), wp.mat33(0.0)
  inv_denom = 1.0 / denom
  kb = (2.0 * inv_denom) * wp.cross(e0, e1)

  # gradients of denom with respect to e0 and e1
  g0 = (l1 / l0) * e0 + e1
  g1 = (l0 / l1) * e1 + e0

  A0 = inv_denom * (-2.0 * wp.skew(e1) - wp.outer(kb, g0))
  A1 = inv_denom * (2.0 * wp.skew(e0) - wp.outer(kb, g1))
  return True, kb, A0, A1


# smoothing of curved rod references at zero curvature, relative to the reference curvature
_ROD_SMOOTH = 1.0e-4


@wp.func
def _rod_hinge_weights(kb: wp.vec3, k: float, kb0: float) -> tuple[wp.vec3, wp.mat33, wp.mat33]:
  """Gradient, Hessian, and damping weight of a single rod hinge in kb space.

  The energy is k |kb|^2 for a straight reference (kb0 = 0), with gradient 2k kb and Hessian 2k I,
  and k (|kb| - kb0)^2 for a curved one, smoothed at kb = 0, with the Hessian projected to PSD. The
  damping weight 2k n n', n = kb / |kb|, damps only the rate of |kb|, so rigid rotations are not
  damped; it is isotropic at kb = 0.
  """
  r = wp.length(kb)
  I3 = wp.identity(n=3, dtype=float)
  Wd = (2.0 * k) * I3
  nn = wp.mat33(0.0)
  if r >= MJ_MINVAL:
    n = kb / r
    nn = wp.outer(n, n)
    Wd = (2.0 * k) * nn

  if kb0 == 0.0:
    return (2.0 * k) * kb, (2.0 * k) * I3, Wd

  # energy k (rho - gam)^2 kb0^2, with rho = sqrt((|kb| / kb0)^2 + e^2) and gam = sqrt(1 + e^2)
  e2 = wp.static(_ROD_SMOOTH * _ROD_SMOOTH)
  gam = wp.static((1.0 + _ROD_SMOOTH * _ROD_SMOOTH) ** 0.5)
  c = r / kb0
  rho2 = c * c + e2
  rho = wp.sqrt(rho2)
  s = 1.0 - gam / rho
  g = (2.0 * k * s) * kb

  # Hessian: tangential 2k s and radial 2k (1 - gam e^2 / rho^3), clamped to PSD
  Wk = wp.mat33(0.0)
  if r >= MJ_MINVAL:
    tang = wp.max(0.0, s)
    rad = wp.max(0.0, 1.0 - gam * e2 / (rho * rho2))
    Wk = (2.0 * k) * (tang * (I3 - nn) + rad * nn)
  return g, Wk, Wd


@wp.func
def _rod_pair(x0: wp.vec3, x1: wp.vec3, x2: wp.vec3, x3: wp.vec3) -> tuple[bool, wp.vec4, mat43, mat43, mat43, mat43]:
  """Curvature binormals of a rod hinge pair in a frame orthogonal to their shared edge.

  Returns whether the pair is valid, om = (kba.u, kba.v, kbb.u, kbb.v) for the hinges
  (x0, x1, x2) and (x1, x2, x3) and axes (u, v) orthogonal to the edge (x1, x2), and the 4x3
  Jacobian blocks d(om)/dx of the four vertices. The axes are held fixed: the hinge pair energy
  does not depend on their rotation about the edge.
  """
  oka, kba, A0, A1 = _rod_hinge(x0, x1, x2)
  okb, kbb, B0, B1 = _rod_hinge(x1, x2, x3)
  edge = x2 - x1
  ledge = wp.length(edge)
  if not oka or not okb or ledge < MJ_MINVAL:
    return False, wp.vec4(0.0), mat43(), mat43(), mat43(), mat43()

  u, v = math.orthogonals(edge / ledge)
  om = wp.vec4(wp.dot(kba, u), wp.dot(kba, v), wp.dot(kbb, u), wp.dot(kbb, v))

  # rows u'd(kb)/dx and v'd(kb)/dx of the Jacobians [-A0, A0 - A1, A1] and [-B0, B0 - B1, B1]
  ua0 = wp.transpose(A0) * u
  va0 = wp.transpose(A0) * v
  ua1 = wp.transpose(A1) * u
  va1 = wp.transpose(A1) * v
  ub0 = wp.transpose(B0) * u
  vb0 = wp.transpose(B0) * v
  ub1 = wp.transpose(B1) * u
  vb1 = wp.transpose(B1) * v
  z3 = wp.vec3(0.0)

  J0 = mat43()
  J0[0] = -ua0
  J0[1] = -va0
  J0[2] = z3
  J0[3] = z3

  J1 = mat43()
  J1[0] = ua0 - ua1
  J1[1] = va0 - va1
  J1[2] = -ub0
  J1[3] = -vb0

  J2 = mat43()
  J2[0] = ua1
  J2[1] = va1
  J2[2] = ub0 - ub1
  J2[3] = vb0 - vb1

  J3 = mat43()
  J3[0] = z3
  J3[1] = z3
  J3[2] = ub1
  J3[3] = vb1

  return True, om, J0, J1, J2, J3


@wp.func
def _rod_pair_weights(om: wp.vec4, w0: float, w1: float, prm: wp.vec4) -> tuple[wp.vec4, wp.mat44, wp.mat44]:
  """Gradient, Hessian, and damping weight of a rod hinge pair in om space.

  The energy is w0 (|oma| - r0a)^2 + w1 (|omb| - r0b)^2 + kt |R(dphi0) nta - ntb|^2, smoothed at
  om = 0, with the Hessian projected to PSD. The damping weight is orthogonal to rotations about
  the shared edge, so rigid rotations are not damped.
  """
  r0a = prm[0]
  r0b = prm[1]
  tc = prm[2]
  ts = prm[3]
  kt = wp.sqrt(tc * tc + ts * ts)
  if w0 <= 0.0 and w1 <= 0.0 and kt <= 0.0:
    return wp.vec4(0.0), wp.mat44(0.0), wp.mat44(0.0)

  e2 = wp.static(_ROD_SMOOTH * _ROD_SMOOTH)
  gam = wp.static((1.0 + _ROD_SMOOTH * _ROD_SMOOTH) ** 0.5)

  # hinge a: smoothed curvature magnitude and unit binormal
  ra = wp.sqrt(om[0] * om[0] + om[1] * om[1])
  na0 = 0.0
  na1 = 0.0
  if ra >= MJ_MINVAL:
    na0 = om[0] / ra
    na1 = om[1] / ra
  ca = wp.where(r0a > 0.0, ra / r0a, 0.0)
  rho2a = ca * ca + e2
  rhoa = wp.sqrt(rho2a)
  sa = wp.where(r0a > 0.0, 1.0 - gam / rhoa, 1.0)

  # hinge b: smoothed curvature magnitude and unit binormal
  rb = wp.sqrt(om[2] * om[2] + om[3] * om[3])
  nb0 = 0.0
  nb1 = 0.0
  if rb >= MJ_MINVAL:
    nb0 = om[2] / rb
    nb1 = om[3] / rb
  cb = wp.where(r0b > 0.0, rb / r0b, 0.0)
  rho2b = cb * cb + e2
  rhob = wp.sqrt(rho2b)
  sb = wp.where(r0b > 0.0, 1.0 - gam / rhob, 1.0)

  # smoothed unit binormals nta = alpa * oma, ntb = alpb * omb and their 2x2 Jacobians Ma, Mb
  alpa = wp.where(r0a > 0.0, gam / (rhoa * r0a), 0.0)
  alpb = wp.where(r0b > 0.0, gam / (rhob * r0b), 0.0)
  nta0 = alpa * om[0]
  nta1 = alpa * om[1]
  ntb0 = alpb * om[2]
  ntb1 = alpb * om[3]

  rad_ma = wp.where(ra >= MJ_MINVAL, e2 / rho2a, 1.0)
  na_perp0 = wp.where(ra >= MJ_MINVAL, na1 * na1, 1.0)
  na_perp1 = wp.where(ra >= MJ_MINVAL, na0 * na0, 1.0)
  Ma00 = alpa * (na_perp0 + rad_ma * na0 * na0)
  Ma01 = alpa * (rad_ma - 1.0) * na0 * na1
  Ma11 = alpa * (na_perp1 + rad_ma * na1 * na1)

  rad_mb = wp.where(rb >= MJ_MINVAL, e2 / rho2b, 1.0)
  nb_perp0 = wp.where(rb >= MJ_MINVAL, nb1 * nb1, 1.0)
  nb_perp1 = wp.where(rb >= MJ_MINVAL, nb0 * nb0, 1.0)
  Mb00 = alpb * (nb_perp0 + rad_mb * nb0 * nb0)
  Mb01 = alpb * (rad_mb - 1.0) * nb0 * nb1
  Mb11 = alpb * (nb_perp1 + rad_mb * nb1 * nb1)

  # gradient: radial bending + dihedral torsion kt |R(dphi0) nta - ntb|^2
  tba0 = tc * ntb0 + ts * ntb1
  tba1 = -ts * ntb0 + tc * ntb1
  tab0 = tc * nta0 - ts * nta1
  tab1 = ts * nta0 + tc * nta1
  da0 = kt * nta0 - tba0
  da1 = kt * nta1 - tba1
  db0 = kt * ntb0 - tab0
  db1 = kt * ntb1 - tab1
  Mada0 = wp.where(
    ra >= MJ_MINVAL,
    alpa * ((-na1 * tba0 + na0 * tba1) * na1 + rad_ma * (na0 * da0 + na1 * da1) * na0),
    Ma00 * da0 + Ma01 * da1,
  )
  Mada1 = wp.where(
    ra >= MJ_MINVAL,
    alpa * ((na1 * tba0 - na0 * tba1) * na0 + rad_ma * (na0 * da0 + na1 * da1) * na1),
    Ma01 * da0 + Ma11 * da1,
  )
  Mbdb0 = wp.where(
    rb >= MJ_MINVAL,
    alpb * ((-nb1 * tab0 + nb0 * tab1) * nb1 + rad_mb * (nb0 * db0 + nb1 * db1) * nb0),
    Mb00 * db0 + Mb01 * db1,
  )
  Mbdb1 = wp.where(
    rb >= MJ_MINVAL,
    alpb * ((nb1 * tab0 - nb0 * tab1) * nb0 + rad_mb * (nb0 * db0 + nb1 * db1) * nb1),
    Mb01 * db0 + Mb11 * db1,
  )
  g = wp.vec4(
    2.0 * w0 * sa * om[0] + 2.0 * Mada0,
    2.0 * w0 * sa * om[1] + 2.0 * Mada1,
    2.0 * w1 * sb * om[2] + 2.0 * Mbdb0,
    2.0 * w1 * sb * om[3] + 2.0 * Mbdb1,
  )

  # Hessian: clamped radial bending + Gauss-Newton torsion 2 kt Jr' Jr (PSD, exact at reference)
  tanga = wp.where(r0a > 0.0, wp.max(0.0, sa), 1.0)
  rada = wp.where(r0a > 0.0, wp.max(0.0, 1.0 - gam * e2 / (rhoa * rho2a)), 1.0)
  tangb = wp.where(r0b > 0.0, wp.max(0.0, sb), 1.0)
  radb = wp.where(r0b > 0.0, wp.max(0.0, 1.0 - gam * e2 / (rhob * rho2b)), 1.0)

  Wka00 = wp.where(
    r0a > 0.0 and ra < MJ_MINVAL,
    0.0,
    2.0 * w0 * (tanga * na_perp0 + rada * na0 * na0),
  )
  Wka01 = wp.where(r0a > 0.0 and ra < MJ_MINVAL, 0.0, 2.0 * w0 * (rada - tanga) * na0 * na1)
  Wka11 = wp.where(
    r0a > 0.0 and ra < MJ_MINVAL,
    0.0,
    2.0 * w0 * (tanga * na_perp1 + rada * na1 * na1),
  )

  Wkb00 = wp.where(
    r0b > 0.0 and rb < MJ_MINVAL,
    0.0,
    2.0 * w1 * (tangb * nb_perp0 + radb * nb0 * nb0),
  )
  Wkb01 = wp.where(r0b > 0.0 and rb < MJ_MINVAL, 0.0, 2.0 * w1 * (radb - tangb) * nb0 * nb1)
  Wkb11 = wp.where(
    r0b > 0.0 and rb < MJ_MINVAL,
    0.0,
    2.0 * w1 * (tangb * nb_perp1 + radb * nb1 * nb1),
  )

  Ma2_00 = Ma00 * Ma00 + Ma01 * Ma01
  Ma2_01 = Ma00 * Ma01 + Ma01 * Ma11
  Ma2_11 = Ma01 * Ma01 + Ma11 * Ma11

  Mb2_00 = Mb00 * Mb00 + Mb01 * Mb01
  Mb2_01 = Mb00 * Mb01 + Mb01 * Mb11
  Mb2_11 = Mb01 * Mb01 + Mb11 * Mb11

  MaTt00 = Ma00 * tc - Ma01 * ts
  MaTt01 = Ma00 * ts + Ma01 * tc
  MaTt10 = Ma01 * tc - Ma11 * ts
  MaTt11 = Ma01 * ts + Ma11 * tc

  Kab00 = -2.0 * (MaTt00 * Mb00 + MaTt01 * Mb01)
  Kab01 = -2.0 * (MaTt00 * Mb01 + MaTt01 * Mb11)
  Kab10 = -2.0 * (MaTt10 * Mb00 + MaTt11 * Mb01)
  Kab11 = -2.0 * (MaTt10 * Mb01 + MaTt11 * Mb11)

  Wk = wp.mat44(
    Wka00 + 2.0 * kt * Ma2_00,
    Wka01 + 2.0 * kt * Ma2_01,
    Kab00,
    Kab01,
    Wka01 + 2.0 * kt * Ma2_01,
    Wka11 + 2.0 * kt * Ma2_11,
    Kab10,
    Kab11,
    Kab00,
    Kab10,
    Wkb00 + 2.0 * kt * Mb2_00,
    Wkb01 + 2.0 * kt * Mb2_01,
    Kab01,
    Kab11,
    Wkb01 + 2.0 * kt * Mb2_01,
    Wkb11 + 2.0 * kt * Mb2_11,
  )

  # damping: radial curvature rates + dihedral twist rate, orthogonal to edge rotations
  Wda00 = wp.where(ra < MJ_MINVAL, 2.0 * w0, 2.0 * w0 * na0 * na0)
  Wda01 = wp.where(ra < MJ_MINVAL, 0.0, 2.0 * w0 * na0 * na1)
  Wda11 = wp.where(ra < MJ_MINVAL, 2.0 * w0, 2.0 * w0 * na1 * na1)

  Wdb00 = wp.where(rb < MJ_MINVAL, 2.0 * w1, 2.0 * w1 * nb0 * nb0)
  Wdb01 = wp.where(rb < MJ_MINVAL, 0.0, 2.0 * w1 * nb0 * nb1)
  Wdb11 = wp.where(rb < MJ_MINVAL, 2.0 * w1, 2.0 * w1 * nb1 * nb1)

  qd = wp.vec4(0.0)
  if ra >= MJ_MINVAL and rb >= MJ_MINVAL and r0a > 0.0 and r0b > 0.0:
    scla_d = alpa * (cb / rhob)
    sclb_d = alpb * (ca / rhoa)
    qd = wp.vec4(scla_d * na1, -scla_d * na0, -sclb_d * nb1, sclb_d * nb0)

  Wd = wp.mat44(
    Wda00,
    Wda01,
    0.0,
    0.0,
    Wda01,
    Wda11,
    0.0,
    0.0,
    0.0,
    0.0,
    Wdb00,
    Wdb01,
    0.0,
    0.0,
    Wdb01,
    Wdb11,
  ) + (2.0 * kt) * wp.outer(qd, qd)

  return g, Wk, Wd


@wp.func
def _rod_rows(a: wp.mat33) -> mat43:
  """Pads a 3x3 single hinge Jacobian block to the 4x3 block of a rod hinge record."""
  res = mat43()
  res[0] = a[0]
  res[1] = a[1]
  res[2] = a[2]
  return res


@wp.func
def _rod_pad44(a: wp.mat33) -> wp.mat44:
  """Pads a 3x3 single hinge weight to the 4x4 weight of a rod hinge record."""
  res = wp.mat44(0.0)
  for i in range(3):
    for j in range(3):
      res[i, j] = a[i, j]
  return res


@wp.kernel
def _eval_rod_chains(
  # Model:
  qpos0: wp.array2d[float],
  jnt_qposadr: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_bendingadr: wp.array[int],
  flex_plasticadr: wp.array[int],
  flex_plasticmode: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_bending: wp.array[float],
  flex_rod_is_chain: wp.array[bool],
  flex_rod_root_clamped: wp.array[bool],
  flex_rod_tail_clamped: wp.array[bool],
  flex_rod_hingeadr: wp.array[int],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_vert: wp.array[wp.vec2i],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  qpos_in: wp.array2d[float],
  plastic_in: wp.array2d[float],
  xquat_in: wp.array2d[wp.quat],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  flex_rod_chain_valid_in: wp.array2d[bool],
  flex_rod_ref_ok_in: wp.array2d[bool],
  flex_rod_frame0_loc_in: wp.array3d[wp.vec3],
  flex_rod_frame0_ref_in: wp.array3d[wp.vec3],
  flex_rod_tail_loc_in: wp.array3d[wp.vec3],
  flex_rodhinge_om0_in: wp.array2d[wp.vec2],
  # Data out:
  flex_rod_chain_ok_out: wp.array2d[bool],
  flex_rodhinge_g_out: wp.array2d[wp.vec3],
  flex_rodhinge_Wk_out: wp.array2d[wp.mat33],
  flex_rodhinge_Wd_out: wp.array2d[wp.mat33],
  flex_rodedge_ktheta_out: wp.array2d[float],
  flex_rodedge_grad_out: wp.array2d[float],
  flex_rodedge_frc_out: wp.array2d[wp.vec3],
  flex_rod_end_torque_out: wp.array2d[wp.spatial_vector],
  flex_rod_chain_valid_out: wp.array2d[bool],
):
  """Evaluates 1D DER rod chains (mj_rodChain) in two streaming passes with zero edge cap.

  Runs once per position state: smooth.flex invalidates flex_rod_chain_valid, and later calls
  return early until it does again.
  """
  worldid, f = wp.tid()
  if flex_rod_chain_valid_in[worldid, f]:
    return
  flex_rod_chain_valid_out[worldid, f] = True
  z3 = wp.vec3(0.0)
  flex_rod_chain_ok_out[worldid, f] = False
  flex_rod_end_torque_out[worldid, f] = wp.spatial_vector(z3, z3)
  if not flex_rod_is_chain[f] or not flex_rod_ref_ok_in[worldid, f]:
    return

  bendingadr = flex_bendingadr[f]
  hadr = flex_rod_hingeadr[f]
  eadr = flex_rod_edgeadr[f]
  nedge = flex_rod_edgenum[f]
  nhinge = nedge - 1
  if bendingadr < 0 or hadr < 0 or eadr < 0 or nhinge <= 0:
    return

  va = flex_vertadr[f]
  padr = flex_plasticadr[f]
  has_bend_plastic = padr >= 0 and (flex_plasticmode[f] & 1) != 0
  bp_base = padr + 6 * nedge + nhinge
  root_clamped = flex_rod_root_clamped[f]
  tail_clamped = flex_rod_tail_clamped[f]

  # Pass 1: validate all edge directors, hinge parallel transports, and curvature binormals.
  ok0, _anc_p, _tp_p, t_prev, u_prev, _vp_p, _l_p = support.rod_chain_edge_director(
    flex_vertadr,
    flex_plasticadr,
    flex_vertbodyid,
    flex_rod_root_clamped,
    flex_rod_tail_clamped,
    flex_rod_edgeadr,
    flex_rod_edgenum,
    flex_rodedge_vert,
    plastic_in,
    xquat_in,
    flexvert_xpos_in,
    flex_rod_frame0_loc_in,
    flex_rod_frame0_ref_in,
    flex_rod_tail_loc_in,
    worldid,
    f,
    0,
    z3,
    z3,
  )
  if not ok0:
    return

  has_ktheta = has_bend_plastic
  for h in range(nhinge):
    ok1, _anc_c, _tp_c, t_cur, u_cur, _vp_c, _l_c = support.rod_chain_edge_director(
      flex_vertadr,
      flex_plasticadr,
      flex_vertbodyid,
      flex_rod_root_clamped,
      flex_rod_tail_clamped,
      flex_rod_edgeadr,
      flex_rod_edgenum,
      flex_rodedge_vert,
      plastic_in,
      xquat_in,
      flexvert_xpos_in,
      flex_rod_frame0_loc_in,
      flex_rod_frame0_ref_in,
      flex_rod_tail_loc_in,
      worldid,
      f,
      h + 1,
      t_prev,
      u_prev,
    )
    if not ok1:
      return
    ok_pth, _ut, _vt = support.rod_parallel_transport(t_prev, t_cur, u_prev)
    if not ok_pth:
      return
    b_h = bendingadr + 1 + ROD_HINGE_SIZE * h
    gv0 = va + int(flex_bending[b_h + 0])
    gv1 = va + int(flex_bending[b_h + 1])
    gv2 = va + int(flex_bending[b_h + 2])
    ok_kb, _kb_c, _A0_c, _A1_c = _rod_hinge(
      flexvert_xpos_in[worldid, gv0],
      flexvert_xpos_in[worldid, gv1],
      flexvert_xpos_in[worldid, gv2],
    )
    if not ok_kb:
      return
    if flex_bending[b_h + 5] != 0.0 or flex_bending[b_h + 6] > 0.0 or flex_bending[b_h + 9] != 0.0:
      has_ktheta = bool(True)
    t_prev = t_cur
    u_prev = u_cur

  # Pass 2: stream along hinges, writing per-hinge weights and per-edge forces/stiffnesses.
  q0_id = worldid % qpos0.shape[0]
  _ok0, anc0, tp0, t0, u0, v0, l0 = support.rod_chain_edge_director(
    flex_vertadr,
    flex_plasticadr,
    flex_vertbodyid,
    flex_rod_root_clamped,
    flex_rod_tail_clamped,
    flex_rod_edgeadr,
    flex_rod_edgenum,
    flex_rodedge_vert,
    plastic_in,
    xquat_in,
    flexvert_xpos_in,
    flex_rod_frame0_loc_in,
    flex_rod_frame0_ref_in,
    flex_rod_tail_loc_in,
    worldid,
    f,
    0,
    z3,
    z3,
  )
  jnt0 = flex_rodedge_jnt[eadr + 0]
  theta0 = (qpos_in[worldid, jnt_qposadr[jnt0]] - qpos0[q0_id, jnt_qposadr[jnt0]]) if jnt0 >= 0 else 0.0
  grad0 = float(0.0)
  ktheta0 = float(0.0)
  ge0 = z3
  tau_b0 = z3
  tau_bT = z3

  for h in range(nhinge):
    e1 = h + 1
    _ok1, anc1, tp1, t1, u1, v1, l1 = support.rod_chain_edge_director(
      flex_vertadr,
      flex_plasticadr,
      flex_vertbodyid,
      flex_rod_root_clamped,
      flex_rod_tail_clamped,
      flex_rod_edgeadr,
      flex_rod_edgenum,
      flex_rodedge_vert,
      plastic_in,
      xquat_in,
      flexvert_xpos_in,
      flex_rod_frame0_loc_in,
      flex_rod_frame0_ref_in,
      flex_rod_tail_loc_in,
      worldid,
      f,
      e1,
      t0,
      u0,
    )
    jnt1 = flex_rodedge_jnt[eadr + e1]
    theta1 = (qpos_in[worldid, jnt_qposadr[jnt1]] - qpos0[q0_id, jnt_qposadr[jnt1]]) if jnt1 >= 0 else 0.0
    grad1 = float(0.0)
    ktheta1 = float(0.0)
    ge1 = z3

    _ok_pth, u_trans, v_trans = support.rod_parallel_transport(t0, t1, u0)
    dpsi_h = wp.atan2(wp.dot(u1, v_trans), wp.dot(u1, u_trans))
    if padr >= 0 and anc0 and anc1:
      psi_prev = plastic_in[worldid, padr + 6 * nedge + h]
      jump = dpsi_h - psi_prev
      dpsi_h -= 2.0 * wp.pi * wp.round(jump / (2.0 * wp.pi))

    b_h = bendingadr + 1 + ROD_HINGE_SIZE * h
    v0_h = va + int(flex_bending[b_h + 0])
    v1_h = va + int(flex_bending[b_h + 1])
    v2_h = va + int(flex_bending[b_h + 2])
    _ok_kb, kb_h, _A0_h, _A1_h = _rod_hinge(
      flexvert_xpos_in[worldid, v0_h],
      flexvert_xpos_in[worldid, v1_h],
      flexvert_xpos_in[worldid, v2_h],
    )

    k1 = flex_bending[b_h + 4]
    k2 = k1 + flex_bending[b_h + 5]
    kt = flex_bending[b_h + 8]
    kd1 = wp.sqrt(k1 * k2)
    om0_h = flex_rodhinge_om0_in[worldid, hadr + h]
    w1_0 = om0_h[0] + (plastic_in[worldid, bp_base + 3 * h + 0] if has_bend_plastic else 0.0)
    w2_0 = om0_h[1] + (plastic_in[worldid, bp_base + 3 * h + 1] if has_bend_plastic else 0.0)

    c0 = wp.cos(theta0)
    s0 = wp.sin(theta0)
    m1_0 = c0 * u0 + s0 * v0
    m2_0 = -s0 * u0 + c0 * v0
    om0_0 = wp.dot(kb_h, u0)
    om0_1 = wp.dot(kb_h, v0)
    w1_s0 = c0 * om0_0 + s0 * om0_1
    w2_s0 = -s0 * om0_0 + c0 * om0_1
    dw1_0 = w1_s0 - w1_0
    dw2_0 = w2_s0 - w2_0
    grad0 += k1 * dw1_0 * w2_s0 - k2 * dw2_0 * w1_s0
    if has_ktheta:
      ktheta0 += wp.max(0.0, k1 * (w2_s0 * w2_s0 - dw1_0 * w1_s0) + k2 * (w1_s0 * w1_s0 - dw2_0 * w2_s0))

    c1 = wp.cos(theta1)
    s1 = wp.sin(theta1)
    m1_1 = c1 * u1 + s1 * v1
    m2_1 = -s1 * u1 + c1 * v1
    om1_0 = wp.dot(kb_h, u1)
    om1_1 = wp.dot(kb_h, v1)
    w1_s1 = c1 * om1_0 + s1 * om1_1
    w2_s1 = -s1 * om1_0 + c1 * om1_1
    dw1_1 = w1_s1 - w1_0
    dw2_1 = w2_s1 - w2_0
    grad1 += k1 * dw1_1 * w2_s1 - k2 * dw2_1 * w1_s1
    if has_ktheta:
      ktheta1 += wp.max(0.0, k1 * (w2_s1 * w2_s1 - dw1_1 * w1_s1) + k2 * (w1_s1 * w1_s1 - dw2_1 * w2_s1))

    dtheta_p = plastic_in[worldid, bp_base + 3 * h + 2] if has_bend_plastic else 0.0
    dtheta = theta1 - theta0 + dpsi_h - dtheta_p
    tau_h = 2.0 * kt * dtheta
    grad0 -= tau_h
    grad1 += tau_h
    ge0 += (tau_h / (2.0 * l0)) * kb_h
    ge1 += (tau_h / (2.0 * l1)) * kb_h

    g_kb = (k1 * dw1_0) * m1_0 + (k2 * dw2_0) * m2_0 + (k1 * dw1_1) * m1_1 + (k2 * dw2_1) * m2_1
    Wk_h = k1 * (wp.outer(m1_0, m1_0) + wp.outer(m1_1, m1_1)) + k2 * (wp.outer(m2_0, m2_0) + wp.outer(m2_1, m2_1))
    Wd_iso = kd1 * (wp.outer(m1_0, m1_0) + wp.outer(m1_1, m1_1)) + k2 * (wp.outer(m2_0, m2_0) + wp.outer(m2_1, m2_1))
    r_kb = wp.length(kb_h)
    if r_kb < MJ_MINVAL:
      Wd_h = Wd_iso
    else:
      n_kb = kb_h / r_kb
      keff2 = wp.dot(n_kb, Wd_iso * n_kb)
      Wd_h = keff2 * wp.outer(n_kb, n_kb)

    flex_rodhinge_g_out[worldid, hadr + h] = g_kb
    flex_rodhinge_Wk_out[worldid, hadr + h] = Wk_h
    flex_rodhinge_Wd_out[worldid, hadr + h] = Wd_h

    if grad0 != 0.0:
      d0_edge = 1.0 + wp.dot(tp0, t0)
      denom0 = l0 * d0_edge
      if denom0 >= MJ_MINVAL:
        ge0 += (-grad0 / denom0) * wp.cross(tp0, t0)
      if h == 0 and root_clamped and d0_edge >= MJ_MINVAL:
        tau_b0 = (-grad0 / d0_edge) * (tp0 + t0)

    flex_rodedge_grad_out[worldid, eadr + h] = grad0
    flex_rodedge_frc_out[worldid, eadr + h] = ge0
    flex_rodedge_ktheta_out[worldid, eadr + h] = ktheta0

    anc0 = anc1
    tp0 = tp1
    t0 = t1
    u0 = u1
    v0 = v1
    l0 = l1
    theta0 = theta1
    grad0 = grad1
    ktheta0 = ktheta1
    ge0 = ge1

  if grad0 != 0.0:
    dT_edge = 1.0 + wp.dot(tp0, t0)
    denom_last = l0 * dT_edge
    if denom_last >= MJ_MINVAL:
      ge0 += (-grad0 / denom_last) * wp.cross(tp0, t0)
    if tail_clamped and dT_edge >= MJ_MINVAL:
      tau_bT = (-grad0 / dT_edge) * (tp0 + t0)

  flex_rodedge_grad_out[worldid, eadr + nhinge] = grad0
  flex_rodedge_frc_out[worldid, eadr + nhinge] = ge0
  flex_rodedge_ktheta_out[worldid, eadr + nhinge] = ktheta0
  flex_rod_end_torque_out[worldid, f] = wp.spatial_vector(tau_b0, tau_bT)
  flex_rod_chain_ok_out[worldid, f] = True


def eval_rod_chains(m: Model, d: Data):
  """Evaluates all 1D DER rod chains into cached Data arrays, once per position state.

  smooth.flex computes the per-world rod reference frames and invalidates the cache; the first
  consumer (eff_build or passive) evaluates the chains and later calls return early.
  """
  if m.nflex == 0:
    return
  if m.nflexrodedge == 0:
    d.flex_rod_chain_ok.zero_()
    return
  wp.launch(
    _eval_rod_chains,
    dim=(d.nworld, m.nflex),
    inputs=[
      m.qpos0,
      m.jnt_qposadr,
      m.flex_vertadr,
      m.flex_bendingadr,
      m.flex_plasticadr,
      m.flex_plasticmode,
      m.flex_vertbodyid,
      m.flex_bending,
      m.flex_rod_is_chain,
      m.flex_rod_root_clamped,
      m.flex_rod_tail_clamped,
      m.flex_rod_hingeadr,
      m.flex_rod_edgeadr,
      m.flex_rod_edgenum,
      m.flex_rodedge_vert,
      m.flex_rodedge_jnt,
      d.qpos,
      d.plastic,
      d.xquat,
      d.flexvert_xpos,
      d.flex_rod_chain_valid,
      d.flex_rod_ref_ok,
      d.flex_rod_frame0_loc,
      d.flex_rod_frame0_ref,
      d.flex_rod_tail_loc,
      d.flex_rodhinge_om0,
    ],
    outputs=[
      d.flex_rod_chain_ok,
      d.flex_rodhinge_g,
      d.flex_rodhinge_Wk,
      d.flex_rodhinge_Wd,
      d.flex_rodedge_ktheta,
      d.flex_rodedge_grad,
      d.flex_rodedge_frc,
      d.flex_rod_end_torque,
      d.flex_rod_chain_valid,
    ],
  )


@wp.func
def rod_stencil(
  # Model:
  flex_vertnum: wp.array[int],
  flex_edgenum: wp.array[int],
  flex_plasticadr: wp.array[int],
  flex_plasticmode: wp.array[int],
  flex_bending: wp.array[float],
  flex_rod_has_twist: wp.array[bool],
  # Data in:
  plastic_in: wp.array2d[float],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  f: int,
  h: int,
  vbase: int,
  adr: int,
) -> tuple[bool, wp.vec4i, mat43, mat43, mat43, mat43, wp.vec4, wp.mat44, wp.mat44]:
  """Vertices, Jacobian, and weights of the 1D rod hinge record at flex_bending[adr].

  A record is a single hinge [v0, v1, v2, -1, k, 0, kb0, 0, 0, 0] (energy in kb space, last
  vertex -1 and last Jacobian row 0) or a hinge pair [v0, v1, v2, v3, w0, w1, om0] (energy in om
  space), see _rod_hinge_weights and _rod_pair_weights. Returns whether the record is valid, its
  global vertex ids, the Jacobian blocks J0..J3 of its vertices, and the gradient g, Hessian Wk,
  and damping weight Wd, so that the forces are -J'g and the stiffness is J'WkJ.
  """
  v0 = vbase + int(flex_bending[adr])
  v1 = vbase + int(flex_bending[adr + 1])
  v2 = vbase + int(flex_bending[adr + 2])
  x0 = flexvert_xpos_in[worldid, v0]
  x1 = flexvert_xpos_in[worldid, v1]
  x2 = flexvert_xpos_in[worldid, v2]

  v3 = int(flex_bending[adr + 3])
  k = flex_bending[adr + 4]

  if v3 < 0:
    ok, kb, A0, A1 = _rod_hinge(x0, x1, x2)
    if not ok:
      return (
        False,
        wp.vec4i(-1),
        mat43(),
        mat43(),
        mat43(),
        mat43(),
        wp.vec4(0.0),
        wp.mat44(0.0),
        wp.mat44(0.0),
      )
    kb0 = support.rod_single_kb0(
      flex_plasticadr,
      flex_plasticmode,
      flex_bending,
      flex_rod_has_twist,
      plastic_in,
      worldid,
      f,
      adr,
    )
    gh, Wkh, Wdh = _rod_hinge_weights(kb, k, kb0)
    return (
      True,
      wp.vec4i(v0, v1, v2, -1),
      _rod_rows(-A0),
      _rod_rows(A0 - A1),
      _rod_rows(A1),
      mat43(),
      wp.vec4(gh[0], gh[1], gh[2], 0.0),
      _rod_pad44(Wkh),
      _rod_pad44(Wdh),
    )

  v3 += vbase
  ok, om, J0, J1, J2, J3 = _rod_pair(x0, x1, x2, flexvert_xpos_in[worldid, v3])
  if not ok:
    return (
      False,
      wp.vec4i(-1),
      mat43(),
      mat43(),
      mat43(),
      mat43(),
      wp.vec4(0.0),
      wp.mat44(0.0),
      wp.mat44(0.0),
    )
  om0 = support.rod_pair_prm(
    flex_vertnum,
    flex_edgenum,
    flex_plasticadr,
    flex_plasticmode,
    flex_bending,
    flex_rod_has_twist,
    plastic_in,
    worldid,
    f,
    h,
    adr,
  )
  g, Wk, Wd = _rod_pair_weights(om, flex_bending[adr + 4], flex_bending[adr + 5], om0)
  return True, wp.vec4i(v0, v1, v2, v3), J0, J1, J2, J3, g, Wk, Wd


@wp.func
def rod_stencil_jacobian(J0: mat43, J1: mat43, J2: mat43, J3: mat43, i: int) -> mat43:
  """Block i (0..3) of the Jacobian of a 1D rod hinge record, see rod_stencil."""
  if i == 0:
    return J0
  if i == 1:
    return J1
  if i == 2:
    return J2
  return J3


@cache_kernel
def _flex_gather_kernel(check_skip: bool):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[wp.vec3],
  ):
    worldid, gvert = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    res_out[worldid, gvert] = flex_gather_vert(
      body_rootid,
      body_weldid,
      body_dofnum,
      body_dofadr,
      body_simple,
      dof_parentid,
      flex_vertbodyid,
      subtree_com_in,
      cdof_in,
      flexvert_xpos_in,
      vec_in,
      worldid,
      gvert,
    )

  return kernel


@cache_kernel
def _flex_scatter_kernel(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[wp.vec3],
    scale: float,
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, gvert = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    flex_scatter_vert(
      body_rootid,
      body_weldid,
      body_dofnum,
      body_dofadr,
      body_simple,
      dof_parentid,
      flex_vertbodyid,
      subtree_com_in,
      cdof_in,
      flexvert_xpos_in,
      worldid,
      gvert,
      vec_in[worldid, gvert],
      scale,
      res_out,
    )

  return kernel


def flex_gather(
  m: Model,
  d: Data,
  res: wp.array2d[wp.vec3],
  vec: wp.array2d[float],
  skip: Optional[wp.array] = None,
):
  """Gathers generalized vector into world-space flex vertex coordinates."""
  if m.nflexvert == 0:
    return
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  wp.launch(
    _flex_gather_kernel(check_skip),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      vec,
      skip_arr,
    ],
    outputs=[res],
  )


def flex_scatter(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[wp.vec3],
  scale: float = 1.0,
  skip: Optional[wp.array] = None,
):
  """Scatters world-space flex vertex forces into generalized coordinates."""
  if m.nflexvert == 0 or scale == 0.0:
    return
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _flex_scatter_kernel(check_skip, m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      vec,
      scale,
      skip_arr,
    ],
    outputs=[res],
  )


@wp.func
def _flex_hessian_active(
  # Model:
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_stiffnessadr: wp.array[int],
  flex_stiffness: wp.array[float],
  flex_rigid: wp.array[bool],
  # In:
  f: int,
) -> bool:
  if f < 0:
    return False
  if flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] < 2:
    return False
  stiffness_adr = flex_stiffnessadr[f]
  if stiffness_adr < 0:
    return False
  return flex_stiffness[stiffness_adr] != 0.0


@wp.kernel
def _flex_hessian_clear(
  # Model:
  nflexvert: int,
  nflexedge: int,
  flex_edgeflexid: wp.array[int],
  flex_vertflexid: wp.array[int],
  # Data in:
  flex_hessian_valid_in: wp.array2d[bool],
  # Data out:
  flexvert_hessian_out: wp.array2d[vec6],
  flexedge_hessian_out: wp.array2d[wp.mat33],
):
  worldid, tid = wp.tid()
  if tid < nflexvert:
    f_v = flex_vertflexid[tid]
    if f_v >= 0 and not flex_hessian_valid_in[worldid, f_v]:
      flexvert_hessian_out[worldid, tid] = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  if tid < nflexedge:
    f_e = flex_edgeflexid[tid]
    if f_e >= 0 and not flex_hessian_valid_in[worldid, f_e]:
      flexedge_hessian_out[worldid, tid] = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@cache_kernel
def _flex_hessian_elem(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flexedge_length0: wp.array[float],
    flex_size: wp.array[wp.vec3],
    flex_stiffness: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_elemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_hessian_valid_in: wp.array2d[bool],
    flexedge_length_in: wp.array2d[float],
    # Data out:
    flexedge_hessian_out: wp.array2d[wp.mat33],
  ):
    worldid, elemid = wp.tid()
    f = flex_elemflexid[elemid]
    if flex_hessian_valid_in[worldid, f]:
      return
    if not _flex_hessian_active(
      flex_dim,
      flex_interp,
      flex_stiffnessadr,
      flex_stiffness,
      flex_rigid,
      f,
    ):
      return

    local_elemid = elemid - flex_elemadr[f]
    dim = flex_dim[f]
    nvrt = dim + 1
    nedge = 3 if dim == 2 else 6
    elem_data_adr = flex_elemdataadr[f] + local_elemid * nvrt
    vbase = flex_vertadr[f]
    ebase = flex_edgeadr[f]
    ee_base = flex_elemedgeadr[f] + local_elemid * nedge
    stiffness_adr = flex_stiffnessadr[f] + local_elemid * (FLEX_STIFFNESS_3D if dim == 3 else 21)
    snh = dim == 3 and flex_stiffness[stiffness_adr + 21] != 0.0
    padr = flex_plasticadr[f] + local_elemid * nedge if (flex_plasticmode[f] & 2) != 0 else -1

    elem_verts = wp.vec4i(-1, -1, -1, -1)
    vert_xpos = mat43()
    for v in range(nvrt):
      vert_idx = flex_elem[elem_data_adr + v]
      elem_verts[v] = vert_idx
      vert_xpos[v] = flexvert_xpos_in[worldid, vbase + vert_idx]

    edgevec = stretch_edge_vectors(vert_xpos, dim)

    metric = mat66(0.0)
    tension = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    rotation = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    proj_grad = mat43()
    stretch = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    symmetric = wp.vec3(0.0, 0.0, 0.0)
    skew = wp.vec3(0.0, 0.0, 0.0)

    if snh:
      elongation = stretch_elongation(
        flex_elemedge,
        flexedge_length0,
        plastic_in,
        flexedge_length_in,
        worldid,
        ee_base,
        ebase,
        padr,
        6,
      )
      active, rotation, proj_grad, stretch, symmetric, skew = snh_project(
        flex_vert0,
        flex_stiffness,
        stiffness_adr,
        vbase,
        elem_verts,
        flex_size[f],
        edgevec,
        elongation,
      )
      if not active:
        return
    else:
      metric, tension = stretch_stiffness(
        flex_elemedge,
        flexedge_length0,
        flex_stiffness,
        plastic_in,
        flexedge_length_in,
        worldid,
        stiffness_adr,
        ee_base,
        ebase,
        padr,
        nedge,
      )

    edges = stretch_edge_endpoints(dim)
    for e in range(6):
      if e < nedge:
        i = edges[e, 0]
        j = edges[e, 1]
        edge_id = ebase + flex_elemedge[ee_base + e]
        endpoints = flex_edge[edge_id]
        if endpoints[0] != elem_verts[i]:
          swap = i
          i = j
          j = swap
        if snh:
          block = snh_projected_block(rotation, proj_grad, stretch, symmetric, skew, i, j)
        else:
          block = stretch_stiffness_block(metric, tension, edgevec, dim, i, j, 1.0)
        wp.atomic_add(flexedge_hessian_out, worldid, edge_id, block)

  return kernel


@cache_kernel
def _flex_hessian_diag(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_stiffness: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_edgeflexid: wp.array[int],
    # Data in:
    flex_hessian_valid_in: wp.array2d[bool],
    flexedge_hessian_in: wp.array2d[wp.mat33],
    # Data out:
    flexvert_hessian_out: wp.array2d[vec6],
  ):
    worldid, edgeid = wp.tid()
    f = flex_edgeflexid[edgeid]
    if flex_hessian_valid_in[worldid, f]:
      return
    if not _flex_hessian_active(
      flex_dim,
      flex_interp,
      flex_stiffnessadr,
      flex_stiffness,
      flex_rigid,
      f,
    ):
      return

    va = flex_vertadr[f]
    vert = flex_edge[edgeid]
    block = flexedge_hessian_in[worldid, edgeid]
    d0 = vec6(
      -block[0, 0],
      -block[0, 1],
      -block[0, 2],
      -block[1, 1],
      -block[1, 2],
      -block[2, 2],
    )
    d1 = vec6(
      -block[0, 0],
      -block[1, 0],
      -block[2, 0],
      -block[1, 1],
      -block[2, 1],
      -block[2, 2],
    )
    wp.atomic_add(flexvert_hessian_out, worldid, va + vert[0], d0)
    wp.atomic_add(flexvert_hessian_out, worldid, va + vert[1], d1)

  return kernel


def flex_hessian(m: Model, d: Data):
  """Caches the unscaled Cartesian stretch Hessian for all flexes."""
  if m.nflex == 0:
    return
  nclear = max(m.nflexvert, m.nflexedge)
  if nclear > 0:
    wp.launch(
      _flex_hessian_clear,
      dim=(d.nworld, nclear),
      inputs=[
        m.nflexvert,
        m.nflexedge,
        m.flex_edgeflexid,
        m.flex_vertflexid,
        d.flex_hessian_valid,
      ],
      outputs=[d.flexvert_hessian, d.flexedge_hessian],
    )
  if m.nflexelem > 0:
    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    wp.launch(
      _flex_hessian_elem(det_atomics),
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_elemadr,
        m.flex_elemdataadr,
        m.flex_stiffnessadr,
        m.flex_elemedgeadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_edge,
        m.flex_elem,
        m.flex_elemedge,
        m.flex_vert0,
        m.flexedge_length0,
        m.flex_size,
        m.flex_stiffness,
        m.flex_rigid,
        m.flex_elemflexid,
        d.plastic,
        d.flexvert_xpos,
        d.flex_hessian_valid,
        d.flexedge_length,
      ],
      outputs=[d.flexedge_hessian],
    )
    wp.launch(
      _flex_hessian_diag(det_atomics),
      dim=(d.nworld, m.nflexedge),
      inputs=[
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_stiffnessadr,
        m.flex_edge,
        m.flex_stiffness,
        m.flex_rigid,
        m.flex_edgeflexid,
        d.flex_hessian_valid,
        d.flexedge_hessian,
      ],
      outputs=[d.flexvert_hessian],
    )
  d.flex_hessian_valid.fill_(True)


@wp.func
def _flex_stretch_mul_scale(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_stiffnessadr: wp.array[int],
  flex_stiffness: wp.array[float],
  flex_damping: wp.array[float],
  flex_rigid: wp.array[bool],
  flex_simple: wp.array[bool],
  # In:
  worldid: int,
  f: int,
  s1_in: float,
  s2_in: float,
  use_timestep: bool,
  non_simple_only: bool,
  snh_only: bool,
) -> float:
  if f < 0:
    return 0.0
  if flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] < 2:
    return 0.0
  if non_simple_only and flex_simple[f]:
    return 0.0
  stiffness_adr = flex_stiffnessadr[f]
  if stiffness_adr < 0:
    return 0.0
  if flex_stiffness[stiffness_adr] == 0.0:
    return 0.0
  if snh_only:
    if flex_dim[f] != 3 or flex_stiffness[stiffness_adr + 21] == 0.0:
      return 0.0
  timestep = opt_timestep[worldid % opt_timestep.shape[0]]
  if use_timestep:
    if s1_in < 0.0:
      s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep
    else:
      s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else s2_in * timestep
    return s1 + s2 * wp.max(0.0, flex_damping[f])
  if s1_in == 0.0 and timestep <= 0.0:
    return 0.0
  return s1_in + s2_in * flex_damping[f]


@cache_kernel
def _flex_hessian_mul_vert(check_skip: bool):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_vertflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    flexvert_hessian_in: wp.array2d[vec6],
    # In:
    vec_in: wp.array2d[wp.vec3],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    snh_only: bool,
    # Out:
    res_out: wp.array2d[wp.vec3],
  ):
    worldid, vertid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    f = flex_vertflexid[vertid]
    scale = _flex_stretch_mul_scale(
      opt_timestep,
      opt_disableflags,
      flex_dim,
      flex_interp,
      flex_stiffnessadr,
      flex_stiffness,
      flex_damping,
      flex_rigid,
      flex_simple,
      worldid,
      f,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
      snh_only,
    )
    if scale == 0.0:
      res_out[worldid, vertid] = wp.vec3(0.0, 0.0, 0.0)
      return
    a = flexvert_hessian_in[worldid, vertid]
    x = vec_in[worldid, vertid]
    res_out[worldid, vertid] = scale * wp.vec3(
      a[0] * x[0] + a[1] * x[1] + a[2] * x[2],
      a[1] * x[0] + a[3] * x[1] + a[4] * x[2],
      a[2] * x[0] + a[4] * x[1] + a[5] * x[2],
    )

  return kernel


@cache_kernel
def _flex_hessian_mul_edge(check_skip: bool, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_edgeflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    flexedge_hessian_in: wp.array2d[wp.mat33],
    # In:
    vec_in: wp.array2d[wp.vec3],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    snh_only: bool,
    # Out:
    res_out: wp.array2d[wp.vec3],
  ):
    worldid, edgeid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    f = flex_edgeflexid[edgeid]
    scale = _flex_stretch_mul_scale(
      opt_timestep,
      opt_disableflags,
      flex_dim,
      flex_interp,
      flex_stiffnessadr,
      flex_stiffness,
      flex_damping,
      flex_rigid,
      flex_simple,
      worldid,
      f,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
      snh_only,
    )
    if scale == 0.0:
      return
    va = flex_vertadr[f]
    v = flex_edge[edgeid]
    v0 = va + v[0]
    v1 = va + v[1]
    block = flexedge_hessian_in[worldid, edgeid]
    x = vec_in[worldid, v0]
    y = vec_in[worldid, v1]
    wp.atomic_add(res_out, worldid, v0, scale * (block * y))
    wp.atomic_add(res_out, worldid, v1, scale * (wp.transpose(block) * x))

  return kernel


def flex_hessian_mul(
  m: Model,
  d: Data,
  res: wp.array2d[wp.vec3],
  vec: wp.array2d[wp.vec3],
  s1_in: float = 1.0,
  s2_in: float = 0.0,
  use_timestep: bool = False,
  non_simple_only: bool = False,
  snh_only: bool = False,
  skip: Optional[wp.array] = None,
):
  """Computes res = (s1 + s2*flex_damping) * H * vec in world vertex coordinates."""
  if m.nflexvert == 0:
    return
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  wp.launch(
    _flex_hessian_mul_vert(check_skip),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.flex_dim,
      m.flex_interp,
      m.flex_stiffnessadr,
      m.flex_stiffness,
      m.flex_damping,
      m.flex_rigid,
      m.flex_vertflexid,
      m.flex_simple,
      d.flexvert_hessian,
      vec,
      skip_arr,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
      snh_only,
    ],
    outputs=[res],
  )
  wp.launch(
    _flex_hessian_mul_edge(check_skip, bool(m.opt.deterministic & DeterminismType.ATOMICS)),
    dim=(d.nworld, m.nflexedge),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.flex_dim,
      m.flex_interp,
      m.flex_vertadr,
      m.flex_stiffnessadr,
      m.flex_edge,
      m.flex_stiffness,
      m.flex_damping,
      m.flex_rigid,
      m.flex_edgeflexid,
      m.flex_simple,
      d.flexedge_hessian,
      vec,
      skip_arr,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
      snh_only,
    ],
    outputs=[res],
  )


def flex_stretch_scratch(m: Model, d: Data) -> tuple[wp.array2d[wp.vec3], wp.array2d[wp.vec3]]:
  """Allocates the per-vertex scratch arrays used by flex_stretch_mul."""
  wvec = wp.empty((d.nworld, m.nflexvert), dtype=wp.vec3)
  wres = wp.empty((d.nworld, m.nflexvert), dtype=wp.vec3)
  return wvec, wres


@cache_kernel
def _flex_cage_stretch_mul(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 3 * nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_edgeequality: wp.array[int],
    flex_rigid: wp.array[bool],
    flex_simple: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedgelen0: wp.array[float],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, cageelemid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_interp[f] >= 0 or flex_rigid[f] or flex_edgeequality[f] == 3:
      return
    if non_simple_only and flex_simple[f]:
      return
    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    local_t = cageelemid - flex_cageelemadr[f]
    stiffness_adr = stiffness_adr_base + 21 * local_t
    if flex_stiffness[stiffness_adr] == 0.0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    if use_timestep:
      if s1_in < 0.0:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep
      else:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep * timestep
      s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else s2_in * timestep
      scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    else:
      if s1_in == 0.0 and timestep <= 0.0:
        return
      scale = s1_in + s2_in * flex_damping[f]
    if scale == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    te = flex_cageelemedge[cageelemid]
    nbase = flex_nodeadr[f]
    padr = flex_plasticadr[f] + 3 * local_t if (flex_plasticadr[f] >= 0 and (flex_plasticmode[f] & 2) != 0) else -1

    vert_xpos = mat43()
    wvec = mat43()
    for v in range(3):
      gn = nbase + elem[v]
      vert_xpos[v] = flexnode_xpos_in[worldid, gn]
      wvec[v] = flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_nodebodyid,
        subtree_com_in,
        cdof_in,
        flexnode_xpos_in,
        vec_in,
        worldid,
        gn,
      )

    edgevec, metric, tension = cage_stretch_stiffness(
      flex_stiffness,
      flex_cageedgelen0,
      plastic_in,
      vert_xpos,
      te,
      worldid,
      stiffness_adr,
      flex_cageedgeadr[f],
      padr,
    )

    for i in range(3):
      wi = wp.vec3(0.0, 0.0, 0.0)
      for j in range(3):
        blk = stretch_stiffness_block(metric, tension, edgevec, 2, i, j, scale)
        wi += blk @ wvec[j]
      flex_scatter_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_nodebodyid,
        subtree_com_in,
        cdof_in,
        flexnode_xpos_in,
        worldid,
        nbase + elem[i],
        wi,
        1.0,
        res_out,
      )

  return kernel


def flex_stretch_mul(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  s1_in: float = 1.0,
  s2_in: float = 0.0,
  use_timestep: bool = True,
  non_simple_only: bool = False,
  snh_only: bool = False,
  skip: Optional[wp.array] = None,
  scratch: Optional[tuple[wp.array2d[wp.vec3], wp.array2d[wp.vec3]]] = None,
):
  """Adds (s1 + s2*flex_damping) * J^T * K_stretch * J * vec to res.

  Pass scratch (from flex_stretch_scratch) when calling inside wp.capture_while, where memory
  cannot be allocated.
  """
  if m.nflex == 0:
    return
  if m.nflexvert > 0:
    wvec, wres = scratch if scratch is not None else flex_stretch_scratch(m, d)
    flex_gather(m, d, wvec, vec, skip=skip)
    flex_hessian_mul(
      m,
      d,
      wres,
      wvec,
      s1_in=s1_in,
      s2_in=s2_in,
      use_timestep=use_timestep,
      non_simple_only=non_simple_only,
      snh_only=snh_only,
      skip=skip,
    )
    flex_scatter(m, d, res, wres, scale=1.0, skip=skip)
  if not snh_only:
    check_skip = skip is not None
    skip_arr = skip if check_skip else m.body_is_free
    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    wp.launch(
      _flex_cage_stretch_mul(check_skip, m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_edgeequality,
        m.flex_rigid,
        m.flex_simple,
        m.flex_cageelemadr,
        m.flex_cageedgeadr,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedgelen0,
        m.flex_cageelemflexid,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        vec,
        skip_arr,
        s1_in,
        s2_in,
        use_timestep,
        non_simple_only,
      ],
      outputs=[res],
    )


@cache_kernel
def _flex_bend_mul(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 6 * nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_edgeflap: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_elemflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, elemid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    f = flex_elemflexid[elemid]
    if f < 0:
      return
    if flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] != 2:
      return
    if non_simple_only and flex_simple[f]:
      return
    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    if use_timestep:
      if s1_in < 0.0:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep
      else:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep * timestep
      s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else s2_in * timestep
      scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    else:
      scale = s1_in + s2_in * flex_damping[f]
    if scale == 0.0:
      return

    local_t = elemid - flex_elemadr[f]
    m_off = bendingadr + flex_edgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    ed_base = flex_elemdataadr[f] + 3 * local_t
    ee_base = flex_elemedgeadr[f] + 3 * local_t
    elem = wp.vec3i(flex_elem[ed_base + 0], flex_elem[ed_base + 1], flex_elem[ed_base + 2])
    eedge = wp.vec3i(
      flex_elemedge[ee_base + 0],
      flex_elemedge[ee_base + 1],
      flex_elemedge[ee_base + 2],
    )
    edgeadr = flex_edgeadr[f]
    np_, patch = shell_bend_patch(elem, eedge, edgeadr, flex_edgeflap)

    vbase = flex_vertadr[f]
    vpos = mat63()
    wvec = mat63()
    for p in range(6):
      if p < np_:
        gv = vbase + patch[p]
        vpos[p] = flexvert_xpos_in[worldid, gv]
        wvec[p] = flex_gather_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          vec_in,
          worldid,
          gv,
        )

    ei0 = edgeadr + eedge[0]
    ei1 = edgeadr + eedge[1]
    ei2 = edgeadr + eedge[2]
    ok0, _th0, G0 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei0], flex_edgeflap[ei0], elem[0])
    ok1, _th1, G1 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei1], flex_edgeflap[ei1], elem[1])
    ok2, _th2, G2 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei2], flex_edgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    q0 = float(0.0)
    q1 = float(0.0)
    q2 = float(0.0)
    for p in range(6):
      if p < np_:
        wp_ = wvec[p]
        if ok0:
          q0 += wp.dot(G0[p], wp_)
        if ok1:
          q1 += wp.dot(G1[p], wp_)
        if ok2:
          q2 += wp.dot(G2[p], wp_)

    t0 = (M0 * q0 + M1 * q1 + M2 * q2) if ok0 else 0.0
    t1 = (M1 * q0 + M3 * q1 + M4 * q2) if ok1 else 0.0
    t2 = (M2 * q0 + M4 * q1 + M5 * q2) if ok2 else 0.0
    if t0 == 0.0 and t1 == 0.0 and t2 == 0.0:
      return

    for p in range(6):
      if p < np_:
        vw = t0 * G0[p] + t1 * G1[p] + t2 * G2[p]
        flex_scatter_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          vbase + patch[p],
          vw,
          scale,
          res_out,
        )

  return kernel


@cache_kernel
def _flex_cage_bend_mul(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 6 * nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_simple: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageedgenum: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedge: wp.array[wp.vec2i],
    flex_cageedgeflap: wp.array[wp.vec2i],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, cageelemid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_interp[f] >= 0 or flex_rigid[f]:
      return
    if non_simple_only and flex_simple[f]:
      return
    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    if use_timestep:
      if s1_in < 0.0:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep
      else:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep * timestep
      s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else s2_in * timestep
      scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    else:
      scale = s1_in + s2_in * flex_damping[f]
    if scale == 0.0:
      return

    local_t = cageelemid - flex_cageelemadr[f]
    m_off = bendingadr + flex_cageedgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    eedge = flex_cageelemedge[cageelemid]
    edgeadr = flex_cageedgeadr[f]
    np_, patch = shell_bend_patch(elem, eedge, edgeadr, flex_cageedgeflap)

    nbase = flex_nodeadr[f]
    vpos = mat63()
    wvec = mat63()
    for p in range(6):
      if p < np_:
        gn = nbase + patch[p]
        vpos[p] = flexnode_xpos_in[worldid, gn]
        wvec[p] = flex_gather_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_nodebodyid,
          subtree_com_in,
          cdof_in,
          flexnode_xpos_in,
          vec_in,
          worldid,
          gn,
        )

    ei0 = edgeadr + eedge[0]
    ei1 = edgeadr + eedge[1]
    ei2 = edgeadr + eedge[2]
    ok0, _th0, G0 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei0], flex_cageedgeflap[ei0], elem[0])
    ok1, _th1, G1 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei1], flex_cageedgeflap[ei1], elem[1])
    ok2, _th2, G2 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei2], flex_cageedgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    q0 = float(0.0)
    q1 = float(0.0)
    q2 = float(0.0)
    for p in range(6):
      if p < np_:
        wp_ = wvec[p]
        if ok0:
          q0 += wp.dot(G0[p], wp_)
        if ok1:
          q1 += wp.dot(G1[p], wp_)
        if ok2:
          q2 += wp.dot(G2[p], wp_)

    t0 = (M0 * q0 + M1 * q1 + M2 * q2) if ok0 else 0.0
    t1 = (M1 * q0 + M3 * q1 + M4 * q2) if ok1 else 0.0
    t2 = (M2 * q0 + M4 * q1 + M5 * q2) if ok2 else 0.0
    if t0 == 0.0 and t1 == 0.0 and t2 == 0.0:
      return

    for p in range(6):
      if p < np_:
        vw = t0 * G0[p] + t1 * G1[p] + t2 * G2[p]
        flex_scatter_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_nodebodyid,
          subtree_com_in,
          cdof_in,
          flexnode_xpos_in,
          worldid,
          nbase + patch[p],
          vw,
          scale,
          res_out,
        )

  return kernel


def flex_bend_mul(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  s1_in: float = 1.0,
  s2_in: float = 0.0,
  use_timestep: bool = True,
  non_simple_only: bool = False,
  skip: Optional[wp.array] = None,
):
  """Adds (s1 + s2*flex_damping) * J^T * K_bend * J * vec to res."""
  if m.nflex == 0:
    return
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  if m.nflexelem > 0:
    wp.launch(
      _flex_bend_mul(check_skip, m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_edgenum,
        m.flex_elemadr,
        m.flex_elemdataadr,
        m.flex_elemedgeadr,
        m.flex_bendingadr,
        m.flex_vertbodyid,
        m.flex_edge,
        m.flex_edgeflap,
        m.flex_elem,
        m.flex_elemedge,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.flex_elemflexid,
        m.flex_simple,
        d.subtree_com,
        d.cdof,
        d.flexvert_xpos,
        vec,
        skip_arr,
        s1_in,
        s2_in,
        use_timestep,
        non_simple_only,
      ],
      outputs=[res],
    )
  wp.launch(
    _flex_cage_bend_mul(check_skip, m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nflexcageelem),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_interp,
      m.flex_nodeadr,
      m.flex_bendingadr,
      m.flex_nodebodyid,
      m.flex_bending,
      m.flex_damping,
      m.flex_rigid,
      m.flex_simple,
      m.flex_cageelemadr,
      m.flex_cageedgeadr,
      m.flex_cageedgenum,
      m.flex_cageelem,
      m.flex_cageelemedge,
      m.flex_cageedge,
      m.flex_cageedgeflap,
      m.flex_cageelemflexid,
      d.subtree_com,
      d.cdof,
      d.flexnode_xpos,
      vec,
      skip_arr,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
    ],
    outputs=[res],
  )


@cache_kernel
def _flex_rod_mul(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4 * nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_simple: wp.array[bool],
    flex_rodhinge_map: wp.array[wp.vec2i],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_hingeadr: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_rod_chain_ok_in: wp.array2d[bool],
    flex_rodhinge_Wk_in: wp.array2d[wp.mat33],
    flex_rodhinge_Wd_in: wp.array2d[wp.mat33],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    s1_in: float,
    s2_in: float,
    use_timestep: bool,
    non_simple_only: bool,
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, hingeid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    mapping = flex_rodhinge_map[hingeid]
    f = mapping[0]
    adr = mapping[1]
    if non_simple_only and flex_simple[f]:
      return

    if use_timestep:
      timestep = opt_timestep[worldid % opt_timestep.shape[0]]
      if s1_in < 0.0:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep
      else:
        s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else s1_in * timestep * timestep
      s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else s2_in * timestep
      damping = wp.max(0.0, flex_damping[f])
    else:
      s1 = s1_in
      s2 = s2_in
      damping = flex_damping[f]
    sd = s2 * damping
    if s1 == 0.0 and sd == 0.0:
      return

    h_idx = hingeid - flex_rod_hingeadr[f]
    ok, verts, J0, J1, J2, J3, _, Wk, Wd = rod_stencil(
      flex_vertnum,
      flex_edgenum,
      flex_plasticadr,
      flex_plasticmode,
      flex_bending,
      flex_rod_has_twist,
      plastic_in,
      flexvert_xpos_in,
      worldid,
      f,
      h_idx,
      flex_vertadr[f],
      adr,
    )
    if not ok:
      return
    ok_chain = verts[3] < 0 and flex_rod_chain_ok_in[worldid, f]
    if ok_chain:
      Wk = _rod_pad44(flex_rodhinge_Wk_in[worldid, hingeid])
      Wd = _rod_pad44(flex_rodhinge_Wd_in[worldid, hingeid])
    W = s1 * Wk + sd * Wd
    nvert = 3 if verts[3] < 0 else 4

    # J' W J vec, without forming the hinge stiffness
    vel_v = mat43()
    u = wp.vec4(0.0)
    for i in range(nvert):
      vel_i = flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        vec_in,
        worldid,
        verts[i],
      )
      vel_v[i] = vel_i
      u += rod_stencil_jacobian(J0, J1, J2, J3, i) * vel_i
    w = W * u

    j_psi = mat43()
    dot_psi = float(0.0)
    if verts[3] < 0 and ok_chain:
      wt = (s1 + sd) * 2.0 * flex_bending[adr + 8]
      if wt > 0.0:
        x0 = flexvert_xpos_in[worldid, verts[0]]
        x1 = flexvert_xpos_in[worldid, verts[1]]
        x2 = flexvert_xpos_in[worldid, verts[2]]
        ok_kb, kb_t, _A0_t, _A1_t = _rod_hinge(x0, x1, x2)
        l0 = wp.length(x1 - x0)
        l1 = wp.length(x2 - x1)
        if ok_kb and l0 >= MJ_MINVAL and l1 >= MJ_MINVAL:
          inv0 = 0.5 / l0
          inv1 = 0.5 / l1
          j_psi[0] = -inv0 * kb_t
          j_psi[1] = (inv0 - inv1) * kb_t
          j_psi[2] = inv1 * kb_t
          dot_psi = wt * (wp.dot(j_psi[0], vel_v[0]) + wp.dot(j_psi[1], vel_v[1]) + wp.dot(j_psi[2], vel_v[2]))

    for i in range(nvert):
      flex_scatter_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        verts[i],
        wp.transpose(rod_stencil_jacobian(J0, J1, J2, J3, i)) * w + dot_psi * j_psi[i],
        1.0,
        res_out,
      )

  return kernel


def flex_rod_mul(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  s1_in: float = 1.0,
  s2_in: float = 0.0,
  use_timestep: bool = True,
  non_simple_only: bool = False,
  skip: Optional[wp.array] = None,
):
  """Adds J^T * (s1 * Wk + s2 * flex_damping * Wd) * J * vec to res for 1D rod bending hinges.

  With use_timestep, s1 is scaled by timestep^2 (by timestep when negative) and s2 by timestep.
  """
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _flex_rod_mul(check_skip, m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nflexrodhinge),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_edgenum,
      m.flex_plasticadr,
      m.flex_plasticmode,
      m.flex_vertbodyid,
      m.flex_bending,
      m.flex_damping,
      m.flex_simple,
      m.flex_rodhinge_map,
      m.flex_rod_has_twist,
      m.flex_rod_hingeadr,
      d.plastic,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      d.flex_rod_chain_ok,
      d.flex_rodhinge_Wk,
      d.flex_rodhinge_Wd,
      vec,
      skip_arr,
      s1_in,
      s2_in,
      use_timestep,
      non_simple_only,
    ],
    outputs=[res],
  )


@cache_kernel
def _flex_elasticity(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flexedge_length0: wp.array[float],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_elemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xipos_in: wp.array2d[wp.vec3],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flexedge_length_in: wp.array2d[float],
    flexedge_velocity_in: wp.array2d[float],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Out:
    flex_spring_body_force_out: wp.array2d[wp.spatial_vector],
    flex_damper_body_force_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, elemid = wp.tid()
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    f = flex_elemflexid[elemid]

    # interpolated flexes store stiffness per cell, not per element
    if flex_interp[f] != 0:
      return

    local_elemid = elemid - flex_elemadr[f]

    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    if flex_stiffness[stiffness_adr_base] == 0.0:
      return

    if timestep > 0.0 and not dsbl_damper:
      kD = flex_damping[f] / timestep
    else:
      kD = 0.0
    if dsbl_spring and kD == 0.0:
      return

    dim = flex_dim[f]
    nvert = dim + 1
    nedge = 3 if dim == 2 else 6

    stiffness_adr = stiffness_adr_base + local_elemid * (FLEX_STIFFNESS_3D if dim == 3 else 21)
    snh = dim == 3 and flex_stiffness[stiffness_adr + 21] != 0.0
    if snh and dsbl_spring:
      return

    edges = wp.where(
      dim == 1,
      wp.matrix(0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, shape=(6, 2), dtype=int),
      stretch_edge_endpoints(dim),
    )

    elem_data_adr = flex_elemdataadr[f] + local_elemid * (dim + 1)
    vbase = flex_vertadr[f]

    vert_body = wp.vec4i(-1, -1, -1, -1)
    vert_xpos = mat43()
    for v in range(nvert):
      vert = flex_elem[elem_data_adr + v]
      gvert = vbase + vert
      bodyid = flex_vertbodyid[gvert]
      if v == 0 and bodyid < 0:
        return
      vert_body[v] = bodyid
      vert_xpos[v] = flexvert_xpos_in[worldid, gvert]

    edgevec = mat63()
    for e in range(nedge):
      edgevec[e] = vert_xpos[edges[e, 0]] - vert_xpos[edges[e, 1]]

    elemedge_adr = flex_elemedgeadr[f] + local_elemid * nedge
    edge_adr = flex_edgeadr[f]
    padr = flex_plasticadr[f] + local_elemid * nedge if (flex_plasticmode[f] & 2) != 0 else -1

    elongation_spring = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if not dsbl_spring:
      elongation_spring = stretch_elongation(
        flex_elemedge,
        flexedge_length0,
        plastic_in,
        flexedge_length_in,
        worldid,
        elemedge_adr,
        edge_adr,
        padr,
        nedge,
      )

    metric, tension_spring = stretch_elasticity(flex_stiffness, stiffness_adr, elongation_spring, nedge)
    if snh:
      tension_spring = _snh_cubic(tension_spring, elongation_spring, flex_stiffness[stiffness_adr + 21])

    tension_damper = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if kD > 0.0 and not snh:
      elongation_damper = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
      for e in range(nedge):
        e_idx = edge_adr + flex_elemedge[elemedge_adr + e]
        deformed = flexedge_length_in[worldid, e_idx]
        vel = flexedge_velocity_in[worldid, e_idx]
        dL = vel * timestep
        elongation_damper[e] = dL * (2.0 * deformed - dL) * kD
      tension_damper = stretch_tension(metric, elongation_damper, nedge)

    force_spring = wp.matrix(0.0, shape=(6, 3))
    force_damper = wp.matrix(0.0, shape=(6, 3))
    for ed2 in range(nedge):
      s_val = tension_spring[ed2]
      d_val = tension_damper[ed2]
      for i in range(2):
        vi = edges[ed2, i]
        for x in range(3):
          g_val = edgevec[ed2, x] if i == 0 else -edgevec[ed2, x]
          if not dsbl_spring:
            force_spring[vi, x] -= s_val * g_val
          if kD > 0.0 and not snh:
            force_damper[vi, x] -= d_val * g_val

    if snh and not dsbl_spring:
      J, vol_grad = _snh_volume(edgevec, flex_stiffness[stiffness_adr + 23])
      pressure = 2.0 * flex_stiffness[stiffness_adr + 22] * (J - 1.0)
      for v in range(4):
        gv = vol_grad[v]
        for x in range(3):
          force_spring[v, x] -= pressure * gv[x]

    for v in range(4):
      if v < nvert:
        bodyid = vert_body[v]
        node_pos = vert_xpos[v]
        body_xipos = xipos_in[worldid, bodyid]
        offset = body_xipos - node_pos
        if not dsbl_spring:
          frc_s = force_spring[v]
          spatial_frc_s = wp.spatial_vector(frc_s, -wp.cross(offset, frc_s))
          wp.atomic_add(flex_spring_body_force_out, worldid, bodyid, spatial_frc_s)
        if kD > 0.0 and not snh:
          frc_d = force_damper[v]
          spatial_frc_d = wp.spatial_vector(frc_d, -wp.cross(offset, frc_d))
          wp.atomic_add(flex_damper_body_force_out, worldid, bodyid, spatial_frc_d)

  return kernel


@cache_kernel
def _flex_rod_bending(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 12 * nv + 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rodhinge_map: wp.array[wp.vec2i],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_root_clamped: wp.array[bool],
    flex_rod_tail_clamped: wp.array[bool],
    flex_rod_hingeadr: wp.array[int],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_vert: wp.array[wp.vec2i],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    cvel_in: wp.array2d[wp.spatial_vector],
    flex_rod_chain_ok_in: wp.array2d[bool],
    flex_rodhinge_g_in: wp.array2d[wp.vec3],
    flex_rodhinge_Wd_in: wp.array2d[wp.mat33],
    flex_rodedge_grad_in: wp.array2d[float],
    flex_rodedge_frc_in: wp.array2d[wp.vec3],
    flex_rod_end_torque_in: wp.array2d[wp.spatial_vector],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Data out:
    qfrc_spring_out: wp.array2d[float],
    qfrc_damper_out: wp.array2d[float],
  ):
    """Passive forces of 1D rod bending, see rod_stencil; damping excludes rigid rotations."""
    worldid, hingeid = wp.tid()
    mapping = flex_rodhinge_map[hingeid]
    f = mapping[0]
    adr = mapping[1]

    damping = flex_damping[f]
    has_spring = not dsbl_spring
    has_damper = not dsbl_damper and damping != 0.0
    if not has_spring and not has_damper:
      return

    va = flex_vertadr[f]
    h_idx = hingeid - flex_rod_hingeadr[f]
    ok, verts, J0, J1, J2, J3, g, _, Wd = rod_stencil(
      flex_vertnum,
      flex_edgenum,
      flex_plasticadr,
      flex_plasticmode,
      flex_bending,
      flex_rod_has_twist,
      plastic_in,
      flexvert_xpos_in,
      worldid,
      f,
      h_idx,
      va,
      adr,
    )
    if not ok:
      return
    ok_chain = verts[3] < 0 and flex_rod_chain_ok_in[worldid, f]
    f_pt0 = wp.vec3(0.0)
    f_pt1 = wp.vec3(0.0)
    f_pt2 = wp.vec3(0.0)
    tau_b0 = wp.vec3(0.0)
    tau_bT = wp.vec3(0.0)
    twist_dof0 = int(-1)
    twist_frc0 = float(0.0)
    twist_dof1 = int(-1)
    twist_frc1 = float(0.0)
    eadr = flex_rod_edgeadr[f]
    nhinge = flex_rod_edgenum[f] - 1
    if ok_chain:
      g_c = flex_rodhinge_g_in[worldid, hingeid]
      g = wp.vec4(g_c[0], g_c[1], g_c[2], 0.0)
      Wd = _rod_pad44(flex_rodhinge_Wd_in[worldid, hingeid])
      if has_spring:
        ge_h = flex_rodedge_frc_in[worldid, eadr + h_idx]
        f_pt0 += ge_h
        f_pt1 -= ge_h
        jnt_h = flex_rodedge_jnt[eadr + h_idx]
        if jnt_h >= 0:
          twist_dof0 = jnt_dofadr[jnt_h]
          twist_frc0 = -flex_rodedge_grad_in[worldid, eadr + h_idx]
        if h_idx == 0:
          tau_b0 = wp.spatial_top(flex_rod_end_torque_in[worldid, f])
        if h_idx == nhinge - 1:
          ge_last = flex_rodedge_frc_in[worldid, eadr + nhinge]
          f_pt1 += ge_last
          f_pt2 -= ge_last
          jnt_last = flex_rodedge_jnt[eadr + nhinge]
          if jnt_last >= 0:
            twist_dof1 = jnt_dofadr[jnt_last]
            twist_frc1 = -flex_rodedge_grad_in[worldid, eadr + nhinge]
          tau_bT = wp.spatial_bottom(flex_rod_end_torque_in[worldid, f])
    nvert = 3 if verts[3] < 0 else 4

    # damper weight Wd * J * qvel and frame-indifferent torsional Rayleigh damping
    wd = wp.vec4(0.0)
    f_dmp = mat43()
    tau_b0_d = wp.vec3(0.0)
    tau_bT_d = wp.vec3(0.0)
    b0_chain = int(-1)
    bT_chain = int(-1)
    dmp_dof0 = int(-1)
    dmp_frc0 = float(0.0)
    dmp_dof1 = int(-1)
    dmp_frc1 = float(0.0)
    if has_damper:
      vvel = mat43()
      udot = wp.vec4(0.0)
      for i in range(nvert):
        vel_i = flex_gather_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          qvel_in,
          worldid,
          verts[i],
        )
        vvel[i] = vel_i
        udot += rod_stencil_jacobian(J0, J1, J2, J3, i) * vel_i
      wd = Wd * udot

      if verts[3] < 0 and ok_chain:
        kt = flex_bending[adr + 8]
        jnt0 = flex_rodedge_jnt[eadr + h_idx]
        jnt1 = flex_rodedge_jnt[eadr + h_idx + 1]
        if kt > 0.0 and (jnt0 >= 0 or jnt1 >= 0):
          b0_chain = flex_vertbodyid[va + flex_rodedge_vert[eadr + 0][0]]
          bT_chain = flex_vertbodyid[va + flex_rodedge_vert[eadr + nhinge][1]]
          root_clamped = flex_rod_root_clamped[f]
          tail_clamped = flex_rod_tail_clamped[f]
          x0 = flexvert_xpos_in[worldid, verts[0]]
          x1 = flexvert_xpos_in[worldid, verts[1]]
          x2 = flexvert_xpos_in[worldid, verts[2]]
          e0 = x1 - x0
          e1 = x2 - x1
          l0 = wp.length(e0)
          l1 = wp.length(e1)
          ok_kb, kb_d, _A0_d, _A1_d = _rod_hinge(x0, x1, x2)
          if ok_kb and l0 >= MJ_MINVAL and l1 >= MJ_MINVAL:
            w0 = float(0.0)
            if jnt0 >= 0:
              w0 = qvel_in[worldid, jnt_dofadr[jnt0]]
            elif h_idx == 0 and root_clamped and b0_chain > 0:
              w0 = wp.dot(wp.spatial_top(cvel_in[worldid, b0_chain]), e0) / l0
            tail = (h_idx == nhinge - 1) and tail_clamped and (bT_chain > 0)
            w1 = float(0.0)
            if jnt1 >= 0:
              w1 = qvel_in[worldid, jnt_dofadr[jnt1]]
            elif tail:
              w1 = wp.dot(wp.spatial_top(cvel_in[worldid, bT_chain]), e1) / l1
            dv0 = vvel[1] - vvel[0]
            dv1 = vvel[2] - vvel[1]
            gamma_dot = (w1 - w0) + wp.dot(kb_d, dv0) / (2.0 * l0) + wp.dot(kb_d, dv1) / (2.0 * l1)
            tau_unscaled = 2.0 * kt * gamma_dot
            tau_d = damping * tau_unscaled
            if jnt1 >= 0:
              dmp_dof1 = jnt_dofadr[jnt1]
              dmp_frc1 = -tau_d
            elif tail:
              tau_bT_d = (-tau_d / l1) * e1
            if jnt0 >= 0:
              dmp_dof0 = jnt_dofadr[jnt0]
              dmp_frc0 = tau_d
            elif h_idx == 0 and root_clamped and b0_chain > 0:
              tau_b0_d = (tau_d / l0) * e0
            f_dmp[0] = (tau_unscaled / (2.0 * l0)) * kb_d
            f_dmp[1] = (-tau_unscaled / (2.0 * l0) + tau_unscaled / (2.0 * l1)) * kb_d
            f_dmp[2] = (-tau_unscaled / (2.0 * l1)) * kb_d

    # vertex forces -J' g and -J' wd
    for i in range(nvert):
      JT = wp.transpose(rod_stencil_jacobian(J0, J1, J2, J3, i))
      if has_spring:
        f_pt = wp.vec3(0.0)
        if i == 0:
          f_pt = f_pt0
        elif i == 1:
          f_pt = f_pt1
        elif i == 2:
          f_pt = f_pt2
        flex_scatter_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          verts[i],
          -(JT * g) + f_pt,
          1.0,
          qfrc_spring_out,
        )
      if has_damper:
        flex_scatter_vert(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          verts[i],
          -(JT * wd) + f_dmp[i],
          damping,
          qfrc_damper_out,
        )
    if has_spring and twist_dof0 >= 0:
      wp.atomic_add(qfrc_spring_out, worldid, twist_dof0, twist_frc0)
    if has_spring and twist_dof1 >= 0:
      wp.atomic_add(qfrc_spring_out, worldid, twist_dof1, twist_frc1)
    if has_spring and wp.dot(tau_b0, tau_b0) > 0.0:
      bw = body_weldid[flex_vertbodyid[verts[0]]]
      dof_i = body_dofadr[bw] + body_dofnum[bw] - 1
      while dof_i >= 0:
        wp.atomic_add(
          qfrc_spring_out,
          worldid,
          dof_i,
          wp.dot(wp.spatial_top(cdof_in[worldid, dof_i]), tau_b0),
        )
        dof_i = dof_parentid[dof_i]
    if has_spring and wp.dot(tau_bT, tau_bT) > 0.0:
      bw_T = body_weldid[flex_vertbodyid[verts[2]]]
      dof_T = body_dofadr[bw_T] + body_dofnum[bw_T] - 1
      while dof_T >= 0:
        wp.atomic_add(
          qfrc_spring_out,
          worldid,
          dof_T,
          wp.dot(wp.spatial_top(cdof_in[worldid, dof_T]), tau_bT),
        )
        dof_T = dof_parentid[dof_T]
    if has_damper and dmp_dof0 >= 0:
      wp.atomic_add(qfrc_damper_out, worldid, dmp_dof0, dmp_frc0)
    if has_damper and dmp_dof1 >= 0:
      wp.atomic_add(qfrc_damper_out, worldid, dmp_dof1, dmp_frc1)
    if has_damper and b0_chain > 0 and wp.dot(tau_b0_d, tau_b0_d) > 0.0:
      bw_d = body_weldid[b0_chain]
      dof_d = body_dofadr[bw_d] + body_dofnum[bw_d] - 1
      while dof_d >= 0:
        wp.atomic_add(
          qfrc_damper_out,
          worldid,
          dof_d,
          wp.dot(wp.spatial_top(cdof_in[worldid, dof_d]), tau_b0_d),
        )
        dof_d = dof_parentid[dof_d]
    if has_damper and bT_chain > 0 and wp.dot(tau_bT_d, tau_bT_d) > 0.0:
      bw_Td = body_weldid[bT_chain]
      dof_Td = body_dofadr[bw_Td] + body_dofnum[bw_Td] - 1
      while dof_Td >= 0:
        wp.atomic_add(
          qfrc_damper_out,
          worldid,
          dof_Td,
          wp.dot(wp.spatial_top(cdof_in[worldid, dof_Td]), tau_bT_d),
        )
        dof_Td = dof_parentid[dof_Td]

  return kernel


@cache_kernel
def _flex_bending(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_edgeflap: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_elemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xipos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    cvel_in: wp.array2d[wp.spatial_vector],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Out:
    flex_spring_body_force_out: wp.array2d[wp.spatial_vector],
    flex_damper_body_force_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, elemid = wp.tid()

    f = flex_elemflexid[elemid]
    if f < 0 or flex_rigid[f] or flex_dim[f] != 2 or flex_interp[f] != 0:
      return

    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    has_spring = not dsbl_spring
    damping = flex_damping[f]
    has_damper = not dsbl_damper and damping != 0.0
    if not has_spring and not has_damper:
      return

    local_t = elemid - flex_elemadr[f]
    m_off = bendingadr + flex_edgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    ed_base = flex_elemdataadr[f] + 3 * local_t
    ee_base = flex_elemedgeadr[f] + 3 * local_t
    elem = wp.vec3i(flex_elem[ed_base + 0], flex_elem[ed_base + 1], flex_elem[ed_base + 2])
    eedge = wp.vec3i(
      flex_elemedge[ee_base + 0],
      flex_elemedge[ee_base + 1],
      flex_elemedge[ee_base + 2],
    )
    edgeadr = flex_edgeadr[f]
    np_, patch = shell_bend_patch(elem, eedge, edgeadr, flex_edgeflap)

    vertadr = flex_vertadr[f]
    vpos = mat63()
    vel = mat63()
    bodyids = vec6i(-1, -1, -1, -1, -1, -1)
    has_dof = vec6i(0, 0, 0, 0, 0, 0)
    for p in range(6):
      if p < np_:
        gv = vertadr + patch[p]
        pos_p = flexvert_xpos_in[worldid, gv]
        vpos[p] = pos_p
        bodyid_p = flex_vertbodyid[gv]
        bodyids[p] = bodyid_p
        if bodyid_p >= 0 and body_dofnum[body_weldid[bodyid_p]] > 0:
          has_dof[p] = 1
          if has_damper:
            cvel_p = cvel_in[worldid, bodyid_p]
            omega_p = wp.spatial_top(cvel_p)
            vcom_p = wp.spatial_bottom(cvel_p)
            com_p = subtree_com_in[worldid, body_rootid[bodyid_p]]
            vel[p] = vcom_p + wp.cross(omega_p, pos_p - com_p)

    e0 = eedge[0]
    e1 = eedge[1]
    e2 = eedge[2]
    ei0 = edgeadr + e0
    ei1 = edgeadr + e1
    ei2 = edgeadr + e2
    ok0, th0, G0 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei0], flex_edgeflap[ei0], elem[0])
    ok1, th1, G1 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei1], flex_edgeflap[ei1], elem[1])
    ok2, th2, G2 = shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei2], flex_edgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    ts0 = float(0.0)
    ts1 = float(0.0)
    ts2 = float(0.0)
    if has_spring:
      padr_base = flex_plasticadr[f]
      has_plastic = padr_base >= 0 and (flex_plasticmode[f] & 1) != 0
      p_off = padr_base + (3 * flex_elemnum[f] if (flex_plasticmode[f] & 2) != 0 else 0)
      q0 = (
        wrap_angle(th0 - (flex_bending[bendingadr + e0] + (plastic_in[worldid, p_off + e0] if has_plastic else 0.0)))
        if ok0
        else 0.0
      )
      q1 = (
        wrap_angle(th1 - (flex_bending[bendingadr + e1] + (plastic_in[worldid, p_off + e1] if has_plastic else 0.0)))
        if ok1
        else 0.0
      )
      q2 = (
        wrap_angle(th2 - (flex_bending[bendingadr + e2] + (plastic_in[worldid, p_off + e2] if has_plastic else 0.0)))
        if ok2
        else 0.0
      )
      ts0 = (M0 * q0 + M1 * q1 + M2 * q2) if ok0 else 0.0
      ts1 = (M1 * q0 + M3 * q1 + M4 * q2) if ok1 else 0.0
      ts2 = (M2 * q0 + M4 * q1 + M5 * q2) if ok2 else 0.0

    td0 = float(0.0)
    td1 = float(0.0)
    td2 = float(0.0)
    if has_damper:
      r0 = float(0.0)
      r1 = float(0.0)
      r2 = float(0.0)
      for p in range(6):
        if p < np_ and has_dof[p] != 0:
          vp = vel[p]
          if ok0:
            r0 += wp.dot(G0[p], vp)
          if ok1:
            r1 += wp.dot(G1[p], vp)
          if ok2:
            r2 += wp.dot(G2[p], vp)
      td0 = (M0 * r0 + M1 * r1 + M2 * r2) if ok0 else 0.0
      td1 = (M1 * r0 + M3 * r1 + M4 * r2) if ok1 else 0.0
      td2 = (M2 * r0 + M4 * r1 + M5 * r2) if ok2 else 0.0

    emit_s = has_spring and (ts0 != 0.0 or ts1 != 0.0 or ts2 != 0.0)
    emit_d = has_damper and (td0 != 0.0 or td1 != 0.0 or td2 != 0.0)
    if not emit_s and not emit_d:
      return

    for p in range(6):
      if p < np_ and has_dof[p] != 0:
        bodyid = bodyids[p]
        offset = xipos_in[worldid, bodyid] - vpos[p]
        if emit_s:
          frc_s = -(ts0 * G0[p] + ts1 * G1[p] + ts2 * G2[p])
          spatial_frc_s = wp.spatial_vector(frc_s, -wp.cross(offset, frc_s))
          wp.atomic_add(flex_spring_body_force_out, worldid, bodyid, spatial_frc_s)
        if emit_d:
          frc_d = -damping * (td0 * G0[p] + td1 * G1[p] + td2 * G2[p])
          spatial_frc_d = wp.spatial_vector(frc_d, -wp.cross(offset, frc_d))
          wp.atomic_add(flex_damper_body_force_out, worldid, bodyid, spatial_frc_d)

  return kernel


@cache_kernel
def _flex_cage_stretch(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_edgeequality: wp.array[int],
    flex_rigid: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedgelen0: wp.array[float],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xipos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cvel_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Out:
    flex_spring_body_force_out: wp.array2d[wp.spatial_vector],
    flex_damper_body_force_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, cageelemid = wp.tid()
    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_interp[f] >= 0 or flex_rigid[f] or flex_edgeequality[f] == 3:
      return
    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    local_t = cageelemid - flex_cageelemadr[f]
    stiffness_adr = stiffness_adr_base + 21 * local_t
    if flex_stiffness[stiffness_adr] == 0.0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    kD = flex_damping[f] / timestep if (timestep > 0.0 and not dsbl_damper) else 0.0
    if dsbl_spring and kD == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    te = flex_cageelemedge[cageelemid]
    nbase = flex_nodeadr[f]
    cgadr = flex_cageedgeadr[f]
    padr = flex_plasticadr[f] + 3 * local_t if (flex_plasticadr[f] >= 0 and (flex_plasticmode[f] & 2) != 0) else -1

    vert_body = wp.vec4i(-1, -1, -1, -1)
    vert_xpos = mat43()
    vert_vel = mat43()
    for v in range(3):
      gn = nbase + elem[v]
      bodyid = flex_nodebodyid[gn]
      if v == 0 and bodyid < 0:
        return
      vert_body[v] = bodyid
      pos_v = flexnode_xpos_in[worldid, gn]
      vert_xpos[v] = pos_v
      if kD > 0.0:
        cvel_v = cvel_in[worldid, bodyid]
        omega_v = wp.spatial_top(cvel_v)
        vcom_v = wp.spatial_bottom(cvel_v)
        com_v = subtree_com_in[worldid, body_rootid[bodyid]]
        vert_vel[v] = vcom_v + wp.cross(omega_v, pos_v - com_v)

    edges = stretch_edge_endpoints(2)
    edgevec = mat63()
    deformed = wp.vec3(0.0, 0.0, 0.0)
    elongation_spring = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for e in range(3):
      ev = vert_xpos[edges[e, 0]] - vert_xpos[edges[e, 1]]
      edgevec[e] = ev
      dlen = wp.length(ev)
      deformed[e] = dlen
      if not dsbl_spring:
        ref = flex_cageedgelen0[cgadr + te[e]]
        val = dlen * dlen - ref * ref
        if padr >= 0:
          val -= plastic_in[worldid, padr + e]
        elongation_spring[e] = val

    metric, tension_spring = stretch_elasticity(flex_stiffness, stiffness_adr, elongation_spring, 3)

    tension_damper = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if kD > 0.0:
      elongation_damper = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
      for e in range(3):
        dlen = deformed[e]
        dv = vert_vel[edges[e, 0]] - vert_vel[edges[e, 1]]
        vel_e = wp.dot(edgevec[e], dv) / dlen if dlen > MJ_MINVAL else 0.0
        dL = vel_e * timestep
        elongation_damper[e] = dL * (2.0 * dlen - dL) * kD
      tension_damper = stretch_tension(metric, elongation_damper, 3)

    force_spring = mat43()
    force_damper = mat43()
    for ed2 in range(3):
      s_val = tension_spring[ed2]
      d_val = tension_damper[ed2]
      for i in range(2):
        vi = edges[ed2, i]
        g_vec = edgevec[ed2] if i == 0 else -edgevec[ed2]
        if not dsbl_spring:
          force_spring[vi] = force_spring[vi] - s_val * g_vec
        if kD > 0.0:
          force_damper[vi] = force_damper[vi] - d_val * g_vec

    for v in range(3):
      bodyid = vert_body[v]
      if bodyid >= 0:
        offset = xipos_in[worldid, bodyid] - vert_xpos[v]
        if not dsbl_spring:
          frc_s = force_spring[v]
          spatial_frc_s = wp.spatial_vector(frc_s, -wp.cross(offset, frc_s))
          wp.atomic_add(flex_spring_body_force_out, worldid, bodyid, spatial_frc_s)
        if kD > 0.0:
          frc_d = force_damper[v]
          spatial_frc_d = wp.spatial_vector(frc_d, -wp.cross(offset, frc_d))
          wp.atomic_add(flex_damper_body_force_out, worldid, bodyid, spatial_frc_d)

  return kernel


@cache_kernel
def _flex_cage_bending(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageelemnum: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageedgenum: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedge: wp.array[wp.vec2i],
    flex_cageedgeflap: wp.array[wp.vec2i],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xipos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cvel_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Out:
    flex_spring_body_force_out: wp.array2d[wp.spatial_vector],
    flex_damper_body_force_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, cageelemid = wp.tid()
    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_rigid[f] or flex_interp[f] >= 0:
      return

    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    has_spring = not dsbl_spring
    damping = flex_damping[f]
    has_damper = not dsbl_damper and damping != 0.0
    if not has_spring and not has_damper:
      return

    local_t = cageelemid - flex_cageelemadr[f]
    m_off = bendingadr + flex_cageedgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    eedge = flex_cageelemedge[cageelemid]
    edgeadr = flex_cageedgeadr[f]
    np_, patch = shell_bend_patch(elem, eedge, edgeadr, flex_cageedgeflap)

    nbase = flex_nodeadr[f]
    vpos = mat63()
    vel = mat63()
    bodyids = vec6i(-1, -1, -1, -1, -1, -1)
    has_dof = vec6i(0, 0, 0, 0, 0, 0)
    for p in range(6):
      if p < np_:
        gn = nbase + patch[p]
        pos_p = flexnode_xpos_in[worldid, gn]
        vpos[p] = pos_p
        bodyid_p = flex_nodebodyid[gn]
        bodyids[p] = bodyid_p
        if bodyid_p >= 0 and body_dofnum[body_weldid[bodyid_p]] > 0:
          has_dof[p] = 1
          if has_damper:
            cvel_p = cvel_in[worldid, bodyid_p]
            omega_p = wp.spatial_top(cvel_p)
            vcom_p = wp.spatial_bottom(cvel_p)
            com_p = subtree_com_in[worldid, body_rootid[bodyid_p]]
            vel[p] = vcom_p + wp.cross(omega_p, pos_p - com_p)

    e0 = eedge[0]
    e1 = eedge[1]
    e2 = eedge[2]
    ei0 = edgeadr + e0
    ei1 = edgeadr + e1
    ei2 = edgeadr + e2
    ok0, th0, G0 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei0], flex_cageedgeflap[ei0], elem[0])
    ok1, th1, G1 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei1], flex_cageedgeflap[ei1], elem[1])
    ok2, th2, G2 = shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei2], flex_cageedgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    ts0 = float(0.0)
    ts1 = float(0.0)
    ts2 = float(0.0)
    if has_spring:
      padr_base = flex_plasticadr[f]
      has_plastic = padr_base >= 0 and (flex_plasticmode[f] & 1) != 0
      p_off = padr_base + (3 * flex_cageelemnum[f] if (flex_plasticmode[f] & 2) != 0 else 0)
      q0 = (
        wrap_angle(th0 - (flex_bending[bendingadr + e0] + (plastic_in[worldid, p_off + e0] if has_plastic else 0.0)))
        if ok0
        else 0.0
      )
      q1 = (
        wrap_angle(th1 - (flex_bending[bendingadr + e1] + (plastic_in[worldid, p_off + e1] if has_plastic else 0.0)))
        if ok1
        else 0.0
      )
      q2 = (
        wrap_angle(th2 - (flex_bending[bendingadr + e2] + (plastic_in[worldid, p_off + e2] if has_plastic else 0.0)))
        if ok2
        else 0.0
      )
      ts0 = (M0 * q0 + M1 * q1 + M2 * q2) if ok0 else 0.0
      ts1 = (M1 * q0 + M3 * q1 + M4 * q2) if ok1 else 0.0
      ts2 = (M2 * q0 + M4 * q1 + M5 * q2) if ok2 else 0.0

    td0 = float(0.0)
    td1 = float(0.0)
    td2 = float(0.0)
    if has_damper:
      r0 = float(0.0)
      r1 = float(0.0)
      r2 = float(0.0)
      for p in range(6):
        if p < np_ and has_dof[p] != 0:
          vp = vel[p]
          if ok0:
            r0 += wp.dot(G0[p], vp)
          if ok1:
            r1 += wp.dot(G1[p], vp)
          if ok2:
            r2 += wp.dot(G2[p], vp)
      td0 = (M0 * r0 + M1 * r1 + M2 * r2) if ok0 else 0.0
      td1 = (M1 * r0 + M3 * r1 + M4 * r2) if ok1 else 0.0
      td2 = (M2 * r0 + M4 * r1 + M5 * r2) if ok2 else 0.0

    emit_s = has_spring and (ts0 != 0.0 or ts1 != 0.0 or ts2 != 0.0)
    emit_d = has_damper and (td0 != 0.0 or td1 != 0.0 or td2 != 0.0)
    if not emit_s and not emit_d:
      return

    for p in range(6):
      if p < np_ and has_dof[p] != 0:
        bodyid = bodyids[p]
        offset = xipos_in[worldid, bodyid] - vpos[p]
        if emit_s:
          frc_s = -(ts0 * G0[p] + ts1 * G1[p] + ts2 * G2[p])
          spatial_frc_s = wp.spatial_vector(frc_s, -wp.cross(offset, frc_s))
          wp.atomic_add(flex_spring_body_force_out, worldid, bodyid, spatial_frc_s)
        if emit_d:
          frc_d = -damping * (td0 * G0[p] + td1 * G1[p] + td2 * G2[p])
          spatial_frc_d = wp.spatial_vector(frc_d, -wp.cross(offset, frc_d))
          wp.atomic_add(flex_damper_body_force_out, worldid, bodyid, spatial_frc_d)

  return kernel


@cache_kernel
def _flex_passive_interp(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = FLEX_INTERP_MAX_NODES

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    nflex: int,
    body_rootid: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_node: wp.array[wp.vec3],
    flex_node0: wp.array[wp.vec3],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_edgeequality: wp.array[int],
    flex_centered: wp.array[bool],
    flex_cell_map: wp.array[wp.vec4i],
    # Data in:
    plastic_in: wp.array2d[float],
    xipos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cvel_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Out:
    flex_spring_body_force_out: wp.array2d[wp.spatial_vector],
    flex_damper_body_force_out: wp.array2d[wp.spatial_vector],
    displ_scratch_out: wp.array3d[wp.vec3],
    vel_corot_scratch_out: wp.array3d[wp.vec3],
  ):
    """Corotational passive forces for volumetric interpolated flex (trilinear/quadratic)."""
    worldid, cellid = wp.tid()

    mapping = flex_cell_map[cellid]
    f = mapping[0]
    ci = mapping[1]
    cj = mapping[2]
    ck = mapping[3]

    order = flex_interp[f]
    if order <= 0:
      return

    npc = (order + 1) * (order + 1) * (order + 1)
    ndof_cell = 3 * npc

    cellnum = flex_cellnum[f]
    cy = cellnum[1]
    cz = cellnum[2]
    nstart = flex_nodeadr[f]
    ny_g = cy * order + 1
    nz_g = cz * order + 1

    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return

    cell_idx = ci * cy * cz + cj * cz + ck
    k_base = stiffness_adr_base + cell_idx * ndof_cell * ndof_cell
    if flex_stiffness[k_base] == 0.0:
      return

    cell_quat = support.compute_interp_cell_quat(
      flex_node0, flexnode_xpos_in, order, ci, cj, ck, cy, cz, ny_g, nz_g, nstart, worldid
    )
    cell_quat_inv = wp.quat(-cell_quat[0], -cell_quat[1], -cell_quat[2], cell_quat[3])

    op1 = order + 1
    node_0 = nstart + (ci * order) * ny_g * nz_g + (cj * order) * nz_g + (ck * order)
    refpos_0 = flex_node0[node_0]
    padr_base = flex_plasticadr[f]
    sp0 = float(0.0)
    sp1 = float(0.0)
    sp2 = float(0.0)
    sp3 = float(0.0)
    sp4 = float(0.0)
    sp5 = float(0.0)
    if not dsbl_spring and padr_base >= 0:
      padr = padr_base + 6 * cell_idx
      sp0 = plastic_in[worldid, padr + 0]
      sp1 = plastic_in[worldid, padr + 1]
      sp2 = plastic_in[worldid, padr + 2]
      sp3 = plastic_in[worldid, padr + 3]
      sp4 = plastic_in[worldid, padr + 4]
      sp5 = plastic_in[worldid, padr + 5]
    for idx_j in range(npc):
      li_j = idx_j // (op1 * op1)
      lj_j = (idx_j // op1) % op1
      lk_j = idx_j % op1
      gidx_j = (ci * order + li_j) * ny_g * nz_g + (cj * order + lj_j) * nz_g + (ck * order + lk_j)
      node_j = nstart + gidx_j

      xpos_j = flexnode_xpos_in[worldid, node_j]

      if not dsbl_spring:
        refpos_j = flex_node0[node_j]
        xrot_j = wp.quat_rotate(cell_quat_inv, xpos_j)
        displ_j = xrot_j - refpos_j
        if padr_base >= 0:
          dx0 = refpos_j - refpos_0
          displ_j[0] -= sp0 * dx0[0] + 0.5 * sp3 * dx0[1] + 0.5 * sp4 * dx0[2]
          displ_j[1] -= 0.5 * sp3 * dx0[0] + sp1 * dx0[1] + 0.5 * sp5 * dx0[2]
          displ_j[2] -= 0.5 * sp4 * dx0[0] + 0.5 * sp5 * dx0[1] + sp2 * dx0[2]
        displ_scratch_out[worldid, cellid, idx_j] = displ_j

      if not dsbl_damper:
        bodyid_j = flex_nodebodyid[node_j]
        cvel_j = cvel_in[worldid, bodyid_j]
        omega_j = wp.spatial_top(cvel_j)
        vcom_j = wp.spatial_bottom(cvel_j)
        com_j = subtree_com_in[worldid, body_rootid[bodyid_j]]
        r_j = xpos_j - com_j
        vel_world_j = vcom_j + wp.cross(omega_j, r_j)
        vel_corot_scratch_out[worldid, cellid, idx_j] = wp.quat_rotate(cell_quat_inv, vel_world_j)

    for idx_i in range(npc):
      li_i = idx_i // (op1 * op1)
      lj_i = (idx_i // op1) % op1
      lk_i = idx_i % op1
      gidx_i = (ci * order + li_i) * ny_g * nz_g + (cj * order + lj_i) * nz_g + (ck * order + lk_i)
      node_i = nstart + gidx_i
      bodyid_i = flex_nodebodyid[node_i]

      frc_spring = wp.vec3(0.0)
      frc_damper = wp.vec3(0.0)

      for comp_i in range(3):
        row = idx_i * 3 + comp_i
        val_spring = float(0.0)
        val_damper = float(0.0)

        for idx_j in range(npc):
          for comp_j in range(3):
            col = idx_j * 3 + comp_j
            K_ij = flex_stiffness[k_base + row * ndof_cell + col]

            if not dsbl_spring:
              val_spring += K_ij * displ_scratch_out[worldid, cellid, idx_j][comp_j]

            if not dsbl_damper:
              val_damper += K_ij * vel_corot_scratch_out[worldid, cellid, idx_j][comp_j]

        frc_spring[comp_i] = val_spring
        frc_damper[comp_i] = val_damper

      frc_spring_world = wp.quat_rotate(cell_quat, frc_spring)
      frc_damper_world = wp.quat_rotate(cell_quat, frc_damper)
      frc_damper_world = frc_damper_world * flex_damping[f]

      node_pos = flexnode_xpos_in[worldid, node_i]
      body_xipos = xipos_in[worldid, bodyid_i]

      offset = body_xipos - node_pos
      if not dsbl_spring:
        spatial_frc_s = wp.spatial_vector(frc_spring_world, -wp.cross(offset, frc_spring_world))
        wp.atomic_add(flex_spring_body_force_out, worldid, bodyid_i, spatial_frc_s)

      if not dsbl_damper:
        spatial_frc_d = wp.spatial_vector(frc_damper_world, -wp.cross(offset, frc_damper_world))
        wp.atomic_add(flex_damper_body_force_out, worldid, bodyid_i, spatial_frc_d)

  return kernel


@wp.func
def _flex_body_mass(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # In:
  worldid: int,
  raw_b: int,
) -> float:
  if raw_b < 0:
    return float(0.0)
  b = body_weldid[raw_b]
  if body_dofnum[b] != 3:
    return float(0.0)
  da = body_dofadr[b]
  diag_idx = M_rowadr[da] + M_rownnz[da] - 1
  return M_in[worldid, diag_idx]


@wp.kernel
def _flex_contact_scale(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # Out:
  flex_contact_scale_out: wp.array2d[float],
):
  """Computes per-flex passive contact stiffness scale (see mjd_flexContactScale)."""
  worldid, f = wp.tid()
  if flex_interp[f] != 0:
    nstart = flex_nodeadr[f]
    nnum = flex_nodenum[f]
    ndyn = int(0)
    for j in range(nnum):
      b = flex_nodebodyid[nstart + j]
      if b >= 0 and body_dofnum[body_weldid[b]] == 3:
        ndyn += 1
    flex_contact_scale_out[worldid, f] = float(ndyn)
    return
  vstart = flex_vertadr[f]
  vnum = flex_vertnum[f]
  mass = float(0.0)
  for j in range(vnum):
    mass += _flex_body_mass(
      body_weldid,
      body_dofnum,
      body_dofadr,
      M_rownnz,
      M_rowadr,
      M_in,
      worldid,
      flex_vertbodyid[vstart + j],
    )
  flex_contact_scale_out[worldid, f] = mass


@wp.func
def _hash_mix(h: wp.uint64, v: int) -> wp.uint64:
  # Bijective SplitMix64-style step: unlike boost::hash_combine, distinct inputs with an
  # identical suffix cannot collapse to the same 64-bit state.
  x = h ^ (wp.uint64(v + 1) * wp.uint64(0x9E3779B97F4A7C15))
  x = (x ^ (x >> wp.uint64(30))) * wp.uint64(0xBF58476D1CE4E5B9)
  return x ^ (x >> wp.uint64(27))


@wp.kernel
def _compute_con_pair_key(
  # Data in:
  contact_geom_in: wp.array[wp.vec2i],
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  contact_type_in: wp.array[int],
  nacon_in: wp.array[int],
  # Out:
  key_out: wp.array[wp.int64],
  val_out: wp.array[int],
):
  cid = wp.tid()
  nacon = wp.min(nacon_in[0], contact_type_in.shape[0])
  if cid >= nacon or not bool(contact_type_in[cid] & int(ContactType.PASSIVE)):
    key_out[cid] = wp.int64(9223372036854775807)
    val_out[cid] = -1
    return
  g = contact_geom_in[cid]
  f = contact_flex_in[cid]
  e = contact_elem_in[cid]
  v = contact_vert_in[cid]
  h = _hash_mix(wp.uint64(0), contact_worldid_in[cid])
  h = _hash_mix(h, g[0])
  h = _hash_mix(h, g[1])
  h = _hash_mix(h, f[0])
  h = _hash_mix(h, f[1])
  h = _hash_mix(h, e[0])
  h = _hash_mix(h, e[1])
  h = _hash_mix(h, v[0])
  h = _hash_mix(h, v[1])
  key_out[cid] = wp.int64(h & wp.uint64(0x7FFFFFFFFFFFFFFE))
  val_out[cid] = cid


@wp.kernel
def _compute_con_pair_mult(
  # Data in:
  contact_geom_in: wp.array[wp.vec2i],
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  naconmax_in: int,
  # In:
  sort_key_in: wp.array[wp.int64],
  sort_val_in: wp.array[int],
  # Out:
  con_mult_out: wp.array[int],
):
  """Counts per-pair passive contact multiplicity across the globally sorted buffer.

  Unlike C MuJoCo where narrowphase emits a pair's contacts contiguously, GPU narrowphase
  writes contacts out of order across threads, so global radix-sort grouping is needed to
  match C's contactPairMultiplicity.
  """
  si = wp.tid()
  cid = sort_val_in[si]
  if cid < 0:
    return
  my_key = sort_key_in[si]
  w = contact_worldid_in[cid]
  g = contact_geom_in[cid]
  f = contact_flex_in[cid]
  e = contact_elem_in[cid]
  v = contact_vert_in[cid]
  count = int(1)
  j = si - 1
  while j >= 0 and sort_key_in[j] == my_key:
    cj = sort_val_in[j]
    if (
      cj >= 0
      and contact_worldid_in[cj] == w
      and contact_geom_in[cj] == g
      and contact_flex_in[cj] == f
      and contact_elem_in[cj] == e
      and contact_vert_in[cj] == v
    ):
      count += 1
    j -= 1
  j = si + 1
  while j < naconmax_in and sort_key_in[j] == my_key:
    cj = sort_val_in[j]
    if (
      cj >= 0
      and contact_worldid_in[cj] == w
      and contact_geom_in[cj] == g
      and contact_flex_in[cj] == f
      and contact_elem_in[cj] == e
      and contact_vert_in[cj] == v
    ):
      count += 1
    j += 1
  con_mult_out[cid] = count


@wp.func
def _flex_contact_weight(
  # Model:
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_elemadr: wp.array[int],
  flexvert_weight0: wp.array[float],
  flexelem_weight0: wp.array[float],
  # In:
  flex_id: int,
  elem_id: int,
  vert_id: int,
) -> float:
  if vert_id >= 0:
    w = flexvert_weight0[flex_vertadr[flex_id] + vert_id]
    if w > 0.0:
      return w
  elif elem_id >= 0:
    w = flexelem_weight0[flex_elemadr[flex_id] + elem_id]
    if w > 0.0:
      return w
  vnum = flex_vertnum[flex_id]
  return 1.0 / float(vnum) if vnum > 0 else 1.0


@wp.func
def _flex_interp_participant_mass(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_elemadr: wp.array[int],
  flexvert_weight0: wp.array[float],
  flexelem_weight0: wp.array[float],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # In:
  flex_contact_scale_in: wp.array2d[float],
  worldid: int,
  flex_id: int,
  elem_id: int,
  vert_id: int,
  nb: int,
  bodies: support.vec_interp_body,
  weights: support.vec_interp_weight,
  mmin_in: float,
) -> float:
  mmin = mmin_in
  inv_m = float(0.0)
  for j in range(nb):
    mb = _flex_body_mass(
      body_weldid,
      body_dofnum,
      body_dofadr,
      M_rownnz,
      M_rowadr,
      M_in,
      worldid,
      bodies[j],
    )
    if mb > 0.0:
      wj = weights[j]
      inv_m += (wj * wj) / mb
  if inv_m > 0.0:
    ndyn = flex_contact_scale_in[worldid, flex_id]
    w = _flex_contact_weight(
      flex_vertadr,
      flex_vertnum,
      flex_elemadr,
      flexvert_weight0,
      flexelem_weight0,
      flex_id,
      elem_id,
      vert_id,
    )
    meff = (ndyn * w) / inv_m
    if meff > 0.0 and (mmin == 0.0 or meff < mmin):
      mmin = meff
  return mmin


@wp.func
def _flex_participant_mass(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_subtreemass: wp.array2d[float],
  body_invweight0: wp.array2d[wp.vec2],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  flexvert_weight0: wp.array[float],
  flexelem_weight0: wp.array[float],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # In:
  flex_contact_scale_in: wp.array2d[float],
  worldid: int,
  geom_id: int,
  flex_id: int,
  elem_id: int,
  vert_id: int,
  mmin_in: float,
) -> float:
  mmin = mmin_in
  if flex_id >= 0:
    has_dyn = int(0)
    if vert_id >= 0:
      gv = flex_vertadr[flex_id] + vert_id
      if (
        _flex_body_mass(
          body_weldid,
          body_dofnum,
          body_dofadr,
          M_rownnz,
          M_rowadr,
          M_in,
          worldid,
          flex_vertbodyid[gv],
        )
        > 0.0
      ):
        has_dyn = 1
    elif elem_id >= 0:
      dim = flex_dim[flex_id]
      nvrt = dim + 1
      base_e = flex_elemdataadr[flex_id] + nvrt * elem_id
      for j in range(nvrt):
        gv = flex_vertadr[flex_id] + flex_elem[base_e + j]
        if (
          _flex_body_mass(
            body_weldid,
            body_dofnum,
            body_dofadr,
            M_rownnz,
            M_rowadr,
            M_in,
            worldid,
            flex_vertbodyid[gv],
          )
          > 0.0
        ):
          has_dyn = 1
          break
    if has_dyn != 0:
      mdyn = flex_contact_scale_in[worldid, flex_id]
      w = _flex_contact_weight(
        flex_vertadr,
        flex_vertnum,
        flex_elemadr,
        flexvert_weight0,
        flexelem_weight0,
        flex_id,
        elem_id,
        vert_id,
      )
      meff = mdyn * w
      if meff > 0.0 and (mmin == 0.0 or meff < mmin):
        mmin = meff
  elif geom_id >= 0:
    b = geom_bodyid[geom_id]
    bw = body_weldid[b]
    if body_dofnum[bw] > 0:
      invw = body_invweight0[worldid % body_invweight0.shape[0], b][0]
      mb = 1.0 / invw if invw > 0.0 else body_subtreemass[worldid % body_subtreemass.shape[0], bw]
      if mb > 0.0 and (mmin == 0.0 or mb < mmin):
        mmin = mb
  return mmin


@wp.func
def _flex_contact_stiffness(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_subtreemass: wp.array2d[float],
  body_invweight0: wp.array2d[wp.vec2],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  flexvert_weight0: wp.array[float],
  flexelem_weight0: wp.array[float],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # In:
  flex_contact_scale_in: wp.array2d[float],
  worldid: int,
  geom0: int,
  geom1: int,
  flex0: int,
  flex1: int,
  elem0: int,
  elem1: int,
  vert0: int,
  vert1: int,
  con_mult: int,
) -> float:
  mmin = _flex_participant_mass(
    body_weldid,
    body_dofnum,
    body_dofadr,
    body_subtreemass,
    body_invweight0,
    geom_bodyid,
    flex_dim,
    flex_vertadr,
    flex_vertnum,
    flex_elemadr,
    flex_elemdataadr,
    flex_vertbodyid,
    flex_elem,
    flexvert_weight0,
    flexelem_weight0,
    M_rownnz,
    M_rowadr,
    M_in,
    flex_contact_scale_in,
    worldid,
    geom0,
    flex0,
    elem0,
    vert0,
    0.0,
  )
  mmin = _flex_participant_mass(
    body_weldid,
    body_dofnum,
    body_dofadr,
    body_subtreemass,
    body_invweight0,
    geom_bodyid,
    flex_dim,
    flex_vertadr,
    flex_vertnum,
    flex_elemadr,
    flex_elemdataadr,
    flex_vertbodyid,
    flex_elem,
    flexvert_weight0,
    flexelem_weight0,
    M_rownnz,
    M_rowadr,
    M_in,
    flex_contact_scale_in,
    worldid,
    geom1,
    flex1,
    elem1,
    vert1,
    mmin,
  )
  if mmin > 0.0 and con_mult > 1:
    mmin = mmin / float(con_mult)
  # 5.0e7 is mjFLEXCONTACT_OMEGA2: squared natural frequency of the passive flex contact law,
  # scaling the minimum nonzero effective participant mass to form the pair stiffness.
  return 5.0e7 * mmin


@wp.func
def _add_con_dof(
  # In:
  max_dof: int,
  r0: int,
  want_tangent: bool,
  dof: int,
  v0: float,
  v1: float,
  v2: float,
  nnz: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
) -> int:
  for idx in range(nnz):
    if efm_con_dof_out[r0, idx] == dof:
      efm_con_val_out[r0, idx] += v0
      if want_tangent:
        efm_con_val_out[r0 + 1, idx] += v1
        efm_con_val_out[r0 + 2, idx] += v2
      return nnz
  if nnz >= max_dof:
    wp.printf("Warning: efm_con_max_dof overflow (%d >= %d)\n", nnz, max_dof)
    return nnz
  efm_con_dof_out[r0, nnz] = dof
  efm_con_val_out[r0, nnz] = v0
  if want_tangent:
    efm_con_dof_out[r0 + 1, nnz] = dof
    efm_con_val_out[r0 + 1, nnz] = v1
    efm_con_dof_out[r0 + 2, nnz] = dof
    efm_con_val_out[r0 + 2, nnz] = v2
  return nnz + 1


@wp.func
def _add_body_frame_jac(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  efm_con_max_dof: int,
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  r0: int,
  want_tangent: bool,
  raw_bodyid: int,
  pos: wp.vec3,
  frame: wp.mat33,
  weight: float,
  nnz: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
) -> int:
  if raw_bodyid < 0:
    return nnz
  b = body_weldid[raw_bodyid]
  dofnum = body_dofnum[b]
  if dofnum == 0:
    return nnz
  da = body_dofadr[b]
  nrm = frame[0]
  t1 = frame[1]
  t2 = frame[2]
  if body_simple[b] == 2:
    for d in range(dofnum):
      col = wp.spatial_bottom(cdof_in[worldid, da + d])
      v0 = weight * wp.dot(nrm, col)
      v1 = weight * wp.dot(t1, col) if want_tangent else 0.0
      v2 = weight * wp.dot(t2, col) if want_tangent else 0.0
      nnz = _add_con_dof(
        efm_con_max_dof,
        r0,
        want_tangent,
        da + d,
        v0,
        v1,
        v2,
        nnz,
        efm_con_dof_out,
        efm_con_val_out,
      )
    return nnz
  offset = pos - subtree_com_in[worldid, body_rootid[b]]
  i = da + dofnum - 1
  while i >= 0:
    cdof = cdof_in[worldid, i]
    column = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset)
    v0 = weight * wp.dot(nrm, column)
    v1 = weight * wp.dot(t1, column) if want_tangent else 0.0
    v2 = weight * wp.dot(t2, column) if want_tangent else 0.0
    nnz = _add_con_dof(
      efm_con_max_dof,
      r0,
      want_tangent,
      i,
      v0,
      v1,
      v2,
      nnz,
      efm_con_dof_out,
      efm_con_val_out,
    )
    i = dof_parentid[i]
  return nnz


def flex_passive_contact(m: Model) -> bool:
  """Returns True if passive flex contacts are active."""
  return bool(
    m.has_flex_passive and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER))
  )


@wp.func
def _build_contact_side(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  jnt_dofadr: wp.array[int],
  dof_parentid: wp.array[int],
  geom_type: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemnum: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_plasticadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  efm_con_max_dof: int,
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  flex_elem_rodedge: wp.array[wp.vec2i],
  flex_vert_rodelem: wp.array[int],
  # Data in:
  plastic_in: wp.array2d[float],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  r0: int,
  want_tangent: bool,
  side: int,
  geom_pair: wp.vec2i,
  flex_pair: wp.vec2i,
  elem_pair: wp.vec2i,
  vert_pair: wp.vec2i,
  gap: float,
  pos: wp.vec3,
  frame: wp.mat33,
  nnz_in: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
) -> int:
  """Accumulates Jacobian rows for one non-interpolated contact side (geom or standard flex)."""
  nnz = nnz_in
  nrm = frame[0]
  t1 = frame[1]
  t2 = frame[2]
  sgn = 1.0 if side == 1 else -1.0
  fs = flex_pair[side]
  if fs < 0:
    gs = geom_pair[side]
    if gs >= 0:
      nnz = _add_body_frame_jac(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        efm_con_max_dof,
        subtree_com_in,
        cdof_in,
        worldid,
        r0,
        want_tangent,
        geom_bodyid[gs],
        pos,
        frame,
        sgn,
        nnz,
        efm_con_dof_out,
        efm_con_val_out,
      )
    return nnz
  vs = vert_pair[side]
  es = elem_pair[side]
  vert_opp = vert_pair[1 - side] if flex_pair[1 - side] == fs else -1
  if vs >= 0:
    gv = flex_vertadr[fs] + vs
    nnz = _add_body_frame_jac(
      body_rootid,
      body_weldid,
      body_dofnum,
      body_dofadr,
      body_simple,
      dof_parentid,
      efm_con_max_dof,
      subtree_com_in,
      cdof_in,
      worldid,
      r0,
      want_tangent,
      flex_vertbodyid[gv],
      pos,
      frame,
      sgn,
      nnz,
      efm_con_dof_out,
      efm_con_val_out,
    )
  elif es >= 0:
    dims = flex_dim[fs]
    nvrts = dims + 1
    bases = flex_elemdataadr[fs] + nvrts * es
    v_s = wp.vec4i(-1, -1, -1, -1)
    n_s = int(0)
    for j in range(nvrts):
      v_local = flex_elem[bases + j]
      if vert_opp >= 0 and v_local == vert_opp:
        continue
      v_s[n_s] = flex_vertadr[fs] + v_local
      n_s += 1
    if n_s == nvrts:
      ws = support.flex_elem_weights(
        flex_dim,
        flex_vertadr,
        flex_elemdataadr,
        flex_elem,
        flexvert_xpos_in,
        fs,
        es,
        pos,
        worldid,
      )
    elif n_s == 1:
      ws = wp.vec4(1.0, 0.0, 0.0, 0.0)
    elif n_s == 2:
      x0 = flexvert_xpos_in[worldid, v_s[0]]
      x1 = flexvert_xpos_in[worldid, v_s[1]]
      ab = x1 - x0
      len2 = wp.dot(ab, ab)
      t = wp.clamp(math.safe_div(wp.dot(pos - x0, ab), len2), 0.0, 1.0)
      ws = wp.vec4(1.0 - t, t, 0.0, 0.0)
    elif n_s == 3:
      wt = support.tri_weights(
        pos,
        flexvert_xpos_in[worldid, v_s[0]],
        flexvert_xpos_in[worldid, v_s[1]],
        flexvert_xpos_in[worldid, v_s[2]],
      )
      ws = wp.vec4(wt[0], wt[1], wt[2], 0.0)
    else:
      ws = wp.vec4(0.0, 0.0, 0.0, 0.0)
    for j in range(n_s):
      nnz = _add_body_frame_jac(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        efm_con_max_dof,
        subtree_com_in,
        cdof_in,
        worldid,
        r0,
        want_tangent,
        flex_vertbodyid[v_s[j]],
        pos,
        frame,
        sgn * ws[j],
        nnz,
        efm_con_dof_out,
        efm_con_val_out,
      )

  (
    dof_twist,
    dp_twist,
    _dr_twist,
    active_rod,
    b0_rod,
    b1_rod,
    x0_rod,
    x1_rod,
    w0_rod,
    w1_rod,
    inv_le_rod,
    t_rod,
    dvec_rod,
    t_cross_r_rod,
    g_psi_rod,
  ) = support.rod_contact_side_params(
    jnt_dofadr,
    geom_type,
    flex_vertadr,
    flex_elemadr,
    flex_elemnum,
    flex_elemdataadr,
    flex_plasticadr,
    flex_vertbodyid,
    flex_elem,
    flex_rod_has_twist,
    flex_rod_edgeadr,
    flex_rod_edgenum,
    flex_rodedge_jnt,
    flex_elem_rodedge,
    flex_vert_rodelem,
    plastic_in,
    flexvert_xpos_in,
    worldid,
    side,
    geom_pair,
    flex_pair,
    elem_pair,
    vert_pair,
    gap,
    pos,
    nrm,
  )
  if dof_twist >= 0:
    v0 = wp.dot(nrm, dp_twist)
    v1 = wp.dot(t1, dp_twist) if want_tangent else 0.0
    v2 = wp.dot(t2, dp_twist) if want_tangent else 0.0
    nnz = _add_con_dof(
      efm_con_max_dof,
      r0,
      want_tangent,
      dof_twist,
      v0,
      v1,
      v2,
      nnz,
      efm_con_dof_out,
      efm_con_val_out,
    )
  if active_rod:
    for ep in range(2):
      bk = b1_rod if ep == 1 else b0_rod
      xk = x1_rod if ep == 1 else x0_rod
      wk = w1_rod if ep == 1 else w0_rod
      esgn = 1.0 if ep == 1 else -1.0
      xk_off = xk - subtree_com_in[worldid, body_rootid[bk]]
      con_minus_xk = pos - xk
      bw = body_weldid[bk]
      da_k = body_dofadr[bw] + body_dofnum[bw] - 1
      while da_k >= 0:
        dp_k, _dr_k = support.rod_contact_dof_delta(
          cdof_in[worldid, da_k],
          xk_off,
          con_minus_xk,
          t_rod,
          dvec_rod,
          t_cross_r_rod,
          g_psi_rod,
          sgn * wk,
          sgn * esgn,
          inv_le_rod,
        )
        v0 = wp.dot(nrm, dp_k)
        v1 = wp.dot(t1, dp_k) if want_tangent else 0.0
        v2 = wp.dot(t2, dp_k) if want_tangent else 0.0
        nnz = _add_con_dof(
          efm_con_max_dof,
          r0,
          want_tangent,
          da_k,
          v0,
          v1,
          v2,
          nnz,
          efm_con_dof_out,
          efm_con_val_out,
        )
        da_k = dof_parentid[da_k]

  return nnz


@wp.func
def _build_interp_contact_side(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  efm_con_max_dof: int,
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  r0: int,
  want_tangent: bool,
  sgn: float,
  nb: int,
  bodies: support.vec_interp_body,
  weights: support.vec_interp_weight,
  pos: wp.vec3,
  frame: wp.mat33,
  nnz_in: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
) -> int:
  """Accumulates Jacobian rows for one interpolated flex contact side from cached weights."""
  nnz = nnz_in
  for j in range(nb):
    nnz = _add_body_frame_jac(
      body_rootid,
      body_weldid,
      body_dofnum,
      body_dofadr,
      body_simple,
      dof_parentid,
      efm_con_max_dof,
      subtree_com_in,
      cdof_in,
      worldid,
      r0,
      want_tangent,
      bodies[j],
      pos,
      frame,
      sgn * weights[j],
      nnz,
      efm_con_dof_out,
      efm_con_val_out,
    )
  return nnz


@wp.func
def _compact_contact_row(
  # In:
  rowid: int,
  nnz: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
  efm_con_nnz_out: wp.array[int],
) -> int:
  real_nnz = int(0)
  for idx in range(nnz):
    val = efm_con_val_out[rowid, idx]
    if wp.abs(val) > 1e-12:
      if real_nnz != idx:
        efm_con_dof_out[rowid, real_nnz] = efm_con_dof_out[rowid, idx]
        efm_con_val_out[rowid, real_nnz] = val
      real_nnz += 1
  # Sort columns ascending so identical DOF supports hash and compare canonically,
  # and lower-triangle indices (q <= p) map directly to upper-triangle Hessian entries.
  gap = real_nnz >> 1
  while gap > 0:
    for i in range(gap, real_nnz):
      d_key = efm_con_dof_out[rowid, i]
      v_key = efm_con_val_out[rowid, i]
      j = i
      while j >= gap and efm_con_dof_out[rowid, j - gap] > d_key:
        efm_con_dof_out[rowid, j] = efm_con_dof_out[rowid, j - gap]
        efm_con_val_out[rowid, j] = efm_con_val_out[rowid, j - gap]
        j -= gap
      efm_con_dof_out[rowid, j] = d_key
      efm_con_val_out[rowid, j] = v_key
    gap = gap >> 1
  efm_con_nnz_out[rowid] = real_nnz
  return real_nnz


@wp.func
def _zero_contact_row(
  # In:
  rowid: int,
  # Out:
  efm_con_scale_out: wp.array[float],
  efm_con_force_out: wp.array[float],
  efm_con_nnz_out: wp.array[int],
):
  efm_con_nnz_out[rowid] = 0
  efm_con_scale_out[rowid] = float(0.0)
  efm_con_force_out[rowid] = float(0.0)


@wp.func
def _finalize_contact_rows(
  # Model:
  efm_con_stride: int,
  # Data in:
  qvel_in: wp.array2d[float],
  # In:
  worldid: int,
  r0: int,
  timestep: float,
  k: float,
  gap: float,
  fn: float,
  mu: float,
  want_tangent: bool,
  nnz: int,
  # Out:
  efm_con_dof_out: wp.array2d[int],
  efm_con_val_out: wp.array2d[float],
  efm_con_scale_out: wp.array[float],
  efm_con_force_out: wp.array[float],
  efm_con_nnz_out: wp.array[int],
):
  """Compacts contact Jacobian rows and populates normal spring and lagged friction terms."""
  nnz0 = _compact_contact_row(r0, nnz, efm_con_dof_out, efm_con_val_out, efm_con_nnz_out)
  if nnz0 > 0:
    efm_con_force_out[r0] = fn
    efm_con_scale_out[r0] = timestep * timestep * k
  else:
    efm_con_force_out[r0] = float(0.0)
    efm_con_scale_out[r0] = float(0.0)

  if efm_con_stride >= 3:
    r1 = r0 + 1
    r2 = r0 + 2
    tangent_active = False
    if want_tangent:
      vel0 = float(0.0)
      for a in range(nnz0):
        vel0 += efm_con_val_out[r0, a] * qvel_in[worldid, efm_con_dof_out[r0, a]]
      if gap - timestep * vel0 <= float(0.0):
        tangent_active = True
        nnz1 = _compact_contact_row(r1, nnz, efm_con_dof_out, efm_con_val_out, efm_con_nnz_out)
        nnz2 = _compact_contact_row(r2, nnz, efm_con_dof_out, efm_con_val_out, efm_con_nnz_out)
        vt1 = float(0.0)
        for a in range(nnz1):
          vt1 += efm_con_val_out[r1, a] * qvel_in[worldid, efm_con_dof_out[r1, a]]
        vt2 = float(0.0)
        for a in range(nnz2):
          vt2 += efm_con_val_out[r2, a] * qvel_in[worldid, efm_con_dof_out[r2, a]]
        vt = wp.sqrt(vt1 * vt1 + vt2 * vt2)
        c = wp.min(math.safe_div(mu * fn, wp.max(vt, 1.0e-3)), timestep * k)
        if nnz1 > 0:
          efm_con_scale_out[r1] = timestep * c
          efm_con_force_out[r1] = -c * vt1
        else:
          efm_con_scale_out[r1] = float(0.0)
          efm_con_force_out[r1] = float(0.0)
        if nnz2 > 0:
          efm_con_scale_out[r2] = timestep * c
          efm_con_force_out[r2] = -c * vt2
        else:
          efm_con_scale_out[r2] = float(0.0)
          efm_con_force_out[r2] = float(0.0)
    if not tangent_active:
      _zero_contact_row(r1, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)
      _zero_contact_row(r2, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)


@cache_kernel
def _eff_contact_build(has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    body_subtreemass: wp.array2d[float],
    body_invweight0: wp.array2d[wp.vec2],
    jnt_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    geom_type: wp.array[int],
    geom_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_celladr: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_cellempty: wp.array[bool],
    flex_vertnode: wp.array[wp.vec4i],
    flex_vertweight: wp.array[wp.vec4],
    flex_elem: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flexvert_weight0: wp.array[float],
    flexelem_weight0: wp.array[float],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    efm_con_max_dof: int,
    efm_con_stride: int,
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    M_in: wp.array2d[float],
    contact_dist_in: wp.array[float],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_friction_in: wp.array[vec5],
    contact_dim_in: wp.array[int],
    contact_geom_in: wp.array[wp.vec2i],
    contact_flex_in: wp.array[wp.vec2i],
    contact_elem_in: wp.array[wp.vec2i],
    contact_vert_in: wp.array[wp.vec2i],
    contact_worldid_in: wp.array[int],
    contact_type_in: wp.array[int],
    nacon_in: wp.array[int],
    # In:
    flex_contact_scale_in: wp.array2d[float],
    con_mult_in: wp.array[int],
    # Out:
    efm_con_dof_out: wp.array2d[int],
    efm_con_val_out: wp.array2d[float],
    efm_con_scale_out: wp.array[float],
    efm_con_force_out: wp.array[float],
    efm_con_nnz_out: wp.array[int],
  ):
    """Builds rank-1 passive flex contact metric terms, Jacobians, and normal/friction forces."""
    cid = wp.tid()
    r0 = efm_con_stride * cid
    nacon = wp.min(nacon_in[0], contact_type_in.shape[0])
    if cid >= nacon:
      for s in range(efm_con_stride):
        _zero_contact_row(r0 + s, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)
      return

    if not bool(contact_type_in[cid] & int(ContactType.PASSIVE)):
      for s in range(efm_con_stride):
        _zero_contact_row(r0 + s, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)
      return

    worldid = contact_worldid_in[cid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    geom_pair = contact_geom_in[cid]
    flex_pair = contact_flex_in[cid]
    elem_pair = contact_elem_in[cid]
    vert_pair = contact_vert_in[cid]
    gap = contact_dist_in[cid]
    pos = contact_pos_in[cid]
    frame = contact_frame_in[cid]
    mu = contact_friction_in[cid][0]
    con_mult = con_mult_in[cid]

    if wp.static(has_interp):
      is_interp0 = flex_pair[0] >= 0 and flex_interp[flex_pair[0]] != 0
      is_interp1 = flex_pair[1] >= 0 and flex_interp[flex_pair[1]] != 0
      nb0 = int(0)
      bodies0 = support.vec_interp_body(-1)
      weights0 = support.vec_interp_weight(0.0)
      nb1 = int(0)
      bodies1 = support.vec_interp_body(-1)
      weights1 = support.vec_interp_weight(0.0)
      if is_interp0:
        nb0, bodies0, weights0 = support.add_flex_interp_weights(
          body_weldid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flexvert_xpos_in,
          flex_pair[0],
          elem_pair[0],
          vert_pair[0],
          pos,
          worldid,
          1.0,
          False,
          nb0,
          bodies0,
          weights0,
        )
        mmin = _flex_interp_participant_mass(
          body_weldid,
          body_dofnum,
          body_dofadr,
          flex_vertadr,
          flex_vertnum,
          flex_elemadr,
          flexvert_weight0,
          flexelem_weight0,
          M_rownnz,
          M_rowadr,
          M_in,
          flex_contact_scale_in,
          worldid,
          flex_pair[0],
          elem_pair[0],
          vert_pair[0],
          nb0,
          bodies0,
          weights0,
          0.0,
        )
      else:
        mmin = _flex_participant_mass(
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_subtreemass,
          body_invweight0,
          geom_bodyid,
          flex_dim,
          flex_vertadr,
          flex_vertnum,
          flex_elemadr,
          flex_elemdataadr,
          flex_vertbodyid,
          flex_elem,
          flexvert_weight0,
          flexelem_weight0,
          M_rownnz,
          M_rowadr,
          M_in,
          flex_contact_scale_in,
          worldid,
          geom_pair[0],
          flex_pair[0],
          elem_pair[0],
          vert_pair[0],
          0.0,
        )
      if is_interp1:
        nb1, bodies1, weights1 = support.add_flex_interp_weights(
          body_weldid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flexvert_xpos_in,
          flex_pair[1],
          elem_pair[1],
          vert_pair[1],
          pos,
          worldid,
          1.0,
          False,
          nb1,
          bodies1,
          weights1,
        )
        mmin = _flex_interp_participant_mass(
          body_weldid,
          body_dofnum,
          body_dofadr,
          flex_vertadr,
          flex_vertnum,
          flex_elemadr,
          flexvert_weight0,
          flexelem_weight0,
          M_rownnz,
          M_rowadr,
          M_in,
          flex_contact_scale_in,
          worldid,
          flex_pair[1],
          elem_pair[1],
          vert_pair[1],
          nb1,
          bodies1,
          weights1,
          mmin,
        )
      else:
        mmin = _flex_participant_mass(
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_subtreemass,
          body_invweight0,
          geom_bodyid,
          flex_dim,
          flex_vertadr,
          flex_vertnum,
          flex_elemadr,
          flex_elemdataadr,
          flex_vertbodyid,
          flex_elem,
          flexvert_weight0,
          flexelem_weight0,
          M_rownnz,
          M_rowadr,
          M_in,
          flex_contact_scale_in,
          worldid,
          geom_pair[1],
          flex_pair[1],
          elem_pair[1],
          vert_pair[1],
          mmin,
        )
      if mmin > 0.0 and con_mult > 1:
        mmin = mmin / float(con_mult)
      k = 5.0e7 * mmin
      if k <= float(0.0):
        for s in range(efm_con_stride):
          _zero_contact_row(r0 + s, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)
        return
      fn = -k * wp.min(gap, float(0.0))
      want_tangent = (efm_con_stride >= 3) and (contact_dim_in[cid] >= 3) and (fn > float(0.0)) and (mu > float(0.0))
      nnz = int(0)
      if is_interp0:
        nnz = _build_interp_contact_side(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          efm_con_max_dof,
          subtree_com_in,
          cdof_in,
          worldid,
          r0,
          want_tangent,
          -1.0,
          nb0,
          bodies0,
          weights0,
          pos,
          frame,
          nnz,
          efm_con_dof_out,
          efm_con_val_out,
        )
      else:
        nnz = _build_contact_side(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          jnt_dofadr,
          dof_parentid,
          geom_type,
          geom_bodyid,
          flex_dim,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_plasticadr,
          flex_vertbodyid,
          flex_elem,
          efm_con_max_dof,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          plastic_in,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          r0,
          want_tangent,
          0,
          geom_pair,
          flex_pair,
          elem_pair,
          vert_pair,
          gap,
          pos,
          frame,
          nnz,
          efm_con_dof_out,
          efm_con_val_out,
        )
      if is_interp1:
        nnz = _build_interp_contact_side(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          efm_con_max_dof,
          subtree_com_in,
          cdof_in,
          worldid,
          r0,
          want_tangent,
          1.0,
          nb1,
          bodies1,
          weights1,
          pos,
          frame,
          nnz,
          efm_con_dof_out,
          efm_con_val_out,
        )
      else:
        nnz = _build_contact_side(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          jnt_dofadr,
          dof_parentid,
          geom_type,
          geom_bodyid,
          flex_dim,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_plasticadr,
          flex_vertbodyid,
          flex_elem,
          efm_con_max_dof,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          plastic_in,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          r0,
          want_tangent,
          1,
          geom_pair,
          flex_pair,
          elem_pair,
          vert_pair,
          gap,
          pos,
          frame,
          nnz,
          efm_con_dof_out,
          efm_con_val_out,
        )
      _finalize_contact_rows(
        efm_con_stride,
        qvel_in,
        worldid,
        r0,
        timestep,
        k,
        gap,
        fn,
        mu,
        want_tangent,
        nnz,
        efm_con_dof_out,
        efm_con_val_out,
        efm_con_scale_out,
        efm_con_force_out,
        efm_con_nnz_out,
      )
      return

    k = _flex_contact_stiffness(
      body_weldid,
      body_dofnum,
      body_dofadr,
      body_subtreemass,
      body_invweight0,
      geom_bodyid,
      flex_dim,
      flex_vertadr,
      flex_vertnum,
      flex_elemadr,
      flex_elemdataadr,
      flex_vertbodyid,
      flex_elem,
      flexvert_weight0,
      flexelem_weight0,
      M_rownnz,
      M_rowadr,
      M_in,
      flex_contact_scale_in,
      worldid,
      geom_pair[0],
      geom_pair[1],
      flex_pair[0],
      flex_pair[1],
      elem_pair[0],
      elem_pair[1],
      vert_pair[0],
      vert_pair[1],
      con_mult,
    )
    if k <= float(0.0):
      for s in range(efm_con_stride):
        _zero_contact_row(r0 + s, efm_con_scale_out, efm_con_force_out, efm_con_nnz_out)
      return

    fn = -k * wp.min(gap, float(0.0))
    want_tangent = (efm_con_stride >= 3) and (contact_dim_in[cid] >= 3) and (fn > float(0.0)) and (mu > float(0.0))
    nnz = int(0)
    for side in range(2):
      nnz = _build_contact_side(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        jnt_dofadr,
        dof_parentid,
        geom_type,
        geom_bodyid,
        flex_dim,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_plasticadr,
        flex_vertbodyid,
        flex_elem,
        efm_con_max_dof,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        flex_elem_rodedge,
        flex_vert_rodelem,
        plastic_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        r0,
        want_tangent,
        side,
        geom_pair,
        flex_pair,
        elem_pair,
        vert_pair,
        gap,
        pos,
        frame,
        nnz,
        efm_con_dof_out,
        efm_con_val_out,
      )
    _finalize_contact_rows(
      efm_con_stride,
      qvel_in,
      worldid,
      r0,
      timestep,
      k,
      gap,
      fn,
      mu,
      want_tangent,
      nnz,
      efm_con_dof_out,
      efm_con_val_out,
      efm_con_scale_out,
      efm_con_force_out,
      efm_con_nnz_out,
    )

  return kernel


def build_efm_contact(
  m: Model,
  d: Data,
  rebuild: bool = True,
) -> tuple[wp.array2d[int], wp.array2d[float], wp.array[float], wp.array[float], wp.array[int]]:
  """Allocates and builds rank-1 passive flex contact metric terms."""
  nrowmax = m.efm_con_stride * d.naconmax
  efm_con_dof = wp.zeros((nrowmax, m.efm_con_max_dof), dtype=int)
  efm_con_val = wp.zeros((nrowmax, m.efm_con_max_dof), dtype=float)
  efm_con_scale = wp.zeros(nrowmax, dtype=float)
  efm_con_force = wp.zeros(nrowmax, dtype=float)
  efm_con_nnz = wp.zeros(nrowmax, dtype=int)
  if rebuild and flex_passive_contact(m) and d.naconmax > 0:
    flex_contact_scale = wp.zeros((d.nworld, m.nflex), dtype=float)
    wp.launch(
      _flex_contact_scale,
      dim=(d.nworld, m.nflex),
      inputs=[
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_nodenum,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.M_rownnz,
        m.M_rowadr,
        d.M,
      ],
      outputs=[flex_contact_scale],
    )
    sort_key = wp.empty(d.naconmax * 2, dtype=wp.int64)
    sort_val = wp.empty(d.naconmax * 2, dtype=int)
    con_mult = wp.ones(d.naconmax, dtype=int)
    wp.launch(
      _compute_con_pair_key,
      dim=d.naconmax,
      inputs=[
        d.contact.geom,
        d.contact.flex,
        d.contact.elem,
        d.contact.vert,
        d.contact.worldid,
        d.contact.type,
        d.nacon,
      ],
      outputs=[sort_key, sort_val],
    )
    wp.utils.radix_sort_pairs(sort_key, sort_val, d.naconmax)
    wp.launch(
      _compute_con_pair_mult,
      dim=d.naconmax,
      inputs=[
        d.contact.geom,
        d.contact.flex,
        d.contact.elem,
        d.contact.vert,
        d.contact.worldid,
        d.naconmax,
        sort_key,
        sort_val,
      ],
      outputs=[con_mult],
    )
    wp.launch(
      _eff_contact_build(m.nflexnode > 0),
      dim=d.naconmax,
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.body_subtreemass,
        m.body_invweight0,
        m.jnt_dofadr,
        m.dof_parentid,
        m.geom_type,
        m.geom_bodyid,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_celladr,
        m.flex_cagevertadr,
        m.flex_nodeadr,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_elemadr,
        m.flex_elemnum,
        m.flex_elemdataadr,
        m.flex_plasticadr,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.flex_cellempty,
        m.flex_vertnode,
        m.flex_vertweight,
        m.flex_elem,
        m.flex_vert0,
        m.flexvert_weight0,
        m.flexelem_weight0,
        m.M_rownnz,
        m.M_rowadr,
        m.efm_con_max_dof,
        m.efm_con_stride,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        m.flex_elem_rodedge,
        m.flex_vert_rodelem,
        d.qvel,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexvert_xpos,
        d.M,
        d.contact.dist,
        d.contact.pos,
        d.contact.frame,
        d.contact.friction,
        d.contact.dim,
        d.contact.geom,
        d.contact.flex,
        d.contact.elem,
        d.contact.vert,
        d.contact.worldid,
        d.contact.type,
        d.nacon,
        flex_contact_scale,
        con_mult,
      ],
      outputs=[
        efm_con_dof,
        efm_con_val,
        efm_con_scale,
        efm_con_force,
        efm_con_nnz,
      ],
    )
  return efm_con_dof, efm_con_val, efm_con_scale, efm_con_force, efm_con_nnz


CON_THREADS_PER_GROUP = 32
CON_MATVEC_THREADS_PER_GROUP = 16


class EfmCon(NamedTuple):
  """Passive flex contact rank-1 rows and support-grouped symmetric dense blocks."""

  dof: wp.array2d[int]
  val: wp.array2d[float]
  scale: wp.array[float]
  force: wp.array[float]
  nnz: wp.array[int]
  sort_val: Optional[wp.array[int]] = None
  grp_start: Optional[wp.array[int]] = None
  grp_end: Optional[wp.array[int]] = None
  grp_badr: Optional[wp.array[int]] = None
  dense_grp_ids: Optional[wp.array[int]] = None
  ndense: Optional[wp.array[int]] = None
  rank1_row_ids: Optional[wp.array[int]] = None
  nrank1: Optional[wp.array[int]] = None
  B_pool: Optional[wp.array[float]] = None
  max_dense_groups: int = 0


def con_group_slots(max_groups: int, threads_per_group: int, kernel: wp.Kernel) -> int:
  """Caps worklist grid slots to a few resident GPU waves so empty capacity is cheap."""
  if max_groups <= 0:
    return 0
  block_size, min_grid_size = wp.get_suggested_block_size(kernel)
  device_groups = max(1, (block_size * min_grid_size) // threads_per_group)
  return max(1, min(max_groups, 2 * device_groups))


@wp.func
def tri_row_col(idx: int) -> tuple[int, int]:  # kernel_analyzer: ignore
  """Maps packed lower-triangle index idx to (p, q) with 0 <= q <= p."""
  p = int((wp.sqrt(float(8 * idx + 1)) - 1.0) * 0.5)
  while ((p + 1) * (p + 2)) // 2 <= idx:
    p += 1
  while (p * (p + 1)) // 2 > idx:
    p -= 1
  q = idx - (p * (p + 1)) // 2
  return p, q


@wp.kernel
def _compute_row_support_key(
  # Model:
  efm_con_stride: int,
  # Data in:
  contact_worldid_in: wp.array[int],
  # In:
  efm_con_dof_in: wp.array2d[int],
  efm_con_scale_in: wp.array[float],
  efm_con_nnz_in: wp.array[int],
  # Out:
  key_out: wp.array[wp.int64],
  val_out: wp.array[int],
):
  rowid = wp.tid()
  nnz = efm_con_nnz_in[rowid]
  if nnz <= 0 or efm_con_scale_in[rowid] <= float(0.0):
    key_out[rowid] = wp.int64(9223372036854775807)
    val_out[rowid] = -1
    return
  worldid = contact_worldid_in[rowid // efm_con_stride]
  h = _hash_mix(wp.uint64(0), worldid)
  h = _hash_mix(h, nnz)
  for a in range(nnz):
    h = _hash_mix(h, efm_con_dof_in[rowid, a])
  # Place nnz in the high bits so identical block sizes sit contiguously (avoiding warp
  # divergence on L) while lower hash bits interleave worlds to minimize atomic contention.
  key_out[rowid] = (wp.int64(nnz) << wp.int64(48)) | wp.int64(h & wp.uint64(0x0000FFFFFFFFFFFF))
  val_out[rowid] = rowid


@wp.kernel
def _find_row_group_starts(
  # Model:
  efm_con_stride: int,
  # Data in:
  contact_worldid_in: wp.array[int],
  # In:
  efm_con_dof_in: wp.array2d[int],
  efm_con_nnz_in: wp.array[int],
  sort_key_in: wp.array[wp.int64],
  sort_val_in: wp.array[int],
  # Out:
  is_start_out: wp.array[int],
):
  si = wp.tid()
  r = sort_val_in[si]
  if r < 0:
    is_start_out[si] = 0
    return
  if si == 0:
    is_start_out[si] = 1
    return
  prev = sort_val_in[si - 1]
  if prev < 0 or sort_key_in[si] != sort_key_in[si - 1]:
    is_start_out[si] = 1
    return
  if contact_worldid_in[r // efm_con_stride] != contact_worldid_in[prev // efm_con_stride]:
    is_start_out[si] = 1
    return
  nnz = efm_con_nnz_in[r]
  if nnz != efm_con_nnz_in[prev]:
    is_start_out[si] = 1
    return
  same = int(1)
  for a in range(nnz):
    if efm_con_dof_in[r, a] != efm_con_dof_in[prev, a]:
      same = 0
      break
  is_start_out[si] = 1 - same


@wp.kernel
def _populate_row_groups(
  # In:
  nrowmax: int,
  sort_val_in: wp.array[int],
  is_start_in: wp.array[int],
  grp_id_in: wp.array[int],
  # Out:
  grp_start_out: wp.array[int],
  grp_end_out: wp.array[int],
  ngroup_out: wp.array[int],
):
  si = wp.tid()
  if si == nrowmax - 1:
    ngroup_out[0] = grp_id_in[si]
  r = sort_val_in[si]
  if r < 0:
    return
  g = grp_id_in[si] - 1
  if is_start_in[si] == 1:
    grp_start_out[g] = si
  if si == nrowmax - 1 or sort_val_in[si + 1] < 0 or is_start_in[si + 1] == 1:
    grp_end_out[g] = si + 1


@wp.kernel
def _plan_con_groups(
  # In:
  efm_con_nnz_in: wp.array[int],
  sort_val_in: wp.array[int],
  grp_start_in: wp.array[int],
  grp_end_in: wp.array[int],
  ngroup_in: wp.array[int],
  # Out:
  grp_need_floats_out: wp.array[int],
  grp_is_dense_out: wp.array[int],
):
  g = wp.tid()
  if g >= ngroup_in[0]:
    grp_need_floats_out[g] = 0
    grp_is_dense_out[g] = 0
    return
  s = grp_start_in[g]
  e = grp_end_in[g]
  R = e - s
  L = efm_con_nnz_in[sort_val_in[s]]
  # Promote to a packed symmetric LxL block when multiple rows share identical support and
  # reducing R atomic writes per DOF outweighs the block storage/FLOPs (overflow beyond
  # b_pool_cap falls back cleanly to rank-1 rows in _clip_con_groups).
  if R >= 2 and L <= 8 * R:
    grp_need_floats_out[g] = (L * (L + 1)) // 2
    grp_is_dense_out[g] = 1
  else:
    grp_need_floats_out[g] = 0
    grp_is_dense_out[g] = 0


@wp.kernel
def _clip_con_groups(
  # In:
  b_pool_cap: int,
  grp_badr_in: wp.array[int],
  grp_need_floats_in: wp.array[int],
  # Out:
  grp_is_dense_out: wp.array[int],
):
  g = wp.tid()
  if grp_is_dense_out[g] == 1 and (grp_badr_in[g] < 0 or grp_badr_in[g] > b_pool_cap - grp_need_floats_in[g]):
    grp_is_dense_out[g] = 0


@wp.kernel
def _mark_rank1_rows(
  # In:
  sort_val_in: wp.array[int],
  grp_id_in: wp.array[int],
  grp_is_dense_in: wp.array[int],
  # Out:
  is_rank1_out: wp.array[int],
):
  si = wp.tid()
  r = sort_val_in[si]
  if r < 0:
    is_rank1_out[si] = 0
    return
  is_rank1_out[si] = 1 - grp_is_dense_in[grp_id_in[si] - 1]


@wp.kernel
def _compact_con_worklists(
  # In:
  nrowmax: int,
  sort_val_in: wp.array[int],
  grp_is_dense_in: wp.array[int],
  dense_scan_in: wp.array[int],
  is_rank1_in: wp.array[int],
  rank1_scan_in: wp.array[int],
  # Out:
  dense_grp_ids_out: wp.array[int],
  ndense_out: wp.array[int],
  rank1_row_ids_out: wp.array[int],
  nrank1_out: wp.array[int],
):
  i = wp.tid()
  if i == nrowmax - 1:
    ndense_out[0] = dense_scan_in[i]
    nrank1_out[0] = rank1_scan_in[i]
  if grp_is_dense_in[i] == 1:
    dense_grp_ids_out[dense_scan_in[i] - 1] = i
  if is_rank1_in[i] == 1:
    rank1_row_ids_out[rank1_scan_in[i] - 1] = sort_val_in[i]


@wp.kernel
def _build_con_group_blocks(
  # In:
  efm_con_val_in: wp.array2d[float],
  efm_con_scale_in: wp.array[float],
  efm_con_nnz_in: wp.array[int],
  sort_val_in: wp.array[int],
  grp_start_in: wp.array[int],
  grp_end_in: wp.array[int],
  grp_badr_in: wp.array[int],
  dense_grp_ids_in: wp.array[int],
  ndense_in: wp.array[int],
  slots: int,
  # Out:
  B_pool_out: wp.array[float],
):
  """Accumulates packed symmetric lower-triangle blocks sum_r scale_r * v_r * v_r^T per group."""
  slot, tid = wp.tid()
  ndense = ndense_in[0]
  d_idx = slot
  while d_idx < ndense:
    g = dense_grp_ids_in[d_idx]
    s = grp_start_in[g]
    e = grp_end_in[g]
    L = efm_con_nnz_in[sort_val_in[s]]
    ntri = (L * (L + 1)) // 2
    badr = grp_badr_in[g]
    idx = tid
    while idx < ntri:
      p, q = tri_row_col(idx)
      acc = float(0.0)
      for si in range(s, e):
        r = sort_val_in[si]
        acc += efm_con_scale_in[r] * efm_con_val_in[r, p] * efm_con_val_in[r, q]
      B_pool_out[badr + idx] = acc
      idx += wp.static(CON_THREADS_PER_GROUP)
    d_idx += slots


def aggregate_efm_contact(
  m: Model,
  d: Data,
  efm_con_raw: tuple[wp.array2d[int], wp.array2d[float], wp.array[float], wp.array[float], wp.array[int]],
) -> EfmCon:
  """Groups passive contact rows by identical DOF support and aggregates symmetric blocks."""
  efm_con_dof, efm_con_val, efm_con_scale, efm_con_force, efm_con_nnz = efm_con_raw
  nrowmax = efm_con_nnz.shape[0]
  if nrowmax == 0 or not flex_passive_contact(m):
    return EfmCon(efm_con_dof, efm_con_val, efm_con_scale, efm_con_force, efm_con_nnz)

  sort_key = wp.empty(nrowmax * 2, dtype=wp.int64)
  sort_val = wp.empty(nrowmax * 2, dtype=int)
  wp.launch(
    _compute_row_support_key,
    dim=nrowmax,
    inputs=[
      m.efm_con_stride,
      d.contact.worldid,
      efm_con_dof,
      efm_con_scale,
      efm_con_nnz,
    ],
    outputs=[sort_key, sort_val],
  )
  wp.utils.radix_sort_pairs(sort_key, sort_val, nrowmax)

  is_start = wp.empty(nrowmax, dtype=int)
  grp_id = wp.empty(nrowmax, dtype=int)
  wp.launch(
    _find_row_group_starts,
    dim=nrowmax,
    inputs=[
      m.efm_con_stride,
      d.contact.worldid,
      efm_con_dof,
      efm_con_nnz,
      sort_key,
      sort_val,
    ],
    outputs=[is_start],
  )
  wp.utils.array_scan(is_start, grp_id, True)

  grp_start = wp.empty(nrowmax, dtype=int)
  grp_end = wp.empty(nrowmax, dtype=int)
  ngroup = wp.zeros(1, dtype=int)
  wp.launch(
    _populate_row_groups,
    dim=nrowmax,
    inputs=[nrowmax, sort_val, is_start, grp_id],
    outputs=[grp_start, grp_end, ngroup],
  )

  grp_need_floats = wp.empty(nrowmax, dtype=int)
  grp_is_dense = wp.empty(nrowmax, dtype=int)
  wp.launch(
    _plan_con_groups,
    dim=nrowmax,
    inputs=[efm_con_nnz, sort_val, grp_start, grp_end, ngroup],
    outputs=[grp_need_floats, grp_is_dense],
  )

  b_pool_cap = max(1, nrowmax * (m.efm_con_max_dof + 1))
  grp_badr = wp.empty(nrowmax, dtype=int)
  dense_scan = wp.empty(nrowmax, dtype=int)
  wp.utils.array_scan(grp_need_floats, grp_badr, False)
  wp.launch(
    _clip_con_groups,
    dim=nrowmax,
    inputs=[b_pool_cap, grp_badr, grp_need_floats],
    outputs=[grp_is_dense],
  )
  wp.utils.array_scan(grp_is_dense, dense_scan, True)

  is_rank1 = wp.empty(nrowmax, dtype=int)
  rank1_scan = wp.empty(nrowmax, dtype=int)
  wp.launch(
    _mark_rank1_rows,
    dim=nrowmax,
    inputs=[sort_val, grp_id, grp_is_dense],
    outputs=[is_rank1],
  )
  wp.utils.array_scan(is_rank1, rank1_scan, True)

  max_dense_groups = nrowmax // 2
  dense_grp_ids = wp.empty(max(1, max_dense_groups), dtype=int)
  ndense = wp.zeros(1, dtype=int)
  rank1_row_ids = wp.empty(nrowmax, dtype=int)
  nrank1 = wp.zeros(1, dtype=int)
  wp.launch(
    _compact_con_worklists,
    dim=nrowmax,
    inputs=[nrowmax, sort_val, grp_is_dense, dense_scan, is_rank1, rank1_scan],
    outputs=[dense_grp_ids, ndense, rank1_row_ids, nrank1],
  )

  b_pool = wp.empty(b_pool_cap, dtype=float)
  if max_dense_groups > 0:
    slots = con_group_slots(max_dense_groups, CON_THREADS_PER_GROUP, _build_con_group_blocks)
    wp.launch(
      _build_con_group_blocks,
      dim=(slots, CON_THREADS_PER_GROUP),
      inputs=[
        efm_con_val,
        efm_con_scale,
        efm_con_nnz,
        sort_val,
        grp_start,
        grp_end,
        grp_badr,
        dense_grp_ids,
        ndense,
        slots,
      ],
      outputs=[b_pool],
    )

  return EfmCon(
    dof=efm_con_dof,
    val=efm_con_val,
    scale=efm_con_scale,
    force=efm_con_force,
    nnz=efm_con_nnz,
    sort_val=sort_val,
    grp_start=grp_start,
    grp_end=grp_end,
    grp_badr=grp_badr,
    dense_grp_ids=dense_grp_ids,
    ndense=ndense,
    rank1_row_ids=rank1_row_ids,
    nrank1=nrank1,
    B_pool=b_pool,
    max_dense_groups=max_dense_groups,
  )


def build_efm_con(m: Model, d: Data, aggregate: Optional[bool] = None) -> EfmCon:
  """Builds passive flex contact rows and optionally aggregates support-grouped blocks."""
  raw = build_efm_contact(m, d, rebuild=True)
  if aggregate is None:
    aggregate = m.nflexnode > 0
  if aggregate:
    return aggregate_efm_contact(m, d, raw)
  return EfmCon(*raw)


@cache_kernel
def _eff_contact_force(max_dof: int, deterministic: bool = False):
  """Applies passive contact normal forces into qfrc_spring and friction into qfrc_damper."""
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_dof

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    efm_con_stride: int,
    # Data in:
    contact_worldid_in: wp.array[int],
    # In:
    efm_con_dof_in: wp.array2d[int],
    efm_con_val_in: wp.array2d[float],
    efm_con_force_in: wp.array[float],
    efm_con_nnz_in: wp.array[int],
    # Data out:
    qfrc_spring_out: wp.array2d[float],
    qfrc_damper_out: wp.array2d[float],
  ):
    rowid = wp.tid()
    nnz = efm_con_nnz_in[rowid]
    if nnz == 0:
      return
    f = efm_con_force_in[rowid]
    if f == float(0.0):
      return
    worldid = contact_worldid_in[rowid // efm_con_stride]
    is_normal = (rowid % efm_con_stride) == 0
    for a in range(nnz):
      dof = efm_con_dof_in[rowid, a]
      val = efm_con_val_in[rowid, a]
      if is_normal:
        wp.atomic_add(qfrc_spring_out, worldid, dof, f * val)
      else:
        wp.atomic_add(qfrc_damper_out, worldid, dof, f * val)

  return kernel


@event_scope
def passive(m: Model, d: Data, efm_con: Optional[tuple] = None):
  """Adds all passive forces."""
  dsbl_spring = m.opt.disableflags & DisableBit.SPRING
  dsbl_damper = m.opt.disableflags & DisableBit.DAMPER

  if dsbl_spring and dsbl_damper:
    d.qfrc_spring.zero_()
    d.qfrc_damper.zero_()
    d.qfrc_gravcomp.zero_()
    d.qfrc_fluid.zero_()
    d.qfrc_passive.zero_()
    return

  wp.launch(
    _spring_damper_dof_passive,
    dim=(d.nworld, m.njnt),
    inputs=[
      m.opt.disableflags,
      m.qpos_spring,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.jnt_actuatorid,
      m.jnt_plasticadr,
      m.jnt_stiffness,
      m.jnt_stiffnesspoly,
      m.dof_damping,
      m.dof_dampingpoly,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_damping,
      m.actuator_dampingpoly,
      m.actuator_gear,
      d.qpos,
      d.qvel,
      d.plastic,
    ],
    outputs=[d.qfrc_spring, d.qfrc_damper],
  )

  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _spring_damper_tendon_passive(m.max_ten_J_rownnz if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.tendon_type,
      m.tendon_actuatorid,
      m.tendon_plasticadr,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.tendon_stiffness,
      m.tendon_stiffnesspoly,
      m.tendon_damping,
      m.tendon_dampingpoly,
      m.tendon_lengthspring,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_damping,
      m.actuator_dampingpoly,
      m.actuator_gear,
      d.plastic,
      d.ten_J,
      d.ten_length,
      d.ten_velocity,
      dsbl_spring,
      dsbl_damper,
    ],
    outputs=[
      d.qfrc_spring,
      d.qfrc_damper,
    ],
  )

  if not (dsbl_spring and dsbl_damper):
    wp.launch(
      _spring_damper_flexedge_passive(m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexedge),
      inputs=[
        m.flexedge_length0,
        m.flex_edgestiffness,
        m.flex_edgedamping,
        m.flexedge_rigid,
        m.flexedge_J_rownnz,
        m.flexedge_J_rowadr,
        m.flexedge_J_colind,
        m.flex_edgeflexid,
        d.flexedge_J,
        d.flexedge_length,
        d.flexedge_velocity,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        d.qfrc_spring,
        d.qfrc_damper,
      ],
    )
    if m.nflexrodhinge > 0:
      eval_rod_chains(m, d)
      wp.launch(
        _flex_rod_bending(m.nv if det_atomics else 0, det_atomics),
        dim=(d.nworld, m.nflexrodhinge),
        inputs=[
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.body_simple,
          m.jnt_dofadr,
          m.dof_parentid,
          m.flex_vertadr,
          m.flex_vertnum,
          m.flex_edgenum,
          m.flex_plasticadr,
          m.flex_plasticmode,
          m.flex_vertbodyid,
          m.flex_bending,
          m.flex_damping,
          m.flex_rodhinge_map,
          m.flex_rod_has_twist,
          m.flex_rod_root_clamped,
          m.flex_rod_tail_clamped,
          m.flex_rod_hingeadr,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_vert,
          m.flex_rodedge_jnt,
          d.qvel,
          d.plastic,
          d.subtree_com,
          d.cdof,
          d.flexvert_xpos,
          d.cvel,
          d.flex_rod_chain_ok,
          d.flex_rodhinge_g,
          d.flex_rodhinge_Wd,
          d.flex_rodedge_grad,
          d.flex_rodedge_frc,
          d.flex_rod_end_torque,
          dsbl_spring,
          dsbl_damper,
        ],
        outputs=[d.qfrc_spring, d.qfrc_damper],
      )

  flex_spring_body_force = None
  flex_damper_body_force = None
  if m.nflex > 0:
    flex_spring_body_force = wp.zeros((d.nworld, m.nbody), dtype=wp.spatial_vector, device=d.qfrc_spring.device)
    flex_damper_body_force = wp.zeros((d.nworld, m.nbody), dtype=wp.spatial_vector, device=d.qfrc_spring.device)

  if not dsbl_spring or not dsbl_damper:
    wp.launch(
      _flex_elasticity(det_atomics),
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.opt.timestep,
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_elemadr,
        m.flex_elemdataadr,
        m.flex_stiffnessadr,
        m.flex_elemedgeadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_vertbodyid,
        m.flex_elem,
        m.flex_elemedge,
        m.flexedge_length0,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_elemflexid,
        d.plastic,
        d.xipos,
        d.flexvert_xpos,
        d.flexedge_length,
        d.flexedge_velocity,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        flex_spring_body_force,
        flex_damper_body_force,
      ],
    )

    wp.launch(
      _flex_bending(det_atomics),
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_edgenum,
        m.flex_elemadr,
        m.flex_elemnum,
        m.flex_elemdataadr,
        m.flex_elemedgeadr,
        m.flex_bendingadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_vertbodyid,
        m.flex_edge,
        m.flex_edgeflap,
        m.flex_elem,
        m.flex_elemedge,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.flex_elemflexid,
        d.plastic,
        d.xipos,
        d.subtree_com,
        d.flexvert_xpos,
        d.cvel,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        flex_spring_body_force,
        flex_damper_body_force,
      ],
    )
    wp.launch(
      _flex_cage_stretch(det_atomics),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_edgeequality,
        m.flex_rigid,
        m.flex_cageelemadr,
        m.flex_cageedgeadr,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedgelen0,
        m.flex_cageelemflexid,
        d.plastic,
        d.xipos,
        d.subtree_com,
        d.cvel,
        d.flexnode_xpos,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        flex_spring_body_force,
        flex_damper_body_force,
      ],
    )
    wp.launch(
      _flex_cage_bending(det_atomics),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_bendingadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.flex_cageelemadr,
        m.flex_cageelemnum,
        m.flex_cageedgeadr,
        m.flex_cageedgenum,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedge,
        m.flex_cageedgeflap,
        m.flex_cageelemflexid,
        d.plastic,
        d.xipos,
        d.subtree_com,
        d.cvel,
        d.flexnode_xpos,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        flex_spring_body_force,
        flex_damper_body_force,
      ],
    )

  gravity_enabled = not (m.opt.disableflags & DisableBit.GRAVITY)
  if gravity_enabled:
    wp.launch(
      _gravity_force,
      dim=(d.nworld, m.nv),
      inputs=[
        m.opt.gravity,
        m.body_parentid,
        m.body_rootid,
        m.body_mass,
        m.body_gravcomp,
        m.dof_bodyid,
        m.body_subtreenum,
        m.body_isdofancestor,
        d.xipos,
        d.subtree_com,
        d.cdof,
      ],
      outputs=[d.qfrc_gravcomp],
    )
  else:
    d.qfrc_gravcomp.zero_()

  # Launch passive interp kernel for interpolated flex (trilinear/quadratic)
  if m.nflex and m.nflexintcell > 0:
    displ_scratch = wp.empty((d.nworld, m.nflexintcell, FLEX_INTERP_MAX_NODES), dtype=wp.vec3)
    vel_corot_scratch = wp.empty((d.nworld, m.nflexintcell, FLEX_INTERP_MAX_NODES), dtype=wp.vec3)
    wp.launch(
      _flex_passive_interp(det_atomics),
      dim=(d.nworld, m.nflexintcell),
      inputs=[
        m.nflex,
        m.body_rootid,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_nodebodyid,
        m.flex_node,
        m.flex_node0,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_edgeequality,
        m.flex_centered,
        m.flex_cell_map,
        d.plastic,
        d.xipos,
        d.subtree_com,
        d.cvel,
        d.flexnode_xpos,
        dsbl_spring,
        dsbl_damper,
      ],
      outputs=[
        flex_spring_body_force,
        flex_damper_body_force,
        displ_scratch,
        vel_corot_scratch,
      ],
    )

  if m.nflex > 0:
    if not dsbl_spring:
      support.apply_ft(m, d, flex_spring_body_force, d.qfrc_spring, True)
    if not dsbl_damper:
      support.apply_ft(m, d, flex_damper_body_force, d.qfrc_damper, True)
    if m.has_flex_snh and not dsbl_damper:
      flex_hessian(m, d)
      flex_stretch_mul(
        m,
        d,
        d.qfrc_damper,
        d.qvel,
        s1_in=0.0,
        s2_in=-1.0,
        use_timestep=False,
        snh_only=True,
      )
    if m.opt.integrator == IntegratorType.DISCRETE and flex_passive_contact(m):
      if efm_con is None:
        efm_con_dof, efm_con_val, _, efm_con_force, efm_con_nnz = build_efm_contact(m, d, rebuild=True)
      else:
        efm_con_dof, efm_con_val, _, efm_con_force, efm_con_nnz = efm_con[:5]
      wp.launch(
        _eff_contact_force(m.efm_con_max_dof if det_atomics else 0, det_atomics),
        dim=m.efm_con_stride * d.naconmax,
        inputs=[
          m.efm_con_stride,
          d.contact.worldid,
          efm_con_dof,
          efm_con_val,
          efm_con_force,
          efm_con_nnz,
        ],
        outputs=[d.qfrc_spring, d.qfrc_damper],
      )

  if m.has_fluid:
    _fluid(m, d)

  d.qfrc_adhesion.zero_()
  if m.flg_adhesion and (not (m.opt.disableflags & DisableBit.CONTACT)) and m.nv > 0:
    wp.launch(
      _qfrc_adhesion(m.nv if det_atomics else 0, det_atomics),
      dim=d.naconmax,
      inputs=[
        m.body_parentid,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.dof_bodyid,
        m.geom_bodyid,
        m.body_isdofancestor,
        d.subtree_com,
        d.cdof,
        d.contact.pos,
        d.contact.frame,
        d.contact.geom,
        d.contact.worldid,
        d.contact.adhesion,
        d.nacon,
      ],
      outputs=[
        d.qfrc_adhesion,
      ],
    )

  wp.launch(
    _qfrc_passive_kernel(m.has_fluid, m.flg_adhesion, gravity_enabled),
    dim=(d.nworld, m.nv),
    inputs=[
      m.jnt_actgravcomp,
      m.dof_jntid,
      d.qfrc_spring,
      d.qfrc_damper,
      d.qfrc_gravcomp,
      d.qfrc_fluid,
      d.qfrc_adhesion,
    ],
    outputs=[
      d.qfrc_passive,
    ],
  )

  if m.callback.passive:
    m.callback.passive(m, d)
