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

import copy
import dataclasses
import warnings
from typing import Any, Optional, Sequence

import mujoco
import numpy as np
import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import history
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import sleep
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src import util_pkg
from mujoco.mjx.third_party.mujoco_warp._src import warp_util

wp.set_module_options({"default_grid_stride": False})

# MuJoCo contact exclusion flags (mjdata.h):
# 0: include, 1: in gap, 2: fused, 3: no dofs.
CONTACT_EXCLUDE_INCLUDE = 0
CONTACT_EXCLUDE_GAP = 1

# kinematics lanes: most lanes of a subtree that share a thread block, and the group size that
# small subtrees are packed into
_KINEMATICS_LANES_CHUNK = 256
_KINEMATICS_LANES_GROUP = 32

# the lookup scans sys.path, so do it once
# TODO(team): remove once mujoco >= 4.1.1 is required.
_MUJOCO_4_1_1 = util_pkg.check_version("mujoco>=4.1.1")
# TODO(team): remove once mujoco >= 4.2.1 is required.
_MUJOCO_4_2_1 = util_pkg.check_version("mujoco>=4.2.1")


def _create_array(data: Any, spec, sizes: dict[str, int], batch_size: int = 1) -> wp.array | None:
  """Creates a warp array and populates it with data.

  The array shape is determined by a field spec referencing MjModel / MjData array sizes.
  """
  spec_shape = getattr(spec, "shape", (0,))
  if spec_shape == (0,):
    if data is None:
      return None
    return wp.array(np.array(data), dtype=spec.dtype)

  shape = tuple(
    batch_size
    if dim == "*"
    else (int(dim) if isinstance(dim, str) and dim.isdigit() else (sizes[dim] if isinstance(dim, str) else dim))
    for dim in spec_shape
  )

  is_batched = spec_shape[0] in ("*", "nworld")

  if data is None:
    array = wp.zeros(shape, dtype=spec.dtype)
  else:
    data = np.array(data)
    if is_batched and shape[0] != 1:
      target_shape = shape + getattr(spec.dtype, "_shape_", ())
      if data.shape != target_shape:
        tail_shape = target_shape[1:]
        if data.size == np.prod(tail_shape):
          data = data.reshape(tail_shape)
        data = np.broadcast_to(data, target_shape).copy()
    array = wp.array(data, dtype=spec.dtype, shape=shape)

  return array


def _create_constraint(
  mjm,
  nworld: int,
  njmax: int,
  sizes: dict,
  mjd=None,
) -> types.Constraint:
  """Construct a types.Constraint with standard and island local fields allocated properly."""
  efc_kwargs = {"J_rownnz": None, "J_rowadr": None, "J_colind": None, "J": None}
  sparse = is_sparse(mjm)
  # The JTDAJ block list is only consumed by the sparse Newton Hessian assembly (JTDACJ_sparse).
  jtdaj_active = sparse and mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON

  efc_D_src = mjd.efc_D if mjd is not None else None
  efc_aref_src = mjd.efc_aref if mjd is not None else None
  if mjd is not None and mjd.nefc > 0 and mjm.opt.integrator == mujoco.mjtIntegrator.mjINT_DISCRETE:
    mjm_tmp = copy.copy(mjm)
    mjm_tmp.opt.disableflags |= (
      mujoco.mjtDisableBit.mjDSBL_SPRING | mujoco.mjtDisableBit.mjDSBL_DAMPER | mujoco.mjtDisableBit.mjDSBL_ACTUATION
    )
    mjm_tmp.opt.density = 0.0
    mjm_tmp.opt.viscosity = 0.0
    mjd_tmp = copy.copy(mjd)
    mujoco.mj_forwardSkip(mjm_tmp, mjd_tmp, mujoco.mjtStage.mjSTAGE_NONE, 1)
    if mjd_tmp.nefc == mjd.nefc:
      efc_D_src = mjd_tmp.efc_D
      efc_aref_src = mjd_tmp.efc_aref

  for f in dataclasses.fields(types.Constraint):
    if f.name in ("jtdaj_adr", "jtdaj_nrow"):
      efc_kwargs[f.name] = wp.empty((nworld, njmax if jtdaj_active else 0), dtype=int)
    elif f.name == "jtdaj_nblock":
      efc_kwargs[f.name] = wp.empty((nworld,), dtype=int)
    else:
      if f.name in efc_kwargs:
        continue

    if mjd is not None:
      shape = tuple(sizes[dim] if isinstance(dim, str) else dim for dim in f.type.shape)
      val = np.full(shape, -1 if f.name == "island" else 0, dtype=wp.dtype_to_numpy(f.type.dtype))
      if f.name == "D":
        val[:, : mjd.nefc] = np.tile(efc_D_src, (nworld, 1))
      elif f.name == "aref":
        val[:, : mjd.nefc] = np.tile(efc_aref_src, (nworld, 1))
      elif f.name in ("type", "id", "pos", "margin", "vel", "frictionloss", "force", "island"):
        val[:, : mjd.nefc] = np.tile(getattr(mjd, "efc_" + f.name), (nworld, 1))
      efc_kwargs[f.name] = wp.array(val, dtype=f.type.dtype)
    else:
      efc_kwargs[f.name] = _create_array(None, f.type, sizes)

  return types.Constraint(**efc_kwargs)


def _jtdaj_groups(mjm: mujoco.MjModel, mjd: mujoco.MjData, dof_friction: bool = False) -> tuple[np.ndarray, np.ndarray]:
  """Group loaded efc rows into JTDAJ blocks: maximal runs sharing (efc_type, efc_id).

  MuJoCo lays each constraint's rows out contiguously, so this reproduces the block list
  make_constraint builds in-kernel. Returns block start rows (adr) and lengths (nrow).
  The edge rows of a flex equality share an efc_id but are each their own block.
  DOF friction rows get no block, matching make_constraint, unless dof_friction.
  """
  nefc = mjd.nefc
  if nefc == 0:
    return np.zeros(0, dtype=int), np.zeros(0, dtype=int)
  etype = mjd.efc_type[:nefc]
  eid = mjd.efc_id[:nefc]
  is_eq = etype == mujoco.mjtConstraint.mjCNSTR_EQUALITY
  is_flex_eq = np.zeros(nefc, dtype=bool)
  is_flex_eq[is_eq] = mjm.eq_type[eid[is_eq]] == mujoco.mjtEq.mjEQ_FLEX
  boundary = np.ones(nefc, dtype=bool)
  boundary[1:] = (etype[1:] != etype[:-1]) | (eid[1:] != eid[:-1]) | is_flex_eq[1:]
  adr = np.flatnonzero(boundary)
  nrow = np.diff(np.append(adr, nefc))
  if dof_friction:
    return adr, nrow
  keep = (etype[adr] != mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF) & (etype[adr] != int(types.ConstraintType.FRICTION_CAPSTAN))
  return adr[keep], nrow[keep]


def _dense_J_supports(mjm: mujoco.MjModel, mjd: mujoco.MjData):
  """Each block's rows and the union of their nonzero columns, DOF friction rows included."""
  dense_J = mjd.efc_J.reshape((mjd.nefc, -1))
  cap_type = int(types.ConstraintType.FRICTION_CAPSTAN)
  has_cap = _capstan_sizes(mjm)["ncapblock"] > 0
  for start, nrow in zip(*_jtdaj_groups(mjm, mjd, dof_friction=True)):
    if has_cap and int(mjd.efc_type[start]) == cap_type:
      tenid = int(mjm.cap_tendonid[int(mjd.efc_id[start])])
      ta = int(mjm.ten_J_rowadr[tenid])
      rn = int(mjm.ten_J_rownnz[tenid])
      yield start, nrow, np.asarray(mjm.ten_J_colind[ta : ta + rn], dtype=np.int32)
    else:
      yield start, nrow, np.flatnonzero(np.any(dense_J[start : start + nrow] != 0.0, axis=0))


def _dense_J_to_sparse(
  mjd: mujoco.MjData,
  supports: list,
  rownnz: np.ndarray,
  rowadr: np.ndarray,
  colind: np.ndarray,
  J: np.ndarray,
):
  """Sparse rows of MuJoCo's dense efc_J; the rows of each JTDAJ block share one support.

  The sparse JTDAJ reads every row of a block at the support of its first row, so zeros within
  the block's support are kept (mju_dense2sparse would drop them per row).
  """
  dense_J = mjd.efc_J.reshape((mjd.nefc, -1))
  adr = 0
  for start, nrow, cols in supports:
    for row in range(start, start + nrow):
      rownnz[row] = cols.size
      rowadr[row] = adr
      colind[adr : adr + cols.size] = cols
      J[adr : adr + cols.size] = dense_J[row, cols]
      adr += cols.size


def _mesh_hull_blocks(mjm: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
  """Packs 4-wide SoA hull edge blocks from mesh_graph, as the MuJoCo compiler does.

  Each hull vertex owns a [start, end) range of blocks holding up to 4 neighbors, stored as
  (x0..3, y0..3, z0..3) with tail lanes padded by the owner vertex.
  """
  hullvertadr = np.full(mjm.nmesh, -1, dtype=np.int32)
  hullblk, edge_vert, edge_id = [], [], []
  for i in range(mjm.nmesh):
    graphadr = mjm.mesh_graphadr[i]
    if graphadr < 0 or mjm.mesh_vertnum[i] < 10:  # mjMESH_HILLCLIMB_MIN
      continue
    graph = mjm.mesh_graph[graphadr:]
    numvert = graph[0]
    vert_edgeadr = graph[2 : 2 + numvert]
    vert_globalid = graph[2 + numvert : 2 + 2 * numvert]
    edge_localid = graph[2 + 2 * numvert :]
    vert = mjm.mesh_vert[mjm.mesh_vertadr[i] :]
    hullvertadr[i] = len(hullblk)
    for v in range(numvert):
      e0 = vert_edgeadr[v]
      deg = 0
      while edge_localid[e0 + deg] >= 0:
        deg += 1
      nblk = (deg + 3) // 4
      ids = np.full(4 * nblk, v, dtype=np.int32)
      ids[:deg] = edge_localid[e0 : e0 + deg]
      ids = ids.reshape(nblk, 4)
      hullblk.append((len(edge_id), len(edge_id) + nblk))
      edge_id.extend(ids)
      edge_vert.extend(vert[vert_globalid[ids]].transpose(0, 2, 1).reshape(nblk, 12))
  return (
    hullvertadr,
    np.array(hullblk, dtype=np.int32).reshape(-1, 2),
    np.array(edge_vert, dtype=np.float32).reshape(-1, 12),
    np.array(edge_id, dtype=np.int32).reshape(-1, 4),
  )


def _flex_has_stiffness(mjm: mujoco.MjModel, f: int) -> bool:
  """Whether flex f has a nonzero stretch stiffness record, see mj_flexHasStiffness."""
  adr = int(mjm.flex_stiffnessadr[f])
  if adr < 0:
    return False
  order = int(mjm.flex_interp[f])
  if order < 0:
    cx, cy, cz = int(mjm.flex_cellnum[f, 0]), int(mjm.flex_cellnum[f, 1]), int(mjm.flex_cellnum[f, 2])
    nelem = 4 * (cx * cy + cy * cz + cx * cz)
    return any(mjm.flex_stiffness[adr + 21 * t] != 0 for t in range(nelem))
  if order == 0:
    return bool(mjm.flex_stiffness[adr] != 0)
  cx, cy, cz = mjm.flex_cellnum[f]
  npe = (order + 1) ** 3
  nelem = int(cx) * int(cy) * int(cz)
  stride = 9 * npe * npe
  return any(mjm.flex_stiffness[adr + e * stride] != 0 for e in range(nelem))


def _get_nflexintcell(mjm: mujoco.MjModel) -> int:
  nflexintcell = 0
  if mjm.nflex > 0:
    for fi in range(mjm.nflex):
      order = int(mjm.flex_interp[fi])
      if order <= 0 or mjm.flex_edgeequality[fi] == 3 or not _flex_has_stiffness(mjm, fi):
        continue
      cx, cy, cz = (int(x) for x in mjm.flex_cellnum[fi])
      nflexintcell += cx * cy * cz
  return nflexintcell


def _flex_body_simple(mjm: mujoco.MjModel, body: int) -> bool:
  b = int(mjm.body_weldid[body])
  if mjm.body_dofnum[b] != 3 or mjm.body_jntnum[b] != 3:
    return False
  if mjm.body_dofnum[mjm.body_weldid[mjm.body_parentid[b]]] != 0:
    return False
  jadr = int(mjm.body_jntadr[b])
  for j in range(3):
    if mjm.jnt_type[jadr + j] != mujoco.mjtJoint.mjJNT_SLIDE:
      return False
    for k in range(3):
      target = 1.0 if j == k else 0.0
      if abs(float(mjm.jnt_axis[jadr + j, k]) - target) > types.MJ_MINVAL:
        return False
  return True


def _flex_simple(mjm: mujoco.MjModel, f: int) -> bool:
  if mjm.flex_interp[f] < 0:
    bodyids = mjm.flex_nodebodyid[int(mjm.flex_nodeadr[f]) : int(mjm.flex_nodeadr[f] + mjm.flex_nodenum[f])]
  else:
    bodyids = mjm.flex_vertbodyid[int(mjm.flex_vertadr[f]) : int(mjm.flex_vertadr[f] + mjm.flex_vertnum[f])]
  for bodyid in bodyids:
    bodyid = int(bodyid)
    if bodyid < 0:
      continue
    b = int(mjm.body_weldid[bodyid])
    if mjm.body_dofnum[b] != 0 and not _flex_body_simple(mjm, b):
      return False
  return True


def _eff_flex_stiff_possible(mjm: mujoco.MjModel, f: int) -> bool:
  """Whether flex f contributes elastic stiffness to the metric, see mj_effFlexStiffPossible."""
  if mjm.flex_rigid[f]:
    return False
  badr = int(mjm.flex_bendingadr[f])
  if mjm.flex_dim[f] == 1:
    return badr >= 0
  if mjm.flex_edgeequality[f] != 3 and _flex_has_stiffness(mjm, f):
    return True
  if badr < 0:
    return False
  if mjm.flex_dim[f] == 2 and mjm.flex_interp[f] == 0:
    start = badr + int(mjm.flex_edgenum[f])
    end = start + types.SHELL_BEND_SIZE * int(mjm.flex_elemnum[f])
    return bool(np.any(mjm.flex_bending[start:end] != 0))
  if mjm.flex_interp[f] < 0:
    cx, cy, cz = int(mjm.flex_cellnum[f, 0]), int(mjm.flex_cellnum[f, 1]), int(mjm.flex_cellnum[f, 2])
    nq = 2 * (cx * cy + cy * cz + cx * cz)
    start = badr + 3 * nq
    end = start + types.SHELL_BEND_SIZE * (2 * nq)
    return bool(np.any(mjm.flex_bending[start:end] != 0))
  end = mjm.nflexbending
  for g in range(f + 1, mjm.nflex):
    if mjm.flex_bendingadr[g] >= 0:
      end = int(mjm.flex_bendingadr[g])
      break
  return bool(np.any(mjm.flex_bending[badr:end] != 0))


def _flex_interp_assemblable(mjm: mujoco.MjModel) -> bool:
  """Whether volumetric interpolated flex stiffness can assemble into efm_K."""
  for fi in range(mjm.nflex):
    if mjm.flex_interp[fi] > 0:
      if not mjm.flex_rigid[fi] and mjm.flex_edgeequality[fi] != 3 and _flex_has_stiffness(mjm, fi):
        nodeadr = int(mjm.flex_nodeadr[fi])
        for n in range(int(mjm.flex_nodenum[fi])):
          nid = int(mjm.flex_nodebodyid[nodeadr + n])
          if nid < 0:
            continue
          bid = int(mjm.body_weldid[nid])
          dofnum = int(mjm.body_dofnum[bid])
          if dofnum != 0 and (int(mjm.body_simple[bid]) != 2 or dofnum != 3):
            return False
  return True


def _is_open_rod_chain(mjm: mujoco.MjModel, fi: int) -> tuple[bool, int]:
  """Returns (is_open_chain, nhinge) for single-hinge open 1D rod flex `fi`."""
  bendingadr = int(mjm.flex_bendingadr[fi])
  if mjm.flex_dim[fi] != 1 or mjm.flex_interp[fi] != 0 or bendingadr < 0:
    return False, 0
  nhinge = int(mjm.flex_bending[bendingadr])
  if nhinge <= 0:
    return False, 0
  records = mjm.flex_bending[bendingadr + 1 : bendingadr + 1 + 10 * nhinge].reshape(nhinge, 10)
  if (records[:, 3] >= 0).any():
    return False, 0
  for h in range(1, nhinge):
    if int(records[h, 0]) != int(records[h - 1, 1]) or int(records[h, 1]) != int(records[h - 1, 2]):
      return False, 0
  if int(records[-1, 1]) == int(records[0, 0]) or int(records[-1, 2]) == int(records[0, 0]):
    return False, 0
  return True, nhinge


def _get_nflexrod_counts(mjm: mujoco.MjModel) -> tuple[int, int]:
  """Returns (nflexrodhinge, nflexrodedge) across all flexes."""
  nflexrodhinge = 0
  nflexrodedge = 0
  for fi in range(mjm.nflex):
    bendingadr = int(mjm.flex_bendingadr[fi])
    if mjm.flex_dim[fi] == 1 and mjm.flex_interp[fi] == 0 and not mjm.flex_rigid[fi] and bendingadr >= 0:
      nhinge = int(mjm.flex_bending[bendingadr])
      if nhinge > 0:
        nflexrodhinge += nhinge
    is_open, nhinge_open = _is_open_rod_chain(mjm, fi)
    if is_open:
      nflexrodedge += nhinge_open + 1
  return nflexrodhinge, nflexrodedge


def _mjm_rod_vert_elems(mjm: mujoco.MjModel, fi: int) -> list[int]:
  """Element of 1D flex `fi` incident to each local vertex, or -1; matches mj_rodVertElem.

  A chain vertex maps to the element of the chain edge leaving it (the last edge at the far end),
  any other vertex to the first element containing it. O(nvert + nelem) via lookup tables.
  """
  nvert = int(mjm.flex_vertnum[fi])
  elemnum = int(mjm.flex_elemnum[fi])
  res = [-1] * nvert
  if mjm.flex_dim[fi] != 1 or elemnum <= 0:
    return res
  ed_base = int(mjm.flex_elemdataadr[fi])
  elem = [(int(mjm.flex_elem[ed_base + 2 * e]), int(mjm.flex_elem[ed_base + 2 * e + 1])) for e in range(elemnum)]
  first_elem = {}
  pair_elem = {}
  for e, (ev0, ev1) in enumerate(elem):
    first_elem.setdefault(ev0, e)
    first_elem.setdefault(ev1, e)
    pair_elem.setdefault((min(ev0, ev1), max(ev0, ev1)), e)

  chain = []
  bendingadr = int(mjm.flex_bendingadr[fi])
  if bendingadr >= 0:
    nhinge = int(mjm.flex_bending[bendingadr])
    if nhinge > 0 and mjm.flex_bending[bendingadr + 1 + 3] < 0:
      chain = [int(mjm.flex_bending[bendingadr + 1 + 10 * h]) for h in range(nhinge)]
      chain += [int(mjm.flex_bending[bendingadr + 1 + 10 * (nhinge - 1) + 1 + i]) for i in range(2)]
  chain_index = {}
  for j, cv in enumerate(chain):
    chain_index.setdefault(cv, j)

  for v in range(nvert):
    k = v if (v < len(chain) and chain[v] == v) else chain_index.get(v, -1)
    if k >= 0:
      c = min(k, len(chain) - 2)
      c0, c1 = chain[c], chain[c + 1]
      if c < elemnum and set(elem[c]) == {c0, c1}:
        res[v] = c
        continue
      e = pair_elem.get((min(c0, c1), max(c0, c1)), -1)
      if e >= 0:
        res[v] = e
        continue
    res[v] = first_elem.get(v, -1)
  return res


def _efm_flex_flags(mjm: mujoco.MjModel) -> tuple[np.ndarray, bool, bool, bool, int]:
  """Computes flex assemblability and general effective-metric CSR flags."""
  # simple flexes: every vertex body is world-welded or a 3-slide (x, y, z) body on a static parent
  flex_simple = np.array([_flex_simple(mjm, f) for f in range(mjm.nflex)], dtype=bool)
  # non-simple vertex and shell-cage flexes with elastic stiffness (mj_effFlexStiffPossible)
  has_non_simple_flex = bool(
    mjm.nflex > 0
    and any(mjm.flex_interp[f] <= 0 and not flex_simple[f] and _eff_flex_stiff_possible(mjm, f) for f in range(mjm.nflex))
  )
  # volumetric interpolated flexes assemble into efm_K only if every node body is a 3-DOF slider
  flex_interp_assemblable = _flex_interp_assemblable(mjm)

  # Newton needs the general (ancestor-Jacobian) efm_K CSR if any flex is
  # non-simple or non-assemblable.
  efm_general_csr = bool(
    mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON and (has_non_simple_flex or not flex_interp_assemblable)
  )
  # Longest DOF chain (body DOFs plus ancestors) among stiffness-carrying flex
  # bodies, sizing CSR rows.
  efm_max_chain = 1
  if efm_general_csr:
    # collect welded bodies that carry flex stiffness
    participating = set()
    for fi in range(mjm.nflex):
      if mjm.flex_rigid[fi]:
        continue
      if mjm.flex_interp[fi] > 0:
        if mjm.flex_edgeequality[fi] != 3 and _flex_has_stiffness(mjm, fi):
          nodeadr = int(mjm.flex_nodeadr[fi])
          for n in range(int(mjm.flex_nodenum[fi])):
            bid = int(mjm.flex_nodebodyid[nodeadr + n])
            if bid >= 0:
              participating.add(int(mjm.body_weldid[bid]))
      elif mjm.flex_interp[fi] < 0:
        if _eff_flex_stiff_possible(mjm, fi):
          nodeadr = int(mjm.flex_nodeadr[fi])
          for n in range(int(mjm.flex_nodenum[fi])):
            bid = int(mjm.flex_nodebodyid[nodeadr + n])
            if bid >= 0:
              participating.add(int(mjm.body_weldid[bid]))
      elif _eff_flex_stiff_possible(mjm, fi):
        vertadr = int(mjm.flex_vertadr[fi])
        for v in range(int(mjm.flex_vertnum[fi])):
          bid = int(mjm.flex_vertbodyid[vertadr + v])
          if bid >= 0:
            participating.add(int(mjm.body_weldid[bid]))
    # walk dof_parentid from each body's last DOF to the root to count its chain length
    for b in participating:
      if mjm.body_dofnum[b] > 0:
        cnt = 0
        d_idx = int(mjm.body_dofadr[b] + mjm.body_dofnum[b] - 1)
        while d_idx >= 0:
          cnt += 1
          d_idx = int(mjm.dof_parentid[d_idx])
        if cnt > efm_max_chain:
          efm_max_chain = cnt

  return flex_simple, has_non_simple_flex, flex_interp_assemblable, efm_general_csr, efm_max_chain


def _rod_twist_chain_dofs(
  mjm: mujoco.MjModel,
  flex_rod_has_twist: np.ndarray,
  flex_rod_edgeadr: np.ndarray,
  flex_rod_edgenum: np.ndarray,
  flex_rodedge_jnt: np.ndarray,
) -> tuple[bool, set[int]]:
  """Returns (all_exact, twist_dofs) matching _eff_twist_solve eligibility."""
  all_exact = True
  twist_dofs: set[int] = set()
  for fi in range(mjm.nflex):
    if mjm.flex_rigid[fi] or not flex_rod_has_twist[fi]:
      continue
    b_adr = int(mjm.flex_bendingadr[fi])
    if b_adr < 0 or int(mjm.flex_bending[b_adr]) <= 0:
      continue
    eadr = int(flex_rod_edgeadr[fi])
    nedge = int(flex_rod_edgenum[fi])
    e0 = -1
    e1 = -2
    chain_ok = True
    chain_dofs: list[int] = []
    for e in range(nedge):
      jnt = int(flex_rodedge_jnt[eadr + e])
      dof = int(mjm.jnt_dofadr[jnt]) if jnt >= 0 else -1
      if dof < 0:
        if e0 >= 0 and e1 < e0:
          e1 = e - 1
        continue
      if e1 >= e0 and e0 >= 0:
        chain_ok = False
        break
      if e0 < 0:
        e0 = e
      if int(mjm.M_rownnz[dof]) != 1 or int(mjm.tree_dofnum[mjm.dof_treeid[dof]]) != 1:
        chain_ok = False
        break
      chain_dofs.append(dof)
    if e0 < 0 or not chain_ok:
      all_exact = False
      continue
    twist_dofs.update(chain_dofs)
  return all_exact, twist_dofs


def _get_efm_data(
  mjm: mujoco.MjModel,
  efm_general_csr: bool,
  flex_interp_assemblable: bool,
) -> mujoco.MjData | None:
  """Runs position kinematics under discrete integrator on a temp MjData for flex stiffness."""
  if mjm.nflex == 0:
    return None
  mjm_tmp = copy.copy(mjm)
  mjm_tmp.opt.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
  mjm_tmp.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
  mjm_tmp.opt.noslip_iterations = 0
  mjm_tmp.opt.enableflags &= ~(int(mujoco.mjtEnableBit.mjENBL_SLEEP) | int(mujoco.mjtEnableBit.mjENBL_IPC))
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if _MUJOCO_4_1_1 and mjm_tmp.nflex > 0:
    mjm_tmp.flex_ipc[:] = 0
  mjm_tmp.opt.disableflags &= ~(
    int(mujoco.mjtDisableBit.mjDSBL_ISLAND) | int(mujoco.mjtDisableBit.mjDSBL_SPRING) | int(mujoco.mjtDisableBit.mjDSBL_DAMPER)
  )
  # Skip collision and constraints; efm_K/efm_dofid/efm_L do not depend on them.
  mjm_tmp.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
  mjm_tmp.flex_edgestiffness[:] = 0.0
  mjm_tmp.flex_edgedamping[:] = 0.0
  if not efm_general_csr:
    if mjm_tmp.nflexvert > 0:
      mjm_tmp.flex_vertbodyid[:] = np.where(
        mjm_tmp.flex_vertbodyid >= 0, mjm_tmp.body_weldid[mjm_tmp.flex_vertbodyid], mjm_tmp.flex_vertbodyid
      )
    if mjm_tmp.nflexnode > 0:
      mjm_tmp.flex_nodebodyid[:] = np.where(
        mjm_tmp.flex_nodebodyid >= 0, mjm_tmp.body_weldid[mjm_tmp.flex_nodebodyid], mjm_tmp.flex_nodebodyid
      )
    for f in range(mjm_tmp.nflex):
      if mjm_tmp.flex_interp[f] > 0:
        if not flex_interp_assemblable:
          mjm_tmp.flex_rigid[f] = True
      elif not _flex_simple(mjm_tmp, f):
        mjm_tmp.flex_rigid[f] = True
  d = mujoco.MjData(mjm_tmp)
  mujoco.mj_fwdPosition(mjm_tmp, d)
  if (
    not efm_general_csr and mjm_tmp.nv > 0 and int(d.nefmdof) > 0 and (int(d.nefmL) <= 1 or float(d.efm_L[0]) not in (1.0, 2.0))
  ):
    active_stiff = [f for f in range(mjm_tmp.nflex) if not mjm_tmp.flex_rigid[f] and _eff_flex_stiff_possible(mjm_tmp, f)]
    if active_stiff and all(
      int(mjm_tmp.flex_dim[f]) == 1 and int(mjm_tmp.flex_interp[f]) == 0 and _flex_simple(mjm_tmp, f) for f in active_stiff
    ):
      mjm_tmp.opt.solver = mujoco.mjtSolver.mjSOL_CG
      mjm_tmp.opt.iterations = max(1, int(mjm_tmp.opt.iterations))
      mjm_tmp.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_WARMSTART) | int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
      d.qfrc_applied[:] = 1.0
      mujoco.mj_forwardSkip(mjm_tmp, d, mujoco.mjtStage.mjSTAGE_POS, 1)
  return d


def _get_efm_chol_info(mjm: mujoco.MjModel, efm_d: mujoco.MjData | None) -> dict:
  """Extracts 1D rod sparse blocked Cholesky layout and source index mappings from efm_d."""
  empty = {
    "active": False,
    "nefmL": 0,
    "nefmBT": 0,
    "L_dofid": np.zeros(0, dtype=np.int32),
    "L_rownnz": np.zeros(0, dtype=np.int32),
    "L_rowadr": np.zeros(0, dtype=np.int32),
    "L_colind": np.zeros(0, dtype=np.int32),
    "BT_adr": np.zeros(0, dtype=np.int32),
    "BT_row": np.zeros(0, dtype=np.int32),
    "BT_off": np.zeros(0, dtype=np.int32),
    "L_M_src": np.zeros(0, dtype=np.int32),
    "L_K_src": np.zeros(0, dtype=np.int32),
    "L_comp_adr": np.zeros(0, dtype=np.int32),
  }
  if efm_d is None or int(efm_d.nefmdof) <= 0 or int(efm_d.nefmL) <= 1 or float(efm_d.efm_L[0]) not in (1.0, 2.0):
    return empty

  active_stiff_flexes = [f for f in range(mjm.nflex) if not mjm.flex_rigid[f] and _eff_flex_stiff_possible(mjm, f)]
  if not active_stiff_flexes or not all(
    int(mjm.flex_dim[f]) == 1 and int(mjm.flex_interp[f]) == 0 and _flex_simple(mjm, f) for f in active_stiff_flexes
  ):
    return empty

  nb = int(efm_d.nefmdof)
  n = 3 * nb
  A = np.frombuffer(efm_d.efm_L[1:].tobytes(), dtype=np.int32)
  nL = int(A[0])
  if nL <= 0 or (nL - 6 * nb) < 0 or (nL - 6 * nb) % 9 != 0:
    return empty
  nBT = (nL - 6 * nb) // 9
  ints = 2 + 8 * nb + nL + 2 * nBT
  npack = (4 * ints + efm_d.efm_L.itemsize - 1) // efm_d.efm_L.itemsize
  if int(efm_d.nefmL) != 1 + npack + nL:
    return empty
  p = 1
  perm = A[p : p + nb].copy()
  if np.any((perm < 0) | (perm >= nb)):
    return empty
  p += nb
  L_rownnz = A[p : p + n].copy()
  p += n
  L_rowadr = A[p : p + n].copy()
  p += n
  L_colind = A[p : p + nL].copy()
  p += nL
  BT_adr = A[p : p + nb + 1].copy()
  p += nb + 1
  BT_row = A[p : p + nBT].copy()
  p += nBT
  BT_off = A[p : p + nBT].copy()

  dofid = np.asarray(efm_d.efm_dofid, dtype=np.int32)
  inv_perm = np.empty(nb, dtype=np.int32)
  inv_perm[perm] = np.arange(nb, dtype=np.int32)
  L_dofid = np.empty(n, dtype=np.int32)
  for r_blk in range(nb):
    base_dof = int(dofid[inv_perm[r_blk]])
    L_dofid[3 * r_blk] = base_dof
    L_dofid[3 * r_blk + 1] = base_dof + 1
    L_dofid[3 * r_blk + 2] = base_dof + 2

  covered_dof_to_r = np.full(mjm.nv, -1, dtype=np.int32)
  for r in range(n):
    covered_dof_to_r[L_dofid[r]] = r

  K_rownnz = np.asarray(efm_d.efm_K_rownnz, dtype=np.int32)
  K_rowadr = np.asarray(efm_d.efm_K_rowadr, dtype=np.int32)
  K_colind = np.asarray(efm_d.efm_K_colind, dtype=np.int32)

  L_M_src = np.full(nL, -1, dtype=np.int32)
  L_K_src = np.full(nL, -1, dtype=np.int32)
  mapped_lower_K = 0
  for r in range(n):
    row_dof = int(L_dofid[r])
    p_blk = r // 3
    m_start = int(mjm.M_rowadr[row_dof])
    m_end = m_start + int(mjm.M_rownnz[row_dof])
    m_cols = mjm.M_colind[m_start:m_end]
    k_start = int(K_rowadr[row_dof])
    k_end = k_start + int(K_rownnz[row_dof])
    k_cols = K_colind[k_start:k_end]
    l_start = int(L_rowadr[r])
    l_nnz = int(L_rownnz[r])
    for idx in range(l_start, l_start + l_nnz):
      c = int(L_colind[idx])
      col_dof = int(L_dofid[c])
      if c // 3 == p_blk:
        pos_m = int(np.searchsorted(m_cols, col_dof))
        if pos_m < len(m_cols) and int(m_cols[pos_m]) == col_dof:
          L_M_src[idx] = m_start + pos_m
      pos_k = int(np.searchsorted(k_cols, col_dof))
      if pos_k < len(k_cols) and int(k_cols[pos_k]) == col_dof:
        L_K_src[idx] = k_start + pos_k
        mapped_lower_K += 1

  total_lower_K = 0
  for row_dof in range(mjm.nv):
    knnz = int(K_rownnz[row_dof])
    if knnz == 0:
      continue
    r = int(covered_dof_to_r[row_dof])
    if r < 0:
      return empty
    k_start = int(K_rowadr[row_dof])
    for j in range(k_start, k_start + knnz):
      col_dof = int(K_colind[j])
      c = int(covered_dof_to_r[col_dof])
      if c < 0:
        return empty
      if c <= r:
        total_lower_K += 1

  if mapped_lower_K != total_lower_K:
    return empty

  # Verify column-subset and sortedness invariants relied on by _eff_chol_factor.
  for p_blk in range(nb):
    ra0 = int(L_rowadr[3 * p_blk])
    nob = int(L_rownnz[3 * p_blk]) - 1
    p_cols = L_colind[ra0 : ra0 + nob]
    if not np.all(p_cols[:-1] < p_cols[1:]):
      raise ValueError("efm_L row columns must be strictly increasing")
    p_blk_set = set(int(c) for c in p_cols[::3])
    for k in range(int(BT_adr[p_blk]), int(BT_adr[p_blk + 1])):
      off = int(BT_off[k])
      if off > 0:
        qa0 = int(L_rowadr[3 * int(BT_row[k])])
        q_cols = L_colind[qa0 : qa0 + off]
        if not np.all(q_cols[:-1] < q_cols[1:]):
          raise ValueError("efm_L ancestor columns must be strictly increasing")
        if not all(int(c) in p_blk_set for c in q_cols[::3]):
          raise ValueError("efm_L ancestor columns must be a subset of child columns")

  # Partition lower-triangular 3x3 blocks into independent contiguous components.
  min_col = np.array([int(L_colind[L_rowadr[3 * r_blk]]) // 3 for r_blk in range(nb)], dtype=np.int32)
  suf_min = np.minimum.accumulate(min_col[::-1])[::-1]
  cuts = [0] + [c for c in range(1, nb) if int(suf_min[c]) >= c] + [nb]
  L_comp_adr = np.array(cuts, dtype=np.int32)

  return {
    "active": True,
    "nefmL": nL,
    "nefmBT": nBT,
    "L_dofid": L_dofid,
    "L_rownnz": L_rownnz,
    "L_rowadr": L_rowadr,
    "L_colind": L_colind,
    "BT_adr": BT_adr,
    "BT_row": BT_row,
    "BT_off": BT_off,
    "L_M_src": L_M_src,
    "L_K_src": L_K_src,
    "L_comp_adr": L_comp_adr,
  }


def is_sparse(mjm: mujoco.MjModel) -> bool:
  if mjm.opt.jacobian == mujoco.mjtJacobian.mjJAC_AUTO:
    if mjm.nv > 32:
      return True
    else:
      return False
  else:
    return bool(mujoco.mj_isSparse(mjm))


def _m_blocks(mjm: mujoco.MjModel):
  """The (start, size) diagonal blocks of M: the kinematic trees, each a contiguous dof range.

  M couples a dof only with its tree ancestors, so its diagonal blocks are exactly the trees.
  (dof_simplenum is not used to classify blocks: it is a contiguous-suffix run-length, so it
  misses interspersed decoupled dofs; the M_rownnz coupling check in m_block_layout catches those.)
  """
  return [(int(adr), int(num)) for adr, num in zip(mjm.tree_dofadr, mjm.tree_dofnum) if num > 0]


def m_block_layout(mjm: mujoco.MjModel) -> dict:
  """Per-block dense/sparse layout for M's diagonal blocks.

  Blocks use scalar Cholesky through six DOFs, tile Cholesky through M_BLOCK_DENSE_MAX, and sparse
  LDL beyond that. Compact diagonal blocks also use the scalar path without allocating a factor.
  """
  nv = mjm.nv
  blocks = _m_blocks(mjm)
  dof_adr = np.full(nv, types.Q_LD_BLOCK_SPARSE, dtype=np.int32)
  scalar_tiles = {}
  gather_tiles = {}
  off = 0
  for start, size in blocks:
    last = start + size - 1
    madr = int(mjm.M_rowadr[start])
    nnz = int(mjm.M_rowadr[last] + mjm.M_rownnz[last] - madr)
    compact = nnz == size
    triangular = nnz == size * (size + 1) // 2

    if size <= types.M_BLOCK_SCALAR_MAX and (compact or triangular):
      scalar_tiles.setdefault(size, []).append(start)
      if compact:
        dof_adr[start : start + size] = types.Q_LD_BLOCK_COMPACT
      else:
        dof_adr[start : start + size] = off
        off += size * size
    elif size <= types.M_BLOCK_DENSE_MAX:
      gather_tiles.setdefault(size, []).append(start)
      dof_adr[start : start + size] = off
      off += size * size
  for starts in scalar_tiles.values():
    starts.sort(key=lambda start: dof_adr[start] >= 0)
  return {
    "total": off,
    "dof_adr": dof_adr,
    "scalar_tiles": scalar_tiles,
    "gather_tiles": gather_tiles,
    "has_sparse": bool(np.any(dof_adr == types.Q_LD_BLOCK_SPARSE)),
  }


def _lowest_common_ancestor(body_parentid: np.ndarray, body1: int, body2: int) -> int:
  """Returns the deepest body that is an ancestor of both bodies (0 if only the world is shared)."""
  while body1 != body2:
    if body1 > body2:
      body1 = body_parentid[body1]
    else:
      body2 = body_parentid[body2]
  return int(body1)


def _capstan_sizes(mjm: mujoco.MjModel) -> dict[str, int]:
  """Returns the capstan friction array sizes, zero for mujoco without capstan friction."""
  # TODO(team): remove once mujoco >= 4.2.0 is required. Checks the field rather than the version,
  # since both older and newer 4.2.0.dev* builds sort under 4.2.0.
  if not hasattr(mjm, "ncap"):
    return {"ncap": 0, "nJtenslip": 0, "ncapblock": 0}
  return {"ncap": mjm.ncap, "nJtenslip": mjm.nJtenslip, "ncapblock": int((mjm.tendon_capnum > 0).sum())}


def _has_flex_ipc(mjm: mujoco.MjModel) -> bool:
  """Returns True if any flex enables per-flex IPC contact."""
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  return bool(_MUJOCO_4_1_1 and mjm.nflex > 0 and np.any(mjm.flex_ipc != 0))


def _ipc_supported_mask(mjm: mujoco.MjModel) -> np.ndarray:
  """Returns boolean mask of flexes supported by MJWarp IPC."""
  if mjm.nflex == 0:
    return np.zeros(0, dtype=bool)
  return ((mjm.flex_dim == 2) & ((mjm.flex_interp == 0) | (mjm.flex_interp == 1))) | (
    (mjm.flex_dim == 3) & (mjm.flex_interp == 1) & (mjm.flex_shellnum > 0) & (mjm.flex_bvhadr >= 0)
  )


def _ipc_nsurf_tri(mjm: mujoco.MjModel) -> int:
  """Returns IPC surface triangle count across active supported IPC flexes (0 if IPC inactive)."""
  if mjm.nflex == 0:
    return 0
  is_global = bool(mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_IPC)
  has_per_flex = _has_flex_ipc(mjm)
  if not (is_global or has_per_flex):
    return 0
  mask = _ipc_supported_mask(mjm)
  if not is_global:
    mask = mask & (mjm.flex_ipc != 0)
  if not np.any(mask):
    return 0
  return int(mjm.flex_elemnum[mask & (mjm.flex_dim == 2)].sum() + mjm.flex_shellnum[mask & (mjm.flex_dim == 3)].sum())


def _check_capstan(mjm: mujoco.MjModel):
  """Raises NotImplementedError for capstan friction features that are not supported."""
  if mjm.opt.noslip_iterations > 0 and not (mjm.opt.enableflags & types.EnableBit.PRIMALNOSLIP):
    raise NotImplementedError("dual noslip is not supported with capstan friction, use primalnoslip.")
  if (mjm.opt.enableflags & types.EnableBit.IPC) or _has_flex_ipc(mjm):
    raise NotImplementedError("IPC is not supported with capstan friction.")

  for t in np.nonzero(mjm.tendon_capnum > 0)[0]:
    wrap_type = mjm.wrap_type[mjm.tendon_adr[t] : mjm.tendon_adr[t] + mjm.tendon_num[t]]
    if (wrap_type == mujoco.mjtWrap.mjWRAP_PULLEY).any():
      raise NotImplementedError(f"tendon {t}: pulleys are not supported with capstan friction.")
    wrap_capstan = mjm.wrap_capstan[mjm.tendon_adr[t] : mjm.tendon_adr[t] + mjm.tendon_num[t]]
    supported_wrap = (
      (wrap_type == types.WrapType.SITE) | (wrap_type == types.WrapType.SPHERE) | (wrap_type == types.WrapType.CYLINDER)
    )
    if ((wrap_capstan > 0) & ~supported_wrap).any():
      raise NotImplementedError(f"tendon {t}: capstan friction is only supported on sites, spheres, and cylinders.")
  if (mjm.tendon_capnum > types.MAX_CAPBEND).any():
    raise NotImplementedError(f"at most {types.MAX_CAPBEND} frictional bends per tendon are supported.")


def _capblock_data(
  mjm: mujoco.MjModel, mjd: mujoco.MjData, njmax: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
  """Returns capblock_efcadr, capblock_num, capblock_beta, capblock_weight of a host mjData.

  capblock_efcadr is -1 and capblock_num is 0 for an inactive block (no rows emitted by MuJoCo).
  """
  capblock = np.nonzero(mjm.tendon_capnum > 0)[0]
  efcadr = np.full(capblock.size, -1, dtype=np.int32)
  blk_num = np.zeros(capblock.size, dtype=np.int32)
  beta = np.zeros((capblock.size, types.MAX_CAPBEND))
  weight = np.zeros((capblock.size, types.MAX_CAPBEND + 1))

  nefc = min(mjd.nefc, njmax)
  rows = np.flatnonzero(mjd.efc_type[:nefc] == types.ConstraintType.FRICTION_CAPSTAN)
  row_tendon = mjm.cap_tendonid[mjd.efc_id[rows]]

  for i, t in enumerate(capblock):
    adr = int(mjm.tendon_capadr[t])
    num = min(int(mjm.tendon_capnum[t]), types.MAX_CAPBEND)
    trows = rows[row_tendon == t]
    n = int(trows.size)
    if n == 0 or n > num or int(trows[-1] - trows[0] + 1) != n:
      continue
    ids = mjd.efc_id[trows]
    if int(ids[0]) < adr or int(ids[-1]) >= adr + num or (n > 1 and np.any(ids[1:] <= ids[:-1])):
      continue
    efcadr[i] = int(trows[0])
    blk_num[i] = n
    nnz = int(mjm.ten_J_rownnz[t])
    any_slip = False
    for cid in ids:
      k = int(cid) - adr
      jslip = mjd.ten_Jslip[mjm.tendon_slipadr[t] + k * nnz : mjm.tendon_slipadr[t] + (k + 1) * nnz]
      if mjd.cap_beta[cid] > 0 and np.any(jslip != 0):
        any_slip = True
        break
    if any_slip:
      b = mjd.cap_beta[ids]
      beta[i, :n] = np.where(b > 0, b, 0.0)

    # group weights from tail weights of the emitted bends, as mj_capstanSolveBlock
    w = mjd.cap_weight[ids]
    wgrp = np.zeros(n + 1)
    wgrp[0] = max(0.0, 1.0 - w[0])
    wgrp[1:n] = np.maximum(0.0, w[:-1] - w[1:])
    wgrp[n] = max(0.0, w[n - 1])
    wsum = wgrp.sum()
    weight[i, : n + 1] = wgrp / wsum if wsum > mujoco.mjMINVAL else 1.0 / (n + 1)

  return efcadr, blk_num, beta, weight


def put_model(mjm: mujoco.MjModel, batch_sizes: dict[str, int] | None = None) -> types.Model:
  """Creates a model on device.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    batch_sizes: Optional per-field leading batch sizes for `Model` fields whose
      array spec starts with `*`. Fields not listed here keep the default shared
      leading dimension of 1.

  Returns:
    The model containing kinematic and dynamic information (device).
  """
  # check for compatible cuda toolkit and driver versions
  warp_util.check_toolkit_driver()

  batch_sizes = batch_sizes or {}
  model_fields = {f.name: f.type for f in dataclasses.fields(types.Model) if warp_util.is_array_spec(f.type)}
  for name, size in batch_sizes.items():
    field_type = model_fields.get(name)
    spec_shape = getattr(field_type, "shape", ())
    if not spec_shape or spec_shape[0] != "*":
      raise ValueError(f"Model field {name!r} is not a batched array field.")
    if size < 1:
      raise ValueError(f"batch_sizes[{name!r}] must be positive, got {size}.")

  # model: check supported features in array types
  for field, field_type, mj_type in (
    (mjm.actuator_trntype, types.TrnType, mujoco.mjtTrn),
    (mjm.actuator_dyntype, types.DynType, mujoco.mjtDyn),
    (mjm.actuator_gaintype, types.GainType, mujoco.mjtGain),
    (mjm.actuator_biastype, types.BiasType, mujoco.mjtBias),
    (mjm.eq_type, types.EqType, mujoco.mjtEq),
    (mjm.geom_type, types.GeomType, mujoco.mjtGeom),
    (mjm.sensor_type, types.SensorType, mujoco.mjtSensor),
    (mjm.wrap_type, types.WrapType, mujoco.mjtWrap),
    (mjm.tree_sleep_policy, types.SleepPolicy, mujoco.mjtSleepPolicy),
    (mjm.cam_projection, types.ProjectionType, mujoco.mjtProjection),
  ):
    missing = ~np.isin(field, field_type)
    if missing.any():
      names = [mj_type(v).name for v in field[missing]]
      raise NotImplementedError(f"{names} not supported.")

  perspective_distorted = (mjm.cam_projection == mujoco.mjtProjection.mjPROJ_PERSPECTIVE) & (mjm.cam_distortion != 0).any(
    axis=1
  )
  if perspective_distorted.any():
    raise NotImplementedError("Perspective camera lens distortion is not supported.")

  for sid in range(mjm.nsensor):
    stype = mjm.sensor_type[sid]
    if stype == mujoco.mjtSensor.mjSENS_RANGEFINDER and mjm.sensor_objtype[sid] == mujoco.mjtObj.mjOBJ_CAMERA:
      if mjm.cam_projection[mjm.sensor_objid[sid]] == mujoco.mjtProjection.mjPROJ_FISHEYE:
        raise NotImplementedError("Camera rangefinder sensor is not supported for fisheye cameras.")
    elif stype == mujoco.mjtSensor.mjSENS_CAMPROJECTION and mjm.sensor_reftype[sid] == mujoco.mjtObj.mjOBJ_CAMERA:
      if mjm.cam_projection[mjm.sensor_refid[sid]] == mujoco.mjtProjection.mjPROJ_FISHEYE:
        raise NotImplementedError("Camprojection sensor is not supported for fisheye cameras.")

  # opt: check supported features in scalar types
  for field, field_type, mj_type in (
    (mjm.opt.integrator, types.IntegratorType, mujoco.mjtIntegrator),
    (mjm.opt.cone, types.ConeType, mujoco.mjtCone),
    (mjm.opt.solver, types.SolverType, mujoco.mjtSolver),
    (mjm.opt.fricmix, types.FricMix, mujoco.mjtFricMix),
    (mjm.opt.solmix, types.SolMix, mujoco.mjtSolMix),
  ):
    if field not in set(field_type):
      raise NotImplementedError(f"{mj_type(field).name} is unsupported.")

  # opt: check supported features in scalar flag types
  for field, field_type, mj_type in (
    (mjm.opt.disableflags, types.DisableBit, mujoco.mjtDisableBit),
    (mjm.opt.enableflags, types.EnableBit, mujoco.mjtEnableBit),
  ):
    unsupported = field & ~np.bitwise_or.reduce(field_type)
    if unsupported:
      raise NotImplementedError(f"{mj_type(unsupported).name} is unsupported.")

  if (mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_SLEEP) and (mjm.eq_type == mujoco.mjtEq.mjEQ_FLEX).any():
    raise NotImplementedError("Flex equality constraints are not supported with sleeping enabled.")

  if mjm.opt.noslip_iterations > 0 and not (mjm.opt.enableflags & types.EnableBit.PRIMALNOSLIP):
    if mjm.opt.integrator == mujoco.mjtIntegrator.mjINT_DISCRETE:
      raise NotImplementedError("noslip solver not implemented for the discrete integrator.")

  if (mjm.body_plugin != -1).any():
    raise NotImplementedError("Body plugins not supported.")

  if (mjm.actuator_plugin != -1).any():
    raise NotImplementedError("Actuator plugins not supported.")

  if (mjm.sensor_plugin != -1).any():
    raise NotImplementedError("Sensor plugins not supported.")

  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if hasattr(mjm, "ncap") and mjm.ncap > 0:
    _check_capstan(mjm)

  # TODO(team): contact sensor linvel and angvel for flex contacts (contact Jacobian)
  contact_dataspec = mjm.sensor_intprm[mjm.sensor_type == mujoco.mjtSensor.mjSENS_CONTACT, 0]
  if mjm.nflex and (contact_dataspec & ((1 << types.ConDataField.LINVEL) | (1 << types.ConDataField.ANGVEL))).any():
    raise NotImplementedError("Contact sensor linvel and angvel not supported for models with flexes.")

  if mjm.nflex > 0:
    for fi in range(mjm.nflex):
      if abs(mjm.flex_interp[fi]) == 2:
        raise NotImplementedError("Quadratic flex interpolation (dof=quadratic) is not supported.")
      # TODO(team): remove once mujoco >= 4.1.1 is required.
      if mjm.flex_dim[fi] == 2 and mjm.flex_interp[fi] == 0 and mjm.flex_bendingadr[fi] >= 0:
        badr = int(mjm.flex_bendingadr[fi])
        bend_end = mjm.nflexbending
        for g in range(fi + 1, mjm.nflex):
          if mjm.flex_bendingadr[g] >= 0:
            bend_end = int(mjm.flex_bendingadr[g])
            break
        expected_len = int(mjm.flex_edgenum[fi]) + types.SHELL_BEND_SIZE * int(mjm.flex_elemnum[fi])
        if not _MUJOCO_4_1_1 or (bend_end - badr) != expected_len:
          raise NotImplementedError("2D flex CR1 bending requires mujoco>=4.1.1.")
      # TODO(team): remove once mujoco >= 4.1.1 is required.
      if mjm.flex_interp[fi] < 0 and not _MUJOCO_4_1_1:
        raise NotImplementedError("Shell-mode interpolated flexes (flex_interp < 0) require mujoco>=4.1.1.")

  # array sizes may change in the future
  if mujoco.mjNPOLY != 2:
    warnings.warn(f"mujoco.mjNPOLY is {mujoco.mjNPOLY}, expected 2. Higher order polynomials may not be supported correctly.")

  # TODO(team): remove after _update_gradient for Newton uses tile operations for islands
  nv_max = 60
  if mjm.nv > nv_max and mjm.opt.jacobian == mujoco.mjtJacobian.mjJAC_DENSE:
    raise ValueError(f"Dense is unsupported for nv > {nv_max} (nv = {mjm.nv}).")

  # sleeping models solve their awake islands with the Newton solver
  if (mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_SLEEP) and mjm.opt.solver != mujoco.mjtSolver.mjSOL_NEWTON:
    raise ValueError(f"sleeping requires the Newton solver (got solver={types.SolverType(mjm.opt.solver).name})")

  # TODO(team): support sites in collision sensors once site CCD is implemented.
  collision_sensors = (mujoco.mjtSensor.mjSENS_GEOMDIST, mujoco.mjtSensor.mjSENS_GEOMNORMAL, mujoco.mjtSensor.mjSENS_GEOMFROMTO)
  is_collision_sensor = np.isin(mjm.sensor_type, collision_sensors)
  if is_collision_sensor.any() and (
    (mjm.sensor_objtype[is_collision_sensor] == mujoco.mjtObj.mjOBJ_SITE).any()
    or (mjm.sensor_reftype[is_collision_sensor] == mujoco.mjtObj.mjOBJ_SITE).any()
  ):
    raise NotImplementedError("Sites are not supported in collision sensors (distance, normal, fromto).")

  def not_implemented(objtype, objid, geomtype):
    if objtype == mujoco.mjtObj.mjOBJ_BODY:
      geomnum = mjm.body_geomnum[objid]
      geomadr = mjm.body_geomadr[objid]
      for geomid in range(geomadr, geomadr + geomnum):
        if mjm.geom_type[geomid] == geomtype:
          return True
    elif objtype == mujoco.mjtObj.mjOBJ_GEOM:
      if mjm.geom_type[objid] == geomtype:
        return True
    return False

  def _check_friction(name: str, id_: int, condim: int, friction, checks):
    for min_condim, indices in checks:
      if condim >= min_condim:
        for idx in indices:
          if friction[idx] < types.MJ_MINMU:
            warnings.warn(
              f"{name} {id_}: friction[{idx}] ({friction[idx]}) < MJ_MINMU ({types.MJ_MINMU}) "
              f"with condim={condim} may cause NaN"
            )

  for geomid in range(mjm.ngeom):
    _check_friction("geom", geomid, mjm.geom_condim[geomid], mjm.geom_friction[geomid], [(3, [0]), (4, [1]), (6, [2])])

  for pairid in range(mjm.npair):
    _check_friction("pair", pairid, mjm.pair_dim[pairid], mjm.pair_friction[pairid], [(3, [0]), (4, [1, 2]), (6, [3, 4])])

  # create opt
  opt_kwargs = {f.name: getattr(mjm.opt, f.name, None) for f in dataclasses.fields(types.Option)}
  if hasattr(mjm.opt, "impratio"):
    opt_kwargs["impratio_invsqrt"] = 1.0 / np.sqrt(np.maximum(mjm.opt.impratio, mujoco.mjMINVAL))
  opt = types.Option(**opt_kwargs)

  # C MuJoCo tolerance was chosen for float64 architecture, but we default to float32 on GPU
  # adjust the tolerance for lower precision, to avoid the solver spending iterations needlessly
  # bouncing around the optimal solution
  opt.tolerance = max(opt.tolerance, 1e-6)

  # warp only fields
  opt.broadphase = types.BroadphaseType.NXN
  opt.broadphase_filter = types.BroadphaseFilter.PLANE | types.BroadphaseFilter.SPHERE | types.BroadphaseFilter.OBB
  opt.graph_conditional = True
  opt.run_collision_detection = True
  opt.warn_overflow = int(types.OverflowType.ALL)
  opt.deterministic = int(types.DeterminismType.NONE)
  opt.run_rne_postconstraint = False
  opt.run_qacc_smooth = opt.integrator != types.IntegratorType.DISCRETE
  contact_sensor_maxmatch_id = mujoco.mj_name2id(mjm, mujoco.mjtObj.mjOBJ_NUMERIC, "contact_sensor_maxmatch")
  if contact_sensor_maxmatch_id > -1:
    opt.contact_sensor_maxmatch = mjm.numeric_data[mjm.numeric_adr[contact_sensor_maxmatch_id]]
  else:
    opt.contact_sensor_maxmatch = 64

  # place opt on device
  for f in dataclasses.fields(types.Option):
    if warp_util.is_array_spec(f.type):
      setattr(opt, f.name, _create_array(getattr(opt, f.name), f.type, {"*": 1}))
    else:
      setattr(opt, f.name, f.type(getattr(opt, f.name)))

  # create model
  m = types.Model(**{f.name: getattr(mjm, f.name, None) for f in dataclasses.fields(types.Model)})
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.mesh_hullvertadr is None:
    m.mesh_hullvertadr, m.mesh_hullblk, m.mesh_hulledge_vert, m.mesh_hulledge_id = _mesh_hull_blocks(mjm)
    m.nmeshhullvert = len(m.mesh_hullblk)
    m.nmeshhullblk = len(m.mesh_hulledge_id)
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.nflexcagevert is None:
    m.nflexcagevert = 0
    m.flex_cagevertadr = np.full(mjm.nflex, -1, dtype=np.int32)
    m.flex_cagediag = np.zeros(m.nflexcell, dtype=bool)
    m.flex_vertnode = np.zeros((0, 4), dtype=np.int32)
    m.flex_vertweight = np.zeros((0, 4), dtype=np.float32)
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.flexvert_weight0 is None:
    m.flexvert_weight0 = np.zeros(mjm.nflexvert, dtype=np.float32)
    m.flexelem_weight0 = np.zeros(mjm.nflexelem, dtype=np.float32)
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.flex_adhesion is None:
    m.flex_adhesion = np.zeros(mjm.nflex, dtype=np.float32)
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.flex_ipc is None:
    m.flex_ipc = np.zeros(mjm.nflex, dtype=bool)
  # TODO(team): remove once mujoco >= 4.2.1 is required.
  if not m.flg_adhesion and mjm.nflex > 0 and np.any((mjm.flex_dim == 0) & (np.asarray(m.flex_adhesion) != 0)):
    m.flg_adhesion = True
  # TODO(team): remove once mujoco >= 4.2.1 is required.
  if m.actuator_efficiency is None:
    m.actuator_efficiency = np.ones((mjm.nactuator, 2), dtype=np.float32)
  if m.flg_efficiency is None:
    m.flg_efficiency = False
  # TODO(team): remove once mujoco >= 4.1.1 is required.
  if m.tendon_capadr is None:
    m.ncap = 0
    m.nJtenslip = 0
    m.tendon_tensionref = np.zeros(mjm.ntendon, dtype=np.int32)
    m.tendon_capadr = np.full(mjm.ntendon, -1, dtype=np.int32)
    m.tendon_capnum = np.zeros(mjm.ntendon, dtype=np.int32)
    m.tendon_slipadr = np.full(mjm.ntendon, -1, dtype=np.int32)
    m.wrap_capstan = np.zeros(mjm.nwrap)
    m.cap_tendonid = np.zeros(0, dtype=np.int32)

  # capstan blocks: tendons with frictional bends
  capblock = np.nonzero(np.asarray(m.tendon_capnum) > 0)[0].astype(np.int32)
  m.ncapblock = capblock.size
  m.capblock_tendonid = capblock
  # TODO(team): remove once mujoco >= 4.2.1 is required.
  if m.flex_viscosity is None:
    m.flex_viscosity = np.zeros(mjm.nflex, dtype=np.float32)
  if m.flex_restdensity is None:
    m.flex_restdensity = np.zeros(mjm.nflex, dtype=np.float32)
  # TODO(team): remove once mujoco >= 4.2.1 is required.
  if m.actuator_gravcomp is None:
    m.actuator_gravcomp = np.zeros(mjm.nactuator, dtype=bool)

  m.opt = opt
  m.callback = types.Callback()

  m.island_tree_nv = _island_tree_nv(mjm.tree_dofnum)
  m.nv_pad = _get_padded_sizes(mjm, 0)[1]
  m.nacttrnbody = (mjm.actuator_trntype == mujoco.mjtTrn.mjTRN_BODY).sum()
  m.nsensortaxel = mjm.mesh_vertnum[mjm.sensor_objid[mjm.sensor_type == mujoco.mjtSensor.mjSENS_TACTILE]].sum()
  # rangefinder ray counts (1 per site sensor, width * height per camera sensor)
  rf_sensors = np.nonzero(mjm.sensor_type == mujoco.mjtSensor.mjSENS_RANGEFINDER)[0]
  rf_nrays = np.array(
    [
      1 if mjm.sensor_objtype[i] == mujoco.mjtObj.mjOBJ_SITE else mjm.cam_resolution[mjm.sensor_objid[i]].prod()
      for i in rf_sensors
    ],
    dtype=int,
  )
  m.nrangefinder = int(rf_nrays.sum())
  condim_arrays = [np.array([0]), mjm.geom_condim, mjm.pair_dim]
  ipc_flex_error = 0
  ipc_max_pin_dofs = 0
  flex_ipc_mask = np.asarray(m.flex_ipc, dtype=bool)
  has_flex_ipc = bool(mjm.nflex > 0 and np.any(flex_ipc_mask))
  is_ipc_global = bool(mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_IPC)
  is_ipc = is_ipc_global or has_flex_ipc
  if mjm.nflex > 0:
    condim_arrays.append(mjm.flex_condim)
    if (mjm.geom_type == mujoco.mjtGeom.mjGEOM_SDF).any():
      raise NotImplementedError("Flex-SDF collision is not implemented.")
    if (mjm.geom_type == mujoco.mjtGeom.mjGEOM_HFIELD).any():
      raise NotImplementedError("Flex-HField collision is not implemented.")
    is_discrete = mjm.opt.integrator == mujoco.mjtIntegrator.mjINT_DISCRETE
    ipc_supported_mask = _ipc_supported_mask(mjm)
    ipc_active_mask = is_ipc_global | flex_ipc_mask
    if np.any((mjm.flex_rigid != 0) & ~((is_ipc or is_discrete) & (mjm.flex_dim == 2))):
      raise NotImplementedError("Rigid flexes are not implemented.")
    # TODO(team): skip volumetric element pairs sharing a grid node, as in mjc_ElemSharedNode
    ipc_trilin_active = (mjm.flex_interp == 1) & ipc_active_mask & ipc_supported_mask
    if np.any(
      (mjm.flex_interp > 0)
      & (mjm.flex_selfcollide != 0)
      & ((mjm.flex_contype & mjm.flex_conaffinity) != 0)
      & ~ipc_trilin_active
    ):
      raise NotImplementedError("Self-collision of interpolated flexes (dof=trilinear or quadratic) is not implemented.")
    ipc_validate_mask = (mjm.flex_dim == 2) | (
      (mjm.flex_dim == 3) & (mjm.flex_interp != 0) & (mjm.flex_shellnum > 0) & (mjm.flex_bvhadr >= 0)
    )
    if has_flex_ipc and np.any(flex_ipc_mask & ~ipc_validate_mask):
      raise NotImplementedError("IPC mode: per-flex ipc is only supported for 2D flexes and 3D trilinear flexes.")

    def _validate_ipc_flexes(active_mask: np.ndarray) -> tuple[int, int]:
      err = 0
      max_pin = 0
      nvertbody = np.zeros(mjm.nbody, dtype=np.int32)
      nnodebody = np.zeros(mjm.nbody, dtype=np.int32)
      for fi in range(mjm.nflex):
        if mjm.flex_interp[fi] == 0:
          va = int(mjm.flex_vertadr[fi])
          vn = int(mjm.flex_vertnum[fi])
          for vg in range(va, va + vn):
            vb = int(mjm.flex_vertbodyid[vg])
            if vb >= 0:
              nvertbody[int(mjm.body_weldid[vb])] += 1
        else:
          na = int(mjm.flex_nodeadr[fi])
          nn = int(mjm.flex_nodenum[fi])
          for ng in range(na, na + nn):
            nb = int(mjm.flex_nodebodyid[ng])
            if nb >= 0:
              nnodebody[int(mjm.body_weldid[nb])] += 1
      isflexvert_body = np.zeros(mjm.nbody, dtype=bool)
      free_vert = np.zeros(mjm.nflexvert, dtype=bool)
      free_node = np.zeros(mjm.nflexnode, dtype=bool)
      flex_vert_3d = mjm.flex_vert.reshape(-1, 3) if mjm.flex_vert.size >= 3 * mjm.nflexvert else None
      flex_node_3d = mjm.flex_node.reshape(-1, 3) if mjm.flex_node.size >= 3 * mjm.nflexnode else None
      for fi in range(mjm.nflex):
        if not active_mask[fi]:
          continue
        centered = bool(mjm.flex_centered[fi])
        if mjm.flex_interp[fi] == 1:
          na = int(mjm.flex_nodeadr[fi])
          nn = int(mjm.flex_nodenum[fi])
          for ng in range(na, na + nn):
            nbid = int(mjm.flex_nodebodyid[ng])
            if nbid <= 0:
              continue
            t = int(mjm.body_treeid[nbid])
            at_origin = centered or (flex_node_3d is not None and np.all(flex_node_3d[ng] == 0.0))
            if (
              _flex_body_simple(mjm, nbid)
              and int(mjm.body_weldid[nbid]) == nbid
              and t >= 0
              and int(mjm.tree_dofnum[t]) == 3
              and nnodebody[nbid] == 1
              and nvertbody[nbid] == 0
              and at_origin
            ):
              free_node[ng] = True
              isflexvert_body[nbid] = True
        elif mjm.flex_interp[fi] == 0:
          va = int(mjm.flex_vertadr[fi])
          vn = int(mjm.flex_vertnum[fi])
          for vg in range(va, va + vn):
            bid = int(mjm.flex_vertbodyid[vg])
            if bid < 0:
              continue
            ja = int(mjm.body_jntadr[bid])
            at_origin = centered or (flex_vert_3d is not None and np.all(flex_vert_3d[vg] == 0.0))
            if (
              int(mjm.body_jntnum[bid]) == 3
              and np.all(mjm.jnt_type[ja : ja + 3] == mujoco.mjtJoint.mjJNT_SLIDE)
              and nvertbody[bid] == 1
              and nnodebody[bid] == 0
              and at_origin
            ):
              free_vert[vg] = True
              isflexvert_body[bid] = True
      isartictree = np.zeros(mjm.ntree, dtype=bool)
      for b in range(1, mjm.nbody):
        if int(mjm.body_dofnum[b]) > 0 and not isflexvert_body[b]:
          isartictree[int(mjm.dof_treeid[int(mjm.body_dofadr[b])])] = True
      for fi in range(mjm.nflex):
        if not active_mask[fi] or err:
          continue
        if int(mjm.flex_interp[fi]) not in (0, 1):
          err = 3
          break
        # TODO(team): remove once mujoco >= 4.1.1 is required.
        if _MUJOCO_4_1_1 and mjm.flex_adhesion[fi] > 0:
          err = 4
          break
        if mjm.flex_interp[fi] == 1:
          na = int(mjm.flex_nodeadr[fi])
          nn = int(mjm.flex_nodenum[fi])
          for ng in range(na, na + nn):
            b = int(mjm.flex_nodebodyid[ng])
            if b < 0:
              continue
            t = int(mjm.body_treeid[b]) if b > 0 else -1
            if free_node[ng]:
              if t >= 0 and isartictree[t]:
                err = 1
                break
            elif b > 0 and t >= 0 and isartictree[t]:
              curr = b
              chain_dofs = 0
              while curr > 0:
                ja = int(mjm.body_jntadr[curr])
                jn = int(mjm.body_jntnum[curr])
                if np.any(mjm.jnt_type[ja : ja + jn] != mujoco.mjtJoint.mjJNT_SLIDE):
                  err = 2
                  break
                chain_dofs += int(mjm.body_dofnum[curr])
                curr = int(mjm.body_parentid[curr])
              max_pin = max(max_pin, chain_dofs)
              if err:
                break
        else:
          va = int(mjm.flex_vertadr[fi])
          vn = int(mjm.flex_vertnum[fi])
          for vg in range(va, va + vn):
            b = int(mjm.flex_vertbodyid[vg])
            if b < 0:
              continue
            t = int(mjm.body_treeid[b]) if b > 0 else -1
            if free_vert[vg]:
              if t >= 0 and isartictree[t]:
                err = 1
                break
            elif b > 0 and t >= 0 and isartictree[t]:
              curr = b
              chain_dofs = 0
              while curr > 0:
                ja = int(mjm.body_jntadr[curr])
                jn = int(mjm.body_jntnum[curr])
                if np.any(mjm.jnt_type[ja : ja + jn] != mujoco.mjtJoint.mjJNT_SLIDE):
                  err = 2
                  break
                chain_dofs += int(mjm.body_dofnum[curr])
                curr = int(mjm.body_parentid[curr])
              max_pin = max(max_pin, chain_dofs)
              if err:
                break
      return err, max_pin

    if np.any(ipc_validate_mask):
      ipc_flex_error, ipc_max_pin_dofs = _validate_ipc_flexes(ipc_validate_mask)
      if is_ipc_global and ipc_flex_error:
        exc = NotImplementedError if ipc_flex_error >= 3 else ValueError
        raise exc(types.IPC_FLEX_ERRORS[ipc_flex_error])
      if has_flex_ipc and not is_ipc_global:
        per_flex_err, per_flex_pin = _validate_ipc_flexes(flex_ipc_mask)
        if per_flex_err:
          exc = NotImplementedError if per_flex_err >= 3 else ValueError
          raise exc(types.IPC_FLEX_ERRORS[per_flex_err])
        ipc_max_pin_dofs = max(ipc_max_pin_dofs, per_flex_pin)
  else:
    ipc_supported_mask = np.zeros(0, dtype=bool)
  m.ipc_flex_error = ipc_flex_error
  m.ipc_max_pin_dofs = ipc_max_pin_dofs
  ipc_max_ngv = 0
  ipc_max_nge = 0
  for gi in range(mjm.ngeom):
    if int(mjm.body_weldid[int(mjm.geom_bodyid[gi])]) != 0:
      continue
    if (int(mjm.geom_contype[gi]) | int(mjm.geom_conaffinity[gi])) == 0:
      continue
    gt = int(mjm.geom_type[gi])
    if gt == int(mujoco.mjtGeom.mjGEOM_SPHERE):
      ipc_max_ngv += 1
    elif gt == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
      ipc_max_ngv += 2
      ipc_max_nge += 1
    elif gt == int(mujoco.mjtGeom.mjGEOM_BOX):
      ipc_max_ngv += 8
      ipc_max_nge += 12
    elif gt == int(mujoco.mjtGeom.mjGEOM_MESH):
      mid = int(mjm.geom_dataid[gi])
      if mid >= 0:
        ipc_max_ngv += int(mjm.mesh_vertnum[mid])
        pa = int(mjm.mesh_polyadr[mid])
        pn = int(mjm.mesh_polynum[mid])
        if pn > 0:
          ipc_max_nge += int(mjm.mesh_polyvertnum[pa : pa + pn].sum())
  m.ipc_max_ngv = ipc_max_ngv
  m.ipc_max_nge = ipc_max_nge
  m.nmaxcondim = np.concatenate(condim_arrays).max()
  m.nmaxpyramid = np.maximum(1, 2 * (m.nmaxcondim - 1))
  m.has_sdf_geom = (mjm.geom_type == mujoco.mjtGeom.mjGEOM_SDF).any()
  m.has_ellipsoid_geom = (mjm.geom_type == mujoco.mjtGeom.mjGEOM_ELLIPSOID).any()
  m.has_cylinder_geom = bool((mjm.geom_type == mujoco.mjtGeom.mjGEOM_CYLINDER).any())
  m.has_plane_geom = bool(mjm.ngeom > 0 and (mjm.geom_type == mujoco.mjtGeom.mjGEOM_PLANE).any())
  ipc_per_flex = flex_ipc_mask & ipc_supported_mask
  ipc_global = ipc_supported_mask
  flex_self_compat = (
    (mjm.flex_selfcollide != 0) & ((mjm.flex_contype & mjm.flex_conaffinity) != 0) if mjm.nflex > 0 else np.zeros(0, dtype=bool)
  )
  m.has_flex_selfcollide = bool(mjm.nflex > 0 and np.any(flex_self_compat))
  m.has_flex_selfcollide_native = bool(mjm.nflex > 0 and np.any(flex_self_compat & ~ipc_per_flex))
  m.has_flex_selfcollide_ipc = bool(mjm.nflex > 0 and np.any(flex_self_compat & ~ipc_global))
  m.has_flex_flex_collide = sum(1 for f in range(mjm.nflex) if mjm.flex_bvhadr[f] >= 0) >= 2
  # Precompute native (non-IPC) flex contact compatibility to skip heavy JIT kernels when no pair can collide.
  if mjm.nflex > 0 and mjm.ngeom > 0:
    flex_geom_compat = (
      (mjm.geom_contype[:, None] & mjm.flex_conaffinity[None, :]) | (mjm.geom_conaffinity[:, None] & mjm.flex_contype[None, :])
    ) != 0
    is_plane = mjm.geom_type == mujoco.mjtGeom.mjGEOM_PLANE
    # Keep in sync with _flex_narrowphase_elem_detect and MJ_FLEX_COLLISION_TABLE (non-plane).
    is_elem_geom = np.isin(
      mjm.geom_type,
      (
        mujoco.mjtGeom.mjGEOM_SPHERE,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        mujoco.mjtGeom.mjGEOM_BOX,
        mujoco.mjtGeom.mjGEOM_CYLINDER,
        mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        mujoco.mjtGeom.mjGEOM_MESH,
      ),
    )
    # Keep in sync with collision_continuous.ipc_owns_flex_geom and _geom_supported.
    is_static_geom = (mjm.geom_bodyid < 0) | (mjm.body_weldid[np.maximum(mjm.geom_bodyid, 0)] == 0)
    is_ipc_geom = is_static_geom & (
      is_plane | (is_elem_geom & ((mjm.geom_type != mujoco.mjtGeom.mjGEOM_MESH) | (mjm.geom_dataid >= 0)))
    )
    native_fg = flex_geom_compat & ~(is_ipc_geom[:, None] & ipc_per_flex[None, :])
    native_fg_ipc = flex_geom_compat & ~(is_ipc_geom[:, None] & ipc_global[None, :])
    is_3d_flex = mjm.flex_dim == 3
    m.has_flex_geom_contact = bool(np.any(native_fg))
    m.has_flex_geom_contact_ipc = bool(np.any(native_fg_ipc))
    m.has_flex_elem_geom_contact = bool(np.any(native_fg[is_elem_geom]))
    m.has_flex_elem_geom_contact_ipc = bool(np.any(native_fg_ipc[is_elem_geom]))
    m.has_flex_elem_geom_3d = bool(np.any(native_fg[np.ix_(is_elem_geom, is_3d_flex)]))
    m.has_flex_elem_geom_3d_ipc = bool(np.any(native_fg_ipc[np.ix_(is_elem_geom, is_3d_flex)]))
    m.flex_plane_id = np.nonzero(is_plane)[0].astype(np.int32)
    m.flex_geom_id = np.nonzero(is_elem_geom)[0].astype(np.int32)
  else:
    m.has_flex_geom_contact = False
    m.has_flex_geom_contact_ipc = False
    m.has_flex_elem_geom_contact = False
    m.has_flex_elem_geom_contact_ipc = False
    m.has_flex_elem_geom_3d = False
    m.has_flex_elem_geom_3d_ipc = False
    m.flex_plane_id = np.zeros(0, dtype=np.int32)
    m.flex_geom_id = np.zeros(0, dtype=np.int32)
  if mjm.nflex > 1:
    flex_flex_compat = (
      (mjm.flex_contype[:, None] & mjm.flex_conaffinity[None, :]) | (mjm.flex_conaffinity[:, None] & mjm.flex_contype[None, :])
    ) != 0
    native_ff = flex_flex_compat & ~(ipc_per_flex[:, None] & ipc_per_flex[None, :])
    native_ff_ipc = flex_flex_compat & ~(ipc_global[:, None] & ipc_global[None, :])
    m.has_flex_flex_contact = bool(np.any(np.triu(native_ff, k=1)))
    m.has_flex_flex_contact_ipc = bool(np.any(np.triu(native_ff_ipc, k=1)))
  else:
    m.has_flex_flex_contact = False
    m.has_flex_flex_contact_ipc = False
  m.has_flex_elasticity = any(
    mjm.flex_interp[f] == 0 and mjm.flex_stiffnessadr[f] >= 0 and mjm.flex_elemnum[f] > 0 for f in range(mjm.nflex)
  )
  m.has_flex_2d_bending = any(
    not mjm.flex_rigid[f]
    and mjm.flex_interp[f] == 0
    and mjm.flex_dim[f] == 2
    and mjm.flex_bendingadr[f] >= 0
    and mjm.flex_elemnum[f] > 0
    for f in range(mjm.nflex)
  )
  m.has_flex_snh = any(
    mjm.flex_interp[f] == 0
    and mjm.flex_dim[f] == 3
    and mjm.flex_stiffnessadr[f] >= 0
    and mjm.flex_elemnum[f] > 0
    and mjm.flex_stiffness[mjm.flex_stiffnessadr[f] + 21] != 0
    for f in range(mjm.nflex)
  )
  if m.has_flex_snh and mjm.opt.integrator != mujoco.mjtIntegrator.mjINT_DISCRETE:
    raise ValueError("stable Neo-Hookean elasticity requires integrator='discrete'")
  flex_simple, has_non_simple_flex, flex_interp_assemblable, efm_general_csr, efm_max_chain = _efm_flex_flags(mjm)
  m.flex_simple = flex_simple
  flex_stiff_possible = np.array([_eff_flex_stiff_possible(mjm, f) for f in range(mjm.nflex)], dtype=bool)
  m.flex_stiff_possible = flex_stiff_possible
  m.has_flex_stiff = bool(flex_stiff_possible.any())
  m.has_non_simple_flex = has_non_simple_flex
  m.flex_interp_assemblable = flex_interp_assemblable
  m.efm_general_csr = efm_general_csr
  m.efm_max_chain = efm_max_chain
  m.has_flex_edge_stiff_damp = bool(
    any(not mjm.flex_rigid[f] and (mjm.flex_edgestiffness[f] != 0 or mjm.flex_edgedamping[f] != 0) for f in range(mjm.nflex))
  )
  m.has_flex_viscosity = bool(
    mjm.nflex > 0
    and mjm.nflexvert >= 2
    and np.any(
      (mjm.flex_dim == 0)
      & (mjm.flex_rigid == 0)
      & (mjm.flex_vertnum >= 2)
      & np.isfinite(m.flex_viscosity)
      & (m.flex_viscosity > 0)
      & (4.0 * mjm.flex_radius > types.MJ_MINVAL)
    )
  )
  m.has_flex_pressure = bool(
    mjm.nflex > 0
    and mjm.nflexvert >= 2
    and np.any(
      (mjm.flex_dim == 0)
      & (mjm.flex_rigid == 0)
      & (mjm.flex_vertnum >= 2)
      & np.isfinite(m.flex_restdensity)
      & (m.flex_restdensity > 0)
      & (4.0 * mjm.flex_radius > types.MJ_MINVAL)
    )
  )
  if m.has_flex_pressure and is_ipc:
    raise NotImplementedError("IPC is not supported with fluid restdensity.")
  if m.has_flex_viscosity:
    dof_verts: list[list[int]] = [[] for _ in range(mjm.nv)]
    for fi in range(mjm.nflex):
      if (
        mjm.flex_dim[fi] != 0
        or mjm.flex_rigid[fi]
        or mjm.flex_vertnum[fi] < 2
        or not np.isfinite(m.flex_viscosity[fi])
        or m.flex_viscosity[fi] <= 0
        or 4.0 * mjm.flex_radius[fi] <= types.MJ_MINVAL
      ):
        continue
      vadr = int(mjm.flex_vertadr[fi])
      for gvert in range(vadr, vadr + int(mjm.flex_vertnum[fi])):
        b = int(mjm.flex_vertbodyid[gvert])
        if b < 0:
          continue
        w = int(mjm.body_weldid[b])
        dn = int(mjm.body_dofnum[w])
        if dn == 0:
          continue
        da = int(mjm.body_dofadr[w])
        if int(mjm.body_simple[w]) == 2:
          for dof in range(da, da + dn):
            dof_verts[dof].append(gvert)
        else:
          dof = da + dn - 1
          while dof >= 0:
            dof_verts[dof].append(gvert)
            dof = int(mjm.dof_parentid[dof])
    visc_dof_vertnum = np.array([len(vs) for vs in dof_verts], dtype=np.int32)
    visc_dof_vertadr = np.zeros(mjm.nv, dtype=np.int32)
    if mjm.nv > 1:
      visc_dof_vertadr[1:] = np.cumsum(visc_dof_vertnum[:-1], dtype=np.int32)
    visc_dof_vert = np.array([v for vs in dof_verts for v in vs], dtype=np.int32)
    m.nflexviscdof = mjm.nv
    m.nflexviscdofvert = visc_dof_vert.size
    m.flex_visc_dof_vertadr = visc_dof_vertadr
    m.flex_visc_dof_vertnum = visc_dof_vertnum
    m.flex_visc_dof_vert = visc_dof_vert
  else:
    m.nflexviscdof = 0
    m.nflexviscdofvert = 0
    m.flex_visc_dof_vertadr = np.zeros(0, dtype=np.int32)
    m.flex_visc_dof_vertnum = np.zeros(0, dtype=np.int32)
    m.flex_visc_dof_vert = np.zeros(0, dtype=np.int32)
  m.has_tendon_stiffness = bool(mjm.ntendon > 0 and (np.any(m.tendon_stiffness != 0) or np.any(m.tendon_stiffnesspoly != 0)))
  tendon_actuator = mjm.actuator_trntype == mujoco.mjtTrn.mjTRN_TENDON
  m.has_tendon_damping = bool(
    mjm.ntendon > 0
    and (
      np.any(m.tendon_damping != 0)
      or np.any(m.tendon_dampingpoly != 0)
      or np.any(mjm.actuator_damping[tendon_actuator] != 0)
      or np.any(mjm.actuator_dampingpoly[tendon_actuator] != 0)
    )
  )
  m.has_efm_actuator = bool(
    mjm.nactuator > 0
    and np.any(
      (
        (mjm.actuator_gaintype == mujoco.mjtGain.mjGAIN_AFFINE)
        & ((mjm.actuator_gainprm[:, 1] != 0) | (mjm.actuator_gainprm[:, 2] != 0))
      )
      | (
        (mjm.actuator_biastype == mujoco.mjtBias.mjBIAS_AFFINE)
        & ((mjm.actuator_biasprm[:, 1] != 0) | (mjm.actuator_biasprm[:, 2] != 0))
      )
      | (mjm.actuator_gaintype == mujoco.mjtGain.mjGAIN_MUSCLE)
      | (mjm.actuator_biastype == mujoco.mjtBias.mjBIAS_MUSCLE)
      | (mjm.actuator_gaintype == mujoco.mjtGain.mjGAIN_DCMOTOR)
      | (mjm.actuator_biastype == mujoco.mjtBias.mjBIAS_DCMOTOR)
      | (mjm.actuator_gaintype == mujoco.mjtGain.mjGAIN_SO3)
      | (mjm.actuator_biastype == mujoco.mjtBias.mjBIAS_SO3)
    )
  )
  has_actuator_wrap = False
  for i in range(mjm.nactuator):
    dyntype = int(mjm.actuator_dyntype[i])
    if dyntype in (
      int(mujoco.mjtDyn.mjDYN_INTEGRATOR),
      int(mujoco.mjtDyn.mjDYN_FILTER),
      int(mujoco.mjtDyn.mjDYN_FILTEREXACT),
    ):
      gaintype = int(mjm.actuator_gaintype[i])
      biastype = int(mjm.actuator_biastype[i])
      if (
        gaintype == int(mujoco.mjtGain.mjGAIN_FIXED)
        and biastype == int(mujoco.mjtBias.mjBIAS_AFFINE)
        and mjm.actuator_gainprm[i, 0] == -mjm.actuator_biasprm[i, 1]
      ):
        trntype = int(mjm.actuator_trntype[i])
        if trntype in (int(mujoco.mjtTrn.mjTRN_JOINT), int(mujoco.mjtTrn.mjTRN_JOINTINPARENT)):
          jntid = int(mjm.actuator_trnid[i, 0])
          jnt_type = int(mjm.jnt_type[jntid])
          if jnt_type == int(mujoco.mjtJoint.mjJNT_BALL) and np.any(mjm.actuator_gear[i, :3] != 0.0):
            has_actuator_wrap = True
            break
        elif (
          trntype == int(mujoco.mjtTrn.mjTRN_SITE)
          and mjm.actuator_trnid[i, 1] >= 0
          and np.all(mjm.actuator_gear[i, :3] == 0.0)
          and np.any(mjm.actuator_gear[i, 3:6] != 0.0)
        ):
          has_actuator_wrap = True
          break
  m.has_actuator_wrap = has_actuator_wrap
  m.has_actuator_dcmotor = bool(mjm.nactuator > 0 and np.any(mjm.actuator_dyntype == int(mujoco.mjtDyn.mjDYN_DCMOTOR)))
  m.has_0d_flex = bool(mjm.nflex > 0 and np.any(mjm.flex_dim == 0))
  m.has_1d_flex = bool(mjm.nflex > 0 and np.any(mjm.flex_dim == 1))
  m.has_2d_flex = bool(mjm.nflex > 0 and np.any(mjm.flex_dim == 2))
  m.has_flex_ipc = has_flex_ipc
  m.has_ipc_eligible_flex = bool(mjm.nflex > 0 and np.any(ipc_supported_mask))
  m.has_ipc_interp_flex = bool(mjm.nflex > 0 and np.any(ipc_supported_mask & (mjm.flex_interp == 1)))
  m.has_flex_ipc_interp = bool(mjm.nflex > 0 and np.any(ipc_supported_mask & flex_ipc_mask & (mjm.flex_interp == 1)))
  m.has_non_ipc_flex = bool(mjm.nflex > 0 and np.any(~flex_ipc_mask))
  m.has_non_ipc_global_flex = bool(mjm.nflex > 0 and np.any(~ipc_supported_mask))
  m.has_3d_flex = bool(mjm.nflex > 0 and np.any(mjm.flex_dim == 3))
  flex_reducible = (mjm.flex_rigid != 0) | (mjm.flex_interp != 0) if mjm.nflex > 0 else np.zeros(0, dtype=bool)
  m.has_reducible_flex = bool(np.any(flex_reducible))
  m.has_reducible_flex_pair = bool(
    np.sum(flex_reducible) >= 2
    or np.any(
      flex_reducible & (mjm.flex_rigid == 0) & (mjm.flex_selfcollide != 0) & ((mjm.flex_contype & mjm.flex_conaffinity) != 0)
    )
  )
  m.max_flex_dim = int(np.max(mjm.flex_dim)) if mjm.nflex > 0 else 0
  hull_verts = sorted(
    int(mjm.mesh_graph[mjm.mesh_graphadr[i]])
    for i in range(mjm.nmesh)
    if mjm.mesh_graphadr[i] >= 0 and mjm.mesh_vertnum[i] >= 10
  )
  m.mesh_hullvert_p75 = hull_verts[(3 * len(hull_verts) - 1) // 4] if hull_verts else 0
  m.mesh_hullvert_max = hull_verts[-1] if hull_verts else 0
  m.block_dim = types.BlockDim()
  # Derive CG solver block_dim from nv: clamp(round_up_to_32(nv), 32, 256)
  _nv_block = max(32, min(256, ((mjm.nv + 31) // 32) * 32))
  m.block_dim.update_gradient_grad = _nv_block
  m.block_dim.solve_search_update_cg = _nv_block
  m.block_dim.solve_init_search_cg = _nv_block
  if mjm.nv > 500:
    m.block_dim.linesearch_iterative = 256
  m.is_sparse = is_sparse(mjm)
  m.has_fluid = bool(mjm.opt.wind.any() or mjm.opt.density > 0 or mjm.opt.viscosity > 0)
  m.flg_gravcomp = np.array([int(np.any(mjm.body_gravcomp[1:] != 0))], dtype=np.int32)
  m.nflexintcell = _get_nflexintcell(mjm)
  m.max_flex_interp_npc = max(((int(o) + 1) ** 3 for o in mjm.flex_interp if int(o) > 0), default=0)
  efm_d = _get_efm_data(mjm, efm_general_csr, flex_interp_assemblable)
  m.nefmK = int(efm_d.nefmK) if efm_d else 0
  m.efm_K_rownnz = efm_d.efm_K_rownnz if efm_d else np.zeros(mjm.nv, dtype=np.int32)
  m.efm_K_rowadr = efm_d.efm_K_rowadr if efm_d else np.zeros(mjm.nv, dtype=np.int32)
  m.efm_K_colind = efm_d.efm_K_colind if (efm_d and efm_d.efm_K_colind is not None) else np.zeros(0, dtype=np.int32)
  if m.nefmK > 0:
    # _add_efmK_metric_dense updates each (r, c) once per row without atomics
    efm_k_keys = np.repeat(np.arange(mjm.nv, dtype=np.int64), m.efm_K_rownnz) * mjm.nv + m.efm_K_colind
    if not np.all(efm_k_keys[:-1] < efm_k_keys[1:]) and np.unique(efm_k_keys).size != efm_k_keys.size:
      raise ValueError("efm_K_colind must have unique column indices within each row.")
  m.nefmdof = int(efm_d.nefmdof) if efm_d else 0
  m.efm_dofid = efm_d.efm_dofid if (efm_d and efm_d.efm_dofid is not None) else np.zeros(0, dtype=np.int32)
  chol_info = _get_efm_chol_info(mjm, efm_d)
  m.efm_chol_active = bool(chol_info["active"])
  m.nefmL = int(chol_info["nefmL"])
  m.nefmBT = int(chol_info["nefmBT"])
  m.efm_L_dofid = chol_info["L_dofid"]
  m.efm_L_rownnz = chol_info["L_rownnz"]
  m.efm_L_rowadr = chol_info["L_rowadr"]
  m.efm_L_colind = chol_info["L_colind"]
  m.efm_BT_adr = chol_info["BT_adr"]
  m.efm_BT_row = chol_info["BT_row"]
  m.efm_BT_off = chol_info["BT_off"]
  m.efm_L_M_src = chol_info["L_M_src"]
  m.efm_L_K_src = chol_info["L_K_src"]
  m.efm_L_comp_adr = chol_info["L_comp_adr"]

  m.has_unsupported_flex_interp = bool(any(int(x) < -1 or int(x) >= 2 for x in mjm.flex_interp))

  # Precompute flex_cell_map (volumetric interpolated flexes only; shell cages use flex_cageelem)
  flex_cell_map = []
  if mjm.nflex > 0:
    for fi in range(mjm.nflex):
      order = int(mjm.flex_interp[fi])
      if order <= 0 or mjm.flex_edgeequality[fi] == 3 or not _flex_has_stiffness(mjm, fi):
        continue
      cx, cy, cz = (int(x) for x in mjm.flex_cellnum[fi])
      for ci in range(cx):
        for cj in range(cy):
          for ck in range(cz):
            flex_cell_map.append((fi, ci, cj, ck))
  if not flex_cell_map:
    m.flex_cell_map = np.zeros((0, 4), dtype=np.int32)
  else:
    m.flex_cell_map = np.array(flex_cell_map, dtype=np.int32)

  m.max_ten_J_rownnz = int(mjm.ten_J_rownnz.max()) if mjm.ntendon else 0

  # body ids grouped by tree level (depth-based traversal)
  bodies, body_depth = {}, np.zeros(mjm.nbody, dtype=int) - 1
  for i in range(mjm.nbody):
    body_depth[i] = body_depth[mjm.body_parentid[i]] + 1
    bodies.setdefault(body_depth[i], []).append(i)
  m.body_tree = tuple(wp.array(bodies[i], dtype=int) for i in sorted(bodies))

  # Subtree sizes include the body itself; parents precede their descendants.
  m.body_subtreenum = np.ones(mjm.nbody, dtype=int)
  for i in reversed(range(1, mjm.nbody)):
    m.body_subtreenum[mjm.body_parentid[i]] += m.body_subtreenum[i]

  # Tree id controlling a body's subtree sleep state: body_treeid for dynamic bodies, or the
  # unique dynamic descendant tree id for static ancestor bodies (-1 if none or multiple trees).
  body_subtree_treeid = mjm.body_treeid.copy()
  for i in range(1, mjm.nbody):
    if body_subtree_treeid[i] < 0 and m.body_subtreenum[i] > 1:
      desc = mjm.body_treeid[i + 1 : i + m.body_subtreenum[i]]
      dyn = desc[desc >= 0]
      if dyn.size > 0 and np.all(dyn == dyn[0]):
        body_subtree_treeid[i] = int(dyn[0])
  m.body_subtree_treeid = body_subtree_treeid

  # branch-based traversal data
  children_count = np.bincount(mjm.body_parentid[1:], minlength=mjm.nbody)
  ancestor_chain = lambda b: ancestor_chain(mjm.body_parentid[b]) + [b] if b else []
  branches = [ancestor_chain(l) for l in np.where(children_count[1:] == 0)[0] + 1]
  m.nbranch = len(branches)

  body_branches = []
  body_branch_start = []
  offset = 0

  for branch in branches:
    body_branches.extend(branch)
    body_branch_start.append(offset)
    offset += len(branch)
  body_branch_start.append(offset)

  m.body_branches = np.array(body_branches, dtype=int)
  m.body_branch_start = np.array(body_branch_start, dtype=int)
  m.kinematics_lanes = _kinematics_lanes(mjm)

  m.mocap_bodyid = np.arange(mjm.nbody)[mjm.body_mocapid >= 0]
  m.mocap_bodyid = m.mocap_bodyid[mjm.body_mocapid[mjm.body_mocapid >= 0].argsort()]
  m.body_fluid_ellipsoid = np.zeros(mjm.nbody, dtype=bool)
  has_fluid = mjm.geom_fluid.reshape(mjm.ngeom, mujoco.mjNFLUID)[:, 0] > 0
  if np.any(has_fluid):
    fluid_bodyids = mjm.geom_bodyid[has_fluid]
    valid_mass = mjm.body_mass[fluid_bodyids] >= types.MJ_MINVAL
    m.body_fluid_ellipsoid[fluid_bodyids[valid_mass]] = True
  m.body_fluid_ellipsoid_adr = np.nonzero(m.body_fluid_ellipsoid)[0]
  body_is_free = np.zeros(mjm.nbody, dtype=bool)
  has_one_jnt = mjm.body_jntnum == 1
  if np.any(has_one_jnt):
    b_indices = np.nonzero(has_one_jnt)[0]
    jnt_adrs = mjm.body_jntadr[b_indices]
    is_free_jnt = mjm.jnt_type[jnt_adrs] == mujoco.mjtJoint.mjJNT_FREE
    if np.any(is_free_jnt):
      b_free = b_indices[is_free_jnt]
      jnt_free_adrs = jnt_adrs[is_free_jnt]
      dof_adrs = mjm.jnt_dofadr[jnt_free_adrs]
      tree_ids = mjm.dof_treeid[dof_adrs]
      tree_dof6 = mjm.tree_dofnum[tree_ids] == 6
      body_is_free[b_free] = tree_dof6
  m.body_is_free = body_is_free
  m.body_freeadr = np.nonzero(m.body_is_free)[0]
  body_fluid_box = np.zeros(mjm.nbody, dtype=bool)
  for b in range(1, mjm.nbody):
    if not m.body_fluid_ellipsoid[b] and mjm.body_mass[b] >= types.MJ_MINVAL:
      body_fluid_box[b] = True
  m.body_fluid_box_adr = np.nonzero(body_fluid_box)[0]
  jnt_limited_slide_hinge = mjm.jnt_limited & np.isin(mjm.jnt_type, (mujoco.mjtJoint.mjJNT_SLIDE, mujoco.mjtJoint.mjJNT_HINGE))
  m.jnt_limited_slide_hinge_adr = np.nonzero(jnt_limited_slide_hinge)[0]
  m.jnt_limited_ball_adr = np.nonzero(mjm.jnt_limited & (mjm.jnt_type == mujoco.mjtJoint.mjJNT_BALL))[0]

  # precompute body_isdofancestor: which DOFs affect each body
  # TODO: Investigate alternative approach such as bitmap
  body_isdofancestor = np.zeros((mjm.nbody, m.nv_pad), dtype=np.int32)
  body_isdofancestor[:, : mjm.nv] = _body_isdofancestor(mjm)
  m.body_isdofancestor = body_isdofancestor

  # precalculated geom pairs
  geom1, geom2, nxn_pairid_contact = _nxn_pairid_contact(mjm)
  m.nxn_geom_pair = np.stack((geom1, geom2), axis=1)
  m.max_efc_J_rownnz = _max_efc_J_rownnz(mjm, (geom1, geom2, nxn_pairid_contact), body_isdofancestor[:, : mjm.nv])

  sensor_collision_adr = np.nonzero(is_collision_sensor)[0]
  collision_sensor_adr = np.full(mjm.nsensor, -1)
  collision_sensor_adr[sensor_collision_adr] = np.arange(len(sensor_collision_adr))

  nxn_pairid_collision = -1 * np.ones(len(geom1), dtype=int)
  pairids = []
  sensor_collision_start_adr = []
  for i in range(sensor_collision_adr.size):
    sensorid = sensor_collision_adr[i]
    objtype = mjm.sensor_objtype[sensorid]
    objid = mjm.sensor_objid[sensorid]
    reftype = mjm.sensor_reftype[sensorid]
    refid = mjm.sensor_refid[sensorid]

    # get lists of geoms to collide
    if objtype == types.ObjType.BODY:
      n1 = mjm.body_geomnum[objid]
      id1 = mjm.body_geomadr[objid]
    else:
      n1 = 1
      id1 = objid
    if reftype == types.ObjType.BODY:
      n2 = mjm.body_geomnum[refid]
      id2 = mjm.body_geomadr[refid]
    else:
      n2 = 1
      id2 = refid

    # collide all pairs
    for geom1id in range(id1, id1 + n1):
      for geom2id in range(id2, id2 + n2):
        pairid = math.upper_tri_index(mjm.ngeom, min(geom1id, geom2id), max(geom1id, geom2id))

        if pairid in pairids:
          sensor_collision_start_adr.append(nxn_pairid_collision[pairid])
        else:
          npairids = len(pairids)
          nxn_pairid_collision[pairid] = npairids
          sensor_collision_start_adr.append(npairids)
          pairids.append(pairid)

  m.nsensorcollision = (nxn_pairid_collision >= 0).sum()
  m.sensor_collision_start_adr = np.array(sensor_collision_start_adr)
  nxn_include = (nxn_pairid_contact > -2) | (nxn_pairid_collision >= 0)

  if nxn_include.sum() < 250_000:
    opt.broadphase = types.BroadphaseType.NXN
  elif mjm.ngeom < 1000:
    opt.broadphase = types.BroadphaseType.SAP_TILE
  else:
    opt.broadphase = types.BroadphaseType.SAP_SEGMENTED

  m.nxn_geom_pair_filtered = m.nxn_geom_pair[nxn_include]
  m.nxn_pairid = np.hstack([nxn_pairid_contact.reshape((-1, 1)), nxn_pairid_collision.reshape((-1, 1))])
  m.nxn_pairid_filtered = m.nxn_pairid[nxn_include]

  if m.nxn_geom_pair_filtered.shape[0] > 0:
    b1 = mjm.geom_bodyid[m.nxn_geom_pair_filtered[:, 0]]
    b2 = mjm.geom_bodyid[m.nxn_geom_pair_filtered[:, 1]]
    if mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_SLEEP:
      # Group dynamic trees (>= 0), mocap (-2), and static (-1) so each group shares body_awake.
      k1 = np.where(mjm.body_treeid[b1] >= 0, mjm.body_treeid[b1], np.where(mjm.body_mocapid[mjm.body_rootid[b1]] >= 0, -2, -1))
      k2 = np.where(mjm.body_treeid[b2] >= 0, mjm.body_treeid[b2], np.where(mjm.body_mocapid[mjm.body_rootid[b2]] >= 0, -2, -1))
      kmin = np.minimum(k1, k2)
      kmax = np.maximum(k1, k2)
      order = np.lexsort((kmax, kmin))
      m.nxn_geom_pair_filtered = m.nxn_geom_pair_filtered[order]
      m.nxn_pairid_filtered = m.nxn_pairid_filtered[order]
      kmin = kmin[order]
      kmax = kmax[order]
      b1 = b1[order]
      b2 = b2[order]
      starts = np.concatenate(([0], np.nonzero((kmin[1:] != kmin[:-1]) | (kmax[1:] != kmax[:-1]))[0] + 1))
      group_id = np.searchsorted(starts, np.arange(len(order)), side="right") - 1
      m.nxn_geom_pair_body = np.stack((b1[starts][group_id], b2[starts][group_id]), axis=1).astype(np.int32)
      m.nxn_treepair_body = np.stack((b1[starts], b2[starts]), axis=1).astype(np.int32)
      m.nxn_treepair_adr = np.append(starts, len(order)).astype(np.int32)
    else:
      m.nxn_geom_pair_body = np.stack((b1, b2), axis=1).astype(np.int32)
      m.nxn_treepair_body = np.empty((0, 2), dtype=np.int32)
      m.nxn_treepair_adr = np.empty((0,), dtype=np.int32)
  else:
    m.nxn_geom_pair_body = np.empty((0, 2), dtype=np.int32)
    m.nxn_treepair_body = np.empty((0, 2), dtype=np.int32)
    m.nxn_treepair_adr = np.empty((0,), dtype=np.int32)

  # count contact pair types
  def geom_trid_index(i, j):
    i, j = (j, i) if j < i else (i, j)
    return (i * (2 * len(types.GeomType) - i - 1)) // 2 + j

  m.geom_pair_type_count = tuple(
    np.bincount(
      [geom_trid_index(mjm.geom_type[geom1[i]], mjm.geom_type[geom2[i]]) for i in np.arange(len(geom1)) if nxn_include[i]],
      minlength=len(types.GeomType) * (len(types.GeomType) + 1) // 2,
    )
  )

  # hull vertices in convex graph order, so the support hill climb reads a neighbor by its graph id
  m.mesh_graphvert = np.zeros_like(mjm.mesh_vert)
  for i in np.nonzero(mjm.mesh_graphadr >= 0)[0]:
    graphadr, vertadr = mjm.mesh_graphadr[i], mjm.mesh_vertadr[i]
    numvert = mjm.mesh_graph[graphadr]
    vert_globalid = mjm.mesh_graph[graphadr + 2 + numvert : graphadr + 2 + 2 * numvert]
    m.mesh_graphvert[vertadr : vertadr + numvert] = mjm.mesh_vert[vertadr + vert_globalid]

  # filter plugins for only geom plugins, drop the rest
  m.plugin, m.plugin_attr = [], []
  m.geom_plugin_index = np.full_like(mjm.geom_type, -1)
  plugin_index = {}

  for i in range(len(mjm.geom_plugin)):
    p = int(mjm.geom_plugin[i])
    if p == -1:
      continue
    if p in plugin_index:
      m.geom_plugin_index[i] = plugin_index[p]
      continue
    plugin_index[p] = len(m.plugin)
    m.geom_plugin_index[i] = len(m.plugin)
    m.plugin.append(mjm.plugin[p])
    start = mjm.plugin_attradr[p]
    end = mjm.plugin_attradr[p + 1] if p + 1 < mjm.nplugin else len(mjm.plugin_attr)
    values = mjm.plugin_attr[start:end]
    attr_values = []
    current = []
    for v in values:
      if v == 0:
        if current:
          s = "".join(chr(int(x)) for x in current)
          attr_values.append(float(s))
          current = []
        else:
          # preserve positional index for unset NUL-terminated attributes
          attr_values.append(0.0)
      else:
        current.append(v)
    if len(attr_values) > types._NPLUGINATTR:
      raise ValueError(f"Plugin has {len(attr_values)} attributes, which exceeds the maximum of {types._NPLUGINATTR}. ")
    # pad with zeros to _NPLUGINATTR
    attr_values += [0.0] * (types._NPLUGINATTR - len(attr_values))
    m.plugin_attr.append(attr_values[: types._NPLUGINATTR])
  m.nplugin = len(m.plugin)

  # equality constraint addresses
  m.eq_connect_adr = np.nonzero(mjm.eq_type == types.EqType.CONNECT)[0]
  m.eq_wld_adr = np.nonzero(mjm.eq_type == types.EqType.WELD)[0]
  m.eq_jnt_adr = np.nonzero(mjm.eq_type == types.EqType.JOINT)[0]
  m.eq_ten_adr = np.nonzero(mjm.eq_type == types.EqType.TENDON)[0]
  m.eq_flex_adr = np.nonzero(mjm.eq_type == types.EqType.FLEX)[0]
  all_flexstrain_adr = np.nonzero(mjm.eq_type == types.EqType.FLEXSTRAIN)[0]
  vol_flexstrain_adr = []
  flexstrain_J_rownnz = []
  flexstrain_J_colind = []

  for eqid in all_flexstrain_adr:
    eqid = int(eqid)
    f = int(mjm.eq_obj1id[eqid])
    order = int(mjm.flex_interp[f])
    if order <= 0:
      continue
    nstart = int(mjm.flex_nodeadr[f])
    # Volume mode: 3D cell eigenmodes
    vol_flexstrain_adr.append(eqid)
    ci = int(mjm.eq_data[eqid, 0])
    cj = int(mjm.eq_data[eqid, 1])
    ck = int(mjm.eq_data[eqid, 2])
    cellnum = mjm.flex_cellnum[f]
    cy = int(cellnum[1])
    cz = int(cellnum[2])
    ny_g = cy * order + 1
    nz_g = cz * order + 1
    node_bodies = [
      mjm.flex_nodebodyid[nstart + (ci * order + li) * ny_g * nz_g + (cj * order + lj) * nz_g + (ck * order + lk)]
      for li in range(order + 1)
      for lj in range(order + 1)
      for lk in range(order + 1)
    ]
    active_dof_mask = np.any(body_isdofancestor[node_bodies, :] != 0, axis=0)
    sorted_dofs = np.nonzero(active_dof_mask)[0].tolist()
    flexstrain_J_rownnz.append(len(sorted_dofs))
    flexstrain_J_colind.extend(sorted_dofs)

  m.eq_flexstrain_adr = np.array(vol_flexstrain_adr, dtype=np.int32)
  m.neq_flexstrain = m.eq_flexstrain_adr.size
  if m.neq_flexstrain > 0:
    m.flexstrain_J_rownnz = np.array(flexstrain_J_rownnz, dtype=np.int32)
    m.flexstrain_J_colind = np.array(flexstrain_J_colind, dtype=np.int32)
    m.flexstrain_J_rowadr = np.cumsum([0] + flexstrain_J_rownnz[:-1], dtype=np.int32)
  else:
    m.flexstrain_J_rownnz = np.zeros((0,), dtype=np.int32)
    m.flexstrain_J_rowadr = np.zeros((0,), dtype=np.int32)
    m.flexstrain_J_colind = np.zeros((0,), dtype=np.int32)
  m.nJfs = m.flexstrain_J_colind.size

  # fixed tendon
  m.tendon_jnt_adr, m.wrap_jnt_adr = [], []
  for i in range(mjm.ntendon):
    adr = mjm.tendon_adr[i]
    if m.tendon_type[i] == types.TendonType.FIXED:
      tendon_num = mjm.tendon_num[i]
      for j in range(tendon_num):
        m.tendon_jnt_adr.append(i)
        m.wrap_jnt_adr.append(adr + j)

  # spatial tendon
  m.tendon_site_pair_adr, m.tendon_geom_adr, m.tendon_geom_wrapadr = [], [], []
  for i, tendon_num in enumerate(mjm.tendon_num):
    adr = mjm.tendon_adr[i]
    # first geom wrap of this tendon, indexing the geom wrap arrays
    m.tendon_geom_wrapadr.append(len(m.tendon_geom_adr))
    for j in range(tendon_num):
      wrap_type = mjm.wrap_type[adr + j]
      if j < tendon_num - 1:
        next_wrap_type = mjm.wrap_type[adr + j + 1]
        if wrap_type == mujoco.mjtWrap.mjWRAP_SITE and next_wrap_type == mujoco.mjtWrap.mjWRAP_SITE:
          m.tendon_site_pair_adr.append(i)
      if wrap_type in (types.WrapType.SPHERE, types.WrapType.CYLINDER, types.WrapType.SPOOL):
        m.tendon_geom_adr.append(i)

  m.tendon_limited_adr = np.nonzero(mjm.tendon_limited)[0]
  m.wrap_site_adr = np.nonzero(mjm.wrap_type == mujoco.mjtWrap.mjWRAP_SITE)[0]
  m.wrap_site_pair_adr = np.setdiff1d(m.wrap_site_adr[np.nonzero(np.diff(m.wrap_site_adr) == 1)[0]], mjm.tendon_adr[1:] - 1)
  is_wrap_geom = np.isin(mjm.wrap_type, [types.WrapType.SPHERE, types.WrapType.CYLINDER, types.WrapType.SPOOL])
  m.wrap_geom_adr = np.nonzero(is_wrap_geom)[0]

  # chains of consecutive geoms between two sites, possibly starting with a spool: first geom (index
  # into wrap_geom_adr), max length
  m.wrap_chain_adr, m.max_wrap_chain = [], 0
  for i, adr in enumerate(m.wrap_geom_adr):
    if is_wrap_geom[adr + 1] and not is_wrap_geom[adr - 1]:
      m.wrap_chain_adr.append(i)
      ngeom = 1
      while is_wrap_geom[adr + ngeom]:
        ngeom += 1
      m.max_wrap_chain = max(m.max_wrap_chain, ngeom)

  wrap_site_pair_lca = []
  for adr in m.wrap_site_pair_adr:
    site0_body = mjm.site_bodyid[mjm.wrap_objid[adr]]
    site1_body = mjm.site_bodyid[mjm.wrap_objid[adr + 1]]
    wrap_site_pair_lca.append(_lowest_common_ancestor(mjm.body_parentid, site0_body, site1_body))
  m.wrap_site_pair_lca = np.array(wrap_site_pair_lca, dtype=np.int32)
  wrap_geom_lca = []
  for adr in m.wrap_geom_adr:
    if is_wrap_geom[adr - 1] or is_wrap_geom[adr + 1]:
      wrap_geom_lca.append((0, 0, 0))
      continue
    site0_body = mjm.site_bodyid[mjm.wrap_objid[adr - 1]]
    geom_body = mjm.geom_bodyid[mjm.wrap_objid[adr]]
    site1_body = mjm.site_bodyid[mjm.wrap_objid[adr + 1]]
    wrap_geom_lca.append(
      (
        _lowest_common_ancestor(mjm.body_parentid, site0_body, geom_body),
        _lowest_common_ancestor(mjm.body_parentid, geom_body, site1_body),
        _lowest_common_ancestor(mjm.body_parentid, site0_body, site1_body),
      )
    )
  m.wrap_geom_lca = np.array(wrap_geom_lca, dtype=np.int32).reshape(-1, 3)

  # pulley wrap address
  m.wrap_pulley_adr = np.full(mjm.nwrap, -1, dtype=int)
  pulley_adr = np.nonzero(mjm.wrap_type == mujoco.mjtWrap.mjWRAP_PULLEY)[0]
  for tadr, tnum in zip(mjm.tendon_adr, mjm.tendon_num):
    for padr in pulley_adr:
      if tadr <= padr < tadr + tnum:
        m.wrap_pulley_adr[padr : tadr + tnum] = padr

  m.actuator_trntype_body_adr = np.nonzero(mjm.actuator_trntype == mujoco.mjtTrn.mjTRN_BODY)[0]

  # sensor addresses
  is_contact = mjm.sensor_type == mujoco.mjtSensor.mjSENS_CONTACT
  m.sensor_pos_adr = np.nonzero(
    (mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_POS)
    & (mjm.sensor_type != mujoco.mjtSensor.mjSENS_JOINTLIMITPOS)
    & (mjm.sensor_type != mujoco.mjtSensor.mjSENS_TENDONLIMITPOS)
    & ~is_contact
  )[0]
  m.sensor_limitpos_adr = np.nonzero(
    (mjm.sensor_type == mujoco.mjtSensor.mjSENS_JOINTLIMITPOS) | (mjm.sensor_type == mujoco.mjtSensor.mjSENS_TENDONLIMITPOS)
  )[0]
  m.sensor_vel_adr = np.nonzero(
    (mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_VEL)
    & (mjm.sensor_type != mujoco.mjtSensor.mjSENS_JOINTLIMITVEL)
    & (mjm.sensor_type != mujoco.mjtSensor.mjSENS_TENDONLIMITVEL)
    & ~is_contact
  )[0]
  m.sensor_limitvel_adr = np.nonzero(
    (mjm.sensor_type == mujoco.mjtSensor.mjSENS_JOINTLIMITVEL) | (mjm.sensor_type == mujoco.mjtSensor.mjSENS_TENDONLIMITVEL)
  )[0]
  acc_excluded_sensors = (
    mujoco.mjtSensor.mjSENS_TOUCH,
    mujoco.mjtSensor.mjSENS_CONTACT,
    mujoco.mjtSensor.mjSENS_JOINTLIMITFRC,
    mujoco.mjtSensor.mjSENS_TENDONLIMITFRC,
    mujoco.mjtSensor.mjSENS_TENDONACTFRC,
  )
  m.sensor_acc_adr = np.nonzero(
    (mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_ACC) & ~np.isin(mjm.sensor_type, acc_excluded_sensors)
  )[0]
  m.sensor_stage_pos_adr = np.nonzero(mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_POS)[0]
  m.sensor_stage_vel_adr = np.nonzero(mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_VEL)[0]
  m.sensor_stage_acc_adr = np.nonzero(mjm.sensor_needstage == mujoco.mjtStage.mjSTAGE_ACC)[0]
  # map each ray to its sensor id and each sensor to its starting ray index
  m.sensor_rangefinder_adr = np.repeat(rf_sensors, rf_nrays)
  m.rangefinder_sensor_adr = np.full(mjm.nsensor, -1)
  m.rangefinder_sensor_adr[rf_sensors] = np.cumsum(rf_nrays) - rf_nrays
  m.collision_sensor_adr = np.full(mjm.nsensor, -1)
  m.collision_sensor_adr[sensor_collision_adr] = np.arange(len(sensor_collision_adr))
  m.sensor_touch_adr = np.nonzero(mjm.sensor_type == mujoco.mjtSensor.mjSENS_TOUCH)[0]
  limitfrc_sensors = (mujoco.mjtSensor.mjSENS_JOINTLIMITFRC, mujoco.mjtSensor.mjSENS_TENDONLIMITFRC)
  m.sensor_limitfrc_adr = np.nonzero(np.isin(mjm.sensor_type, limitfrc_sensors))[0]
  has_hist = mjm.sensor_history[:, 0] > 0
  hist_batched = "sensor_history" in batch_sizes
  maybe_hist = has_hist | hist_batched
  is_user = mjm.sensor_type == mujoco.mjtSensor.mjSENS_USER
  always_plain = ~maybe_hist & ~is_user
  maybe_plain = (~has_hist | hist_batched) & ~is_user
  maybe_delayed = maybe_hist & ((mjm.sensor_delay > 0) | ("sensor_delay" in batch_sizes)) & ~is_user
  is_collision = np.isin(
    mjm.sensor_type,
    (mujoco.mjtSensor.mjSENS_GEOMDIST, mujoco.mjtSensor.mjSENS_GEOMNORMAL, mujoco.mjtSensor.mjSENS_GEOMFROMTO),
  )
  m.has_sensor_history = bool(mjm.nhistory > 0 and maybe_hist.any())
  m.has_sensor_delay = bool(m.has_sensor_history and maybe_delayed.any())
  m.has_sensor_collision_interval = bool(
    m.has_sensor_history
    and (is_collision & maybe_hist & ((mjm.sensor_interval[:, 0] > 0) | ("sensor_interval" in batch_sizes))).any()
  )
  m.sensor_user_stages = sum(1 << int(s) for s in np.unique(mjm.sensor_needstage[is_user]))
  m.sensor_history_stages = sum(1 << int(s) for s in np.unique(mjm.sensor_needstage[maybe_hist])) if m.has_sensor_history else 0
  m.sensor_plain_stages = sum(1 << int(s) for s in np.unique(mjm.sensor_needstage[maybe_plain]))
  m.sensor_delayed_stages = (
    sum(1 << int(s) for s in np.unique(mjm.sensor_needstage[maybe_delayed])) if m.has_sensor_delay else 0
  )
  m.sensor_plain_types = sum(1 << int(t) for t in np.unique(mjm.sensor_type[always_plain]))
  m.sensor_maybe_plain_types = sum(1 << int(t) for t in np.unique(mjm.sensor_type[maybe_plain]))
  m.sensor_delayed_types = sum(1 << int(t) for t in np.unique(mjm.sensor_type[maybe_delayed])) if m.has_sensor_delay else 0
  m.sensor_e_potential = bool(np.any(mjm.sensor_type == mujoco.mjtSensor.mjSENS_E_POTENTIAL))
  m.sensor_e_kinetic = bool(np.any(mjm.sensor_type == mujoco.mjtSensor.mjSENS_E_KINETIC))
  m.sensor_tendonactfrc_adr = np.nonzero(mjm.sensor_type == mujoco.mjtSensor.mjSENS_TENDONACTFRC)[0]
  subtreevel_sensors = (mujoco.mjtSensor.mjSENS_SUBTREELINVEL, mujoco.mjtSensor.mjSENS_SUBTREEANGMOM)
  m.sensor_subtree_vel = bool(np.isin(mjm.sensor_type, subtreevel_sensors).any())
  is_sorted = np.isin(mjm.sensor_intprm[:, 1], (1, 2))  # mindist, maxforce

  def _contact_stage_adr(stage):
    adr = np.nonzero(is_contact & (mjm.sensor_needstage == stage))[0]
    mask = is_sorted[adr]
    return np.concatenate((adr[mask], adr[~mask])), int(mask.sum())

  m.sensor_contact_pos_adr, m.nsensor_contact_sort_pos = _contact_stage_adr(mujoco.mjtStage.mjSTAGE_POS)
  m.sensor_contact_vel_adr, m.nsensor_contact_sort_vel = _contact_stage_adr(mujoco.mjtStage.mjSTAGE_VEL)
  m.sensor_contact_acc_adr, m.nsensor_contact_sort_acc = _contact_stage_adr(mujoco.mjtStage.mjSTAGE_ACC)
  m.sensor_rne_postconstraint = bool(
    np.isin(
      mjm.sensor_type,
      [
        mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        mujoco.mjtSensor.mjSENS_FORCE,
        mujoco.mjtSensor.mjSENS_TORQUE,
        mujoco.mjtSensor.mjSENS_FRAMELINACC,
        mujoco.mjtSensor.mjSENS_FRAMEANGACC,
      ],
    ).any()
  )
  # exclude attached site or camera body from ray intersection
  rf_bodyids = np.array(
    [
      mjm.site_bodyid[mjm.sensor_objid[i]]
      if mjm.sensor_objtype[i] == mujoco.mjtObj.mjOBJ_SITE
      else mjm.cam_bodyid[mjm.sensor_objid[i]]
      for i in rf_sensors
    ],
    dtype=int,
  )
  m.sensor_rangefinder_bodyid = np.repeat(rf_bodyids, rf_nrays)
  m.taxel_vertadr = [
    j + mjm.mesh_vertadr[mjm.sensor_objid[i]]
    for i in range(mjm.nsensor)
    if mjm.sensor_type[i] == mujoco.mjtSensor.mjSENS_TACTILE
    for j in range(mjm.mesh_vertnum[mjm.sensor_objid[i]])
  ]
  m.taxel_sensorid = [
    i
    for i in range(mjm.nsensor)
    if mjm.sensor_type[i] == mujoco.mjtSensor.mjSENS_TACTILE
    for j in range(mjm.mesh_vertnum[mjm.sensor_objid[i]])
  ]
  tactile_geomid = mjm.sensor_refid[mjm.sensor_type == mujoco.mjtSensor.mjSENS_TACTILE]
  tactile_weldid = mjm.body_weldid[mjm.geom_bodyid[tactile_geomid]]
  unique_tactile_welds = np.unique(tactile_weldid)
  m.ntactileweld = int(len(unique_tactile_welds))
  weld_tactile_id = np.full(mjm.nbody, -1, dtype=np.int32)
  for idx, weld in enumerate(unique_tactile_welds):
    weld_tactile_id[weld] = idx
  m.weld_tactile_id = weld_tactile_id

  # Per-block scalar/tile/sparse layout (see m_block_layout).
  _lay = m_block_layout(mjm)
  m.qLD_block_total = _lay["total"]  # packed dense region length / offset of the LDL region
  m.qLD_block_adr = _lay["dof_adr"]

  # inv(M) is block diagonal per tree: one dense block per tree
  tree_area = mjm.tree_dofnum * mjm.tree_dofnum
  m.Minv_block_total = int(tree_area.sum())
  m.Minv_block_adr = (np.cumsum(tree_area) - tree_area)[mjm.dof_treeid]
  m.Minv_block_dofmax = int(mjm.tree_dofnum.max(initial=0))

  scalar_tiles = [
    types.TileSet(
      adr=wp.array(_lay["scalar_tiles"][size], dtype=int),
      size=size,
    )
    for size in sorted(_lay["scalar_tiles"])
  ]
  gather_tiles = [
    types.TileSet(adr=wp.array(_lay["gather_tiles"][size], dtype=int), size=size) for size in sorted(_lay["gather_tiles"])
  ]
  m.M_tiles = tuple(scalar_tiles + gather_tiles)

  # Sparse rows are full ancestor chains; their depth is M_rownnz - 1.
  m.dof_subtreenum = np.ones(mjm.nv, dtype=np.int32)
  for i in reversed(range(mjm.nv)):
    if mjm.dof_parentid[i] >= 0:
      m.dof_subtreenum[mjm.dof_parentid[i]] += m.dof_subtreenum[i]
  sparse_blocks = [(start, size) for start, size in _m_blocks(mjm) if _lay["dof_adr"][start] == types.Q_LD_BLOCK_SPARSE]
  level_adr, pair_adr, pairs = [0], [], []
  for start, size in sparse_blocks:
    depth = mjm.M_rownnz[start : start + size] - 1
    for level in range(int(depth.max()) + 1):
      pair_adr.append(len(pairs))
      for i in np.flatnonzero(depth == level) + start:
        pairs.extend((i, j) for j in range(mjm.M_rownnz[i]))
    pair_adr.append(len(pairs))
    level_adr.append(len(pair_adr))
  m.qLD_fused_level_adr = level_adr
  m.qLD_fused_pair_adr = pair_adr
  m.qLD_fused_pairs = np.array(pairs, dtype=np.int32).reshape(-1, 2)
  # Match block width to the average number of factor entries per dependency level.
  nlevel = max(1, len(pair_adr) - len(sparse_blocks))
  mean_width = max(1, (len(pairs) + nlevel - 1) // nlevel)
  m.block_dim.factor_LD_sparse_fused = max(64, min(512, 1 << (mean_width - 1).bit_length()))

  # Group sparse LDL updates by tree depth. Block-path DOFs never touch the LDL region.
  sparse_updates, dof_depth = {}, np.zeros(mjm.nv, dtype=int) - 1

  for k in range(mjm.nv):
    # skip diagonal rows
    if mjm.M_rownnz[k] == 1:
      continue
    dof_depth[k] = dof_depth[mjm.dof_parentid[k]] + 1
    if _lay["dof_adr"][k] != types.Q_LD_BLOCK_SPARSE:
      continue
    i = mjm.dof_parentid[k]
    diag_k = mjm.M_rowadr[k] + mjm.M_rownnz[k] - 1
    Madr_ki = diag_k - 1
    while i > -1:
      sparse_updates.setdefault(dof_depth[i], []).append((i, k, Madr_ki))
      i = mjm.dof_parentid[i]
      Madr_ki -= 1
  m.qLD_updates = tuple(wp.array(sparse_updates[i], dtype=wp.vec3i) for i in sorted(sparse_updates))

  # Build concatenated updates for fused kernel
  all_updates_flat = []
  level_offsets = [0]
  for level in sorted(sparse_updates):
    all_updates_flat.extend(sparse_updates[level])
    level_offsets.append(len(all_updates_flat))
  m.qLD_all_updates = all_updates_flat if all_updates_flat else [(0, 0, 0)]
  m.qLD_level_offsets = level_offsets

  # M_elemid maps (row, col) -> madr index in the native CSR M layout
  M_elemid = np.full((mjm.nv, mjm.nv), -1, dtype=np.int32)
  # M_hinit_i: row index of each CSR entry (its madr is the flat index). The dense Newton H-init
  # uses (M_hinit_i, M_colind) to scatter M's upper triangle into the dense H tile from CSR.
  M_hinit_i = np.zeros(mjm.nC, dtype=np.int32)
  for i in range(mjm.nv):
    rowadr = mjm.M_rowadr[i]
    rownnz = mjm.M_rownnz[i]
    for k in range(rownnz):
      madr = rowadr + k
      col = int(mjm.M_colind[madr])
      M_elemid[i, col] = madr
      M_hinit_i[madr] = i
  m.M_elemid = M_elemid
  m.M_hinit_i = M_hinit_i

  # Precompute per-block gather indices for the dense-block densify (tile_load_indexed). For each
  # dense block and flat slot (row, col), store the CSR address of M[max(i,j), min(i,j)], or nC
  # (out of bounds -> read as 0) for structurally absent pairs. Laid out [block, slot] so the kernel
  # reads slice (block_size^2,) at offset blk * block_size^2.
  for tile in gather_tiles:
    sz = tile.size
    starts = np.array(_lay["gather_tiles"][sz], dtype=np.int32)
    dofs = starts[:, None] + np.arange(sz)[None, :]  # (nblock, sz) global dof per block row
    gi = dofs[:, :, None]  # (nblock, sz, 1)
    gj = dofs[:, None, :]  # (nblock, 1, sz)
    elemid = M_elemid[np.maximum(gi, gj), np.minimum(gi, gj)]  # (nblock, sz, sz), -1 if absent
    elemid = np.where(elemid >= 0, elemid, mjm.nC)
    tile.elemid = wp.array(elemid.reshape(-1).astype(np.int32), dtype=int)

  # indices for sparse qD_fullm (used in RNE derivatives)
  # D-structure is the full square sparsity pattern (both upper and lower triangle)
  m.qD_fullm_i, m.qD_fullm_j = [], []
  for i in range(mjm.nv):
    rowadr = mjm.D_rowadr[i]
    rownnz = mjm.D_rownnz[i]
    for k in range(rownnz):
      m.qD_fullm_i.append(i)
      m.qD_fullm_j.append(int(mjm.D_colind[rowadr + k]))
  m.nD = mjm.nD

  # Gather-based sparse mul_m: for each row, all (col, madr) including diagonal
  row_elements = [[] for _ in range(mjm.nv)]

  for i in range(mjm.nv):
    rowadr = mjm.M_rowadr[i]
    rownnz = mjm.M_rownnz[i]
    for k in range(rownnz):
      madr = rowadr + k
      col = int(mjm.M_colind[madr])
      row_elements[i].append((col, madr))  # row i gathers M[i,col] * vec[col]
      if i != col:
        row_elements[col].append((i, madr))  # row col gathers M[i,col] * vec[i]

  # Flatten into CSR-like arrays
  m.M_mulm_rowadr = [0]
  m.M_mulm_entry = []
  for row in row_elements:
    m.M_mulm_entry.extend((int(madr) << 32) | col for col, madr in row)
    m.M_mulm_rowadr.append(len(m.M_mulm_entry))

  m.flexedge_J_rownnz = mjm.flexedge_J_rownnz
  m.flexedge_J_rowadr = mjm.flexedge_J_rowadr
  m.flexedge_J_colind = mjm.flexedge_J_colind.reshape(-1)

  # Populate lookup maps
  flex_elemflexid = np.zeros(mjm.nflexelem, dtype=np.int32)
  flex_edgeflexid = np.zeros(mjm.nflexedge, dtype=np.int32)
  flex_shellflexid = np.zeros(mjm.nflexshelldata, dtype=np.int32)
  flex_vertflexid = np.zeros(mjm.nflexvert, dtype=np.int32)
  flex_shelladr = np.zeros(mjm.nflex, dtype=np.int32)
  flex_efcnum = np.zeros(mjm.nflex, dtype=np.int32)
  flex_efcnnz = np.zeros(mjm.nflex, dtype=np.int32)
  flexedge_efcadr = np.full(mjm.nflexedge, -1, dtype=np.int32)
  flexedge_efcnnzadr = np.zeros(mjm.nflexedge, dtype=np.int32)

  if mjm.nflex > 0:
    shell_offset = 0
    for fi in range(mjm.nflex):
      elem_start = mjm.flex_elemadr[fi]
      elem_num = mjm.flex_elemnum[fi]
      flex_elemflexid[elem_start : elem_start + elem_num] = fi

      edge_start = mjm.flex_edgeadr[fi]
      edge_num = mjm.flex_edgenum[fi]
      flex_edgeflexid[edge_start : edge_start + edge_num] = fi

      # edge equality rows of a flex are allocated as one block: rigid edges, edges without
      # DOFs and interpolated flexes have no rows
      if mjm.flex_interp[fi] == 0:
        edges = np.arange(edge_start, edge_start + edge_num)
        edges = edges[~mjm.flexedge_rigid[edges].astype(bool) & (mjm.flexedge_J_rownnz[edges] > 0)]
        edge_nnz = mjm.flexedge_J_rownnz[edges]
        flexedge_efcadr[edges] = np.arange(edges.size)
        flexedge_efcnnzadr[edges] = np.cumsum(edge_nnz) - edge_nnz
        flex_efcnum[fi] = edges.size
        flex_efcnnz[fi] = edge_nnz.sum()

      flex_shelladr[fi] = shell_offset
      shell_num = mjm.flex_shellnum[fi]
      flex_shellflexid[shell_offset : shell_offset + shell_num] = fi
      shell_offset += shell_num

      vert_start = mjm.flex_vertadr[fi]
      vert_num = mjm.flex_vertnum[fi]
      flex_vertflexid[vert_start : vert_start + vert_num] = fi

  m.flex_elemflexid = flex_elemflexid
  m.flex_edgeflexid = flex_edgeflexid
  m.flex_shellflexid = flex_shellflexid
  m.flex_vertflexid = flex_vertflexid
  flex_nodeflexid = np.zeros(mjm.nflexnode, dtype=np.int32)
  for fi in range(mjm.nflex):
    na = int(mjm.flex_nodeadr[fi])
    nn = int(mjm.flex_nodenum[fi])
    if nn > 0:
      flex_nodeflexid[na : na + nn] = fi
  m.flex_nodeflexid = flex_nodeflexid
  m.flex_shelladr = flex_shelladr
  m.flex_efcnum = flex_efcnum
  m.flex_efcnnz = flex_efcnnz
  m.flexedge_efcadr = flexedge_efcadr
  m.flexedge_efcnnzadr = flexedge_efcnnzadr

  # Precompute unified IPC surface topology (2D elements + 3D boundary shells) and trilinear metadata.
  ipc_tri_adr = np.full(mjm.nflex, -1, dtype=np.int32)
  ipc_tri_num = np.zeros(mjm.nflex, dtype=np.int32)
  ipc_edge_adr_local = np.full(mjm.nflex, -1, dtype=np.int32)
  ipc_edge_num_local = np.zeros(mjm.nflex, dtype=np.int32)
  ipc_tet_adr = np.full(mjm.nflex, -1, dtype=np.int32)
  ipc_vert_is_surf = np.zeros(mjm.nflexvert, dtype=bool)
  ipc_tris_list: list[tuple[int, int, int]] = []
  ipc_tri_edge_list: list[tuple[int, int, int]] = []
  ipc_edges_list: list[tuple[int, int]] = []
  ipc_tet_tri_list: list[tuple[int, int, int, int]] = []
  _tet_faces = ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3))
  for fi in range(mjm.nflex):
    if not ipc_supported_mask[fi]:
      continue
    va = int(mjm.flex_vertadr[fi])
    vn = int(mjm.flex_vertnum[fi])
    tri_off = len(ipc_tris_list)
    edge_off = len(ipc_edges_list)
    ipc_edge_adr_local[fi] = edge_off
    if int(mjm.flex_dim[fi]) == 2:
      ipc_vert_is_surf[va : va + vn] = True
      ne = int(mjm.flex_elemnum[fi])
      ed_base = int(mjm.flex_elemdataadr[fi])
      ipc_tri_adr[fi] = tri_off
      ipc_tri_num[fi] = ne
      for e in range(ne):
        t0 = va + int(mjm.flex_elem[ed_base + 3 * e + 0])
        t1 = va + int(mjm.flex_elem[ed_base + 3 * e + 1])
        t2 = va + int(mjm.flex_elem[ed_base + 3 * e + 2])
        ipc_tris_list.append((t0, t1, t2))
      ee_adr = int(mjm.flex_elemedgeadr[fi])
      if ee_adr >= 0 and mjm.flex_elemedge.size > 0:
        nedge_f = int(mjm.flex_edgenum[fi])
        eadr_f = int(mjm.flex_edgeadr[fi])
        for ei in range(nedge_f):
          u = va + int(mjm.flex_edge[eadr_f + ei, 0])
          v = va + int(mjm.flex_edge[eadr_f + ei, 1])
          ipc_edges_list.append((u, v))
        for e in range(ne):
          e0 = edge_off + int(mjm.flex_elemedge[ee_adr + 3 * e + 0])
          e1 = edge_off + int(mjm.flex_elemedge[ee_adr + 3 * e + 1])
          e2 = edge_off + int(mjm.flex_elemedge[ee_adr + 3 * e + 2])
          ipc_tri_edge_list.append((e0, e1, e2))
      else:
        edge_map: dict[tuple[int, int], int] = {}
        for e in range(ne):
          tri_v = ipc_tris_list[tri_off + e]
          te = [0, 0, 0]
          for j in range(3):
            u, v = tri_v[j], tri_v[(j + 1) % 3]
            key = (u, v) if u < v else (v, u)
            eid = edge_map.get(key)
            if eid is None:
              eid = len(ipc_edges_list)
              edge_map[key] = eid
              ipc_edges_list.append(key)
            te[j] = eid
          ipc_tri_edge_list.append((te[0], te[1], te[2]))
    else:
      # 3D trilinear flex: boundary surface is flex_shell, mapped from boundary tets (elemlayer == 0)
      ns = int(mjm.flex_shellnum[fi])
      sbase = int(mjm.flex_shelldataadr[fi])
      ipc_tri_adr[fi] = tri_off
      ipc_tri_num[fi] = ns
      face_map: dict[tuple[int, int, int], int] = {}
      edge_map_3d: dict[tuple[int, int], int] = {}
      for s in range(ns):
        a = int(mjm.flex_shell[sbase + 3 * s + 0])
        b = int(mjm.flex_shell[sbase + 3 * s + 1])
        c = int(mjm.flex_shell[sbase + 3 * s + 2])
        ga, gb, gc = va + a, va + b, va + c
        ipc_vert_is_surf[ga] = True
        ipc_vert_is_surf[gb] = True
        ipc_vert_is_surf[gc] = True
        tri_id = tri_off + s
        ipc_tris_list.append((ga, gb, gc))
        face_map[tuple(sorted((a, b, c)))] = tri_id
        sv = (ga, gb, gc)
        te = [0, 0, 0]
        for j in range(3):
          u, v = sv[j], sv[(j + 1) % 3]
          key = (u, v) if u < v else (v, u)
          eid = edge_map_3d.get(key)
          if eid is None:
            eid = len(ipc_edges_list)
            edge_map_3d[key] = eid
            ipc_edges_list.append(key)
          te[j] = eid
        ipc_tri_edge_list.append((te[0], te[1], te[2]))
      # Map each tet to its 0..4 boundary shell triangles (matching C buildDim3Surf)
      ne = int(mjm.flex_elemnum[fi])
      eadr = int(mjm.flex_elemadr[fi])
      ed_base = int(mjm.flex_elemdataadr[fi])
      ipc_tet_adr[fi] = len(ipc_tet_tri_list)
      for e in range(ne):
        if int(mjm.flex_elemlayer[eadr + e]) != 0:
          ipc_tet_tri_list.append((-1, -1, -1, -1))
          continue
        tv = (
          int(mjm.flex_elem[ed_base + 4 * e + 0]),
          int(mjm.flex_elem[ed_base + 4 * e + 1]),
          int(mjm.flex_elem[ed_base + 4 * e + 2]),
          int(mjm.flex_elem[ed_base + 4 * e + 3]),
        )
        matched = [-1, -1, -1, -1]
        cnt = 0
        for f0, f1, f2 in _tet_faces:
          tid = face_map.get(tuple(sorted((tv[f0], tv[f1], tv[f2]))))
          if tid is not None:
            matched[cnt] = tid
            cnt += 1
        ipc_tet_tri_list.append((matched[0], matched[1], matched[2], matched[3]))
    ipc_edge_num_local[fi] = len(ipc_edges_list) - edge_off

  nipctri = len(ipc_tris_list)
  nipcedge = len(ipc_edges_list)
  nipctet = len(ipc_tet_tri_list)
  ipc_tri_arr = np.array(ipc_tris_list, dtype=np.int32).reshape(nipctri, 3)
  ipc_tri_edge_arr = np.array(ipc_tri_edge_list, dtype=np.int32).reshape(nipctri, 3)
  ipc_edge_arr = np.array(ipc_edges_list, dtype=np.int32).reshape(nipcedge, 2)
  ipc_edge_tri = np.full(nipcedge, 1 << 30, dtype=np.int32)
  if nipctri > 0:
    tids = np.repeat(np.arange(nipctri, dtype=np.int32), 3)
    np.minimum.at(ipc_edge_tri, ipc_tri_edge_arr.ravel(), tids)
  m.ipc_tri_adr = ipc_tri_adr
  m.ipc_tri = ipc_tri_arr
  m.ipc_tri_edge = ipc_tri_edge_arr
  m.ipc_edge = ipc_edge_arr
  m.ipc_edge_tri = ipc_edge_tri
  m.ipc_vert_is_surf = ipc_vert_is_surf
  m.ipc_tet_adr = ipc_tet_adr
  m.ipc_tet_tri = np.array(ipc_tet_tri_list, dtype=np.int32).reshape(nipctet, 4)

  # Precompute trilinear IPC self-collision cell ranges, rest boundary dual areas, and node elastic mass floor.
  if m.has_ipc_interp_flex:
    ipc_vert_cell_lo = np.zeros((mjm.nflexvert, 3), dtype=np.int32)
    ipc_vert_cell_hi = np.zeros((mjm.nflexvert, 3), dtype=np.int32)
    ipc_vert_varea = np.zeros(mjm.nflexvert, dtype=np.float32)
    ipc_node_emass = np.zeros(mjm.nflexnode, dtype=np.float32)
    vert0_3d = mjm.flex_vert0.reshape(-1, 3)
    emass_scale = types.IPC_ELASTIC_MU_SCALE / (3.0 * types.FLEXCONTACT_OMEGA2)
    for fi in range(mjm.nflex):
      if not (ipc_supported_mask[fi] and int(mjm.flex_interp[fi]) == 1):
        continue
      va = int(mjm.flex_vertadr[fi])
      vn = int(mjm.flex_vertnum[fi])
      cx, cy, cz = int(mjm.flex_cellnum[fi, 0]), int(mjm.flex_cellnum[fi, 1]), int(mjm.flex_cellnum[fi, 2])
      cn_vec = np.array([cx, cy, cz], dtype=np.float64)
      cn_max = np.array([cx - 1, cy - 1, cz - 1], dtype=np.int32)
      # Cell ranges (matches C mjc_vertCellRange)
      coords = vert0_3d[va : va + vn]
      u = coords * cn_vec
      eps = 1e-6 * cn_vec
      lo = np.clip(np.floor(u - eps).astype(np.int32), 0, cn_max)
      hi = np.clip(np.floor(u + eps).astype(np.int32), 0, cn_max)
      vcells = mjm.flex_vertcell[va : va + vn]
      base_ijk = np.clip(np.floor(u).astype(np.int32), 0, cn_max)
      base_cell = base_ijk[:, 0] * (cy * cz) + base_ijk[:, 1] * cz + base_ijk[:, 2]
      redir = (vcells >= 0) & (vcells != base_cell)
      if np.any(redir):
        rc = vcells[redir]
        rijk = np.stack([rc // (cy * cz), (rc // cz) % cy, rc % cz], axis=-1).astype(np.int32)
        lo[redir] = rijk
        hi[redir] = rijk
      ipc_vert_cell_lo[va : va + vn] = lo
      ipc_vert_cell_hi[va : va + vn] = hi
      # Rest boundary dual area in normalized flex_vert0 coordinates (matches C ipc_flexVertArea physical=0)
      t_off = int(ipc_tri_adr[fi])
      t_num = int(ipc_tri_num[fi])
      if t_num > 0:
        tris = ipc_tri_arr[t_off : t_off + t_num]
        ab = vert0_3d[tris[:, 1]] - vert0_3d[tris[:, 0]]
        ac = vert0_3d[tris[:, 2]] - vert0_3d[tris[:, 0]]
        a3 = (np.linalg.norm(np.cross(ab, ac), axis=-1) / 6.0).astype(np.float32)
        np.add.at(ipc_vert_varea, tris[:, 0], a3)
        np.add.at(ipc_vert_varea, tris[:, 1], a3)
        np.add.at(ipc_vert_varea, tris[:, 2], a3)
      # Node elastic stiffness mass floor (matches C ipc_flexNodeElasticMass)
      if int(mjm.flex_edgeequality[fi]) != 3 and not mjm.flex_rigid[fi] and _flex_has_stiffness(mjm, fi):
        sadr = int(mjm.flex_stiffnessadr[fi])
        ny_g = cy + 1
        nz_g = cz + 1
        nelem = cx * cy * cz
        dim_e = 24  # 3 * (1 + 1)^3
        na = int(mjm.flex_nodeadr[fi])
        K_f = mjm.flex_stiffness[sadr : sadr + nelem * dim_e * dim_e].reshape(nelem, dim_e, dim_e)
        diag = np.diagonal(K_f, axis1=1, axis2=2).reshape(nelem, 8, 3)
        traces = -diag.sum(axis=-1)
        active_e = K_f[:, 0, 0] != 0.0
        for fe in np.nonzero(active_e)[0]:
          fe_i = int(fe)
          ci = fe_i // (cy * cz)
          cj = (fe_i // cz) % cy
          ck = fe_i % cz
          local = 0
          for li in range(2):
            gi_off = (ci + li) * ny_g * nz_g
            for lj in range(2):
              gj_off = gi_off + (cj + lj) * nz_g + ck
              for lk in range(2):
                tr = float(traces[fe_i, local])
                if tr > 0.0:
                  ipc_node_emass[na + gj_off + lk] += emass_scale * tr
                local += 1
    m.ipc_vert_cell_lo = ipc_vert_cell_lo
    m.ipc_vert_cell_hi = ipc_vert_cell_hi
    m.ipc_vert_varea = ipc_vert_varea
    m.ipc_node_emass = ipc_node_emass
  else:
    m.ipc_vert_cell_lo = np.zeros((0, 3), dtype=np.int32)
    m.ipc_vert_cell_hi = np.zeros((0, 3), dtype=np.int32)
    m.ipc_vert_varea = np.zeros(0, dtype=np.float32)
    m.ipc_node_emass = np.zeros(0, dtype=np.float32)

  # Compute tight deduplicated per-pair DOF upper bound for IPC friction rows when trilinear flexes exist.
  if m.has_ipc_interp_flex and mjm.nv > 0:
    def _body_chain_dofs(b: int) -> frozenset[int]:
      dofs: list[int] = []
      curr = b
      while curr > 0:
        da = int(mjm.body_dofadr[curr])
        dn = int(mjm.body_dofnum[curr])
        dofs.extend(range(da, da + dn))
        curr = int(mjm.body_parentid[curr])
      return frozenset(dofs)

    vert0_3d_f = mjm.flex_vert0.reshape(-1, 3)
    flex_dofs: list[frozenset[int]] = [frozenset() for _ in range(mjm.nflex)]
    m1_dofs = [0] * mjm.nflex
    m2_dofs = [0] * mjm.nflex
    m3_dofs = [0] * mjm.nflex
    for fi in range(mjm.nflex):
      if not ipc_supported_mask[fi]:
        continue
      if int(mjm.flex_interp[fi]) == 0:
        va = int(mjm.flex_vertadr[fi])
        vn = int(mjm.flex_vertnum[fi])
        all_d: set[int] = set()
        vmax = 0
        for vg in range(va, va + vn):
          vb = int(mjm.flex_vertbodyid[vg])
          if vb > 0:
            ds = _body_chain_dofs(vb)
            all_d.update(ds)
            if len(ds) > vmax:
              vmax = len(ds)
        flex_dofs[fi] = frozenset(all_d)
        m1_dofs[fi] = min(len(all_d), vmax)
        m2_dofs[fi] = min(len(all_d), 2 * vmax)
        m3_dofs[fi] = min(len(all_d), 3 * vmax)
      else:
        na = int(mjm.flex_nodeadr[fi])
        nn = int(mjm.flex_nodenum[fi])
        cx, cy, cz = int(mjm.flex_cellnum[fi, 0]), int(mjm.flex_cellnum[fi, 1]), int(mjm.flex_cellnum[fi, 2])
        ny_g, nz_g = cy + 1, cz + 1
        ndofs = [
          _body_chain_dofs(int(mjm.flex_nodebodyid[na + i])) if int(mjm.flex_nodebodyid[na + i]) > 0 else frozenset()
          for i in range(nn)
        ]
        all_d = set().union(*ndofs) if ndofs else set()
        flex_dofs[fi] = frozenset(all_d)
        ncell = cx * cy * cz
        if ncell == 1:
          m1_dofs[fi] = m2_dofs[fi] = m3_dofs[fi] = len(all_d)
        else:
          cell_dofs: list[frozenset[int]] = []
          for ci in range(cx):
            for cj in range(cy):
              for ck in range(cz):
                base = (ci * ny_g + cj) * nz_g + ck
                cd: set[int] = set()
                for li in range(2):
                  for lj in range(2):
                    for lk in range(2):
                      cd.update(ndofs[base + (li * ny_g + lj) * nz_g + lk])
                cell_dofs.append(frozenset(cd))
          va = int(mjm.flex_vertadr[fi])
          vn = int(mjm.flex_vertnum[fi])
          coords = vert0_3d_f[va : va + vn]
          ci_v = np.clip(np.floor(coords[:, 0] * cx).astype(np.int32), 0, cx - 1)
          cj_v = np.clip(np.floor(coords[:, 1] * cy).astype(np.int32), 0, cy - 1)
          ck_v = np.clip(np.floor(coords[:, 2] * cz).astype(np.int32), 0, cz - 1)
          vcell_f = ci_v * (cy * cz) + cj_v * cz + ck_v
          vc_raw = mjm.flex_vertcell[va : va + vn]
          vcell_f = np.where(vc_raw >= 0, vc_raw, vcell_f)
          m1_dofs[fi] = max((len(cd) for cd in cell_dofs), default=0)
          e_off = int(ipc_edge_adr_local[fi])
          e_num = int(ipc_edge_num_local[fi])
          m2 = m1_dofs[fi]
          for ei in range(e_off, e_off + e_num):
            u, v = int(ipc_edge_arr[ei, 0]) - va, int(ipc_edge_arr[ei, 1]) - va
            m2 = max(m2, len(cell_dofs[int(vcell_f[u])] | cell_dofs[int(vcell_f[v])]))
          m2_dofs[fi] = min(len(all_d), m2)
          t_off = int(ipc_tri_adr[fi])
          t_num = int(ipc_tri_num[fi])
          m3 = m2_dofs[fi]
          for ti in range(t_off, t_off + t_num):
            a, b, c = int(ipc_tri_arr[ti, 0]) - va, int(ipc_tri_arr[ti, 1]) - va, int(ipc_tri_arr[ti, 2]) - va
            m3 = max(m3, len(cell_dofs[int(vcell_f[a])] | cell_dofs[int(vcell_f[b])] | cell_dofs[int(vcell_f[c])]))
          m3_dofs[fi] = min(len(all_d), m3)
    fric_bound = 1
    sup_ids = [fi for fi in range(mjm.nflex) if ipc_supported_mask[fi]]
    for idx1, f1 in enumerate(sup_ids):
      fric_bound = max(fric_bound, m3_dofs[f1])
      if mjm.flex_selfcollide[f1] != 0 and (int(mjm.flex_contype[f1]) & int(mjm.flex_conaffinity[f1])) != 0:
        fric_bound = max(fric_bound, min(len(flex_dofs[f1]), max(m1_dofs[f1] + m3_dofs[f1], 2 * m2_dofs[f1])))
      for f2 in sup_ids[idx1 + 1 :]:
        if (
          (int(mjm.flex_contype[f1]) & int(mjm.flex_conaffinity[f2])) != 0
          or (int(mjm.flex_contype[f2]) & int(mjm.flex_conaffinity[f1])) != 0
        ):
          union_sz = len(flex_dofs[f1] | flex_dofs[f2])
          pair_max = max(m1_dofs[f1] + m3_dofs[f2], m3_dofs[f1] + m1_dofs[f2], m2_dofs[f1] + m2_dofs[f2])
          fric_bound = max(fric_bound, min(union_sz, pair_max))
    m.ipc_fric_max_dof = max(1, min(int(mjm.nv), fric_bound))
  else:
    m.ipc_fric_max_dof = max(1, min(int(mjm.nv), 4 * max(3, ipc_max_pin_dofs))) if mjm.nv > 0 else 1

  # flex bvh nodes are the dynamic bvh nodes, stored after the static (body) nodes
  flex_bvhflexid = np.zeros(mjm.nbvhdynamic, dtype=np.int32)
  flex_bvh_leaf = []
  flex_bvh_tree = {}
  for fi in range(mjm.nflex):
    bvhadr, bvhnum = mjm.flex_bvhadr[fi], mjm.flex_bvhnum[fi]
    if bvhadr < 0:
      continue
    flex_bvhflexid[bvhadr - mjm.nbvhstatic : bvhadr - mjm.nbvhstatic + bvhnum] = fi
    for i in range(bvhadr, bvhadr + bvhnum):
      if mjm.bvh_nodeid[i] < 0:
        flex_bvh_tree.setdefault(mjm.bvh_depth[i], []).append(i)
      else:
        flex_bvh_leaf.append(i - mjm.nbvhstatic)
  m.flex_bvhflexid = flex_bvhflexid
  m.flex_bvh_leaf = np.array(flex_bvh_leaf, dtype=np.int32)
  m.flex_bvh_tree = tuple(wp.array(flex_bvh_tree[i], dtype=int) for i in sorted(flex_bvh_tree))

  # Derive coarse shell cage topology from flex_cellnum + flex_cagediag (matches C mj_flexCageTopo)
  cage_elemadr = np.full(mjm.nflex, -1, dtype=np.int32)
  cage_elemnum = np.zeros(mjm.nflex, dtype=np.int32)
  cage_edgeadr = np.full(mjm.nflex, -1, dtype=np.int32)
  cage_edgenum = np.zeros(mjm.nflex, dtype=np.int32)
  cage_elems_list = []
  cage_elemedges_list = []
  cage_edges_list = []
  cage_edgeflaps_list = []
  cage_edgelen0_list = []
  cage_elemflexid_list = []
  cage_edgeflexid_list = []
  elem_off = 0
  edge_off = 0
  _local_edge = ((1, 2), (2, 0), (0, 1))
  for fi in range(mjm.nflex):
    if mjm.flex_interp[fi] < 0:
      cx, cy, cz = int(mjm.flex_cellnum[fi, 0]), int(mjm.flex_cellnum[fi, 1]), int(mjm.flex_cellnum[fi, 2])
      nx, ny, nz = cx + 1, cy + 1, cz + 1
      nq = 2 * (cx * cy + cy * cz + cx * cz)
      cadr = int(mjm.flex_celladr[fi])
      if int(mjm.flex_cagevertadr[fi]) < 0 or cadr < 0 or cadr + nq > mjm.nflexcell:
        continue
      diag = mjm.flex_cagediag[cadr : cadr + nq]
      slice0 = ny * nz
      mid_slice = 2 * (ny + nz - 2)

      def _cid(gi: int, gj: int, gk: int) -> int:
        if gi == 0:
          return gj * nz + gk
        if gi == nx - 1:
          return slice0 + (nx - 2) * mid_slice + gj * nz + gk
        base = slice0 + (gi - 1) * mid_slice
        if gj == 0:
          return base + gk
        if gj == ny - 1:
          return base + nz + 2 * (ny - 2) + gk
        return base + nz + 2 * (gj - 1) + (1 if gk == nz - 1 else 0)

      quads = []
      for j in range(cy):
        for k in range(cz):
          quads.append((_cid(0, j, k), _cid(0, j, k + 1), _cid(0, j + 1, k + 1), _cid(0, j + 1, k)))
          quads.append((_cid(nx - 1, j, k), _cid(nx - 1, j + 1, k), _cid(nx - 1, j + 1, k + 1), _cid(nx - 1, j, k + 1)))
      for i in range(cx):
        for k in range(cz):
          quads.append((_cid(i, 0, k), _cid(i + 1, 0, k), _cid(i + 1, 0, k + 1), _cid(i, 0, k + 1)))
          quads.append((_cid(i, ny - 1, k), _cid(i, ny - 1, k + 1), _cid(i + 1, ny - 1, k + 1), _cid(i + 1, ny - 1, k)))
      for i in range(cx):
        for j in range(cy):
          quads.append((_cid(i, j, 0), _cid(i, j + 1, 0), _cid(i + 1, j + 1, 0), _cid(i + 1, j, 0)))
          quads.append((_cid(i, j, nz - 1), _cid(i + 1, j, nz - 1), _cid(i + 1, j + 1, nz - 1), _cid(i, j + 1, nz - 1)))

      tris = []
      for qi, (q0, q1, q2, q3) in enumerate(quads):
        if not diag[qi]:
          tris.append((q0, q1, q2))
          tris.append((q0, q2, q3))
        else:
          tris.append((q0, q1, q3))
          tris.append((q1, q2, q3))

      ntri = len(tris)
      edge_map = {}
      edges = []
      flaps = []
      ee = np.zeros((ntri, 3), dtype=np.int32)
      for t, v in enumerate(tris):
        for e in range(3):
          a, b = v[_local_edge[e][0]], v[_local_edge[e][1]]
          key = (a, b) if a < b else (b, a)
          opp = v[e]
          eid = edge_map.get(key)
          if eid is None:
            eid = len(edges)
            edge_map[key] = eid
            edges.append(key)
            flaps.append([opp, -1])
          else:
            flaps[eid][1] = opp
          ee[t, e] = eid

      nedge = len(edges)
      edges_arr = np.array(edges, dtype=np.int32)
      nstart = int(mjm.flex_nodeadr[fi])
      node0 = mjm.flex_node0[nstart : nstart + int(mjm.flex_nodenum[fi])]
      len0 = np.linalg.norm(node0[edges_arr[:, 1]] - node0[edges_arr[:, 0]], axis=1).astype(np.float32)

      cage_elemadr[fi] = elem_off
      cage_elemnum[fi] = ntri
      cage_edgeadr[fi] = edge_off
      cage_edgenum[fi] = nedge
      cage_elems_list.append(np.array(tris, dtype=np.int32))
      cage_elemedges_list.append(ee)
      cage_edges_list.append(edges_arr)
      cage_edgeflaps_list.append(np.array(flaps, dtype=np.int32))
      cage_edgelen0_list.append(len0)
      cage_elemflexid_list.append(np.full(ntri, fi, dtype=np.int32))
      cage_edgeflexid_list.append(np.full(nedge, fi, dtype=np.int32))
      elem_off += ntri
      edge_off += nedge

  m.nflexcageelem = elem_off
  m.nflexcageedge = edge_off
  m.flex_cageelemadr = cage_elemadr
  m.flex_cageelemnum = cage_elemnum
  m.flex_cageedgeadr = cage_edgeadr
  m.flex_cageedgenum = cage_edgenum
  m.flex_cageelem = np.concatenate(cage_elems_list, axis=0) if cage_elems_list else np.zeros((0, 3), dtype=np.int32)
  m.flex_cageelemedge = np.concatenate(cage_elemedges_list, axis=0) if cage_elemedges_list else np.zeros((0, 3), dtype=np.int32)
  m.flex_cageedge = np.concatenate(cage_edges_list, axis=0) if cage_edges_list else np.zeros((0, 2), dtype=np.int32)
  m.flex_cageedgeflap = np.concatenate(cage_edgeflaps_list, axis=0) if cage_edgeflaps_list else np.zeros((0, 2), dtype=np.int32)
  m.flex_cageedgelen0 = np.concatenate(cage_edgelen0_list, axis=0) if cage_edgelen0_list else np.zeros((0,), dtype=np.float32)
  m.flex_cageelemflexid = (
    np.concatenate(cage_elemflexid_list, axis=0) if cage_elemflexid_list else np.zeros((0,), dtype=np.int32)
  )
  m.flex_cageedgeflexid = (
    np.concatenate(cage_edgeflexid_list, axis=0) if cage_edgeflexid_list else np.zeros((0,), dtype=np.int32)
  )

  # 1D rod bending hinges: (flex id, address of the hinge data in flex_bending)
  flex_rodhinge_map = []
  flex_rod_hingeadr = np.full(mjm.nflex, -1, dtype=np.int32)
  for fi in range(mjm.nflex):
    bendingadr = int(mjm.flex_bendingadr[fi])
    if mjm.flex_dim[fi] != 1 or mjm.flex_interp[fi] != 0 or mjm.flex_rigid[fi] or bendingadr < 0:
      continue
    nhinge = int(mjm.flex_bending[bendingadr])
    if nhinge > 0:
      flex_rod_hingeadr[fi] = len(flex_rodhinge_map)
      for h in range(nhinge):
        flex_rodhinge_map.append((fi, bendingadr + 1 + types.ROD_HINGE_SIZE * h))
  m.nflexrodhinge = len(flex_rodhinge_map)
  m.flex_rodhinge_map = np.array(flex_rodhinge_map, dtype=np.int32).reshape(-1, 2)
  m.flex_rod_hingeadr = flex_rod_hingeadr

  nflex = mjm.nflex
  nflexrodedge = 0

  flex_rod_is_chain = np.zeros(nflex, dtype=bool)
  flex_rod_has_twist = np.zeros(nflex, dtype=bool)
  flex_rod_is_box = np.zeros(nflex, dtype=bool)
  flex_rod_root_clamped = np.zeros(nflex, dtype=bool)
  flex_rod_tail_clamped = np.zeros(nflex, dtype=bool)
  flex_eff_possible = np.array(
    [
      _eff_flex_stiff_possible(mjm, fi)
      or (not mjm.flex_rigid[fi] and mjm.flex_dim[fi] == 0 and (m.flex_viscosity[fi] > 0 or m.flex_restdensity[fi] > 0))
      for fi in range(nflex)
    ],
    dtype=bool,
  )
  flex_rod_box_size = np.zeros((nflex, 2), dtype=np.float32)
  flex_rod_edgeadr = np.zeros(nflex, dtype=np.int32)
  flex_rod_edgenum = np.zeros(nflex, dtype=np.int32)

  rodedge_vert_list = []
  rodedge_jnt_list = []

  flex_elem_rodedge = np.empty((mjm.nflexelem, 2), dtype=np.int32)
  flex_elem_rodedge[:, 0] = -1
  flex_elem_rodedge[:, 1] = 1
  flex_vert_rodelem = np.full(mjm.nflexvert, -1, dtype=np.int32)

  for fi in range(nflex):
    va = int(mjm.flex_vertadr[fi])
    if mjm.flex_dim[fi] == 1:
      flex_vert_rodelem[va : va + int(mjm.flex_vertnum[fi])] = _mjm_rod_vert_elems(mjm, fi)

    bendingadr = int(mjm.flex_bendingadr[fi])
    if mjm.flex_dim[fi] == 1 and bendingadr >= 0:
      nhinge_raw = int(mjm.flex_bending[bendingadr])
      if nhinge_raw > 0:
        h0 = mjm.flex_bending[bendingadr + 1 : bendingadr + 1 + 10]
        if h0[3] < 0 and h0[4] > 0 and h0[9] != 0:
          flex_rod_is_box[fi] = True
          b_half = abs(float(h0[9]))
          a_half = b_half * np.sqrt(max(1.0, 1.0 + float(h0[5]) / float(h0[4])))
          flex_rod_box_size[fi, 0] = a_half
          flex_rod_box_size[fi, 1] = b_half

    is_open, nhinge = _is_open_rod_chain(mjm, fi)
    if not is_open:
      continue

    records = mjm.flex_bending[bendingadr + 1 : bendingadr + 1 + 10 * nhinge].reshape(nhinge, 10)
    has_twist = bool(mjm.flex_elemnum[fi] > 0 and (records[0, 7] >= 0 or records[-1, 7] >= 0 or records[0, 9] != 0))
    flex_rod_has_twist[fi] = has_twist

    b0 = int(mjm.flex_vertbodyid[va + int(records[0, 0])])
    b1 = int(mjm.flex_vertbodyid[va + int(records[0, 1])])
    root_clamped = b0 == b1
    flex_rod_root_clamped[fi] = root_clamped

    bT_prev = int(mjm.flex_vertbodyid[va + int(records[-1, 1])])
    bT = int(mjm.flex_vertbodyid[va + int(records[-1, 2])])
    tail_clamped = bool(nhinge >= 2 and bT_prev == bT)
    flex_rod_tail_clamped[fi] = tail_clamped

    nedge = nhinge + 1
    flex_rod_edgeadr[fi] = nflexrodedge
    flex_rod_edgenum[fi] = nedge

    v_chain = [int(records[h, 0]) for h in range(nhinge)] + [int(records[-1, 1]), int(records[-1, 2])]
    for e in range(nedge):
      rodedge_vert_list.append((v_chain[e], v_chain[e + 1]))
      if e == 0:
        jnt1 = int(records[0, 7])
        jnt = (jnt1 - 1) if (not root_clamped and jnt1 >= 1) else -1
      else:
        jnt = int(records[e - 1, 7])
      if jnt < 0 or jnt >= mjm.njnt:
        jnt = -1
      rodedge_jnt_list.append(jnt)

    elem_start = int(mjm.flex_elemadr[fi])
    elem_data_start = int(mjm.flex_elemdataadr[fi])
    for e in range(int(mjm.flex_elemnum[fi])):
      ed = elem_data_start + 2 * e
      ev0 = int(mjm.flex_elem[ed])
      ev1 = int(mjm.flex_elem[ed + 1])
      edge_idx = -1
      edge_sign = 1
      for k in range(nedge):
        idx = e if (k == 0 and e < nedge) else (0 if (k == e and e < nedge) else k)
        v0, v1 = rodedge_vert_list[nflexrodedge + idx]
        if ev0 == v0 and ev1 == v1:
          edge_idx = idx
          edge_sign = 1
          break
        elif ev0 == v1 and ev1 == v0:
          edge_idx = idx
          edge_sign = -1
          break
      flex_elem_rodedge[elem_start + e, 0] = edge_idx
      flex_elem_rodedge[elem_start + e, 1] = edge_sign

    flex_rod_is_chain[fi] = bool(not mjm.flex_rigid[fi] and has_twist)
    nflexrodedge += nedge

  m.nflexrodedge = nflexrodedge
  m.flex_rod_is_chain = flex_rod_is_chain
  m.flex_rod_has_twist = flex_rod_has_twist
  m.flex_rod_is_box = flex_rod_is_box
  m.has_flex_rod_box = bool(nflex > 0 and np.any(flex_rod_is_box))
  m.flex_rod_root_clamped = flex_rod_root_clamped
  m.flex_rod_tail_clamped = flex_rod_tail_clamped
  m.flex_eff_possible = flex_eff_possible
  m.flex_rod_box_size = flex_rod_box_size
  m.flex_rod_edgeadr = flex_rod_edgeadr
  m.flex_rod_edgenum = flex_rod_edgenum
  m.flex_rodedge_vert = (
    np.array(rodedge_vert_list, dtype=np.int32).reshape(-1, 2) if rodedge_vert_list else np.zeros((0, 2), dtype=np.int32)
  )
  m.flex_rodedge_jnt = np.array(rodedge_jnt_list, dtype=np.int32)
  m.flex_elem_rodedge = flex_elem_rodedge
  m.flex_vert_rodelem = flex_vert_rodelem

  # Static internal Newton H permutation (rigid-last RCM, gated on tile GEMMs) and M tile pattern.
  tile = _sparse_cholesky_tile_size(mjm)
  h_perm, h_invperm, has_h_perm = _compute_h_perm(mjm, m, M_hinit_i, tile=tile)
  ntiles = max(1, (m.nv_pad + tile - 1) // tile)
  M_tile_colmask = np.zeros((ntiles, (ntiles + 63) // 64), dtype=np.uint64)
  M_tile_offdiag = np.zeros(ntiles, dtype=np.int32)
  for i in range(mjm.nv):
    pi = int(h_perm[i]) if has_h_perm else i
    rowadr = mjm.M_rowadr[i]
    rownnz = mjm.M_rownnz[i]
    for k in range(rownnz):
      col = int(mjm.M_colind[rowadr + k])
      pj = int(h_perm[col]) if has_h_perm else col
      r, c = (pj, pi) if pj <= pi else (pi, pj)
      tr, tc = r // tile, c // tile
      if tr < tc:
        M_tile_colmask[tc, tr // 64] |= np.uint64(1) << np.uint64(tr % 64)
      elif r != c:
        M_tile_offdiag[tc] = 1
  has_efm_k_mask = bool(mjm.opt.integrator == mujoco.mjtIntegrator.mjINT_DISCRETE and m.nefmK > 0)
  if has_efm_k_mask:
    rows = np.repeat(np.arange(mjm.nv, dtype=np.int32), m.efm_K_rownnz)
    cols = m.efm_K_colind
    pr = h_perm[rows] if has_h_perm else rows
    pc = h_perm[cols] if has_h_perm else cols
    ti, tc = pr // tile, pc // tile
    hi, lo = np.maximum(ti, tc), np.minimum(ti, tc)
    off_tile = hi != lo
    np.bitwise_or.at(
      M_tile_colmask,
      (hi[off_tile], lo[off_tile] // 64),
      np.uint64(1) << (lo[off_tile] % 64).astype(np.uint64),
    )
    M_tile_offdiag[ti[(~off_tile) & (pr != pc)]] = 1
  m.M_tile_colmask = M_tile_colmask
  m.M_tile_offdiag = M_tile_offdiag
  m.M_tile_size = tile
  m.M_tile_has_efmK = has_efm_k_mask
  # whether M and its reverse-elimination fill-in cover every tile holding real DOFs
  ntiles_nv = (mjm.nv + tile - 1) // tile
  colmask = [sum(int(w) << (64 * k) for k, w in enumerate(row)) for row in M_tile_colmask[:ntiles_nv]]
  for tk in range(ntiles_nv - 1, 0, -1):
    if colmask[tk]:
      parent = colmask[tk].bit_length() - 1
      colmask[parent] |= colmask[tk] & ((1 << parent) - 1)
  # SPH viscosity couples arbitrary spatially-neighboring particles dynamically each step, so
  # Newton currently falls back to dense factorization; a hash-ordered sparse factorization or
  # coarse-space preconditioner is planned as a follow-up.
  m.M_tile_full = m.has_flex_viscosity or all(colmask[tk] == (1 << tk) - 1 for tk in range(ntiles_nv))
  m.h_perm = h_perm
  m.h_invperm = h_invperm
  m.has_h_perm = has_h_perm

  all_twist_chains_exact, twist_dofs = (
    _rod_twist_chain_dofs(mjm, flex_rod_has_twist, flex_rod_edgeadr, flex_rod_edgenum, m.flex_rodedge_jnt)
    if (m.efm_chol_active or (m.nefmdof > 0 and nflexrodedge > 0))
    else (True, set())
  )

  if m.efm_chol_active:
    m.efm_all_covered_or_twist = bool(all_twist_chains_exact and (3 * m.nefmdof + len(twist_dofs) == mjm.nv))
    tendon_diag_only = not (m.has_tendon_stiffness or m.has_tendon_damping) or m.max_ten_J_rownnz <= 1
    actuator_diag_only = True
    if m.has_efm_actuator:
      for a in range(mjm.nactuator):
        trntype = int(mjm.actuator_trntype[a])
        if trntype not in (int(mujoco.mjtTrn.mjTRN_JOINT), int(mujoco.mjtTrn.mjTRN_JOINTINPARENT)):
          actuator_diag_only = False
          break
        jntid = int(mjm.actuator_trnid[a, 0])
        if int(mjm.jnt_type[jntid]) not in (int(mujoco.mjtJoint.mjJNT_SLIDE), int(mujoco.mjtJoint.mjJNT_HINGE)):
          actuator_diag_only = False
          break
    covered_standalone = all(int(mjm.tree_dofnum[mjm.dof_treeid[int(dof)]]) == 3 for dof in m.efm_dofid)
    m.efm_prec_exact = bool(
      covered_standalone and all_twist_chains_exact and tendon_diag_only and actuator_diag_only and not m.has_flex_viscosity
    )
  else:
    m.efm_all_covered_or_twist = False
    m.efm_prec_exact = False

  efm_tree_ids: list[int] = []
  efm_tree_offs: list[int] = []
  efm_dof2blk = np.full(mjm.nv, -1, dtype=np.int32)
  efm_tree_val = 0
  if m.nefmdof > 0:
    cov = np.sort(m.efm_dofid)
    ncov = len(cov)
    for t in range(mjm.ntree):
      bn = int(mjm.tree_dofnum[t])
      if bn <= 0 or bn > types.EFM_TREE_BLK_MAX:
        continue
      g0 = int(mjm.tree_dofadr[t])
      cov_idx = int(np.searchsorted(cov, g0))
      if cov_idx < ncov and int(cov[cov_idx]) < g0 + bn:
        continue
      # Exclude 1-DOF rod twist chains statically so tree-block layout stays graph-invariant
      # even if disableflags is mutated after put_model (remains SPD either way).
      if bn == 1 and g0 in twist_dofs:
        continue
      ntri = (bn * (bn + 1)) // 2
      if efm_tree_val + ntri > types.EFM_TREE_BLK_CAP:
        continue
      bi = len(efm_tree_ids)
      efm_tree_ids.append(t)
      efm_tree_offs.append(efm_tree_val)
      efm_dof2blk[g0 : g0 + bn] = bi
      efm_tree_val += ntri
  m.nefm_tree_blk = len(efm_tree_ids)
  m.nefm_tree_val = efm_tree_val
  efm_tree_offs_strict = [
    int(mjm.tree_dofnum[t]) * (int(mjm.tree_dofnum[t]) - 1) // 2 for t in efm_tree_ids if int(mjm.tree_dofnum[t]) > 1
  ]
  if efm_tree_offs_strict:
    # Non-interpolated flex contacts span up to 4 bodies per side (8 trees total).
    max_row_trees = 8
    if mjm.neq > 0:
      known_eq = {
        int(mujoco.mjtEq.mjEQ_CONNECT),
        int(mujoco.mjtEq.mjEQ_WELD),
        int(mujoco.mjtEq.mjEQ_JOINT),
        int(mujoco.mjtEq.mjEQ_TENDON),
        int(mujoco.mjtEq.mjEQ_FLEX),
        int(mujoco.mjtEq.mjEQ_FLEXSTRAIN),
      }
      if {int(et) for et in mjm.eq_type} - known_eq:
        max_row_trees = len(efm_tree_offs_strict)
    if m.max_ten_J_rownnz > 1:
      has_eq_ten = mjm.neq > 0 and bool(np.any(mjm.eq_type == int(mujoco.mjtEq.mjEQ_TENDON)))
      ten_dofs = (2 if has_eq_ten else 1) * m.max_ten_J_rownnz
      max_row_trees = max(max_row_trees, ten_dofs // 2)
    if mjm.nflex > 0 and bool(np.any(mjm.flex_interp != 0)):
      max_row_trees = max(max_row_trees, 2 * types.FLEX_INTERP_MAX_NODES)
    efm_tree_offs_strict.sort(reverse=True)
    m.efm_tree_row_off = sum(efm_tree_offs_strict[:max_row_trees])
  else:
    m.efm_tree_row_off = 0
  m.efm_tree_id = np.array(efm_tree_ids, dtype=np.int32)
  m.efm_tree_off = np.array(efm_tree_offs, dtype=np.int32)
  m.efm_dof2blk = efm_dof2blk

  sizes = {f.name: getattr(m, f.name) for f in dataclasses.fields(types.Model) if f.type is int}
  sizes.update(
    {
      "nbody_branches": len(m.body_branches),
      "nbranch_start": len(m.body_branch_start),
      "nbodyfree": sum(body_is_free),
      "nbody_fluid_ellipsoid": len(m.body_fluid_ellipsoid_adr),
      "nbody_fluid_box": len(m.body_fluid_box_adr),
      "njnt_limited_slide_hinge": len(m.jnt_limited_slide_hinge_adr),
      "njnt_limited_ball": len(m.jnt_limited_ball_adr),
      "nnxn_geom_pair": len(m.nxn_geom_pair),
      "nnxn_geom_pair_filtered": len(m.nxn_geom_pair_filtered),
      "nnxn_geom_pair_body": len(m.nxn_geom_pair_body),
      "nnxn_treepair": len(m.nxn_treepair_body),
      "nnxn_treepair_adr": len(m.nxn_treepair_adr),
      "neq_connect": len(m.eq_connect_adr),
      "neq_wld": len(m.eq_wld_adr),
      "neq_jnt": len(m.eq_jnt_adr),
      "neq_ten": len(m.eq_ten_adr),
      "neq_flex": len(m.eq_flex_adr),
      "ntendon_jnt": len(m.tendon_jnt_adr),
      "ntendon_site_pair": len(m.tendon_site_pair_adr),
      "ntendon_geom": len(m.tendon_geom_adr),
      "ntendon_limited": len(m.tendon_limited_adr),
      "nwrap_jnt": len(m.wrap_jnt_adr),
      "nwrap_site": len(m.wrap_site_adr),
      "nwrap_site_pair": len(m.wrap_site_pair_adr),
      "nwrap_geom": len(m.wrap_geom_adr),
      "nwrap_chain": len(m.wrap_chain_adr),
      "nsensor_pos": len(m.sensor_pos_adr),
      "nsensor_limitpos": len(m.sensor_limitpos_adr),
      "nsensor_vel": len(m.sensor_vel_adr),
      "nsensor_limitvel": len(m.sensor_limitvel_adr),
      "nsensor_acc": len(m.sensor_acc_adr),
      "nsensor_stage_pos": len(m.sensor_stage_pos_adr),
      "nsensor_stage_vel": len(m.sensor_stage_vel_adr),
      "nsensor_stage_acc": len(m.sensor_stage_acc_adr),
      "nsensor_touch": len(m.sensor_touch_adr),
      "nsensor_limitfrc": len(m.sensor_limitfrc_adr),
      "nsensor_tendonactfrc": len(m.sensor_tendonactfrc_adr),
      "nsensor_contact_pos": len(m.sensor_contact_pos_adr),
      "nsensor_contact_vel": len(m.sensor_contact_vel_adr),
      "nsensor_contact_acc": len(m.sensor_contact_acc_adr),
      "nsensor_collision_start_adr": len(m.sensor_collision_start_adr),
      "nqLD_fused_level_adr": len(m.qLD_fused_level_adr),
      "nqLD_fused_pair_adr": len(m.qLD_fused_pair_adr),
      "nqLD_fused_pairs": len(m.qLD_fused_pairs),
      "nqLD_all_updates": len(m.qLD_all_updates),
      "nqLD_level_offsets": len(m.qLD_level_offsets),
      "nv_tile": m.M_tile_colmask.shape[0],
      "nv_tile_word": m.M_tile_colmask.shape[1],
      "nqD_fullm": len(m.qD_fullm_i),
      "nv_plus_1": len(m.M_mulm_rowadr),
      "nM_mulm": len(m.M_mulm_entry),
      "nefm_3dof": len(m.efm_L_dofid),
      "nefm_bt_adr": len(m.efm_BT_adr),
      "nefm_comp_adr": len(m.efm_L_comp_adr),
      "nflexplane": len(m.flex_plane_id),
      "nflexgeom": len(m.flex_geom_id),
      "nflexbvhleaf": len(m.flex_bvh_leaf),
      "nipctri": len(m.ipc_tri),
      "nipcedge": len(m.ipc_edge),
      "nipctet": len(m.ipc_tet_tri),
      "nipcinterpvert": len(m.ipc_vert_cell_lo),
      "nipcinterpnode": len(m.ipc_node_emass),
    }
  )
  for f in dataclasses.fields(types.Model):
    if warp_util.is_array_spec(f.type):
      batch_size = batch_sizes.get(f.name, 1)
      setattr(m, f.name, _create_array(getattr(m, f.name), f.type, sizes, batch_size))

  warp_util.mark_batched(m)
  return m


def _island_tree_nv(tree_dofnum) -> int:
  """Padded size of the largest tree of 17 to 32 DOFs; 16 if there is none."""
  sizes = [int(n) for n in tree_dofnum if 16 < n <= 32]
  return (max(sizes) + 3) // 4 * 4 if sizes else 16


def _kinematics_lanes(mjm: mujoco.MjModel) -> tuple[types.LaneSet, ...]:
  """Lays out the kinematic tree as lanes: one per joint, and one per body without joints.

  The parent of a lane is the lane of the previous joint of its body, or the last lane of the
  parent body. A subtree with more lanes than _KINEMATICS_LANES_CHUNK is cut into chunks, and a
  chunk whose root has a parent body runs in a later launch than that body. Within a launch,
  chunks are packed into groups of equal size.
  """
  nbody, parentid = mjm.nbody, mjm.body_parentid
  nlane = np.maximum(mjm.body_jntnum, 1)
  if nbody == 1 or nlane[1:].max() > _KINEMATICS_LANES_CHUNK:
    return ()

  # keep the largest child subtrees that fit in a chunk and cut the rest
  children = [[] for _ in range(nbody)]
  for i in range(1, nbody):
    children[parentid[i]].append(i)
  size, ischunk = nlane.copy(), np.zeros(nbody, dtype=bool)
  ischunk[children[0]] = True
  for i in reversed(range(1, nbody)):
    for child in sorted(children[i], key=lambda c: -size[c]):
      if size[i] + size[child] > _KINEMATICS_LANES_CHUNK:
        ischunk[child] = True
      else:
        size[i] += size[child]

  chunkid, launchid = np.zeros(nbody, dtype=int), np.zeros(nbody, dtype=int)
  for i in range(1, nbody):
    chunkid[i] = i if ischunk[i] else chunkid[parentid[i]]
    launchid[i] = launchid[parentid[i]] + (ischunk[i] and parentid[i] > 0)

  lanes = []
  for launch in range(launchid.max() + 1):
    roots = np.nonzero(ischunk & (launchid == launch))[0]
    group = max(_KINEMATICS_LANES_GROUP, size[roots].max())
    groups = [[]]
    for root in roots:
      if sum(size[groups[-1]]) + size[root] > group:
        groups.append([])
      groups[-1].append(root)
    group = max(sum(size[g]) for g in groups)

    lane = np.full((len(groups) * group, 4), -1, dtype=np.int32)
    lane_parentid = np.full(len(groups) * group, -1, dtype=np.int32)
    depth = np.zeros(len(groups) * group, dtype=int)
    for g, chunks in enumerate(groups):
      adr, last = g * group, {}
      for i in np.nonzero(np.isin(chunkid, chunks))[0]:
        for j in range(nlane[i]):
          jntid = mjm.body_jntadr[i] + j if j < mjm.body_jntnum[i] else -1
          free = jntid >= 0 and mjm.jnt_type[jntid] == mujoco.mjtJoint.mjJNT_FREE
          lane[adr] = (i, jntid, (j == 0) + 2 * (j == nlane[i] - 1) + 4 * free, -1)
          if j:
            lane_parentid[adr] = adr - g * group - 1
          elif not ischunk[i]:
            lane_parentid[adr] = last[parentid[i]]
          elif parentid[i]:
            lane[adr, 3] = parentid[i]
          if lane_parentid[adr] >= 0:
            depth[adr] = depth[g * group + lane_parentid[adr]] + 1
          adr += 1
        last[i] = adr - g * group - 1

    # lane of the ancestor 2**i lanes up: one round of pointer jumping each
    nround = int(np.ceil(np.log2(depth.max() + 1)))
    lane_ancestorid = np.full((nround, len(lane)), -1, dtype=np.int32)
    groupadr = np.arange(len(lane)) // group * group
    for i in range(nround):
      up = lane_ancestorid[i - 1] if i else lane_parentid
      lane_ancestorid[i] = np.where(up >= 0, up[groupadr + up], -1) if i else up
    lanes.append(
      types.LaneSet(
        lane=wp.array(lane, dtype=wp.vec4i),
        ancestorid=wp.array(lane_ancestorid, dtype=int, ndim=2),
        group=int(group),
      )
    )
  return tuple(lanes)


def _tile_gemm(
  nv: int,
  edge_u: np.ndarray,
  edge_v: np.ndarray,
  perm: np.ndarray | None,
  tile: int = types.TILE_SIZE_JTDAJ_DENSE,
) -> int:
  """Counts exact tile GEMMs in reverse symbolic tile Cholesky."""
  ntiles = (nv + tile - 1) // tile
  pu = perm[edge_u] if perm is not None else edge_u
  pv = perm[edge_v] if perm is not None else edge_v
  tu = pu // tile
  tv = pv // tile
  mask = tu != tv
  if not np.any(mask):
    return 0
  t_lo = np.minimum(tu[mask], tv[mask])
  t_hi = np.maximum(tu[mask], tv[mask])
  tkeys = np.unique(t_hi.astype(np.int64) * ntiles + t_lo)
  colmask = [0] * ntiles
  for k in tkeys.tolist():
    tk, ti = divmod(k, ntiles)
    colmask[tk] |= 1 << ti
  for tk in range(ntiles - 1, 0, -1):
    cm = colmask[tk]
    if cm:
      parent = cm.bit_length() - 1
      colmask[parent] |= cm & ((1 << parent) - 1)
  rowmask = [0] * ntiles
  for tk in range(ntiles):
    cm = colmask[tk]
    tk_bit = 1 << tk
    while cm:
      lsb = cm & -cm
      rowmask[lsb.bit_length() - 1] |= tk_bit
      cm ^= lsb
  gemm = 0
  for tk in range(ntiles):
    rk = rowmask[tk]
    if rk:
      gemm += rk.bit_count()
    cm = colmask[tk]
    while cm:
      lsb = cm & -cm
      gemm += (rk & rowmask[lsb.bit_length() - 1]).bit_count()
      cm ^= lsb
  return gemm


def _compute_h_perm(
  mjm: mujoco.MjModel,
  m: types.Model,
  M_hinit_i: np.ndarray,
  tile: int = types.TILE_SIZE_JTDAJ_DENSE,
) -> tuple[np.ndarray, np.ndarray, bool]:
  """Computes a static rigid-last RCM permutation for sparse-tile Newton H, gated on tile GEMMs."""
  nv = mjm.nv
  ident = np.arange(nv, dtype=np.int32)
  if mjm.nflex == 0 or nv <= types.SPARSE_BLOCK_CHOLESKY_DIM or not m.is_sparse:
    return ident, ident, False

  # Classify true 3-slide flex vertex bodies only; pinned vertices point to rigid parent bodies.
  body_is_flex = np.zeros(mjm.nbody, dtype=bool)
  slide_type = int(mujoco.mjtJoint.mjJNT_SLIDE)
  for fi in range(mjm.nflex):
    if mjm.flex_rigid[fi]:
      continue
    if mjm.flex_interp[fi] != 0:
      adr, num = int(mjm.flex_nodeadr[fi]), int(mjm.flex_nodenum[fi])
      bids = mjm.flex_nodebodyid[adr : adr + num]
    else:
      adr, num = int(mjm.flex_vertadr[fi]), int(mjm.flex_vertnum[fi])
      bids = mjm.flex_vertbodyid[adr : adr + num]
    for b in bids:
      bi = int(b)
      if bi > 0 and int(mjm.body_dofnum[bi]) == 3 and int(mjm.body_jntnum[bi]) == 3:
        jadr = int(mjm.body_jntadr[bi])
        if (
          int(mjm.jnt_type[jadr]) == slide_type
          and int(mjm.jnt_type[jadr + 1]) == slide_type
          and int(mjm.jnt_type[jadr + 2]) == slide_type
        ):
          body_is_flex[bi] = True

  # Group contiguous same-body DOFs into blocks of size <= 3.
  bstart: list[int] = []
  bsz: list[int] = []
  is_flex: list[bool] = []
  dof2blk = np.empty(nv, dtype=np.int32)
  i = 0
  while i < nv:
    body = int(mjm.dof_bodyid[i])
    s = 1
    while s < 3 and i + s < nv and int(mjm.dof_bodyid[i + s]) == body:
      s += 1
    blk = len(bstart)
    bstart.append(i)
    bsz.append(s)
    is_flex.append(bool(body_is_flex[body]))
    dof2blk[i : i + s] = blk
    i += s
  nb = len(bstart)
  if not any(is_flex):
    return ident, ident, False

  # Collect static DOF couplings from M + S_static + active J_eq.
  u_chunks: list[np.ndarray] = []
  v_chunks: list[np.ndarray] = []
  if mjm.nC > 0:
    m_c = mjm.M_colind.reshape(-1)
    mask = m_c < M_hinit_i
    if np.any(mask):
      u_chunks.append(m_c[mask].astype(np.int32, copy=False))
      v_chunks.append(M_hinit_i[mask].astype(np.int32, copy=False))
  if m.nefmK > 0:
    k_r = np.repeat(np.arange(nv, dtype=np.int32), m.efm_K_rownnz)
    k_c = np.asarray(m.efm_K_colind, dtype=np.int32)
    mask = k_r < k_c
    if np.any(mask):
      u_chunks.append(k_r[mask])
      v_chunks.append(k_c[mask])

  extra_u: list[int] = []
  extra_v: list[int] = []

  def _add_clique(dofs: Sequence[int]):
    nd = len(dofs)
    for a in range(nd):
      da = int(dofs[a])
      for b_idx in range(a + 1, nd):
        db = int(dofs[b_idx])
        if da < db:
          extra_u.append(da)
          extra_v.append(db)
        elif db < da:
          extra_u.append(db)
          extra_v.append(da)

  def _add_body_pair_clique(b0: int, b1: int):
    dofs_set: set[int] = set()
    for b in (b0, b1):
      b = int(mjm.body_weldid[b]) if b > 0 else 0
      if b > 0 and int(mjm.body_dofnum[b]) > 0:
        d_idx = int(mjm.body_dofadr[b] + mjm.body_dofnum[b] - 1)
        while d_idx >= 0:
          dofs_set.add(d_idx)
          d_idx = int(mjm.dof_parentid[d_idx])
    if len(dofs_set) > 1:
      _add_clique(list(dofs_set))

  ten_colind = mjm.ten_J_colind.reshape(-1) if mjm.ntendon > 0 else np.zeros(0, dtype=np.int32)
  for t in range(mjm.ntendon):
    if (mjm.tendon_stiffness[t] > 0.0 or mjm.tendon_damping[t] > 0.0) and int(mjm.ten_J_rownnz[t]) > 1:
      radr = int(mjm.ten_J_rowadr[t])
      rnnz = int(mjm.ten_J_rownnz[t])
      _add_clique(ten_colind[radr : radr + rnnz])

  if m.nflexrodedge > 0:
    for fi in range(mjm.nflex):
      if mjm.flex_rigid[fi] or not m.flex_rod_has_twist[fi]:
        continue
      b_adr = int(mjm.flex_bendingadr[fi])
      nhinge = int(mjm.flex_bending[b_adr]) if b_adr >= 0 else 0
      eadr = int(m.flex_rod_edgeadr[fi])
      for hi in range(nhinge):
        j0 = int(m.flex_rodedge_jnt[eadr + hi])
        j1 = int(m.flex_rodedge_jnt[eadr + hi + 1])
        d0 = int(mjm.jnt_dofadr[j0]) if j0 >= 0 else -1
        d1 = int(mjm.jnt_dofadr[j1]) if j1 >= 0 else -1
        if d0 >= 0 and d1 >= 0 and d0 != d1:
          extra_u.append(min(d0, d1))
          extra_v.append(max(d0, d1))

  if mjm.neq > 0:
    flexedge_colind = mjm.flexedge_J_colind.reshape(-1)
    has_flexstrain = False
    for eq in range(mjm.neq):
      if not mjm.eq_active0[eq]:
        continue
      et = int(mjm.eq_type[eq])
      if et == int(mujoco.mjtEq.mjEQ_FLEX):
        fi = int(mjm.eq_obj1id[eq])
        if mjm.flex_rigid[fi] or mjm.flex_interp[fi] != 0:
          continue
        e0 = int(mjm.flex_edgeadr[fi])
        for e in range(e0, e0 + int(mjm.flex_edgenum[fi])):
          if mjm.flexedge_rigid[e]:
            continue
          radr = int(mjm.flexedge_J_rowadr[e])
          rnnz = int(mjm.flexedge_J_rownnz[e])
          if rnnz > 1:
            _add_clique(flexedge_colind[radr : radr + rnnz])
      elif et == int(mujoco.mjtEq.mjEQ_FLEXSTRAIN):
        has_flexstrain = True
      elif et == int(mujoco.mjtEq.mjEQ_FLEXVERT):
        fi = int(mjm.eq_obj1id[eq])
        if mjm.flex_rigid[fi] or mjm.flex_interp[fi] != 0:
          continue
        vadr = int(mjm.flex_vertadr[fi])
        e0 = int(mjm.flex_edgeadr[fi])
        for e in range(e0, e0 + int(mjm.flex_edgenum[fi])):
          if mjm.flexedge_rigid[e]:
            continue
          b0 = int(mjm.flex_vertbodyid[vadr + int(mjm.flex_edge[e, 0])])
          b1 = int(mjm.flex_vertbodyid[vadr + int(mjm.flex_edge[e, 1])])
          _add_body_pair_clique(b0, b1)
      elif et == int(mujoco.mjtEq.mjEQ_JOINT):
        j1, j2 = int(mjm.eq_obj1id[eq]), int(mjm.eq_obj2id[eq])
        if j1 >= 0 and j2 >= 0:
          d1, d2 = int(mjm.jnt_dofadr[j1]), int(mjm.jnt_dofadr[j2])
          if d1 != d2:
            extra_u.append(min(d1, d2))
            extra_v.append(max(d1, d2))
      elif et in (int(mujoco.mjtEq.mjEQ_CONNECT), int(mujoco.mjtEq.mjEQ_WELD)):
        is_site = int(mjm.eq_objtype[eq]) == int(mujoco.mjtObj.mjOBJ_SITE)
        o1, o2 = int(mjm.eq_obj1id[eq]), int(mjm.eq_obj2id[eq])
        b1 = int(mjm.site_bodyid[o1]) if is_site and o1 >= 0 else o1
        b2 = int(mjm.site_bodyid[o2]) if is_site and o2 >= 0 else o2
        _add_body_pair_clique(b1, b2)
      elif et == int(mujoco.mjtEq.mjEQ_TENDON):
        dofs_set = set()
        for t in (int(mjm.eq_obj1id[eq]), int(mjm.eq_obj2id[eq])):
          if t >= 0:
            radr = int(mjm.ten_J_rowadr[t])
            rnnz = int(mjm.ten_J_rownnz[t])
            dofs_set.update(int(x) for x in ten_colind[radr : radr + rnnz])
        if len(dofs_set) > 1:
          _add_clique(list(dofs_set))
    if has_flexstrain and m.neq_flexstrain > 0:
      for r in range(m.neq_flexstrain):
        radr = int(m.flexstrain_J_rowadr[r])
        rnnz = int(m.flexstrain_J_rownnz[r])
        if rnnz > 1:
          _add_clique(m.flexstrain_J_colind[radr : radr + rnnz])

  if extra_u:
    u_chunks.append(np.array(extra_u, dtype=np.int32))
    v_chunks.append(np.array(extra_v, dtype=np.int32))
  if not u_chunks:
    return ident, ident, False

  all_u = np.concatenate(u_chunks)
  all_v = np.concatenate(v_chunks)
  keys = np.unique(all_u.astype(np.int64) * nv + all_v)
  edge_u = (keys // nv).astype(np.int32)
  edge_v = (keys % nv).astype(np.int32)

  # Build block adjacency graph.
  bu = dof2blk[edge_u]
  bv = dof2blk[edge_v]
  bmask = bu != bv
  adj: list[list[int]] = [[] for _ in range(nb)]
  if np.any(bmask):
    b_lo = np.minimum(bu[bmask], bv[bmask])
    b_hi = np.maximum(bu[bmask], bv[bmask])
    bkeys = np.unique(b_lo.astype(np.int64) * nb + b_hi)
    for k in bkeys.tolist():
      u_b, v_b = divmod(k, nb)
      adj[u_b].append(v_b)
      adj[v_b].append(u_b)

  # Rigid-last RCM: keep all rigid/non-flex blocks at [0..nrigid-1] (eliminated last in
  # reverse Cholesky), and order remaining flex blocks with pseudo-peripheral Cuthill-McKee.
  rigid = [b for b in range(nb) if not is_flex[b]]
  vis = [not f for f in is_flex]
  dist = [-1] * nb
  seq: list[int] = []
  for start in range(nb):
    if vis[start]:
      continue
    root = start
    best_d = -1
    for _ in range(10):
      comp = [root]
      dist[root] = 0
      head = 0
      max_d = 0
      while head < len(comp):
        u = comp[head]
        head += 1
        du1 = dist[u] + 1
        for v in adj[u]:
          if not vis[v] and dist[v] == -1:
            dist[v] = du1
            if du1 > max_d:
              max_d = du1
            comp.append(v)
      next_root = root
      best_deg = nb + 1
      for u in comp:
        if dist[u] == max_d and len(adj[u]) < best_deg:
          best_deg = len(adj[u])
          next_root = u
        dist[u] = -1
      if max_d <= best_d:
        break
      best_d = max_d
      root = next_root

    vis[root] = True
    head = len(seq)
    seq.append(root)
    while head < len(seq):
      u = seq[head]
      head += 1
      nbrs = [v for v in adj[u] if not vis[v]]
      nbrs.sort(key=lambda v: (len(adj[v]), v))
      for v in nbrs:
        vis[v] = True
        seq.append(v)

  def _expand(order: list[int]) -> tuple[np.ndarray, np.ndarray]:
    invperm = np.empty(nv, dtype=np.int32)
    cur = 0
    for b in order:
      s = bsz[b]
      st = bstart[b]
      invperm[cur : cur + s] = np.arange(st, st + s, dtype=np.int32)
      cur += s
    perm = np.empty(nv, dtype=np.int32)
    perm[invperm] = np.arange(nv, dtype=np.int32)
    return perm, invperm

  gemm_nat = _tile_gemm(nv, edge_u, edge_v, None, tile)
  if gemm_nat == 0:
    return ident, ident, False

  perm_f, invperm_f = _expand(rigid + seq)
  gemm_f = _tile_gemm(nv, edge_u, edge_v, perm_f, tile)
  perm_r, invperm_r = _expand(rigid + seq[::-1])
  gemm_r = _tile_gemm(nv, edge_u, edge_v, perm_r, tile)
  if gemm_r < gemm_f:
    best_gemm, best_perm, best_invperm = gemm_r, perm_r, invperm_r
  else:
    best_gemm, best_perm, best_invperm = gemm_f, perm_f, invperm_f

  if best_gemm * 100 <= 85 * gemm_nat:
    return best_perm, best_invperm, True
  return ident, ident, False


def _sparse_cholesky_tile_size(mjm: mujoco.MjModel) -> int:
  """Tile size used at put_model to pad nv_pad and build M_tile_colmask."""
  return (
    types.TILE_SIZE_CHOLESKY_LARGE
    if (mjm.nv > types.CHOLESKY_LARGE_DIM and is_sparse(mjm) and mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON)
    else types.TILE_SIZE_JTDAJ_DENSE
  )


def _get_padded_sizes(mjm: mujoco.MjModel, njmax: int):
  def round_up(x, multiple):
    return ((x + multiple - 1) // multiple) * multiple

  tile_size = types.TILE_SIZE_JTDAJ_SPARSE if is_sparse(mjm) else types.TILE_SIZE_JTDAJ_DENSE
  njmax_padded = round_up(njmax, tile_size)
  nv = mjm.nv
  if nv > types.H_ONE_TILE_MAX:
    # the blocked Cholesky's tiles, and its augmented row for Newton
    chol_tile = _sparse_cholesky_tile_size(mjm)
    nv_padded = round_up(nv + int(mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON), chol_tile)
  else:
    # the one-tile Cholesky factors the padded tile: rows of whole 16-byte vectors
    nv_padded = round_up(nv, 4)

  return njmax_padded, nv_padded


def _deprecate_nvmax(nvmax: Optional[int]):
  # TODO(team): remove the nvmax argument of make_data and put_data after a deprecation period
  if nvmax is not None:
    warnings.warn(
      "nvmax is deprecated and unused: sleeping models solve their awake islands.", DeprecationWarning, stacklevel=3
    )


def _default_nconmax(mjm: mujoco.MjModel, mjd: Optional[mujoco.MjData] = None) -> int:
  """Returns a default guess for an ideal nconmax given a Model and optional Data.

  This guess is based off a very simple heuristic, and may need to be manually raised if MJWarp
  reports ncon overflow, or lowered in order to get the very best performance.
  """
  valid_sizes = (2 + (np.arange(19) % 2)) * (2 ** (np.arange(19) // 2 + 3))  # 16, 24, 32, 48, ... 8192
  has_sdf = (mjm.geom_type == mujoco.mjtGeom.mjGEOM_SDF).any()
  has_flex = mjm.nflex > 0
  nsurf_tri = _ipc_nsurf_tri(mjm)
  if nsurf_tri > 0:
    flex_ncon = max(4096, nsurf_tri * 24)
  else:
    flex_ncon = 256 * has_flex
  nconmax = max(mjm.nv * 0.35 * (mjm.nhfield > 0) * 10 + 45, flex_ncon, 64 * has_sdf, mjd.ncon if mjd else 0)
  if nconmax > valid_sizes[-1]:
    return int(nconmax)
  return int(valid_sizes[np.searchsorted(valid_sizes, nconmax)])


def _default_njmax(mjm: mujoco.MjModel, mjd: Optional[mujoco.MjData] = None) -> int:
  """Returns a default guess for an ideal njmax given a Model and optional Data.

  This guess is based off a very simple heuristic, and may need to be manually raised if MJWarp
  reports ncon overflow, or lowered in order to get the very best performance.
  """
  valid_sizes = (2 + (np.arange(19) % 2)) * (2 ** (np.arange(19) // 2 + 3))  # 16, 24, 32, 48, ... 8192
  has_sdf = (mjm.geom_type == mujoco.mjtGeom.mjGEOM_SDF).any()
  has_flex = mjm.nflex > 0
  nsurf_tri = _ipc_nsurf_tri(mjm)
  if nsurf_tri > 0:
    flex_nj = max(2048, nsurf_tri * 8)
  else:
    flex_nj = 512 * has_flex
  # headroom for capstan rows of bends that are inactive in mjd
  ncap = _capstan_sizes(mjm)["ncap"]
  njmax = max(mjm.nv * 2.26 * (mjm.nhfield > 0) * 18 + 53, flex_nj, 256 * has_sdf, mjd.nefc if mjd else 0) + ncap
  if njmax > valid_sizes[-1]:
    return int(njmax)
  return int(valid_sizes[np.searchsorted(valid_sizes, njmax)])


def _mjm_rod_has_twist(mjm: mujoco.MjModel, fi: int) -> bool:
  """Returns True when flex `fi` is an open 1D DER rod chain with twist DOFs or box section."""
  if mjm.flex_elemnum[fi] <= 0:
    return False
  is_open, nhinge = _is_open_rod_chain(mjm, fi)
  if not is_open:
    return False
  bendingadr = int(mjm.flex_bendingadr[fi])
  records = mjm.flex_bending[bendingadr + 1 : bendingadr + 1 + 10 * nhinge].reshape(nhinge, 10)
  return bool(records[0, 7] >= 0 or records[-1, 7] >= 0 or records[0, 9] != 0)


def _mjm_rod_elem_twist_jnts(mjm: mujoco.MjModel, fi: int) -> list[int]:
  """Twist joint of each element of open 1D DER rod `fi`, or -1; O(nelem) via a chain-edge table."""
  elemnum = int(mjm.flex_elemnum[fi])
  res = [-1] * elemnum
  if not _mjm_rod_has_twist(mjm, fi):
    return res
  bendingadr = int(mjm.flex_bendingadr[fi])
  nhinge = int(mjm.flex_bending[bendingadr])
  va = int(mjm.flex_vertadr[fi])
  root_clamped = (
    mjm.flex_vertbodyid[va + int(mjm.flex_bending[bendingadr + 1])]
    == mjm.flex_vertbodyid[va + int(mjm.flex_bending[bendingadr + 2])]
  )
  edge_jnt = {}
  for c in range(nhinge + 1):
    if c < nhinge:
      cv0 = int(mjm.flex_bending[bendingadr + 1 + 10 * c])
      cv1 = int(mjm.flex_bending[bendingadr + 1 + 10 * c + 1])
    else:
      cv0 = int(mjm.flex_bending[bendingadr + 1 + 10 * (nhinge - 1) + 1])
      cv1 = int(mjm.flex_bending[bendingadr + 1 + 10 * (nhinge - 1) + 2])
    if c == 0:
      jnt1 = int(mjm.flex_bending[bendingadr + 1 + 7])
      jnt = (jnt1 - 1) if (not root_clamped and jnt1 >= 1) else -1
    else:
      jnt = int(mjm.flex_bending[bendingadr + 1 + 10 * (c - 1) + 7])
    edge_jnt.setdefault((min(cv0, cv1), max(cv0, cv1)), jnt if (0 <= jnt < mjm.njnt) else -1)
  ed_base = int(mjm.flex_elemdataadr[fi])
  for e in range(elemnum):
    v0, v1 = int(mjm.flex_elem[ed_base + 2 * e]), int(mjm.flex_elem[ed_base + 2 * e + 1])
    res[e] = edge_jnt.get((min(v0, v1), max(v0, v1)), -1)
  return res


def _flex_side_nnz(mjm: mujoco.MjModel, fi: int) -> int:
  """Returns upper bound on unique DOFs affected by one contact side of flex `fi`."""
  f_nnz = 0
  if mjm.flex_interp[fi] == 0:
    vert_start = int(mjm.flex_vertadr[fi])
    dim = int(mjm.flex_dim[fi])
    elem_num = int(mjm.flex_elemnum[fi])
    elem_data_start = int(mjm.flex_elemdataadr[fi])
    if elem_num > 0:
      has_rod_twist = _mjm_rod_has_twist(mjm, fi)
      elem_jnt = _mjm_rod_elem_twist_jnts(mjm, fi) if has_rod_twist else []
      for e in range(elem_num):
        elem_bodies = {
          mjm.flex_vertbodyid[vert_start + mjm.flex_elem[elem_data_start + e * (dim + 1) + k]] for k in range(dim + 1)
        }
        if has_rod_twist:
          jnt_e = elem_jnt[e]
          if 0 <= jnt_e < mjm.njnt:
            elem_bodies.add(int(mjm.jnt_bodyid[jnt_e]))
        f_nnz = max(f_nnz, _body_set_nnz(mjm, elem_bodies))
      if has_rod_twist:
        vert_elem = _mjm_rod_vert_elems(mjm, fi)
        for v in range(int(mjm.flex_vertnum[fi])):
          e_rod = vert_elem[v]
          vert_bodies = {mjm.flex_vertbodyid[vert_start + v]}
          if e_rod >= 0:
            vert_bodies.add(mjm.flex_vertbodyid[vert_start + mjm.flex_elem[elem_data_start + 2 * e_rod]])
            vert_bodies.add(mjm.flex_vertbodyid[vert_start + mjm.flex_elem[elem_data_start + 2 * e_rod + 1]])
            jnt_e = elem_jnt[e_rod]
            if 0 <= jnt_e < mjm.njnt:
              vert_bodies.add(int(mjm.jnt_bodyid[jnt_e]))
          f_nnz = max(f_nnz, _body_set_nnz(mjm, vert_bodies))
    else:
      for v in range(int(mjm.flex_vertnum[fi])):
        f_nnz = max(f_nnz, _body_set_nnz(mjm, {mjm.flex_vertbodyid[vert_start + v]}))
  elif int(mjm.flex_interp[fi]) < 0:
    # Shell cage mode: each vertex binds to at most 4 coarse cage nodes.
    # TODO(team): remove once mujoco >= 4.1.1 is required.
    if not _MUJOCO_4_1_1 or int(mjm.flex_cagevertadr[fi]) < 0:
      return 0
    cvadr = int(mjm.flex_cagevertadr[fi])
    nstart = int(mjm.flex_nodeadr[fi])
    dim = int(mjm.flex_dim[fi])
    elem_num = int(mjm.flex_elemnum[fi])
    elem_data_start = int(mjm.flex_elemdataadr[fi])
    if elem_num > 0:
      for e in range(elem_num):
        elem_bodies = set()
        for k in range(dim + 1):
          lv = int(mjm.flex_elem[elem_data_start + e * (dim + 1) + k])
          for j in range(4):
            if mjm.flex_vertweight[cvadr + lv, j] != 0.0:
              bid = int(mjm.flex_nodebodyid[nstart + int(mjm.flex_vertnode[cvadr + lv, j])])
              if bid >= 0:
                elem_bodies.add(bid)
        f_nnz = max(f_nnz, _body_set_nnz(mjm, elem_bodies))
    else:
      for lv in range(int(mjm.flex_vertnum[fi])):
        vert_bodies = {
          int(mjm.flex_nodebodyid[nstart + int(mjm.flex_vertnode[cvadr + lv, j])])
          for j in range(4)
          if mjm.flex_vertweight[cvadr + lv, j] != 0.0
          and int(mjm.flex_nodebodyid[nstart + int(mjm.flex_vertnode[cvadr + lv, j])]) >= 0
        }
        f_nnz = max(f_nnz, _body_set_nnz(mjm, vert_bodies))
  else:
    # Volumetric interpolated flexes index a full 3D node grid (see
    # support.add_interp_point_weights), so take the max over all cells.
    order = int(mjm.flex_interp[fi])
    cx, cy, cz = (int(x) for x in mjm.flex_cellnum[fi])
    nstart = int(mjm.flex_nodeadr[fi])
    ny = cy * order + 1
    nz = cz * order + 1
    for ci in range(cx):
      for cj in range(cy):
        for ck in range(cz):
          cell_bodies = set()
          for li in range(order + 1):
            for lj in range(order + 1):
              for lk in range(order + 1):
                gi, gj, gk = ci * order + li, cj * order + lj, ck * order + lk
                bid = int(mjm.flex_nodebodyid[nstart + (gi * ny + gj) * nz + gk])
                if bid >= 0:
                  cell_bodies.add(bid)
          f_nnz = max(f_nnz, _body_set_nnz(mjm, cell_bodies))
  return f_nnz


def _body_isdofancestor(mjm: mujoco.MjModel) -> np.ndarray:
  """Returns which dofs move each body (nbody, nv)."""
  body_isdofancestor = np.zeros((mjm.nbody, mjm.nv), dtype=np.int32)
  for bodyid in range(mjm.nbody):
    b = bodyid
    while b > 0 and mjm.body_dofnum[b] == 0:
      b = mjm.body_parentid[b]
    if mjm.body_dofnum[b] == 0:
      continue
    dofid = mjm.body_dofadr[b] + mjm.body_dofnum[b] - 1
    while dofid >= 0:
      body_isdofancestor[bodyid, dofid] = 1
      dofid = mjm.dof_parentid[dofid]
  return body_isdofancestor


def _nxn_pairid_contact(mjm: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Returns the geom pairs and their contact pair id: -1 without a pair, -2 if filtered."""
  filterparent = not (mjm.opt.disableflags & types.DisableBit.FILTERPARENT)

  geom1, geom2 = np.triu_indices(mjm.ngeom, k=1)

  bodyid1 = mjm.geom_bodyid[geom1]
  bodyid2 = mjm.geom_bodyid[geom2]
  contype1 = mjm.geom_contype[geom1]
  contype2 = mjm.geom_contype[geom2]
  conaffinity1 = mjm.geom_conaffinity[geom1]
  conaffinity2 = mjm.geom_conaffinity[geom2]
  weldid1 = mjm.body_weldid[bodyid1]
  weldid2 = mjm.body_weldid[bodyid2]
  weld_parentid1 = mjm.body_weldid[mjm.body_parentid[weldid1]]
  weld_parentid2 = mjm.body_weldid[mjm.body_parentid[weldid2]]

  self_collision = weldid1 == weldid2
  # both weld bodies dof-less: no forces can act, skip (matches filterBodyPair)
  no_dofs = (mjm.body_dofnum[weldid1] == 0) & (mjm.body_dofnum[weldid2] == 0)
  parent_child_collision = (
    filterparent & (weldid1 != 0) & (weldid2 != 0) & ((weldid1 == weld_parentid2) | (weldid2 == weld_parentid1))
  )
  mask = np.array((contype1 & conaffinity2) | (contype2 & conaffinity1), dtype=bool)
  exclude = np.isin((bodyid1 << 16) + bodyid2, mjm.exclude_signature)

  nxn_pairid_contact = -1 * np.ones(len(geom1), dtype=int)
  nxn_pairid_contact[~(mask & ~self_collision & ~no_dofs & ~parent_child_collision & ~exclude)] = -2

  # contact pairs
  for i in range(mjm.npair):
    g1, g2 = int(mjm.pair_geom1[i]), int(mjm.pair_geom2[i])
    nxn_pairid_contact[math.upper_tri_index(mjm.ngeom, min(g1, g2), max(g1, g2))] = i

  return geom1, geom2, nxn_pairid_contact


def _body_pair_nnz(mjm: mujoco.MjModel, body1: int, body2: int) -> int:
  """Returns the number of unique DOFs in the kinematic tree union of two bodies."""
  body1 = mjm.body_weldid[body1]
  body2 = mjm.body_weldid[body2]
  da1 = mjm.body_dofadr[body1] + mjm.body_dofnum[body1] - 1
  da2 = mjm.body_dofadr[body2] + mjm.body_dofnum[body2] - 1
  nnz = 0
  while da1 >= 0 or da2 >= 0:
    da = max(da1, da2)
    if da1 == da:
      da1 = mjm.dof_parentid[da1]
    if da2 == da:
      da2 = mjm.dof_parentid[da2]
    nnz += 1
  return nnz


def _body_set_nnz(mjm: mujoco.MjModel, bodies) -> int:
  """Returns the number of unique DOFs in the kinematic tree union of a set of bodies."""
  active_dofs = set()
  for b in bodies:
    b = mjm.body_weldid[b]
    da = mjm.body_dofadr[b] + mjm.body_dofnum[b] - 1
    while da >= 0:
      active_dofs.add(da)
      da = mjm.dof_parentid[da]
  return len(active_dofs)


def _calculate_max_contact_nnz(
  mjm: mujoco.MjModel,
  nxn_pair: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None,
  body_isdofancestor: np.ndarray | None = None,
) -> int:
  """Returns the maximum number of non-zeros for a single contact constraint.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    nxn_pair: The result of `_nxn_pairid_contact`, if the caller already has it.
    body_isdofancestor: The result of `_body_isdofancestor`, if the caller already has it.
  """
  # a rigid contact row spans the dofs that move either body of a geom pair that can collide
  geom1, geom2, nxn_pairid_contact = nxn_pair or _nxn_pairid_contact(mjm)
  contact = nxn_pairid_contact > -2
  weld = np.unique(mjm.body_weldid)
  index = np.zeros(mjm.nbody, dtype=int)
  index[weld] = np.arange(weld.size)
  if body_isdofancestor is None:
    body_isdofancestor = _body_isdofancestor(mjm)
  moves = body_isdofancestor[weld].astype(np.float32)
  ndof = moves.sum(axis=1)
  union = ndof[:, None] + ndof[None, :] - moves @ moves.T
  body1 = index[mjm.body_weldid[mjm.geom_bodyid[geom1[contact]]]]
  body2 = index[mjm.body_weldid[mjm.geom_bodyid[geom2[contact]]]]
  max_contact_nnz = int(union[body1, body2].max(initial=0))

  if mjm.nflex == 0:
    return max_contact_nnz

  # Compute upper bound NNZ contribution for each flex individually
  flex_nnz = [_flex_side_nnz(mjm, fi) for fi in range(mjm.nflex)]

  geom_nnz = [_body_set_nnz(mjm, {mjm.geom_bodyid[g]}) for g in range(mjm.ngeom)]

  for fi in range(mjm.nflex):
    fct = mjm.flex_contype[fi]
    fca = mjm.flex_conaffinity[fi]

    # flex-geom contacts
    for g in range(mjm.ngeom):
      ct, ca = mjm.geom_contype[g], mjm.geom_conaffinity[g]
      if (fct & ca) or (ct & fca):
        max_contact_nnz = max(max_contact_nnz, flex_nnz[fi] + geom_nnz[g])

    # flex self-collision
    if mjm.flex_selfcollide[fi] and (fct & fca):
      max_contact_nnz = max(max_contact_nnz, 2 * flex_nnz[fi])

    # flex-flex collision
    for fj in range(fi + 1, mjm.nflex):
      fct_j = mjm.flex_contype[fj]
      fca_j = mjm.flex_conaffinity[fj]
      if (fct & fca_j) or (fct_j & fca):
        max_contact_nnz = max(max_contact_nnz, flex_nnz[fi] + flex_nnz[fj])

  return max_contact_nnz


def _efc_rownnz(mjm: mujoco.MjModel) -> list[tuple[int, int]]:
  """Returns (rows, non-zeros per row) of the equality, friction and limit constraints.

  Assumes all of them are active.
  """
  rows = []

  def _eq_bodies(i):
    """Returns body pair for equality constraint i."""
    obj1id, obj2id = mjm.eq_obj1id[i], mjm.eq_obj2id[i]
    if mjm.eq_objtype[i] == mujoco.mjtObj.mjOBJ_SITE:
      return mjm.site_bodyid[obj1id], mjm.site_bodyid[obj2id]
    return obj1id, obj2id

  # equality constraints (assume all active)
  for i in range(mjm.neq):
    eq_type = mjm.eq_type[i]

    if eq_type == mujoco.mjtEq.mjEQ_CONNECT:
      rows.append((3, _body_pair_nnz(mjm, *_eq_bodies(i))))

    elif eq_type == mujoco.mjtEq.mjEQ_WELD:
      rows.append((6, _body_pair_nnz(mjm, *_eq_bodies(i))))

    elif eq_type == mujoco.mjtEq.mjEQ_JOINT:
      rows.append((1, 2 if mjm.eq_obj2id[i] >= 0 else 1))

    elif eq_type == mujoco.mjtEq.mjEQ_TENDON:
      obj1id = mjm.eq_obj1id[i]
      obj2id = mjm.eq_obj2id[i]
      rownnz1 = mjm.ten_J_rownnz[obj1id] if obj1id < mjm.ntendon else 0
      if obj2id >= 0 and obj2id < mjm.ntendon:
        rowadr1 = mjm.ten_J_rowadr[obj1id]
        rowadr2 = mjm.ten_J_rowadr[obj2id]
        rownnz2 = mjm.ten_J_rownnz[obj2id]
        cols = set()
        for j in range(rownnz1):
          cols.add(mjm.ten_J_colind[rowadr1 + j])
        for j in range(rownnz2):
          cols.add(mjm.ten_J_colind[rowadr2 + j])
        rows.append((1, len(cols)))
      else:
        rows.append((1, rownnz1))

    elif eq_type == mujoco.mjtEq.mjEQ_FLEX:
      obj1id = mjm.eq_obj1id[i]
      if obj1id < mjm.nflex:
        edge_start = mjm.flex_edgeadr[obj1id]
        edge_count = mjm.flex_edgenum[obj1id]
        for e in range(edge_count):
          if mjm.flexedge_rigid is not None and mjm.flexedge_rigid[edge_start + e]:
            continue
          if mjm.flexedge_J_rownnz[edge_start + e]:
            rows.append((1, mjm.flexedge_J_rownnz[edge_start + e]))

    elif eq_type == mujoco.mjtEq.mjEQ_FLEXSTRAIN:
      # strain constraints: volume cells emit eigenmode rows
      obj1id = mjm.eq_obj1id[i]
      if obj1id < mjm.nflex and int(mjm.flex_interp[obj1id]) > 0:
        adr = mjm.flex_stiffnessadr[obj1id]
        if adr >= 0:
          neig = int(mjm.flex_stiffness[adr])
          rows.append((neig, mjm.nv))

  # friction constraints
  dof_fric = mjm.dof_frictionloss > 0
  ten_fric = mjm.tendon_frictionloss > 0
  # TODO(team): remove once mujoco >= 4.2.1 is required.
  if _MUJOCO_4_2_1 and mjm.flg_efficiency:
    dof_fric = dof_fric.copy()
    ten_fric = ten_fric.copy()
    for a in np.flatnonzero(np.any(mjm.actuator_efficiency < 1.0, axis=1)):
      trn = int(mjm.actuator_trntype[a])
      tid = int(mjm.actuator_trnid[a, 0])
      if trn in (int(mujoco.mjtTrn.mjTRN_JOINT), int(mujoco.mjtTrn.mjTRN_JOINTINPARENT)):
        dof_fric[mjm.jnt_dofadr[tid]] = True
      elif trn == int(mujoco.mjtTrn.mjTRN_TENDON):
        ten_fric[tid] = True
  rows.append((int(dof_fric.sum()), 1))
  for i in range(mjm.ntendon):
    if ten_fric[i]:
      rows.append((1, mjm.ten_J_rownnz[i]))
  if _capstan_sizes(mjm)["ncap"]:
    for i in range(mjm.ntendon):
      if mjm.tendon_capnum[i] > 0:
        rows.append((int(mjm.tendon_capnum[i]), int(mjm.ten_J_rownnz[i])))

  # limit constraints (assume all active)
  for i in range(mjm.njnt):
    if mjm.jnt_limited[i]:
      jnt_type = int(mjm.jnt_type[i])
      if jnt_type == mujoco.mjtJoint.mjJNT_BALL:
        rows.append((1, 3))
      elif jnt_type in (mujoco.mjtJoint.mjJNT_SLIDE, mujoco.mjtJoint.mjJNT_HINGE):
        # both sides are active when the range is narrower than twice the margin
        rows.append((1 + int(mjm.jnt_range[i, 1] - mjm.jnt_range[i, 0] < 2 * mjm.jnt_margin[i]), 1))
  for i in range(mjm.ntendon):
    if mjm.tendon_limited[i]:
      bilateral = mjm.tendon_range[i, 1] - mjm.tendon_range[i, 0] < 2 * mjm.tendon_margin[i]
      rows.append((1 + int(bilateral), mjm.ten_J_rownnz[i]))

  return rows


def _max_efc_J_rownnz(
  mjm: mujoco.MjModel, nxn_pair: tuple[np.ndarray, np.ndarray, np.ndarray], body_isdofancestor: np.ndarray
) -> int:
  """Returns an upper bound on the number of non-zeros in one constraint Jacobian row.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    nxn_pair: The result of `_nxn_pairid_contact`.
    body_isdofancestor: The result of `_body_isdofancestor`.
  """
  if mjm.nflex:
    # the flex contact estimate samples one cell of an interpolated flex, so it is not a bound
    return mjm.nv
  rownnz = max([1, _calculate_max_contact_nnz(mjm, nxn_pair, body_isdofancestor)] + [nnz for _, nnz in _efc_rownnz(mjm)])
  if mjm.ntendon:
    # frictionloss can be set on any tendon after construction
    rownnz = max(rownnz, int(mjm.ten_J_rownnz.max()))
  return int(min(rownnz, mjm.nv))


def _default_njmax_nnz(mjm: mujoco.MjModel, nconmax: int, njmax: int) -> int:
  """Returns a heuristic estimate for the number of non-zeros in the sparse constraint Jacobian.

  Assumes all equality, friction, and limit constraints are active and computes
  their non-zeros. For contacts, assumes njmax contact rows at the maximum
  body-pair non-zeros from all enabled collision pairs.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    nconmax: Maximum number of contacts per world.
    njmax: Maximum number of constraint rows per world.

  Returns:
    Estimated number of non-zeros in the constraint Jacobian.
  """
  total_nnz = sum(nrow * nnz for nrow, nnz in _efc_rownnz(mjm))

  # contact constraints: njmax rows at max contact non-zeros
  max_contact_nnz = _calculate_max_contact_nnz(mjm)
  total_nnz += njmax * max_contact_nnz

  return int(min(max(total_nnz, 1), njmax * mjm.nv))


def _resolve_batch_size(na: int | None, n: int | None, nworld: int, default: int) -> int:
  if na is not None:
    return na
  if n is not None:
    return n * nworld
  return default


def _allocate_island_arrays(
  mjm: mujoco.MjModel,
  d: types.Data,
  nworld: int,
  njmax: int,
  mjd: mujoco.MjData,
):
  ntree = mjm.ntree
  nv = mjm.nv
  nisland = int(mjd.nisland)
  nidof = int(mjd.nidof)
  nefc = int(mjd.nefc)

  d.nisland = wp.array(np.full(nworld, nisland, dtype=np.int32), dtype=int)
  d.nidof = wp.array(np.full(nworld, nidof, dtype=np.int32), dtype=int)

  tree_island = np.tile(mjd.tree_island[:ntree], (nworld, 1)) if nisland > 0 else np.full((nworld, ntree), -1, dtype=np.int32)
  d.tree_island = wp.array(tree_island, dtype=int)
  dof_island = np.tile(mjd.dof_island[:nv], (nworld, 1)) if nisland > 0 else np.full((nworld, nv), -1, dtype=np.int32)
  d.dof_island = wp.array(dof_island, dtype=int)

  # Island arrays sized by ntree
  for name in (
    "island_dofadr",
    "island_idofadr",
    "island_nv",
    "island_nefc",
    "island_ne",
    "island_nf",
    "island_iefcadr",
  ):
    arr = np.zeros((nworld, ntree), dtype=np.int32)
    if nisland > 0:
      arr[:, :nisland] = getattr(mjd, name)[:nisland]
    setattr(d, name, wp.array(arr, dtype=int))

  # DOF mapping arrays sized by nv
  if nisland > 0:
    map_dof2idof = np.tile(mjd.map_dof2idof[:nv], (nworld, 1))
    map_idof2dof = np.tile(mjd.map_idof2dof[:nv], (nworld, 1))
  else:
    map_dof2idof = np.zeros((nworld, nv), dtype=np.int32)
    map_idof2dof = np.zeros((nworld, nv), dtype=np.int32)
  dof_islandid = np.full((nworld, nv), -1, dtype=np.int32)
  if nisland > 0 and nidof > 0:
    dof_islandid[:, :nidof] = mjd.dof_island[mjd.map_idof2dof[:nidof]]

  d.map_dof2idof = wp.array(map_dof2idof, dtype=int)
  d.map_idof2dof = wp.array(map_idof2dof, dtype=int)
  d.dof_islandid = wp.array(dof_islandid, dtype=int)

  # Constraint mapping arrays sized by njmax
  map_efc2iefc = np.zeros((nworld, njmax), dtype=np.int32)
  map_iefc2efc = np.zeros((nworld, njmax), dtype=np.int32)
  efc_islandid = np.full((nworld, njmax), -1, dtype=np.int32)

  if nefc > 0:
    map_efc2iefc[:, :nefc] = mjd.map_efc2iefc[:nefc]
    map_iefc2efc[:, :nefc] = mjd.map_iefc2efc[:nefc]
    if nisland > 0:
      total_iefc = int(mjd.island_iefcadr[nisland - 1] + mjd.island_nefc[nisland - 1])
      efc_islandid[:, :total_iefc] = mjd.efc_island[mjd.map_iefc2efc[:total_iefc]]

  d.map_efc2iefc = wp.array(map_efc2iefc, dtype=int)
  d.map_iefc2efc = wp.array(map_iefc2efc, dtype=int)
  d.efc_islandid = wp.array(efc_islandid, dtype=int)


_AWAKE_TREEPAIR_FIELDS: tuple[str, ...] = (
  "nxn_awake_tp_count",
  "nxn_awake_tp_id",
  "nxn_awake_tp_prefix",
)


def _allocate_island_solver(mjm: mujoco.MjModel, d: types.Data):
  """Allocate the island layout's buffers for models that can take island rows (island.island_rows).

  If the Model's options change later so that it takes island rows after all, make_constraint
  allocates them.
  """
  # island builds on modules that import late
  from mujoco.mjx.third_party.mujoco_warp._src import island

  sleep_enabled = bool(mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_SLEEP)
  islands = is_sparse(mjm) and mjm.nflex == 0 and _capstan_sizes(mjm)["ncap"] == 0 and mjm.ntree > 0 and d.njmax > 0
  islands = islands and (sleep_enabled or (mjm.nv > island.MIN_NV and mjm.ntree > 1))
  islands = islands and mjm.nv <= island.MAX_NV
  islands = islands and int(mjm.tree_dofnum.max(initial=0)) <= island.MAX_TREE_NV
  # the options of island.island_rows that MuJoCo's model has
  islands = islands and not (mjm.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_ISLAND)
  islands = islands and mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON
  islands = islands and mjm.opt.integrator != mujoco.mjtIntegrator.mjINT_DISCRETE
  islands = islands and mjm.opt.noslip_iterations == 0
  islands = islands and not np.any(mjm.actuator_trntype == mujoco.mjtTrn.mjTRN_BODY)
  if islands:
    d.island_groups = island.create_groups(d.nworld, mjm.ntree, mjm.nv, d.njmax, _island_tree_nv(mjm.tree_dofnum))
  else:
    d.island_groups = island.create_groups(0, 0, 0, 0, 0)


def _allocate_awake_treepairs(mjm: mujoco.MjModel, d: types.Data, nworld: int):
  """Allocate the per-world awake NxN tree-pair prefix sums (bounded to <= 256 groups)."""
  max_tp = (mjm.ntree + 2) * (mjm.ntree + 3) // 2
  alloc_awake_tp = bool(mjm.opt.enableflags & mujoco.mjtEnableBit.mjENBL_SLEEP) and 0 < max_tp <= 256
  if alloc_awake_tp:
    d.nxn_awake_tp_count = wp.full((nworld,), -1, dtype=int)
    d.nxn_awake_tp_id = wp.empty((nworld, max_tp), dtype=int)
    d.nxn_awake_tp_prefix = wp.empty((nworld, max_tp + 1), dtype=int)
  else:
    d.nxn_awake_tp_count = wp.empty((0,), dtype=int)
    d.nxn_awake_tp_id = wp.empty((0, 0), dtype=int)
    d.nxn_awake_tp_prefix = wp.empty((0, 0), dtype=int)


def _sleep_arrays(mjm: mujoco.MjModel, tree_asleep: np.ndarray, nworld: int) -> dict[str, wp.array]:
  """Computes initial sleeping Data arrays from 1D tree_asleep (matching mj_updateSleep)."""
  tree_asleep_1d = np.asarray(tree_asleep, dtype=np.int32)
  tree_awake_1d = (tree_asleep_1d < 0).astype(np.int32)
  ntree_awake = int(tree_awake_1d.sum())

  body_awake_1d = np.empty(mjm.nbody, dtype=np.int32)
  for b in range(mjm.nbody):
    tree = mjm.body_treeid[b]
    if tree < 0:
      if mjm.body_mocapid[mjm.body_rootid[b]] >= 0:
        body_awake_1d[b] = int(types.SleepState.AWAKE)
      else:
        body_awake_1d[b] = int(types.SleepState.STATIC)
    else:
      body_awake_1d[b] = int(types.SleepState.AWAKE) if tree_awake_1d[tree] else int(types.SleepState.ASLEEP)

  awake_bodies = np.flatnonzero(body_awake_1d != int(types.SleepState.ASLEEP)).astype(np.int32)
  nbody_awake = int(awake_bodies.size)
  body_awake_ind_1d = np.zeros(mjm.nbody, dtype=np.int32)
  body_awake_ind_1d[:nbody_awake] = awake_bodies

  dof_awake_ind_1d = np.zeros(mjm.nv, dtype=np.int32)
  if mjm.nv > 0:
    dof_body = mjm.dof_bodyid
    awake_dofs = np.flatnonzero(
      (mjm.body_treeid[dof_body] >= 0) & (body_awake_1d[dof_body] == int(types.SleepState.AWAKE))
    ).astype(np.int32)
  else:
    awake_dofs = np.empty(0, dtype=np.int32)
  nv_awake = int(awake_dofs.size)
  dof_awake_ind_1d[:nv_awake] = awake_dofs

  return {
    "tree_asleep": wp.array(np.tile(tree_asleep_1d, (nworld, 1)), dtype=int),
    "tree_awake": wp.array(np.tile(tree_awake_1d, (nworld, 1)), dtype=int),
    "ntree_awake": wp.full((nworld,), ntree_awake, dtype=int),
    "body_awake": wp.array(np.tile(body_awake_1d, (nworld, 1)), dtype=int),
    "body_awake_ind": wp.array(np.tile(body_awake_ind_1d, (nworld, 1)), dtype=int),
    "nbody_awake": wp.full((nworld,), nbody_awake, dtype=int),
    "dof_awake_ind": wp.array(np.tile(dof_awake_ind_1d, (nworld, 1)), dtype=int),
    "nv_awake": wp.full((nworld,), nv_awake, dtype=int),
  }


def _quat_to_mat(quat: np.ndarray) -> np.ndarray:
  """Rotation matrices (..., 3, 3) of quaternions (..., 4), computed like math.quat_to_mat."""
  q0, q1, q2, q3 = np.moveaxis(quat, -1, 0)
  mat = np.stack(
    [
      q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3,
      2 * (q1 * q2 - q0 * q3),
      2 * (q1 * q3 + q0 * q2),
      2 * (q1 * q2 + q0 * q3),
      q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3,
      2 * (q2 * q3 - q0 * q1),
      2 * (q1 * q3 - q0 * q2),
      2 * (q2 * q3 + q0 * q1),
      q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3,
    ],
    axis=-1,
  )
  return mat.reshape(quat.shape[:-1] + (3, 3))


def make_data(
  mjm: mujoco.MjModel,
  nworld: int = 1,
  nconmax: Optional[int] = None,
  nccdmax: Optional[int] = None,
  njmax: Optional[int] = None,
  njmax_nnz: Optional[int] = None,
  naconmax: Optional[int] = None,
  naccdmax: Optional[int] = None,
  nvmax: Optional[int] = None,
) -> types.Data:
  """Creates a data object on device.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    nworld: Number of worlds.
    nconmax: Number of contacts to allocate per world. Contacts exist in large
             heterogeneous arrays: one world may have more than nconmax contacts.
    nccdmax: Number of CCD contacts to allocate per world. Same semantics as nconmax.
    njmax: Number of constraints to allocate per world. Constraint arrays are
           batched by world: no world may have more than njmax constraints.
    njmax_nnz: Number of non-zeros in constraint Jacobian (sparse). Defaults to njmax * nv.
    naconmax: Number of contacts to allocate for all worlds. Overrides nconmax.
    naccdmax: Maximum number of CCD contacts. Defaults to naconmax.
    nvmax: Deprecated and unused.

  Returns:
    The data object containing the current state and output arrays (device).
  """
  # TODO(team): move nconmax, njmax to Model?
  if nconmax is None:
    nconmax = _default_nconmax(mjm)

  if njmax is None:
    njmax = _default_njmax(mjm)

  _deprecate_nvmax(nvmax)

  if nconmax < 0:
    raise ValueError("nconmax must be >= 0")

  if njmax < 0:
    raise ValueError("njmax must be >= 0")

  if nworld < 1:
    raise ValueError(f"nworld must be >= 1")

  naconmax = _resolve_batch_size(naconmax, nconmax, nworld, 0)
  if naconmax < 0:
    raise ValueError("naconmax must be >= 0")

  naccdmax = _resolve_batch_size(naccdmax, nccdmax, nworld, naconmax)
  if naccdmax < 0:
    raise ValueError("naccdmax must be >= 0")
  elif naccdmax > naconmax:
    raise ValueError(f"naccdmax ({naccdmax}) must be <= naconmax ({naconmax})")

  if nccdmax is None:
    nccdmax = nconmax
  else:
    if nccdmax < 0:
      raise ValueError("nccdmax must be >= 0")
    elif nccdmax > nconmax:
      raise ValueError(f"nccdmax ({nccdmax}) must be <= nconmax ({nconmax})")

  sizes = dict(
    {"*": 1},
    **{f.name: getattr(mjm, f.name, None) for f in dataclasses.fields(types.Model) if f.type is int},
  )
  condim_arrays = [np.array([0]), mjm.geom_condim, mjm.pair_dim]
  if mjm.nflex > 0:
    condim_arrays.append(mjm.flex_condim)
  sizes["nmaxcondim"] = np.concatenate(condim_arrays).max()
  sizes["nmaxpyramid"] = np.maximum(1, 2 * (sizes["nmaxcondim"] - 1))
  sizes["njmax_pad"], sizes["nv_pad"] = _get_padded_sizes(mjm, njmax)
  sizes["nworld"] = nworld
  sizes["naconmax"] = naconmax
  sizes["njmax"] = njmax
  sizes["nflexintcell"] = _get_nflexintcell(mjm)
  sizes.update(_capstan_sizes(mjm))
  sizes["nflexrodhinge"], sizes["nflexrodedge"] = _get_nflexrod_counts(mjm)
  _, _, flex_interp_assemblable, efm_general_csr, _ = _efm_flex_flags(mjm)
  efm_d = _get_efm_data(mjm, efm_general_csr, flex_interp_assemblable)
  sizes["nefmK"] = int(efm_d.nefmK) if efm_d else 0
  chol_info = _get_efm_chol_info(mjm, efm_d)
  sizes["nefmL"] = int(chol_info["nefmL"])

  # qLD holds the factor: a packed dense region for dense blocks followed
  # by an nC-length LDL region for sparse blocks (present only when some block is sparse). Either
  # region may be empty (pure dense / pure sparse).
  _lay = m_block_layout(mjm)
  qld_total = _lay["total"] + (mjm.nC if _lay["has_sparse"] else 0)
  sizes["qld_total"] = qld_total

  if njmax_nnz is None:
    if is_sparse(mjm):
      njmax_nnz = _default_njmax_nnz(mjm, nconmax, njmax)
    else:
      njmax_nnz = njmax * mjm.nv

  contact_kwargs = {}
  for f in dataclasses.fields(types.Contact):
    if f.name in ["flex", "elem", "vert"]:
      contact_kwargs[f.name] = wp.full(naconmax, wp.vec2i(-1, -1)) if mjm.nflex > 0 else wp.empty(0, dtype=wp.vec2i)
    else:
      contact_kwargs[f.name] = _create_array(None, f.type, sizes)
  contact = types.Contact(**contact_kwargs)
  contact.efc_address = wp.array(np.full((naconmax, sizes["nmaxpyramid"]), -1, dtype=int), dtype=int)

  efc = _create_constraint(mjm, nworld, njmax, sizes)

  if is_sparse(mjm):
    efc.J_rownnz = wp.zeros((nworld, njmax), dtype=int)
    efc.J_rowadr = wp.zeros((nworld, njmax), dtype=int)
    efc.J_colind = wp.zeros((nworld, 1, njmax_nnz), dtype=int)
    efc.J = wp.zeros((nworld, 1, njmax_nnz), dtype=float)
  else:
    efc.J_rownnz = wp.zeros((nworld, 0), dtype=int)
    efc.J_rowadr = wp.zeros((nworld, 0), dtype=int)
    efc.J_colind = wp.zeros((nworld, 0, 0), dtype=int)
    efc.J = wp.zeros((nworld, sizes["njmax_pad"], sizes["nv_pad"]), dtype=float)

  # Compute initial kinematic state. Static geom positions (geom_xpos, geom_xquat) are set here
  # and never updated by the physics loop (see smooth.py geom_kinematics), so this call is the
  # only place they are initialized. Also seeds body poses (xquat, xiquat) at qpos0.
  mjd = mujoco.MjData(mjm)
  mujoco.mj_kinematics(mjm, mjd)

  # mocap
  mocap_body = np.nonzero(mjm.body_mocapid >= 0)[0]
  mocap_id = mjm.body_mocapid[mocap_body]

  d_kwargs = {
    "qpos": wp.array(np.tile(mjm.qpos0, nworld), shape=(nworld, mjm.nq), dtype=float),
    "contact": contact,
    "efc": efc,
    "nworld": nworld,
    "naconmax": naconmax,
    "naccdmax": naccdmax,
    "njmax": njmax,
    "njmax_pad": sizes["njmax_pad"],
    "njmax_nnz": njmax_nnz,
    # world body
    "xquat": wp.array(np.tile(mjd.xquat, (nworld, 1)), shape=(nworld, mjm.nbody), dtype=wp.quat),
    "xiquat": wp.array(np.tile(mjd.xiquat, (nworld, 1)), shape=(nworld, mjm.nbody), dtype=wp.quat),
    # static geoms
    "geom_xpos": wp.array(np.tile(mjd.geom_xpos, (nworld, 1)), shape=(nworld, mjm.ngeom), dtype=wp.vec3),
    "geom_xquat": wp.array(np.tile(mjd.geom_xquat, (nworld, 1)), shape=(nworld, mjm.ngeom), dtype=wp.quat),
    # mocap
    "mocap_pos": wp.array(np.tile(mjm.body_pos[mocap_body[mocap_id]], (nworld, 1)), shape=(nworld, mjm.nmocap), dtype=wp.vec3),
    "mocap_quat": wp.array(
      np.tile(mjm.body_quat[mocap_body[mocap_id]], (nworld, 1)), shape=(nworld, mjm.nmocap), dtype=wp.quat
    ),
    # equality constraints
    "eq_active": wp.array(np.tile(mjm.eq_active0.astype(bool), (nworld, 1)), shape=(nworld, mjm.neq), dtype=bool),
    # history
    "history": (
      wp.array(np.tile(mjd.history, (nworld, 1)), shape=(nworld, mjm.nhistory), dtype=float)
      if mjm.nhistory > 0
      else wp.zeros((nworld, 0), dtype=float)
    ),
    # plastic
    "plastic": (
      wp.array(np.tile(mjd.plastic, (nworld, 1)), shape=(nworld, mjm.nplastic), dtype=float)
      if mjm.nplastic > 0
      else wp.zeros((nworld, 0), dtype=float)
    ),
    # island arrays
    "nisland": None,
    "tree_island": None,
    "dof_island": None,
    "island_dofadr": None,
    "island_idofadr": None,
    "island_nv": None,
    "island_nefc": None,
    "island_ne": None,
    "island_nf": None,
    "island_iefcadr": None,
    "nidof": None,
    "map_dof2idof": None,
    "map_idof2dof": None,
    "map_efc2iefc": None,
    "map_iefc2efc": None,
    "dof_islandid": None,
    "efc_islandid": None,
    # allocated by _allocate_awake_treepairs
    **{name: None for name in _AWAKE_TREEPAIR_FIELDS},
    # allocated by _allocate_island_solver
    "island_order": False,
    "island_groups": None,
    **_sleep_arrays(mjm, np.full(mjm.ntree, -(1 + types.MJ_MINAWAKE), dtype=np.int32), nworld),
    "capblock_efcadr": wp.full((nworld, sizes["ncapblock"]), -1, dtype=int),
    "capblock_num": wp.zeros((nworld, sizes["ncapblock"]), dtype=int),
  }
  for f in dataclasses.fields(types.Data):
    if f.name in d_kwargs:
      continue
    d_kwargs[f.name] = _create_array(None, f.type, sizes)

  d = types.Data(**d_kwargs)

  _allocate_island_arrays(mjm, d, nworld, njmax, mjd)
  _allocate_awake_treepairs(mjm, d, nworld)
  _allocate_island_solver(mjm, d)

  warp_util.mark_batched(d)
  return d


def put_data(
  mjm: mujoco.MjModel,
  mjd: mujoco.MjData,
  nworld: int = 1,
  nconmax: Optional[int] = None,
  nccdmax: Optional[int] = None,
  njmax: Optional[int] = None,
  njmax_nnz: Optional[int] = None,
  naconmax: Optional[int] = None,
  naccdmax: Optional[int] = None,
  nvmax: Optional[int] = None,
) -> types.Data:
  """Moves data from host to a device.

  Args:
    mjm: The model containing kinematic and dynamic information (host).
    mjd: The data object containing current state and output arrays (host).
    nworld: The number of worlds.
    nconmax: Number of contacts to allocate per world.  Contacts exist in large
             heterogeneous arrays: one world may have more than nconmax contacts.
    nccdmax: Number of CCD contacts to allocate per world. Same semantics as nconmax.
    njmax: Number of constraints to allocate per world.  Constraint arrays are
           batched by world: no world may have more than njmax constraints.
    njmax_nnz: Number of non-zeros in constraint Jacobian (sparse). Defaults to njmax * nv.
    naconmax: Number of contacts to allocate for all worlds. Overrides nconmax.
    naccdmax: Maximum number of CCD contacts. Defaults to naconmax.
    nvmax: Deprecated and unused.

  Returns:
    The data object containing the current state and output arrays (device).
  """
  # TODO(team): move nconmax and njmax to Model?
  # TODO(team): decide what to do about uninitialized warp-only fields created by put_data
  #             we need to ensure these are only workspace fields and don't carry state

  if nconmax is None:
    nconmax = _default_nconmax(mjm, mjd)

  if njmax is None:
    njmax = _default_njmax(mjm, mjd)

  _deprecate_nvmax(nvmax)

  if nconmax < 0:
    raise ValueError("nconmax must be >= 0")

  if njmax < 0:
    raise ValueError("njmax must be >= 0")

  if nworld < 1:
    raise ValueError(f"nworld must be >= 1")

  naconmax_is_input = naconmax is not None
  naconmax = _resolve_batch_size(naconmax, nconmax, nworld, 0)
  if naconmax < 0:
    raise ValueError("naconmax must be >= 0")

  if not naconmax_is_input and mjd.ncon > nconmax:
    raise ValueError(f"nconmax overflow (nconmax must be >= {mjd.ncon})")
  elif naconmax < mjd.ncon * nworld:
    raise ValueError(f"naconmax overflow (naconmax must be >= {mjd.ncon * nworld})")

  naccdmax = _resolve_batch_size(naccdmax, nccdmax, nworld, naconmax)

  if naccdmax < 0:
    raise ValueError("naccdmax must be >= 0")
  elif naccdmax > naconmax:
    raise ValueError(f"naccdmax ({naccdmax}) must be <= naconmax ({naconmax})")

  if nccdmax is None:
    nccdmax = nconmax
  else:
    if nccdmax < 0:
      raise ValueError("nccdmax must be >= 0")
    elif nccdmax > nconmax:
      raise ValueError(f"nccdmax ({nccdmax}) must be <= nconmax ({nconmax})")

  if mjd.nefc > njmax:
    raise ValueError(f"njmax overflow (njmax must be >= {mjd.nefc})")

  sizes = dict(
    {"*": 1},
    **{f.name: getattr(mjm, f.name, None) for f in dataclasses.fields(types.Model) if f.type is int},
  )
  condim_arrays = [np.array([0]), mjm.geom_condim, mjm.pair_dim]
  if mjm.nflex > 0:
    condim_arrays.append(mjm.flex_condim)
  sizes["nmaxcondim"] = np.concatenate(condim_arrays).max()
  sizes["nmaxpyramid"] = np.maximum(1, 2 * (sizes["nmaxcondim"] - 1))
  sizes["njmax_pad"], sizes["nv_pad"] = _get_padded_sizes(mjm, njmax)
  sizes["nworld"] = nworld
  sizes["naconmax"] = naconmax
  sizes["njmax"] = njmax
  sizes.update(_capstan_sizes(mjm))
  sizes["nflexrodhinge"], sizes["nflexrodedge"] = _get_nflexrod_counts(mjm)
  _, _, flex_interp_assemblable, efm_general_csr, _ = _efm_flex_flags(mjm)
  efm_d = _get_efm_data(mjm, efm_general_csr, flex_interp_assemblable)
  sizes["nefmK"] = int(efm_d.nefmK) if efm_d else 0
  chol_info = _get_efm_chol_info(mjm, efm_d)
  sizes["nefmL"] = int(chol_info["nefmL"])
  lay = m_block_layout(mjm)
  qld_total = lay["total"] + (mjm.nC if lay["has_sparse"] else 0)
  sizes["qld_total"] = qld_total

  # MuJoCo's dense efc_J loads as sparse rows that keep their block's union support
  supports = list(_dense_J_supports(mjm, mjd)) if is_sparse(mjm) and not mujoco.mj_isSparse(mjm) and mjd.nefc else []
  supports_nnz = sum(nrow * cols.size for _, nrow, cols in supports)
  loaded_nnz = 0
  if is_sparse(mjm) and mjd.nefc:
    loaded_nnz = int(mjd.efc_J_rownnz[: mjd.nefc].sum()) if mujoco.mj_isSparse(mjm) else supports_nnz
  if njmax_nnz is None:
    if is_sparse(mjm):
      njmax_nnz = max(_default_njmax_nnz(mjm, nconmax, njmax), loaded_nnz)
    else:
      njmax_nnz = njmax * mjm.nv
  elif njmax_nnz < loaded_nnz:
    raise ValueError(f"njmax_nnz {njmax_nnz} is below the {loaded_nnz} Jacobian entries of the loaded constraints")

  # Capture sleep state before mj_kinematics, which resets tree_asleep as a side effect.
  tree_asleep_init = mjd.tree_asleep.copy()

  # Ensure kinematic state is populated. mujoco.MjData() does not call mj_kinematics, so a freshly
  # created mjd has zero geom positions. Static geoms are never updated by the physics loop
  # (see smooth.py geom_kinematics), so without this call they would remain at (0,0,0).
  mujoco.mj_kinematics(mjm, mjd)
  # Populate smooth position-dependent terms and mass matrix without invoking mj_collision.
  if np.all(mjd.M == 0):
    mujoco.mj_comPos(mjm, mjd)
    mujoco.mj_camlight(mjm, mjd)
    mujoco.mj_tendon(mjm, mjd)
    mujoco.mj_crb(mjm, mjd)
    mujoco.mj_factorM(mjm, mjd)

  # create contact
  contact_kwargs = {"efc_address": None, "worldid": None, "type": None, "geomcollisionid": None}
  for f in dataclasses.fields(types.Contact):
    if f.name in contact_kwargs:
      continue
    if f.name in ["flex", "elem", "vert"] and mjm.nflex == 0:
      contact_kwargs[f.name] = wp.empty(0, dtype=wp.vec2i)
      continue
    val = getattr(mjd.contact, f.name)
    val = np.tile(val, (nworld,) + (1,) * (val.ndim - 1))
    width = ((0, naconmax - val.shape[0]),) + ((0, 0),) * (val.ndim - 1)
    val = np.pad(val, width)
    contact_kwargs[f.name] = _create_array(val, f.type, sizes)

  contact = types.Contact(**contact_kwargs)

  contact.efc_address = np.full((naconmax, sizes["nmaxpyramid"]), -1, dtype=int)
  for i in range(mjd.ncon):
    efc_address = mjd.contact.efc_address[i]
    if efc_address == -1:
      continue
    condim = mjd.contact.dim[i]
    ndim = max(1, 2 * (condim - 1)) if mjm.opt.cone == mujoco.mjtCone.mjCONE_PYRAMIDAL else condim
    for j in range(nworld):
      contact.efc_address[j * mjd.ncon + i, :ndim] = efc_address + np.arange(ndim)

  contact.efc_address = wp.array(contact.efc_address, dtype=int)
  contact.worldid = np.pad(np.repeat(np.arange(nworld), mjd.ncon), (0, naconmax - nworld * mjd.ncon))
  contact.worldid = wp.array(contact.worldid, dtype=int)
  con_type = np.full(mjd.ncon, int(types.ContactType.CONSTRAINT), dtype=int)
  if mjd.ncon > 0:
    exclude = mjd.contact.exclude[: mjd.ncon]
    is_speculative = (
      (exclude == CONTACT_EXCLUDE_INCLUDE)
      & (mjd.contact.dist[: mjd.ncon] >= mjd.contact.includemargin[: mjd.ncon])
      & (mjd.contact.adhesion[: mjd.ncon] == 0.0)
    )
    con_type[is_speculative] |= int(types.ContactType.SPECULATIVE)
  contact.type = wp.array(
    np.pad(np.tile(con_type, nworld), (0, naconmax - nworld * mjd.ncon), constant_values=1),
    dtype=int,
  )
  # Native contacts have no collision-local ID and are not collision-sensor contacts.
  # Use a neutral tie breaker; physical contact fields distinguish imported contacts.
  contact.geomcollisionid = wp.zeros((naconmax,), dtype=int)

  # create efc
  efc = _create_constraint(mjm, nworld, njmax, sizes, mjd)

  # make_constraint builds the block list in-kernel; put_data does not run it, so build it here
  # -- otherwise solving a put_data state would assemble an empty J^T D J.
  if is_sparse(mjm) and mjm.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON:
    jtdaj_adr, jtdaj_nrow = _jtdaj_groups(mjm, mjd)
    nblock = jtdaj_adr.shape[0]
    adr_row = np.zeros(njmax, dtype=int)
    nrow_row = np.zeros(njmax, dtype=int)
    adr_row[:nblock] = jtdaj_adr
    nrow_row[:nblock] = jtdaj_nrow
    efc.jtdaj_adr = wp.array(np.tile(adr_row, (nworld, 1)), dtype=int)
    efc.jtdaj_nrow = wp.array(np.tile(nrow_row, (nworld, 1)), dtype=int)
    efc.jtdaj_nblock = wp.array(np.full(nworld, nblock, dtype=int), dtype=int)

  if is_sparse(mjm):
    J_rownnz = np.zeros(njmax, dtype=np.int32)
    J_rowadr = np.zeros(njmax, dtype=np.int32)
    J_colind = np.zeros(njmax_nnz, dtype=np.int32)
    J = np.zeros(njmax_nnz, dtype=np.float64)
    if mjd.nefc:
      if mujoco.mj_isSparse(mjm):
        J_rownnz[: mjd.nefc] = mjd.efc_J_rownnz[: mjd.nefc]
        J_rowadr[: mjd.nefc] = mjd.efc_J_rowadr[: mjd.nefc]
        nnz = int(mjd.efc_J_rownnz[: mjd.nefc].sum())
        J_colind[:nnz] = mjd.efc_J_colind[:nnz]
        J[:nnz] = mjd.efc_J[:nnz]
      else:
        _dense_J_to_sparse(mjd, supports, J_rownnz, J_rowadr, J_colind, J)

    efc.J_rownnz = wp.array(np.tile(J_rownnz, (nworld, 1)), dtype=int)
    efc.J_rowadr = wp.array(np.tile(J_rowadr, (nworld, 1)), dtype=int)
    efc.J_colind = wp.array(np.tile(J_colind, (nworld, 1)).reshape((nworld, 1, -1)), dtype=int)
    efc.J = wp.array(np.tile(J, (nworld, 1)).reshape((nworld, 1, -1)), dtype=float)
  else:
    efc.J_rownnz = wp.zeros((nworld, 0), dtype=int)
    efc.J_rowadr = wp.zeros((nworld, 0), dtype=int)
    efc.J_colind = wp.zeros((nworld, 0, 0), dtype=int)

    mj_efc_J = np.zeros((mjd.nefc, mjm.nv))
    if mjd.nefc:
      if mujoco.mj_isSparse(mjm):
        mujoco.mju_sparse2dense(mj_efc_J, mjd.efc_J, mjd.efc_J_rownnz, mjd.efc_J_rowadr, mjd.efc_J_colind)
      else:
        mj_efc_J = mjd.efc_J.reshape((-1, mjm.nv))[: mjd.nefc]
    efc_J = np.zeros((nworld, sizes["njmax_pad"], sizes["nv_pad"]), dtype=float)
    efc_J[:, : mjd.nefc, : mjm.nv] = np.tile(mj_efc_J, (nworld, 1, 1))
    efc.J = wp.array(efc_J, dtype=float)

  # create data
  d_kwargs = {
    "contact": contact,
    "efc": efc,
    "nworld": nworld,
    "naconmax": naconmax,
    "naccdmax": naccdmax,
    "njmax": njmax,
    "njmax_pad": sizes["njmax_pad"],
    "njmax_nnz": njmax_nnz,
    # fields set after initialization:
    "solver_niter": None,
    "qLD": None,
    "nacon": None,
    # island arrays
    "nisland": None,
    "tree_island": None,
    "dof_island": None,
    "island_dofadr": None,
    "island_idofadr": None,
    "island_nv": None,
    "island_nefc": None,
    "island_ne": None,
    "island_nf": None,
    "island_iefcadr": None,
    "nidof": None,
    "map_dof2idof": None,
    "map_idof2dof": None,
    "map_efc2iefc": None,
    "map_iefc2efc": None,
    "dof_islandid": None,
    "efc_islandid": None,
    # allocated by _allocate_awake_treepairs
    **{name: None for name in _AWAKE_TREEPAIR_FIELDS},
    # allocated by _allocate_island_solver
    "island_order": False,
    "island_groups": None,
    **_sleep_arrays(mjm, tree_asleep_init, nworld),
    # plastic
    "plastic": (
      wp.array(np.tile(mjd.plastic, (nworld, 1)), shape=(nworld, mjm.nplastic), dtype=float)
      if mjm.nplastic > 0
      else wp.zeros((nworld, 0), dtype=float)
    ),
  }
  capblock = None
  for f in dataclasses.fields(types.Data):
    if f.name in d_kwargs:
      continue
    val = getattr(mjd, f.name, None)
    if f.name == "efm_K_val" and val is not None and val.size != sizes["nefmK"]:
      val = efm_d.efm_K_val if efm_d else None
    elif f.name == "efm_L_val":
      val = (
        mjd.efm_L[-sizes["nefmL"] :]
        if sizes["nefmL"] > 0 and mjd.nefmL > sizes["nefmL"] and float(mjd.efm_L[0]) == 1.0
        else None
      )
    elif f.name == "efm_ts":
      val = np.zeros(mjm.ntendon, dtype=np.float32)
      if mjd.nefmT > 0 and mjd.efm_ts is not None and mjd.efm_tid is not None:
        val[mjd.efm_tid[: mjd.nefmT]] = mjd.efm_ts[: mjd.nefmT]
    elif f.name == "dof_frictionadr":
      # efc address of each DOF's friction row, as make_constraint writes it
      val = np.full(mjm.nv, -1, dtype=np.int32)
      rows = np.flatnonzero(mjd.efc_type[: min(mjd.nefc, njmax)] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
      val[mjd.efc_id[rows]] = rows
    elif f.name == "efm_as":
      val = np.zeros(mjm.nactuator, dtype=np.float32)
      if mjd.nefmA > 0 and mjd.efm_as is not None and mjd.efm_aid is not None:
        val[mjd.efm_aid[: mjd.nefmA]] = mjd.efm_as[: mjd.nefmA]
    elif f.name in ("capblock_efcadr", "capblock_num", "capblock_beta", "capblock_weight"):
      if sizes["ncapblock"] and capblock is None:
        capblock_fields = ("capblock_efcadr", "capblock_num", "capblock_beta", "capblock_weight")
        capblock = dict(zip(capblock_fields, _capblock_data(mjm, mjd, njmax)))
      val = capblock[f.name] if capblock else None
    d_kwargs[f.name] = _create_array(val, f.type, sizes)

  d = types.Data(**d_kwargs)
  d.solver_niter = wp.full((nworld,), mjd.solver_niter[0], dtype=int)

  # qLD = [packed block Cholesky | nC LDL region]. Block factors store their upper Cholesky
  # packed; the LDL region (present iff some block is sparse) holds MuJoCo's full L'DL factor (only
  # its sparse-block entries are read by the solve).
  qLD = np.zeros(qld_total, dtype=np.float32)
  if lay["total"]:
    Mfull = np.zeros((mjm.nv, mjm.nv))
    mujoco.mju_sym2dense(Mfull, mjd.M, mjm.M_rownnz, mjm.M_rowadr, mjm.M_colind)
    for size, starts in list(lay["scalar_tiles"].items()) + list(lay["gather_tiles"].items()):
      for start in starts:
        off = lay["dof_adr"][start]
        if off < 0:
          continue
        blk = Mfull[start : start + size, start : start + size]
        if blk.any():
          qLD[off : off + size * size] = np.linalg.cholesky(blk).T.reshape(-1)
  if lay["has_sparse"]:
    qLD[lay["total"] :] = mjd.qLD
  d.qLD = wp.array(np.full((nworld, qld_total), qLD), dtype=float)

  _allocate_island_arrays(mjm, d, nworld, njmax, mjd)
  _allocate_awake_treepairs(mjm, d, nworld)
  _allocate_island_solver(mjm, d)
  d.nacon = wp.array([mjd.ncon * nworld], dtype=int)

  warp_util.mark_batched(d)
  return d


def _island_dense_rows(efc_J: np.ndarray, d: types.Data, groups, worldid: int):
  """Fill the rows of island groups with dense rows (see island.dense_width).

  A group's dense rows are a block of efc.J, a row of its n DOFs in group order each.
  """
  group_dense, J = groups.group_dense.numpy()[worldid], d.efc.J.numpy()[worldid, 0]
  group_idofadr = groups.group_idofadr.numpy()[worldid]
  idof2dof = d.map_idof2dof.numpy()[worldid]
  for g in range(groups.ngroup.numpy()[worldid]):
    n, base, nrow, rowadr = group_dense[g]
    if n == 0:
      continue
    cols = idof2dof[group_idofadr[g] : group_idofadr[g] + n]
    stride = (n + 3) // 4 * 4
    efc_J[rowadr : rowadr + nrow, cols] = J[base : base + nrow * stride].reshape((nrow, stride))[:, :n]


def get_data_into(
  result: mujoco.MjData,
  mjm: mujoco.MjModel,
  d: types.Data,
  world_id: int = 0,
):
  """Gets data from a device into an existing mujoco.MjData.

  Args:
    result: The data object containing the current state and output arrays (host).
    mjm: The model containing kinematic and dynamic information (host).
    d: The data object containing the current state and output arrays (device).
    world_id: The id of the world to get the data from.
  """
  # nacon and nefc can overflow.  in that case, only pull up to the max contacts and constraints
  nacon = min(d.nacon.numpy()[0], d.naconmax)
  nefc_raw = min(d.nefc.numpy()[world_id], d.njmax)

  contact_worldid = d.contact.worldid.numpy()
  contact_type = d.contact.type.numpy()
  ncon_filter = np.zeros_like(contact_worldid, dtype=bool)
  is_exported = (contact_type[:nacon] & types.ContactType.CONSTRAINT) != 0
  ncon_filter[:nacon] = (contact_worldid[:nacon] == world_id) & is_exported
  ncon = ncon_filter.sum()

  ne = d.ne.numpy()[world_id]
  nf = d.nf.numpy()[world_id]
  nl = d.nl.numpy()[world_id]

  # efc indexing
  # mujoco expects contiguous efc ordering for contacts
  # this ordering is not guaranteed with mujoco warp, we enforce order here
  # non-contact rows by type (island solve orders rows by island, not by type)
  efc_type = d.efc.type.numpy()[world_id, :nefc_raw]
  # (rows of rejected contacts have no type)
  is_capstan = efc_type == int(types.ConstraintType.FRICTION_CAPSTAN)
  efc_idx_efl = np.flatnonzero(((efc_type >= 0) & (efc_type < int(types.ConstraintType.CONTACT_FRICTIONLESS))) | is_capstan)
  # Keep capstan friction rows in the friction section after FRICTION_TENDON, before limits.
  efl_type = efc_type[efc_idx_efl]
  efl_key = np.where(
    efl_type == int(types.ConstraintType.FRICTION_CAPSTAN),
    2 * int(types.ConstraintType.FRICTION_TENDON) + 1,
    2 * efl_type,
  )
  efc_idx_efl = efc_idx_efl[np.argsort(efl_key, kind="stable")]
  if ncon > 0:
    contact_dim = d.contact.dim.numpy()[ncon_filter]
    contact_efc_address = d.contact.efc_address.numpy()[ncon_filter]

    efc_idx_c = []
    contact_efc_address_ordered = []
    efc_offset = ne + nf + nl
    for i in range(ncon):
      if contact_efc_address[i, 0] < 0:
        contact_efc_address_ordered.append(-1)
        continue
      dim = contact_dim[i]
      if mjm.opt.cone == mujoco.mjtCone.mjCONE_PYRAMIDAL:
        ndim = np.maximum(1, 2 * (dim - 1))
      else:
        ndim = dim
      efc_idx_c.append(contact_efc_address[i, :ndim])
      contact_efc_address_ordered.append(efc_offset)
      efc_offset += ndim
    efc_idx = np.concatenate((efc_idx_efl, *efc_idx_c)) if efc_idx_c else efc_idx_efl
    contact_efc_address_ordered = np.array(contact_efc_address_ordered)
  else:
    efc_idx = efc_idx_efl
    contact_efc_address_ordered = np.empty(0)

  efc_idx = efc_idx[:nefc_raw]  # don't emit indices for overflow constraints
  nefc = len(efc_idx)
  ne = min(ne, nefc)
  nf = min(nf, nefc - ne)
  nl = min(nl, nefc - ne - nf)

  if ncon != result.ncon or nefc != result.nefc:
    # TODO(team): if sparse, set nJ based on sparse efc_J
    mujoco._functions._realloc_con_efc(result, ncon=ncon, nefc=nefc, nJ=nefc * mjm.nv)

  # Check island compatibility between MjModel and Data
  nisland = int(d.nisland.numpy()[world_id])
  nidof = int(d.nidof.numpy()[world_id]) if nisland > 0 else 0
  if nisland > 0:
    needs_realloc = (
      result.island_idofadr.shape[0] < nisland or result.ifrc_smooth.shape[0] < nidof or result.map_efc2iefc.shape[0] < nefc
    )
    if needs_realloc:
      mujoco._functions._realloc_island(result, nisland=nisland, nidof=nidof)

  result.solver_niter[0] = d.solver_niter.numpy()[world_id]
  result.ncon = ncon
  result.ne = ne
  result.nf = nf
  result.nl = nl
  result.time = d.time.numpy()[world_id]
  result.energy[:] = d.energy.numpy()[world_id]
  result.qpos[:] = d.qpos.numpy()[world_id]
  result.qvel[:] = d.qvel.numpy()[world_id]
  result.act[:] = d.act.numpy()[world_id]
  result.qacc_warmstart[:] = d.qacc_warmstart.numpy()[world_id]
  result.ctrl[:] = d.ctrl.numpy()[world_id]
  result.qfrc_applied[:] = d.qfrc_applied.numpy()[world_id]
  result.xfrc_applied[:] = d.xfrc_applied.numpy()[world_id]
  result.eq_active[:] = d.eq_active.numpy()[world_id]
  result.mocap_pos[:] = d.mocap_pos.numpy()[world_id]
  result.mocap_quat[:] = d.mocap_quat.numpy()[world_id]
  result.qacc[:] = d.qacc.numpy()[world_id]
  result.act_dot[:] = d.act_dot.numpy()[world_id]
  result.xpos[:] = d.xpos.numpy()[world_id]
  xquat = d.xquat.numpy()[world_id]
  result.xquat[:] = xquat
  result.xmat[:] = _quat_to_mat(xquat).reshape((-1, 9))
  result.xipos[:] = d.xipos.numpy()[world_id]
  xiquat = d.xiquat.numpy()[world_id]
  result.xiquat[:] = xiquat
  result.ximat[:] = _quat_to_mat(xiquat).reshape((-1, 9))
  result.xanchor[:] = d.xanchor.numpy()[world_id]
  result.xaxis[:] = d.xaxis.numpy()[world_id]
  result.geom_xpos[:] = d.geom_xpos.numpy()[world_id]
  geom_xquat = d.geom_xquat.numpy()[world_id]
  result.geom_xquat[:] = geom_xquat
  result.geom_xmat[:] = _quat_to_mat(geom_xquat).reshape((-1, 9))
  result.site_xpos[:] = d.site_xpos.numpy()[world_id]
  site_xquat = d.site_xquat.numpy()[world_id]
  result.site_xquat[:] = site_xquat
  result.site_xmat[:] = _quat_to_mat(site_xquat).reshape((-1, 9))
  result.cam_xpos[:] = d.cam_xpos.numpy()[world_id]
  result.cam_xmat[:] = d.cam_xmat.numpy()[world_id].reshape((-1, 9))
  result.light_xpos[:] = d.light_xpos.numpy()[world_id]
  result.light_xdir[:] = d.light_xdir.numpy()[world_id]
  result.subtree_com[:] = d.subtree_com.numpy()[world_id]
  result.cdof[:] = d.cdof.numpy()[world_id]
  result.cinert[:] = d.cinert.numpy()[world_id]
  result.flexvert_xpos[:] = d.flexvert_xpos.numpy()[world_id]
  result.flexvert_lambda[:] = d.flexvert_lambda.numpy()[world_id]
  result.flexvert_conage[:] = d.flexvert_conage.numpy()[world_id]
  if mjm.nflexedge > 0:
    result.flexedge_J[:] = d.flexedge_J.numpy()[world_id].reshape(-1)
  result.flexedge_length[:] = d.flexedge_length.numpy()[world_id]
  result.flexedge_velocity[:] = d.flexedge_velocity.numpy()[world_id]
  if mjm.nflex > 0:
    result.flex_hessian_valid[:] = d.flex_hessian_valid.numpy()[world_id]
    result.flexvert_hessian[:] = d.flexvert_hessian.numpy()[world_id]
    result.flexedge_hessian[:] = d.flexedge_hessian.numpy()[world_id].reshape((-1, 9))
  result.actuator_length[:] = d.actuator_length.numpy()[world_id]
  result.moment_rownnz[:] = d.moment_rownnz.numpy()[world_id]
  result.moment_rowadr[:] = d.moment_rowadr.numpy()[world_id]
  if mjm.nJmom:
    result.moment_colind[:] = d.moment_colind.numpy()[world_id]
    result.actuator_moment[:] = d.actuator_moment.numpy()[world_id]
  result.crb[:] = d.crb.numpy()[world_id]
  result.qLDiagInv[:] = d.qLDiagInv.numpy()[world_id]
  result.ten_velocity[:] = d.ten_velocity.numpy()[world_id]
  result.actuator_velocity[:] = d.actuator_velocity.numpy()[world_id]
  result.cvel[:] = d.cvel.numpy()[world_id]
  result.cdof_dot[:] = d.cdof_dot.numpy()[world_id]
  result.qfrc_bias[:] = d.qfrc_bias.numpy()[world_id]
  result.qfrc_spring[:] = d.qfrc_spring.numpy()[world_id]
  result.qfrc_damper[:] = d.qfrc_damper.numpy()[world_id]
  result.qfrc_gravcomp[:] = d.qfrc_gravcomp.numpy()[world_id]
  result.qfrc_fluid[:] = d.qfrc_fluid.numpy()[world_id]
  result.qfrc_adhesion[:] = d.qfrc_adhesion.numpy()[world_id]
  result.qfrc_passive[:] = d.qfrc_passive.numpy()[world_id]
  result.subtree_linvel[:] = d.subtree_linvel.numpy()[world_id]
  result.subtree_angmom[:] = d.subtree_angmom.numpy()[world_id]
  result.actuator_force[:] = d.actuator_force.numpy()[world_id]
  result.qfrc_actuator[:] = d.qfrc_actuator.numpy()[world_id]
  result.qfrc_smooth[:] = d.qfrc_smooth.numpy()[world_id]
  result.qacc_smooth[:] = d.qacc_smooth.numpy()[world_id]
  result.qfrc_constraint[:] = d.qfrc_constraint.numpy()[world_id]
  result.qfrc_inverse[:] = d.qfrc_inverse.numpy()[world_id]

  if mjm.nhistory > 0:
    result.history[:] = d.history.numpy()[world_id]

  if mjm.nplastic > 0:
    result.plastic[:] = d.plastic.numpy()[world_id]

  if mjm.nuserdata > 0:
    result.userdata[:] = d.userdata.numpy()[world_id]

  # contact
  result.contact.dist[:ncon] = d.contact.dist.numpy()[ncon_filter]
  result.contact.pos[:ncon] = d.contact.pos.numpy()[ncon_filter]
  result.contact.frame[:ncon] = d.contact.frame.numpy()[ncon_filter].reshape((-1, 9))
  result.contact.includemargin[:ncon] = d.contact.includemargin.numpy()[ncon_filter]
  result.contact.friction[:ncon] = d.contact.friction.numpy()[ncon_filter]
  result.contact.solref[:ncon] = d.contact.solref.numpy()[ncon_filter]
  result.contact.solreffriction[:ncon] = d.contact.solreffriction.numpy()[ncon_filter]
  result.contact.solimp[:ncon] = d.contact.solimp.numpy()[ncon_filter]
  result.contact.adhesion[:ncon] = d.contact.adhesion.numpy()[ncon_filter]
  result.contact.surfacevel[:ncon] = d.contact.surfacevel.numpy()[ncon_filter]
  result.contact.dim[:ncon] = d.contact.dim.numpy()[ncon_filter]
  result.contact.geom[:ncon] = d.contact.geom.numpy()[ncon_filter]
  is_speculative = (contact_type[ncon_filter] & types.ContactType.SPECULATIVE) != 0
  is_gap = (
    ~is_speculative
    & (result.contact.dist[:ncon] >= result.contact.includemargin[:ncon])
    & (result.contact.adhesion[:ncon] == 0.0)
  )
  result.contact.exclude[:ncon] = np.where(is_gap, CONTACT_EXCLUDE_GAP, CONTACT_EXCLUDE_INCLUDE)
  if mjm.nflex > 0:
    result.contact.flex[:ncon] = d.contact.flex.numpy()[ncon_filter]
    result.contact.elem[:ncon] = d.contact.elem.numpy()[ncon_filter]
    result.contact.vert[:ncon] = d.contact.vert.numpy()[ncon_filter]
  result.contact.efc_address[:ncon] = contact_efc_address_ordered[:ncon]

  result.M[:] = d.M.numpy()[world_id]
  _lay = m_block_layout(mjm)
  if _lay["scalar_tiles"] or _lay["gather_tiles"]:
    # Block factors do not use MuJoCo's LDL representation.
    if not np.all(result.M == 0):
      mujoco.mj_factorM(mjm, result)
  else:
    # Pure sparse: qLD is exactly MuJoCo's nC LDL factor.
    result.qLD[:] = d.qLD.numpy()[world_id]

  if nefc > 0:
    if is_sparse(mjm):
      efc_J = np.zeros((nefc_raw, mjm.nv))
      mujoco.mju_sparse2dense(
        efc_J,
        d.efc.J.numpy()[world_id, 0],
        d.efc.J_rownnz.numpy()[world_id, :nefc_raw],
        d.efc.J_rowadr.numpy()[world_id, :nefc_raw],
        d.efc.J_colind.numpy()[world_id, 0],
      )
      # groups with dense rows (see island.dense_width) keep them only there, in group-local columns
      groups = d.island_groups
      if d.island_order:
        _island_dense_rows(efc_J, d, groups, world_id)
    else:
      efc_J = d.efc.J.numpy()[world_id, :nefc_raw, : mjm.nv]

    # write to mujoco result (format depends on mj_isSparse)
    if mujoco.mj_isSparse(mjm):
      mujoco.mju_dense2sparse(
        result.efc_J,
        efc_J[efc_idx],
        result.efc_J_rownnz,
        result.efc_J_rowadr,
        result.efc_J_colind,
      )
    else:
      result.efc_J[: nefc * mjm.nv] = efc_J[efc_idx].flatten()

  # efc
  result.efc_type[:] = d.efc.type.numpy()[world_id, efc_idx]
  result.efc_id[:] = d.efc.id.numpy()[world_id, efc_idx]
  result.efc_pos[:] = d.efc.pos.numpy()[world_id, efc_idx]
  result.efc_margin[:] = d.efc.margin.numpy()[world_id, efc_idx]
  result.efc_D[:] = d.efc.D.numpy()[world_id, efc_idx]
  result.efc_vel[:] = d.efc.vel.numpy()[world_id, efc_idx]
  result.efc_aref[:] = d.efc.aref.numpy()[world_id, efc_idx]
  result.efc_frictionloss[:] = d.efc.frictionloss.numpy()[world_id, efc_idx]
  result.efc_state[:] = d.efc.state.numpy()[world_id, efc_idx]
  result.efc_force[:] = d.efc.force.numpy()[world_id, efc_idx]

  # rne_postconstraint
  result.cacc[:] = d.cacc.numpy()[world_id]
  result.cfrc_int[:] = d.cfrc_int.numpy()[world_id]
  result.cfrc_ext[:] = d.cfrc_ext.numpy()[world_id]

  # tendon
  result.ten_length[:] = d.ten_length.numpy()[world_id]
  if mjm.ntendon > 0:
    result.ten_J[:] = d.ten_J.numpy()[world_id]
  if _capstan_sizes(mjm)["ncap"]:
    result.ten_Jslip[:] = d.ten_Jslip.numpy()[world_id]
    result.cap_beta[:] = d.cap_beta.numpy()[world_id]
    result.cap_weight[:] = d.cap_weight.numpy()[world_id]
    result.ten_tref[:] = d.ten_tref.numpy()[world_id]
  result.ten_wrapadr[:] = d.ten_wrapadr.numpy()[world_id]
  result.ten_wrapnum[:] = d.ten_wrapnum.numpy()[world_id]
  result.wrap_obj[:] = d.wrap_obj.numpy()[world_id]
  result.wrap_xpos[:] = d.wrap_xpos.numpy()[world_id]

  # sensors
  result.sensordata[:] = d.sensordata.numpy()[world_id]

  # sleep
  result.tree_asleep[:] = d.tree_asleep.numpy()[world_id]
  result.tree_awake[:] = d.tree_awake.numpy()[world_id]
  result.body_awake[:] = d.body_awake.numpy()[world_id]

  # discrete integrator
  if mjm.opt.integrator == types.IntegratorType.DISCRETE:
    result.efm_active = 1
    if result.efm_c is not None and result.efm_c.size == mjm.nv:
      result.efm_c[:] = d.efm_c.numpy()[world_id]
    if result.efm_diag is not None and result.efm_diag.size == mjm.nv:
      result.efm_diag[:] = d.efm_diag.numpy()[world_id]

  # islands
  result.nisland = nisland
  result.nidof = d.nidof.numpy()[world_id]
  if d.tree_island.shape[1] > 0 and nisland:
    result.tree_island[:] = d.tree_island.numpy()[world_id]
    result.dof_island[:] = d.dof_island.numpy()[world_id]
    result.island_idofadr[:nisland] = d.island_idofadr.numpy()[world_id, :nisland]
    result.island_dofadr[:nisland] = d.island_dofadr.numpy()[world_id, :nisland]
    result.island_nv[:nisland] = d.island_nv.numpy()[world_id, :nisland]
    result.island_nefc[:nisland] = d.island_nefc.numpy()[world_id, :nisland]
    result.island_ne[:nisland] = d.island_ne.numpy()[world_id, :nisland]
    result.island_nf[:nisland] = d.island_nf.numpy()[world_id, :nisland]
    result.island_iefcadr[:nisland] = d.island_iefcadr.numpy()[world_id, :nisland]
    nv = mjm.nv
    result.map_dof2idof[:nv] = d.map_dof2idof.numpy()[world_id, :nv]
    result.map_idof2dof[:nv] = d.map_idof2dof.numpy()[world_id, :nv]
    result.efc_island[:] = d.efc.island.numpy()[world_id, efc_idx]
    result.map_efc2iefc[:nefc] = d.map_efc2iefc.numpy()[world_id, efc_idx]
    # remap island-to-efc indices to match compacted/reordered efc_idx
    old_to_new = np.full(nefc_raw, -1, dtype=np.int32)
    old_to_new[efc_idx] = np.arange(nefc, dtype=np.int32)
    niefc = min(int(result.island_nefc[:nisland].sum()), nefc)
    result.map_iefc2efc[:nefc] = 0
    result.map_iefc2efc[:niefc] = old_to_new[d.map_iefc2efc.numpy()[world_id, :niefc]]


def reset_data(m: types.Model, d: types.Data, reset: Optional[wp.array] = None):
  """Clear data, set defaults; optionally by world.

  Args:
    m: The model containing kinematic and dynamic information (device).
    d: The data object containing the current state and output arrays (device).
    reset: Per-world bitmask (bool or integer array). Reset if nonzero/True.

  Raises:
    ValueError: If reset is specified but its shape is not (d.nworld,) or its
      dtype is not bool or integer.
  """
  sleep_enabled = bool(m.opt.enableflags & types.EnableBit.SLEEP)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_xfrc_applied(reset_in: wp.array[bool], xfrc_applied_out: wp.array2d[wp.spatial_vector]):
    worldid, bodyid, elemid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    xfrc_applied_out[worldid, bodyid][elemid] = 0.0

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_ngroup(reset_in: wp.array[bool], ngroup_out: wp.array[int]):
    worldid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    ngroup_out[worldid] = 0

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_M(reset_in: wp.array[bool], M_out: wp.array2d[float]):
    worldid, elemid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    M_out[worldid, elemid] = 0.0

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_nworld(
    # Model:
    nq: int,
    nv: int,
    nu: int,
    na: int,
    nbody: int,
    ntree: int,
    nflex: int,
    nflexvert: int,
    neq: int,
    nuserdata: int,
    nsensordata: int,
    qpos0: wp.array2d[float],
    eq_active0: wp.array[bool],
    # Data in:
    nworld_in: int,
    # In:
    reset_in: wp.array[bool],
    # Data out:
    solver_niter_out: wp.array[int],
    ne_out: wp.array[int],
    nf_out: wp.array[int],
    nl_out: wp.array[int],
    nefc_out: wp.array[int],
    ntree_awake_out: wp.array[int],
    nbody_awake_out: wp.array[int],
    nv_awake_out: wp.array[int],
    time_out: wp.array[float],
    energy_out: wp.array[wp.vec2],
    qpos_out: wp.array2d[float],
    qvel_out: wp.array2d[float],
    act_out: wp.array2d[float],
    qacc_warmstart_out: wp.array2d[float],
    ctrl_out: wp.array2d[float],
    qfrc_applied_out: wp.array2d[float],
    eq_active_out: wp.array2d[bool],
    qacc_out: wp.array2d[float],
    act_dot_out: wp.array2d[float],
    userdata_out: wp.array2d[float],
    sensordata_out: wp.array2d[float],
    flex_hessian_valid_out: wp.array2d[bool],
    flexvert_lambda_out: wp.array2d[float],
    flexvert_conage_out: wp.array2d[int],
    nacon_out: wp.array[int],
    overflow_out: wp.array[int],
  ):
    worldid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    solver_niter_out[worldid] = 0
    if wp.static(reset is None):
      if worldid == 0:
        nacon_out[0] = 0
    ne_out[worldid] = 0
    nf_out[worldid] = 0
    nl_out[worldid] = 0
    nefc_out[worldid] = 0
    time_out[worldid] = 0.0
    energy_out[worldid] = wp.vec2(0.0, 0.0)
    ntree_awake_out[worldid] = ntree
    nbody_awake_out[worldid] = nbody
    nv_awake_out[worldid] = nv
    qpos0_id = worldid % qpos0.shape[0]
    for i in range(nq):
      qpos_out[worldid, i] = qpos0[qpos0_id, i]
      if i < nv:
        qvel_out[worldid, i] = 0.0
        qacc_warmstart_out[worldid, i] = 0.0
        qfrc_applied_out[worldid, i] = 0.0
        qacc_out[worldid, i] = 0.0
    for i in range(nu):
      ctrl_out[worldid, i] = 0.0
    for i in range(na):
      act_out[worldid, i] = 0.0
      act_dot_out[worldid, i] = 0.0
    for i in range(neq):
      eq_active_out[worldid, i] = eq_active0[i]
    for i in range(nflex):
      flex_hessian_valid_out[worldid, i] = False
    for i in range(nflexvert):
      flexvert_lambda_out[worldid, i] = 0.0
      flexvert_conage_out[worldid, i] = 0
    for i in range(nsensordata):
      sensordata_out[worldid, i] = 0.0
    for i in range(nuserdata):
      userdata_out[worldid, i] = 0.0
    overflow_out[worldid] = 0

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_mocap(
    # Model:
    body_mocapid: wp.array[int],
    body_pos: wp.array2d[wp.vec3],
    body_quat: wp.array2d[wp.quat],
    # In:
    reset_in: wp.array[bool],
    # Data out:
    mocap_pos_out: wp.array2d[wp.vec3],
    mocap_quat_out: wp.array2d[wp.quat],
  ):
    worldid, bodyid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    mocapid = body_mocapid[bodyid]

    if mocapid >= 0:
      mocap_pos_out[worldid, mocapid] = body_pos[worldid % body_pos.shape[0], bodyid]
      mocap_quat_out[worldid, mocapid] = body_quat[worldid % body_quat.shape[0], bodyid]

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_contact(
    # Data in:
    nacon_in: wp.array[int],
    # In:
    reset_in: wp.array[bool],
    nefcaddress: int,
    # Data out:
    contact_dist_out: wp.array[float],
    contact_pos_out: wp.array[wp.vec3],
    contact_frame_out: wp.array[wp.mat33],
    contact_includemargin_out: wp.array[float],
    contact_friction_out: wp.array[types.vec5],
    contact_solref_out: wp.array[wp.vec2],
    contact_solreffriction_out: wp.array[wp.vec2],
    contact_solimp_out: wp.array[types.vec5],
    contact_dim_out: wp.array[int],
    contact_geom_out: wp.array[wp.vec2i],
    contact_flex_out: wp.array[wp.vec2i],
    contact_elem_out: wp.array[wp.vec2i],
    contact_vert_out: wp.array[wp.vec2i],
    contact_efc_address_out: wp.array2d[int],
    contact_worldid_out: wp.array[int],
    contact_type_out: wp.array[int],
    contact_geomcollisionid_out: wp.array[int],
    contact_adhesion_out: wp.array[float],
    contact_surfacevel_out: wp.array[wp.vec3],
  ):
    conid = wp.tid()

    if conid >= nacon_in[0]:
      return

    if wp.static(reset is not None):
      worldid = contact_worldid_out[conid]
      if worldid < 0:
        return
      if not reset_in[worldid]:
        return

    contact_dist_out[conid] = 0.0
    contact_pos_out[conid] = wp.vec3(0.0)
    contact_frame_out[conid] = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    contact_includemargin_out[conid] = 0.0
    contact_friction_out[conid] = types.vec5(0.0, 0.0, 0.0, 0.0, 0.0)
    contact_solref_out[conid] = wp.vec2(0.0, 0.0)
    contact_solreffriction_out[conid] = wp.vec2(0.0, 0.0)
    contact_solimp_out[conid] = types.vec5(0.0, 0.0, 0.0, 0.0, 0.0)
    contact_dim_out[conid] = 0
    contact_geom_out[conid] = wp.vec2i(0, 0)
    if contact_flex_out.shape[0] > 0:
      contact_flex_out[conid] = wp.vec2i(-1, -1)
    if contact_elem_out.shape[0] > 0:
      contact_elem_out[conid] = wp.vec2i(-1, -1)
    if contact_vert_out.shape[0] > 0:
      contact_vert_out[conid] = wp.vec2i(-1, -1)
    for i in range(nefcaddress):
      contact_efc_address_out[conid, i] = -1
    if wp.static(reset is not None):
      # Mark reset slots inactive inside [0, nacon) since nacon is preserved.
      contact_worldid_out[conid] = -1
    else:
      contact_worldid_out[conid] = 0
    contact_type_out[conid] = 0
    contact_geomcollisionid_out[conid] = 0
    contact_adhesion_out[conid] = 0.0
    contact_surfacevel_out[conid] = wp.vec3(0.0)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_sleep(
    # Model:
    nv: int,
    nbody: int,
    ntree: int,
    body_mocapid: wp.array[int],
    body_treeid: wp.array[int],
    # In:
    mj_minawake: int,
    reset_in: wp.array[bool],
    # Data out:
    tree_asleep_out: wp.array2d[int],
    tree_awake_out: wp.array2d[int],
    body_awake_out: wp.array2d[int],
    body_awake_ind_out: wp.array2d[int],
    dof_awake_ind_out: wp.array2d[int],
  ):
    worldid, elemid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    if elemid < ntree:
      tree_asleep_out[worldid, elemid] = -(1 + mj_minawake)
      tree_awake_out[worldid, elemid] = 1

    if elemid < nbody:
      if body_treeid[elemid] < 0:
        if body_mocapid[elemid] >= 0:
          body_awake_out[worldid, elemid] = int(types.SleepState.AWAKE)
        else:
          body_awake_out[worldid, elemid] = int(types.SleepState.STATIC)
      else:
        body_awake_out[worldid, elemid] = int(types.SleepState.AWAKE)
      body_awake_ind_out[worldid, elemid] = elemid

    if elemid < nv:
      dof_awake_ind_out[worldid, elemid] = elemid

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_plastic(
    # Model:
    njnt: int,
    ntendon: int,
    nplastic: int,
    qpos_spring: wp.array2d[float],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_plasticadr: wp.array[int],
    tendon_plasticadr: wp.array[int],
    tendon_lengthspring: wp.array2d[wp.vec2],
    # In:
    reset_in: wp.array[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    for i in range(nplastic):
      plastic_out[worldid, i] = 0.0

    qpos_spring_id = worldid % qpos_spring.shape[0]
    for j in range(njnt):
      padr = jnt_plasticadr[j]
      if padr >= 0:
        qadr = jnt_qposadr[j]
        jtype = jnt_type[j]
        nq_j = 4 if jtype == types.JointType.BALL else 1
        for k in range(nq_j):
          plastic_out[worldid, padr + k] = qpos_spring[qpos_spring_id, qadr + k]

    tendon_lengthspring_id = worldid % tendon_lengthspring.shape[0]
    for t in range(ntendon):
      padr = tendon_plasticadr[t]
      if padr >= 0:
        lengthspring = tendon_lengthspring[tendon_lengthspring_id, t]
        plastic_out[worldid, padr + 0] = lengthspring[0]
        plastic_out[worldid, padr + 1] = lengthspring[1]

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def reset_inverse_inputs(
    # Model:
    nactuator: int,
    ntendon: int,
    ncapblock: int,
    # In:
    reset_in: wp.array[bool],
    # Data out:
    actuator_force_out: wp.array2d[float],
    ten_tref_out: wp.array2d[float],
    capblock_efcadr_out: wp.array2d[int],
    capblock_num_out: wp.array2d[int],
  ):
    worldid = wp.tid()

    if wp.static(reset is not None):
      if not reset_in[worldid]:
        return

    for i in range(nactuator):
      actuator_force_out[worldid, i] = 0.0
    if ncapblock == 0:
      return

    for i in range(ntendon):
      ten_tref_out[worldid, i] = 0.0
    for i in range(ncapblock):
      capblock_efcadr_out[worldid, i] = -1
      capblock_num_out[worldid, i] = 0

  if reset is None:
    reset_input = wp.ones(d.nworld, dtype=bool)
  elif isinstance(reset, wp.array):
    if reset.shape != (d.nworld,):
      raise ValueError(f"reset array must have shape ({d.nworld},), got {reset.shape}.")
    if reset.dtype == wp.bool:
      reset_input = reset
    elif wp.types.type_is_int(reset.dtype):
      reset_input = wp.empty(d.nworld, dtype=bool)
      wp.utils.array_cast(reset, reset_input)
    else:
      raise ValueError(f"reset array must be of bool or integer type, got {reset.dtype}.")
  else:
    raise ValueError(f"reset must be None or a wp.array, got {type(reset)}.")

  wp.launch(reset_xfrc_applied, dim=(d.nworld, m.nbody, 6), inputs=[reset_input], outputs=[d.xfrc_applied])
  wp.launch(
    reset_M,
    dim=(d.nworld, d.M.shape[1]),
    inputs=[reset_input],
    outputs=[d.M],
  )

  # set mocap_pos/quat = body_pos/quat for mocap bodies
  wp.launch(
    reset_mocap,
    dim=(d.nworld, m.nbody),
    inputs=[m.body_mocapid, m.body_pos, m.body_quat, reset_input],
    outputs=[d.mocap_pos, d.mocap_quat],
  )

  # clear contacts
  wp.launch(
    reset_contact,
    dim=d.naconmax,
    inputs=[d.nacon, reset_input, d.contact.efc_address.shape[1]],
    outputs=[
      d.contact.dist,
      d.contact.pos,
      d.contact.frame,
      d.contact.includemargin,
      d.contact.friction,
      d.contact.solref,
      d.contact.solreffriction,
      d.contact.solimp,
      d.contact.dim,
      d.contact.geom,
      d.contact.flex,
      d.contact.elem,
      d.contact.vert,
      d.contact.efc_address,
      d.contact.worldid,
      d.contact.type,
      d.contact.geomcollisionid,
      d.contact.adhesion,
      d.contact.surfacevel,
    ],
  )

  wp.launch(
    reset_sleep,
    dim=(d.nworld, max(m.ntree, m.nbody, m.nv)),
    inputs=[m.nv, m.nbody, m.ntree, m.body_mocapid, m.body_treeid, types.MJ_MINAWAKE, reset_input],
    outputs=[
      d.tree_asleep,
      d.tree_awake,
      d.body_awake,
      d.body_awake_ind,
      d.dof_awake_ind,
    ],
  )

  wp.launch(
    reset_nworld,
    dim=d.nworld,
    inputs=[
      m.nq,
      m.nv,
      m.nu,
      m.na,
      m.nbody,
      m.ntree,
      m.nflex,
      m.nflexvert,
      m.neq,
      m.nuserdata,
      m.nsensordata,
      m.qpos0,
      m.eq_active0,
      d.nworld,
      reset_input,
    ],
    outputs=[
      d.solver_niter,
      d.ne,
      d.nf,
      d.nl,
      d.nefc,
      d.ntree_awake,
      d.nbody_awake,
      d.nv_awake,
      d.time,
      d.energy,
      d.qpos,
      d.qvel,
      d.act,
      d.qacc_warmstart,
      d.ctrl,
      d.qfrc_applied,
      d.eq_active,
      d.qacc,
      d.act_dot,
      d.userdata,
      d.sensordata,
      d.flex_hessian_valid,
      d.flexvert_lambda,
      d.flexvert_conage,
      d.nacon,
      d.overflow,
    ],
  )

  if m.nhistory > 0:
    history.reset_history(m, d, reset=reset_input)

  if m.nplastic > 0:
    wp.launch(
      reset_plastic,
      dim=d.nworld,
      inputs=[
        m.njnt,
        m.ntendon,
        m.nplastic,
        m.qpos_spring,
        m.jnt_type,
        m.jnt_qposadr,
        m.jnt_plasticadr,
        m.tendon_plasticadr,
        m.tendon_lengthspring,
        reset_input,
      ],
      outputs=[d.plastic],
    )

  # the rows are gone: a solve before the next make_constraint has no island rows or groups
  if reset is None:
    d.island_order = False
  if d.island_groups.ngroup.shape[0] == d.nworld:
    wp.launch(reset_ngroup, dim=d.nworld, inputs=[reset_input], outputs=[d.island_groups.ngroup])

  if m.ncap > 0 or m.flg_efficiency:
    wp.launch(
      reset_inverse_inputs,
      dim=d.nworld,
      inputs=[m.nactuator, m.ntendon, m.ncapblock, reset_input],
      outputs=[d.actuator_force, d.ten_tref, d.capblock_efcadr, d.capblock_num],
    )

  if sleep_enabled:
    sleep.update_sleep(m, d)


def reset_data_keyframe(m: types.Model, d: types.Data, key: int | wp.array):
  """Reset data, set fields from specified keyframe.

  Args:
    m: The model containing kinematic and dynamic information (device).
    d: The data object containing the current state and output arrays (device).
    key: The keyframe index to initialize the data with. If a plain integer is
      given, all worlds are reset to that keyframe (in this case, if keyframe
      index is < 0 or >= m.nkey, a ValueError is raised). If an array of
      integers is given, each value of the array indicates the target
      keyframe of the corresponding world (in this case, worlds whose
      keyframe index is < 0 or >= m.nkey are not reset).

  Raises:
    ValueError: If key is an int and key<0 or key>=m.nkey.
    ValueError: If key is a wp.array but its shape is not (d.nworld,) or its
      dtype is not int.
  """
  # Resolve target keyframe index
  if isinstance(key, wp.array):
    if key.shape != (d.nworld,):
      raise ValueError(f"key array must have shape ({d.nworld},), got {key.shape}.")
    if not wp.types.type_is_int(key.dtype):
      raise ValueError(f"key array must be of integer type, got {key.dtype}.")
    key_input = key

    # Worlds whose keyframe index is out of bounds are left untouched.
    @wp.kernel(module="unique", enable_backward=False)
    def valid_key_mask(
      # Model:
      nkey: int,
      # In:
      key_in: wp.array[int],
      # Out:
      mask_out: wp.array[bool],
    ):
      worldid = wp.tid()
      key = key_in[worldid]
      mask_out[worldid] = key >= 0 and key < nkey

    reset_mask = wp.empty(d.nworld, dtype=bool)
    wp.launch(
      valid_key_mask,
      dim=d.nworld,
      inputs=[m.nkey, key_input],
      outputs=[reset_mask],
    )
  elif isinstance(key, (int, np.integer)):
    key = int(key)
    if key < 0 or key >= m.nkey:
      raise ValueError(f"key ({key}) must be in [0, {m.nkey}).")
    key_input = wp.full(d.nworld, key, dtype=int)
    reset_mask = None
  else:
    raise ValueError(f"key must be an int or a wp.array, got {type(key)}.")

  # Pass reset=None for scalar keys so full-reset state (nacon, island_order) is cleared.
  reset_data(m, d, reset=reset_mask)

  # Set time, qpos, qvel, act, ctrl, mocap_pos, mocap_quat, plastic from the keyframe.
  @wp.kernel(module="unique", enable_backward=False)
  def reset_keyframe_data(
    # Model:
    nq: int,
    nv: int,
    nu: int,
    na: int,
    nmocap: int,
    nplastic: int,
    key_time: wp.array[float],
    key_qpos: wp.array2d[float],
    key_qvel: wp.array2d[float],
    key_act: wp.array2d[float],
    key_mpos: wp.array2d[wp.vec3],
    key_mquat: wp.array2d[wp.quat],
    key_ctrl: wp.array2d[float],
    key_plastic: wp.array2d[float],
    # In:
    key_in: wp.array[int],
    reset_in: wp.array[bool],
    # Data out:
    time_out: wp.array[float],
    qpos_out: wp.array2d[float],
    qvel_out: wp.array2d[float],
    act_out: wp.array2d[float],
    plastic_out: wp.array2d[float],
    ctrl_out: wp.array2d[float],
    mocap_pos_out: wp.array2d[wp.vec3],
    mocap_quat_out: wp.array2d[wp.quat],
  ):
    worldid = wp.tid()

    if wp.static(reset_mask is not None):
      if not reset_in[worldid]:
        return

    key = key_in[worldid]
    time_out[worldid] = key_time[key]
    for i in range(nq):
      qpos_out[worldid, i] = key_qpos[key, i]
    for i in range(nv):
      qvel_out[worldid, i] = key_qvel[key, i]
    for i in range(na):
      act_out[worldid, i] = key_act[key, i]
    for i in range(nmocap):
      mocap_pos_out[worldid, i] = key_mpos[key, i]
      mocap_quat_out[worldid, i] = key_mquat[key, i]
    for i in range(nu):
      ctrl_out[worldid, i] = key_ctrl[key, i]
    for i in range(nplastic):
      plastic_out[worldid, i] = key_plastic[key, i]

  wp.launch(
    reset_keyframe_data,
    dim=d.nworld,
    inputs=[
      m.nq,
      m.nv,
      m.nu,
      m.na,
      m.nmocap,
      m.nplastic,
      m.key_time,
      m.key_qpos,
      m.key_qvel,
      m.key_act,
      m.key_mpos,
      m.key_mquat,
      m.key_ctrl,
      m.key_plastic,
      key_input,
      reset_mask if reset_mask is not None else wp.empty(0, dtype=bool),
    ],
    outputs=[
      d.time,
      d.qpos,
      d.qvel,
      d.act,
      d.plastic,
      d.ctrl,
      d.mocap_pos,
      d.mocap_quat,
    ],
  )


def override_model(model: types.Model | mujoco.MjModel, overrides: dict[str, Any] | Sequence[str]):
  """Overrides model parameters.

  Overrides are of the format:
    opt.iterations = 1
    opt.cone = pyramidal
    opt.disableflags = contact | spring
  """
  enum_fields = {
    "opt.broadphase": types.BroadphaseType,
    "opt.broadphase_filter": types.BroadphaseFilter,
    "opt.cone": types.ConeType,
    "opt.fricmix": types.FricMix,
    "opt.solmix": types.SolMix,
    "opt.disableflags": types.DisableBit,
    "opt.enableflags": types.EnableBit,
    "opt.integrator": types.IntegratorType,
    "opt.solver": types.SolverType,
    "opt.warn_overflow": types.OverflowType,
    "opt.deterministic": types.DeterminismType,
  }
  # MuJoCo pybind11 enums don't support iteration, so we provide explicit mappings
  mj_enum_fields = {
    "opt.jacobian": {
      "DENSE": mujoco.mjtJacobian.mjJAC_DENSE,
      "SPARSE": mujoco.mjtJacobian.mjJAC_SPARSE,
      "AUTO": mujoco.mjtJacobian.mjJAC_AUTO,
    },
  }
  mjw_only_fields = {
    "opt.broadphase",
    "opt.broadphase_filter",
    "opt.graph_conditional",
    "opt.contact_sensor_maxmatch",
    "opt.warn_overflow",
    "opt.deterministic",
    "opt.run_collision_detection",
    "opt.run_rne_postconstraint",
    "opt.run_qacc_smooth",
  }
  mj_only_fields = {"opt.jacobian", "vis.quality.offsamples"}

  if not isinstance(overrides, dict):
    overrides_dict = {}
    for override in overrides:
      if "=" not in override:
        raise ValueError(f"Invalid override format: {override}")
      k, v = override.split("=", 1)
      overrides_dict[k.strip()] = v.strip()
    overrides = overrides_dict

  for key, val in overrides.items():
    if key == "opt.ls_parallel":
      raise ValueError("ls_parallel was removed in MuJoCo Warp 3.9.1.")
    if key == "opt.ls_parallel_min_step":
      raise ValueError("ls_parallel_min_step was removed in MuJoCo Warp 3.9.1.")

    # skip overrides on MjModel for properties that are only on mjw.Model
    if key in mjw_only_fields and isinstance(model, mujoco.MjModel):
      continue
    if key in mj_only_fields and isinstance(model, types.Model):
      continue

    obj, attrs = model, key.split(".")
    for i, attr in enumerate(attrs):
      if not hasattr(obj, attr):
        raise ValueError(f"Unrecognized model field: {key}")
      if i < len(attrs) - 1:
        obj = getattr(obj, attr)
        continue

      typ = type(getattr(obj, attr))

      if key == "opt.deterministic":
        if isinstance(val, str) and val.upper() in ("TRUE", "FALSE"):
          val = val.upper() == "TRUE"
        if isinstance(val, (bool, np.bool_)):
          val = int(types.DeterminismType.ALL if val else types.DeterminismType.NONE)
        elif isinstance(val, str) and val.isdigit():
          val = int(val)

      if key in mj_enum_fields and isinstance(val, str):
        enum_member = val.strip().upper()
        if enum_member not in mj_enum_fields[key]:
          raise ValueError(f"Unrecognized enum value for {key}: {enum_member}")
        val = mj_enum_fields[key][enum_member]
      elif key in enum_fields and isinstance(val, str):
        # special case: enum value
        enum_members = val.split("|")
        enum_cls = enum_fields[key]
        val = int(getattr(obj, attr)) if any(m.strip().startswith("~") for m in enum_members) else 0
        for enum_member in enum_members:
          enum_member = enum_member.strip().upper()
          is_negated = enum_member.startswith("~")
          name = enum_member[1:].strip() if is_negated else enum_member
          if name not in enum_cls.__members__:
            raise ValueError(f"Unrecognized enum value for {enum_cls.__name__}: {enum_member}")
          if is_negated:
            val &= ~int(enum_cls[name])
          else:
            val |= int(enum_cls[name])
      elif typ is bool and isinstance(val, str):
        # special case: "true", "TRUE", "false", "FALSE" etc.
        if val.upper() not in ("TRUE", "FALSE"):
          raise ValueError(f"Unrecognized value for field: {key}")
        val = val.upper() == "TRUE"
      elif typ is wp.array and isinstance(val, str):
        arr = getattr(obj, attr)
        floats = [float(p) for p in val.strip("[]").split()]
        val = wp.array([arr.dtype(*floats)], dtype=arr.dtype)
      elif typ is np.ndarray and isinstance(val, str):
        arr = getattr(obj, attr)
        val = np.array([float(p) for p in val.strip("[]").split()], dtype=arr.dtype)
      elif typ is np.ndarray:
        arr = getattr(obj, attr)
        val = np.asarray(val, dtype=arr.dtype)
      else:
        val = typ(val)

      setattr(obj, attr, val)


def find_keys(model: mujoco.MjModel, keyname_prefix: str) -> list[int]:
  """Finds keyframes that start with keyname_prefix."""
  keys = []

  for keyid in range(model.nkey):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_KEY, keyid)
    if name.startswith(keyname_prefix):
      keys.append(keyid)

  return keys


def make_trajectory(model: mujoco.MjModel, keys: list[int]) -> np.ndarray:
  """Make a ctrl trajectory with linear interpolation."""
  ctrls = []
  prev_ctrl_key = np.zeros(model.nu, dtype=np.float64)
  prev_time, time = 0.0, 0.0

  for key in keys:
    ctrl_key, ctrl_time = model.key_ctrl[key], model.key_time[key]
    if not ctrls and ctrl_time != 0.0:
      raise ValueError("first keyframe must have time 0.0")
    elif ctrls and ctrl_time <= prev_time:
      raise ValueError("keyframes must be in time order")

    while time < ctrl_time:
      frac = (time - prev_time) / (ctrl_time - prev_time)
      ctrls.append(prev_ctrl_key * (1 - frac) + ctrl_key * frac)
      time += model.opt.timestep

    ctrls.append(ctrl_key)
    time += model.opt.timestep
    prev_ctrl_key = ctrl_key
    prev_time = time

  return np.array(ctrls)


def load_trajectory(npz_path: str, mjm: mujoco.MjModel, mjd: mujoco.MjData) -> np.ndarray:
  """Load ctrl sequence from NPZ and interpolate to model timestep.

  Controls are sampled on the model timestep using zero-order hold. ``times``
  may contain one timestamp per control or interval boundaries with one extra
  final timestamp. For per-control timestamps, the final interval repeats the
  preceding interval duration, or one model timestep for a single control.
  Sub-timestep control intervals may be skipped when no model-timestep sample
  falls within them.

  The NPZ file should contain:
    - 'ctrl': array of shape (nstep, nu) with ctrl values
    - 'times': array of shape (nstep,) or (nstep + 1,) with timestamps
    - 'qpos' (optional): array of shape (1, nq) - initial state
    - 'qvel' (optional): array of shape (1, nv) - initial state
  """
  data = np.load(npz_path)
  ctrl = data["ctrl"]
  times = data["times"]

  if ctrl.ndim != 2 or len(ctrl) == 0:
    raise ValueError(f"ctrl must have shape (nstep, nu) with nstep > 0, got {ctrl.shape}")
  if ctrl.shape[1] != mjm.nu:
    raise ValueError(f"ctrl shape {ctrl.shape} does not match model nu={mjm.nu}")
  if times.ndim != 1 or len(times) not in (len(ctrl), len(ctrl) + 1):
    raise ValueError(f"times shape {times.shape} must contain {len(ctrl)} or {len(ctrl) + 1} timestamps")
  if not np.all(np.isfinite(times)):
    raise ValueError("times must be finite")

  intervals = np.diff(times)
  if np.any(intervals <= 0):
    raise ValueError("times must be strictly increasing")

  # set initial state from first frame if available
  if "qpos" in data and data["qpos"].shape[1] == mjm.nq:
    mjd.qpos[:] = data["qpos"][0]
  if "qvel" in data and data["qvel"].shape[1] == mjm.nv:
    mjd.qvel[:] = data["qvel"][0]

  if len(times) == len(ctrl):
    final_dt = intervals[-1] if len(intervals) else mjm.opt.timestep
    times = np.append(times, times[-1] + final_dt)

  n_steps = int(np.round((times[-1] - times[0]) / mjm.opt.timestep))
  sample_times = times[0] + (np.arange(n_steps) + 1e-7) * mjm.opt.timestep
  ctrl_indices = np.searchsorted(times, sample_times, side="right") - 1
  return ctrl[ctrl_indices]
