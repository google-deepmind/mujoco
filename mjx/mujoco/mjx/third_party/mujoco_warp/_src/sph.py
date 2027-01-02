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

import dataclasses
from typing import Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel

wp.set_module_options({"enable_backward": False})


# Ratio of 3D cubic-spline SPH support radius h to dim="0" particle radius (h = 4 * radius).
_SPH_SUPPORT_RATIO = 4.0

# Dimensionless unilateral soft-penalty stiffness gamma = d / (1 - d) for SPH pressure
# (matches C mjSPH_PRESSURE_GAMMA; equivalent to MuJoCo constraint impedance d = gamma / (1 + gamma)).
_SPH_PRESSURE_GAMMA = 10.0


@wp.func
def _sph_cubic_w(q: float) -> float:
  """3D cubic spline SPH kernel W_tilde(q) (unnormalized by 8 / (pi * h^3))."""
  if q <= 0.5:
    return 6.0 * (q * q * q - q * q) + 1.0
  u = 1.0 - q
  return 2.0 * u * u * u


@wp.func
def _sph_cubic_neg_dw(q: float) -> float:
  """3D cubic spline SPH negative radial derivative G_tilde(q) (unnormalized by 48 / (pi * h^4))."""
  if q <= 0.5:
    return q * (2.0 - 3.0 * q)
  u = 1.0 - q
  return u * u


@wp.func
def _spatial_hash_bucket(f: int, cx: int, cy: int, cz: int, mask: int) -> int:
  """Prime-XOR spatial hash mapping (flex, cell_x, cell_y, cell_z) to [0, mask]."""
  h = (
    (wp.uint64(wp.int64(cx)) * wp.uint64(73856093))
    ^ (wp.uint64(wp.int64(cy)) * wp.uint64(19349663))
    ^ (wp.uint64(wp.int64(cz)) * wp.uint64(83492791))
    ^ (wp.uint64(wp.int64(f)) * wp.uint64(2654435761))
  )
  h = h ^ (h >> wp.uint64(32))
  h = h * wp.uint64(0x9E3779B97F4A7C15)
  h = h ^ (h >> wp.uint64(29))
  return int(h & wp.uint64(mask))


@wp.func
def _visc_dof_proj(
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  dof: int,
  offset: wp.vec3,
  n: wp.vec3,
) -> float:
  cd = cdof_in[worldid, dof]
  col = wp.cross(wp.spatial_top(cd), offset) + wp.spatial_bottom(cd)
  return wp.dot(col, n)


@wp.func
def _visc_chain_proj_at(
  # Model:
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  w: int,
  offset: wp.vec3,
  n: wp.vec3,
  target_dof: int,
) -> float:
  dn = body_dofnum[w]
  if dn == 0:
    return 0.0
  da = body_dofadr[w]
  if body_simple[w] == 2:
    if target_dof >= da and target_dof < da + dn:
      return wp.dot(wp.spatial_bottom(cdof_in[worldid, target_dof]), n)
    return 0.0
  d_cur = da + dn - 1
  while d_cur >= 0:
    if d_cur == target_dof:
      return _visc_dof_proj(cdof_in, worldid, d_cur, offset, n)
    if d_cur < target_dof:
      return 0.0
    d_cur = dof_parentid[d_cur]
  return 0.0


@wp.func
def _visc_pair_eval(
  # Model:
  body_weldid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  # Data in:
  visc_vol_in: wp.array2d[float],
  sorted_vert_in: wp.array2d[int],
  sorted_coord_in: wp.array2d[wp.vec3i],
  sorted_pos_in: wp.array2d[wp.vec3],
  sorted_flexid_in: wp.array2d[int],
  # In:
  worldid: int,
  s: int,
  f: int,
  nx: int,
  ny: int,
  nz: int,
  gvert: int,
  wi: int,
  pi: wp.vec3,
  h2: float,
  inv_h: float,
  v_i_pref: float,
) -> tuple[int, int, float, wp.vec3, wp.vec3]:
  """Validates candidate slot s in cell (nx, ny, nz).

  Returns (j, wj, sc, pj, diff) with j=-1 if skipped.
  """
  if sorted_flexid_in[worldid, s] != f:
    return -1, 0, 0.0, wp.vec3(0.0), wp.vec3(0.0)
  cj = sorted_coord_in[worldid, s]
  if cj[0] != nx or cj[1] != ny or cj[2] != nz:
    return -1, 0, 0.0, wp.vec3(0.0), wp.vec3(0.0)
  j = sorted_vert_in[worldid, s]
  if j == gvert:
    return -1, 0, 0.0, wp.vec3(0.0), wp.vec3(0.0)
  bj = flex_vertbodyid[j]
  wj = body_weldid[bj] if bj >= 0 else 0
  if wi == wj:
    return -1, 0, 0.0, wp.vec3(0.0), wp.vec3(0.0)
  pj = sorted_pos_in[worldid, s]
  diff = pi - pj
  r2 = wp.dot(diff, diff)
  if r2 >= h2 or r2 <= MJ_MINVAL:
    return -1, 0, 0.0, wp.vec3(0.0), wp.vec3(0.0)
  q = wp.sqrt(r2) * inv_h
  g = q * _sph_cubic_neg_dw(q) / (q * q + 0.01)
  sc = v_i_pref * visc_vol_in[worldid, j] * g
  return j, wj, sc, pj, diff


@wp.func
def _visc_row_accum_chain(
  # Model:
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  h_perm: wp.array[int],
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  w: int,
  offset: wp.vec3,
  n: wp.vec3,
  pr: int,
  scale: float,
  permuted: bool,
  # Out:
  h_out: wp.array3d[float],
):
  """Accumulates scale * proj(w, c) into row pr of strictly upper-triangular h_out."""
  dn = body_dofnum[w]
  if dn == 0:
    return
  da = body_dofadr[w]
  if body_simple[w] == 2:
    for p in range(dn):
      c = da + p
      pc = h_perm[c] if permuted else c
      if pc > pr:
        h_out[worldid, pr, pc] += scale * wp.dot(wp.spatial_bottom(cdof_in[worldid, c]), n)
  else:
    c = da + dn - 1
    while c >= 0:
      pc = h_perm[c] if permuted else c
      if pc > pr:
        h_out[worldid, pr, pc] += scale * _visc_dof_proj(cdof_in, worldid, c, offset, n)
      c = dof_parentid[c]



@wp.kernel
def _flex_visc_flex_prep(
  # Model:
  opt_enableflags: int,
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_treeid: wp.array[int],
  body_mass: wp.array2d[float],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_radius: wp.array[float],
  flex_viscosity: wp.array[float],
  flex_restdensity: wp.array[float],
  flex_rigid: wp.array[bool],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  tree_awake_in: wp.array2d[int],
  # Out:
  visc_mavg_out: wp.array2d[float],
  visc_origin_out: wp.array2d[wp.vec3],
  pressure_mref_out: wp.array2d[float],
):
  worldid, f = wp.tid()
  nvert = flex_vertnum[f]
  mu = flex_viscosity[f]
  rho0 = flex_restdensity[f]
  h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
  if flex_dim[f] != 0 or (mu <= 0.0 and rho0 <= 0.0) or flex_rigid[f] or nvert < 2 or h <= MJ_MINVAL:
    visc_mavg_out[worldid, f] = 0.0
    visc_origin_out[worldid, f] = wp.vec3(0.0, 0.0, 0.0)
    pressure_mref_out[worldid, f] = 0.0
    return

  vadr = flex_vertadr[f]
  bm_wid = worldid % body_mass.shape[0]
  sleep_enabled = (opt_enableflags & int(EnableBit.SLEEP.value)) != 0
  any_awake = int(0)
  mass_sum = float(0.0)
  mass_ref = float(0.0)
  dyn_count = int(0)
  have_origin = int(0)
  origin = wp.vec3(0.0, 0.0, 0.0)
  for k in range(nvert):
    if have_origin == 0:
      pk = flexvert_xpos_in[worldid, vadr + k]
      if wp.isfinite(pk[0]) and wp.isfinite(pk[1]) and wp.isfinite(pk[2]):
        origin = pk
        have_origin = 1
    b = flex_vertbodyid[vadr + k]
    if b >= 0:
      w = body_weldid[b]
      bm = body_mass[bm_wid, w]
      if bm > mass_ref:
        mass_ref = bm
      if body_dofnum[w] > 0 and bm > MJ_MINVAL:
        mass_sum += bm
        dyn_count += 1
      if sleep_enabled and any_awake == 0:
        t = body_treeid[b]
        if t >= 0 and tree_awake_in[worldid, t] != 0:
          any_awake = 1

  visc_mavg = (mass_sum / float(dyn_count)) if (mu > 0.0 and dyn_count > 0) else 0.0
  pressure_mref = mass_ref if (rho0 > 0.0 and dyn_count > 0 and (not sleep_enabled or any_awake != 0)) else 0.0
  visc_mavg_out[worldid, f] = visc_mavg
  visc_origin_out[worldid, f] = origin if (visc_mavg > 0.0 or pressure_mref > 0.0) else wp.vec3(0.0, 0.0, 0.0)
  pressure_mref_out[worldid, f] = pressure_mref


@cache_kernel
def _flex_visc_hash_keys(has_visc: bool = True):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nflexvert: int,
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_mass: wp.array2d[float],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_vertflexid: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    visc_mavg_in: wp.array2d[float],
    visc_origin_in: wp.array2d[wp.vec3],
    pressure_mref_in: wp.array2d[float],
    nbuckets: int,
    mask: int,
    vert_bits: int,
    # Out:
    visc_mass_out: wp.array2d[float],
    visc_inv_dyn_mass_out: wp.array2d[float],
    cell_coord_out: wp.array2d[wp.vec3i],
    vert_valid_out: wp.array2d[int],
    sort_key_out: wp.array[wp.int64],
    sort_val_out: wp.array[int],
  ):
    worldid, gvert = wp.tid()
    idx = worldid * nflexvert + gvert
    stride = wp.int64(nbuckets + 1)
    wb_invalid = wp.int64(worldid) * stride + wp.int64(nbuckets)
    f = flex_vertflexid[gvert]
    m_avg = visc_mavg_in[worldid, f]
    if m_avg <= 0.0 and pressure_mref_in[worldid, f] <= 0.0:
      cell_coord_out[worldid, gvert] = wp.vec3i(0, 0, 0)
      vert_valid_out[worldid, gvert] = 0
      sort_key_out[idx] = (wb_invalid << wp.int64(vert_bits)) | wp.int64(gvert)
      sort_val_out[idx] = gvert
      return

    if wp.static(has_visc):
      bm_wid = worldid % body_mass.shape[0]
      bi = flex_vertbodyid[gvert]
      m_i = m_avg
      inv_m_i = float(0.0)
      if bi >= 0:
        wi = body_weldid[bi]
        bmi = body_mass[bm_wid, wi]
        if body_dofnum[wi] > 0 and bmi > MJ_MINVAL:
          m_i = bmi
          inv_m_i = 1.0 / bmi
      visc_mass_out[worldid, gvert] = m_i
      visc_inv_dyn_mass_out[worldid, gvert] = inv_m_i

    # Inflate cell size slightly so pairs at distance <= h always lie within +/-1 cell.
    h_cell = (wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]) * 1.0001
    inv_cell = 1.0 / h_cell
    rel = (flexvert_xpos_in[worldid, gvert] - visc_origin_in[worldid, f]) * inv_cell
    valid = (
      wp.isfinite(rel[0])
      and wp.isfinite(rel[1])
      and wp.isfinite(rel[2])
      and wp.abs(rel[0]) < 1.0e9
      and wp.abs(rel[1]) < 1.0e9
      and wp.abs(rel[2]) < 1.0e9
    )
    if valid:
      cx = int(wp.floor(rel[0]))
      cy = int(wp.floor(rel[1]))
      cz = int(wp.floor(rel[2]))
      cell_coord_out[worldid, gvert] = wp.vec3i(cx, cy, cz)
      vert_valid_out[worldid, gvert] = 1
      b = _spatial_hash_bucket(f, cx, cy, cz, mask)
      wb = wp.int64(worldid) * stride + wp.int64(b)
      # Unique key (wb << vert_bits) | gvert enforces canonical ascending gvert order per bucket.
      sort_key_out[idx] = (wb << wp.int64(vert_bits)) | wp.int64(gvert)
      sort_val_out[idx] = gvert
    else:
      cell_coord_out[worldid, gvert] = wp.vec3i(0, 0, 0)
      vert_valid_out[worldid, gvert] = 0
      sort_key_out[idx] = (wb_invalid << wp.int64(vert_bits)) | wp.int64(gvert)
      sort_val_out[idx] = gvert

  return kernel


@wp.kernel
def _flex_visc_bucket_bounds(
  # Model:
  nflexvert: int,
  flex_vertflexid: wp.array[int],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  cell_coord_in: wp.array2d[wp.vec3i],
  sort_key_in: wp.array[wp.int64],
  sort_val_in: wp.array[int],
  nbuckets: int,
  vert_bits: int,
  # Out:
  cell_start_out: wp.array2d[int],
  cell_end_out: wp.array2d[int],
  sorted_vert_out: wp.array2d[int],
  sorted_coord_out: wp.array2d[wp.vec3i],
  sorted_pos_out: wp.array2d[wp.vec3],
  sorted_flexid_out: wp.array2d[int],
):
  t = wp.tid()
  w = t // nflexvert
  t_loc = t - w * nflexvert
  shift = wp.int64(vert_bits)
  wb = sort_key_in[t] >> shift
  b = int(wb - wp.int64(w) * wp.int64(nbuckets + 1))
  if b >= nbuckets:
    return

  j = sort_val_in[t]
  sorted_vert_out[w, t_loc] = j
  sorted_coord_out[w, t_loc] = cell_coord_in[w, j]
  sorted_pos_out[w, t_loc] = flexvert_xpos_in[w, j]
  sorted_flexid_out[w, t_loc] = flex_vertflexid[j]

  if t_loc == 0 or (sort_key_in[t - 1] >> shift) != wb:
    cell_start_out[w, b] = t_loc
  if t_loc == nflexvert - 1 or (sort_key_in[t + 1] >> shift) != wb:
    cell_end_out[w, b] = t_loc + 1


@wp.kernel
def _flex_visc_density(
  # Model:
  flex_radius: wp.array[float],
  flex_vertflexid: wp.array[int],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  visc_mavg_in: wp.array2d[float],
  visc_mass_in: wp.array2d[float],
  cell_coord_in: wp.array2d[wp.vec3i],
  vert_valid_in: wp.array2d[int],
  cell_start_in: wp.array2d[int],
  cell_end_in: wp.array2d[int],
  sorted_vert_in: wp.array2d[int],
  sorted_coord_in: wp.array2d[wp.vec3i],
  sorted_pos_in: wp.array2d[wp.vec3],
  sorted_flexid_in: wp.array2d[int],
  mask: int,
  # Out:
  visc_vol_out: wp.array2d[float],
):
  worldid, gvert = wp.tid()
  f = flex_vertflexid[gvert]
  if visc_mavg_in[worldid, f] <= 0.0 or vert_valid_in[worldid, gvert] == 0:
    visc_vol_out[worldid, gvert] = 0.0
    return

  h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
  h2 = h * h
  inv_h = 1.0 / h
  m_i = visc_mass_in[worldid, gvert]
  pi = flexvert_xpos_in[worldid, gvert]
  ci = cell_coord_in[worldid, gvert]

  # Initialize dimensionless SPH density with self-term W_tilde(0) = 1.
  rho_i = m_i
  for cell_idx in range(27):
    nx = ci[0] + (cell_idx // 9) - 1
    ny = ci[1] + ((cell_idx // 3) % 3) - 1
    nz = ci[2] + (cell_idx % 3) - 1
    nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
    for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
      if sorted_flexid_in[worldid, s] != f:
        continue
      cj = sorted_coord_in[worldid, s]
      if cj[0] != nx or cj[1] != ny or cj[2] != nz:
        continue
      j = sorted_vert_in[worldid, s]
      if j == gvert:
        continue
      diff = pi - sorted_pos_in[worldid, s]
      r2 = wp.dot(diff, diff)
      if r2 < h2:
        rho_i += visc_mass_in[worldid, j] * _sph_cubic_w(wp.sqrt(r2) * inv_h)

  visc_vol_out[worldid, gvert] = m_i / rho_i


@wp.kernel
def _flex_visc_stab(
  # Model:
  opt_timestep: wp.array[float],
  body_weldid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_radius: wp.array[float],
  flex_viscosity: wp.array[float],
  flex_vertflexid: wp.array[int],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  visc_mavg_in: wp.array2d[float],
  visc_inv_dyn_mass_in: wp.array2d[float],
  visc_vol_in: wp.array2d[float],
  cell_coord_in: wp.array2d[wp.vec3i],
  vert_valid_in: wp.array2d[int],
  cell_start_in: wp.array2d[int],
  cell_end_in: wp.array2d[int],
  sorted_vert_in: wp.array2d[int],
  sorted_coord_in: wp.array2d[wp.vec3i],
  sorted_pos_in: wp.array2d[wp.vec3],
  sorted_flexid_in: wp.array2d[int],
  mask: int,
  # Out:
  visc_stab_out: wp.array2d[float],
):
  worldid, gvert = wp.tid()
  f = flex_vertflexid[gvert]
  if visc_mavg_in[worldid, f] <= 0.0 or vert_valid_in[worldid, gvert] == 0:
    visc_stab_out[worldid, gvert] = 0.0
    return

  inv_m_i = visc_inv_dyn_mass_in[worldid, gvert]
  dt = opt_timestep[worldid % opt_timestep.shape[0]]
  if inv_m_i <= 0.0 or dt <= 0.0:
    visc_stab_out[worldid, gvert] = 0.0
    return

  h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
  h2 = h * h
  inv_h = 1.0 / h
  v_i_pref = wp.static(7.5 * wp.pi) * flex_viscosity[f] * h * visc_vol_in[worldid, gvert]
  pi = flexvert_xpos_in[worldid, gvert]
  ci = cell_coord_in[worldid, gvert]
  bi = flex_vertbodyid[gvert]
  wi = body_weldid[bi] if bi >= 0 else 0

  c_sum = float(0.0)
  for cell_idx in range(27):
    nx = ci[0] + (cell_idx // 9) - 1
    ny = ci[1] + ((cell_idx // 3) % 3) - 1
    nz = ci[2] + (cell_idx % 3) - 1
    nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
    for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
      j, _wj, sc, _pj, _diff = _visc_pair_eval(
        body_weldid,
        flex_vertbodyid,
        visc_vol_in,
        sorted_vert_in,
        sorted_coord_in,
        sorted_pos_in,
        sorted_flexid_in,
        worldid,
        s,
        f,
        nx,
        ny,
        nz,
        gvert,
        wi,
        pi,
        h2,
        inv_h,
        v_i_pref,
      )
      if j >= 0:
        c_sum += sc

  visc_stab_out[worldid, gvert] = (2.0 * dt) * c_sum * inv_m_i


@cache_kernel
def _flex_visc_gather_vel(check_skip: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_vertflexid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    visc_mavg_in: wp.array2d[float],
    skip_in: wp.array[bool],
    # Out:
    visc_vvec_out: wp.array2d[wp.vec3],
  ):
    worldid, gvert = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return
    f = flex_vertflexid[gvert]
    if visc_mavg_in[worldid, f] <= 0.0:
      return
    visc_vvec_out[worldid, gvert] = support.flex_gather_vert(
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
def _flex_visc_force(
  nv: int,
  clipped: bool = True,
  use_timestep: bool = False,
  check_skip: bool = False,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_viscosity: wp.array[float],
    flex_vertflexid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    visc_mavg_in: wp.array2d[float],
    visc_vvel_in: wp.array2d[wp.vec3],
    visc_vol_in: wp.array2d[float],
    visc_stab_in: wp.array2d[float],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    skip_in: wp.array[bool],
    # Out:
    qfrc_out: wp.array2d[float],
  ):
    worldid, gvert = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return
    f = flex_vertflexid[gvert]
    if visc_mavg_in[worldid, f] <= 0.0 or vert_valid_in[worldid, gvert] == 0:
      return

    bi = flex_vertbodyid[gvert]
    if bi < 0:
      return
    wi = body_weldid[bi]
    if body_dofnum[wi] == 0:
      return

    dt_scale = float(-1.0)
    if wp.static(use_timestep):
      dt = opt_timestep[worldid % opt_timestep.shape[0]]
      if dt <= 0.0:
        return
      dt_scale = dt

    h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
    h2 = h * h
    inv_h = 1.0 / h
    v_i_pref = wp.static(7.5 * wp.pi) * flex_viscosity[f] * h * visc_vol_in[worldid, gvert]
    s_i = visc_stab_in[worldid, gvert] if wp.static(clipped) else float(0.0)
    pi = flexvert_xpos_in[worldid, gvert]
    vi = visc_vvel_in[worldid, gvert]
    ci = cell_coord_in[worldid, gvert]

    frc = wp.vec3(0.0, 0.0, 0.0)
    for cell_idx in range(27):
      nx = ci[0] + (cell_idx // 9) - 1
      ny = ci[1] + ((cell_idx // 3) % 3) - 1
      nz = ci[2] + (cell_idx % 3) - 1
      nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
      for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
        j, _wj, c, _pj, diff = _visc_pair_eval(
          body_weldid,
          flex_vertbodyid,
          visc_vol_in,
          sorted_vert_in,
          sorted_coord_in,
          sorted_pos_in,
          sorted_flexid_in,
          worldid,
          s,
          f,
          nx,
          ny,
          nz,
          gvert,
          wi,
          pi,
          h2,
          inv_h,
          v_i_pref,
        )
        if j < 0:
          continue
        if wp.static(clipped):
          smax = wp.max(s_i, visc_stab_in[worldid, j])
          if smax > 1.0:
            c = c / smax
        dv = vi - visc_vvel_in[worldid, j]
        scl = (dt_scale * c) * wp.dot(dv, diff) / wp.dot(diff, diff)
        frc += scl * diff

    support.flex_scatter_vert(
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
      frc,
      1.0,
      qfrc_out,
    )

  return kernel


@cache_kernel
def _flex_visc_add_qH_diag(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_viscosity: wp.array[float],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    visc_mavg_in: wp.array2d[float],
    visc_vol_in: wp.array2d[float],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    # Data out:
    qH_out: wp.array2d[float],
  ):
    worldid, gvert = wp.tid()
    f = flex_vertflexid[gvert]
    if visc_mavg_in[worldid, f] <= 0.0 or vert_valid_in[worldid, gvert] == 0:
      return
    dt = opt_timestep[worldid % opt_timestep.shape[0]]
    if dt <= 0.0:
      return

    bi = flex_vertbodyid[gvert]
    if bi < 0:
      return
    wi = body_weldid[bi]
    dni = body_dofnum[wi]
    if dni == 0:
      return

    h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
    h2 = h * h
    inv_h = 1.0 / h
    v_i_pref = dt * wp.static(7.5 * wp.pi) * flex_viscosity[f] * h * visc_vol_in[worldid, gvert]
    pi = flexvert_xpos_in[worldid, gvert]
    ci = cell_coord_in[worldid, gvert]
    dai = body_dofadr[wi]
    simple_i = body_simple[wi] == 2

    if simple_i and dni <= 3:
      a0 = wp.spatial_bottom(cdof_in[worldid, dai + 0])
      a1 = wp.spatial_bottom(cdof_in[worldid, dai + 1]) if dni >= 2 else wp.vec3(0.0, 0.0, 0.0)
      a2 = wp.spatial_bottom(cdof_in[worldid, dai + 2]) if dni == 3 else wp.vec3(0.0, 0.0, 0.0)
      d0 = float(0.0)
      d1 = float(0.0)
      d2 = float(0.0)
      for cell_idx in range(27):
        nx = ci[0] + (cell_idx // 9) - 1
        ny = ci[1] + ((cell_idx // 3) % 3) - 1
        nz = ci[2] + (cell_idx % 3) - 1
        nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
        for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
          j, _wj, sc, _pj, diff = _visc_pair_eval(
            body_weldid,
            flex_vertbodyid,
            visc_vol_in,
            sorted_vert_in,
            sorted_coord_in,
            sorted_pos_in,
            sorted_flexid_in,
            worldid,
            s,
            f,
            nx,
            ny,
            nz,
            gvert,
            wi,
            pi,
            h2,
            inv_h,
            v_i_pref,
          )
          if j < 0:
            continue
          n = diff / wp.length(diff)
          p0 = wp.dot(a0, n)
          d0 += sc * p0 * p0
          if dni >= 2:
            p1 = wp.dot(a1, n)
            d1 += sc * p1 * p1
          if dni == 3:
            p2 = wp.dot(a2, n)
            d2 += sc * p2 * p2
      if d0 != 0.0:
        wp.atomic_add(qH_out, worldid, M_rowadr[dai + 0] + M_rownnz[dai + 0] - 1, d0)
      if dni >= 2 and d1 != 0.0:
        wp.atomic_add(qH_out, worldid, M_rowadr[dai + 1] + M_rownnz[dai + 1] - 1, d1)
      if dni == 3 and d2 != 0.0:
        wp.atomic_add(qH_out, worldid, M_rowadr[dai + 2] + M_rownnz[dai + 2] - 1, d2)
      return

    # General body path: accumulate per ancestor DOF across neighbors so each thread emits <= nv atomics.
    off_i = pi - subtree_com_in[worldid, body_rootid[wi]]
    dk = dai + dni - 1
    while dk >= 0:
      acc = float(0.0)
      for cell_idx in range(27):
        nx = ci[0] + (cell_idx // 9) - 1
        ny = ci[1] + ((cell_idx // 3) % 3) - 1
        nz = ci[2] + (cell_idx % 3) - 1
        nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
        for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
          j, wj, sc, pj, diff = _visc_pair_eval(
            body_weldid,
            flex_vertbodyid,
            visc_vol_in,
            sorted_vert_in,
            sorted_coord_in,
            sorted_pos_in,
            sorted_flexid_in,
            worldid,
            s,
            f,
            nx,
            ny,
            nz,
            gvert,
            wi,
            pi,
            h2,
            inv_h,
            v_i_pref,
          )
          if j < 0:
            continue
          n = diff / wp.length(diff)
          vi_k = _visc_dof_proj(cdof_in, worldid, dk, off_i, n)
          if vi_k != 0.0:
            off_j = (
              pj - subtree_com_in[worldid, body_rootid[wj]]
              if body_dofnum[wj] > 0 and body_simple[wj] != 2
              else wp.vec3(0.0, 0.0, 0.0)
            )
            vj_k = _visc_chain_proj_at(
              body_dofnum, body_dofadr, body_simple, dof_parentid, cdof_in, worldid, wj, off_j, n, dk
            )
            acc += sc * vi_k * (vi_k - vj_k)
      if acc != 0.0:
        wp.atomic_add(qH_out, worldid, M_rowadr[dk] + M_rownnz[dk] - 1, acc)
      dk = dof_parentid[dk]

  return kernel


@cache_kernel
def _flex_visc_add_metric_h(permuted: bool = False):
  """Zero-atomic row-parallel assembly of strictly upper-triangular h * D_sph.

  Each thread owns row pr = perm(r) exclusively and traverses only the viscous vertices
  whose kinematic chain includes DOF r (via the static CSR map built in io.py).
  """

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_viscosity: wp.array[float],
    h_perm: wp.array[int],
    flex_vertflexid: wp.array[int],
    flex_visc_dof_vertadr: wp.array[int],
    flex_visc_dof_vertnum: wp.array[int],
    flex_visc_dof_vert: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    visc_mavg_in: wp.array2d[float],
    visc_vol_in: wp.array2d[float],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, r = wp.tid()
    if done_in[worldid]:
      return
    vnum = flex_visc_dof_vertnum[r]
    if vnum == 0:
      return
    dt = opt_timestep[worldid % opt_timestep.shape[0]]
    if dt <= 0.0:
      return

    pr = h_perm[r] if wp.static(permuted) else r
    vadr = flex_visc_dof_vertadr[r]

    for k in range(vnum):
      gvert = flex_visc_dof_vert[vadr + k]
      f = flex_vertflexid[gvert]
      if visc_mavg_in[worldid, f] <= 0.0 or vert_valid_in[worldid, gvert] == 0:
        continue
      bi = flex_vertbodyid[gvert]
      wi = body_weldid[bi]
      simple_i = body_simple[wi] == 2

      h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
      h2 = h * h
      inv_h = 1.0 / h
      v_i_pref = dt * wp.static(7.5 * wp.pi) * flex_viscosity[f] * h * visc_vol_in[worldid, gvert]
      pi = flexvert_xpos_in[worldid, gvert]
      ci = cell_coord_in[worldid, gvert]
      off_i = pi - subtree_com_in[worldid, body_rootid[wi]] if not simple_i else wp.vec3(0.0, 0.0, 0.0)
      ar = wp.spatial_bottom(cdof_in[worldid, r]) if simple_i else wp.vec3(0.0, 0.0, 0.0)

      for cell_idx in range(27):
        nx = ci[0] + (cell_idx // 9) - 1
        ny = ci[1] + ((cell_idx // 3) % 3) - 1
        nz = ci[2] + (cell_idx % 3) - 1
        nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
        for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
          j, wj, sc, pj, diff = _visc_pair_eval(
            body_weldid,
            flex_vertbodyid,
            visc_vol_in,
            sorted_vert_in,
            sorted_coord_in,
            sorted_pos_in,
            sorted_flexid_in,
            worldid,
            s,
            f,
            nx,
            ny,
            nz,
            gvert,
            wi,
            pi,
            h2,
            inv_h,
            v_i_pref,
          )
          if j < 0:
            continue
          n = diff / wp.length(diff)
          vr = wp.dot(ar, n) if simple_i else _visc_dof_proj(cdof_in, worldid, r, off_i, n)
          if vr == 0.0:
            continue
          sc_vr = sc * vr
          _visc_row_accum_chain(
            body_dofnum,
            body_dofadr,
            body_simple,
            dof_parentid,
            h_perm,
            cdof_in,
            worldid,
            wi,
            off_i,
            n,
            pr,
            sc_vr,
            wp.static(permuted),
            h_out,
          )
          off_j = (
            pj - subtree_com_in[worldid, body_rootid[wj]]
            if body_dofnum[wj] > 0 and body_simple[wj] != 2
            else wp.vec3(0.0, 0.0, 0.0)
          )
          _visc_row_accum_chain(
            body_dofnum,
            body_dofadr,
            body_simple,
            dof_parentid,
            h_perm,
            cdof_in,
            worldid,
            wj,
            off_j,
            n,
            pr,
            -sc_vr,
            wp.static(permuted),
            h_out,
          )

  return kernel


@dataclasses.dataclass
class SphState:
  """Internal per-step spatial-hash and SPH density workspace for 0D flex viscosity and pressure."""

  mavg: wp.array2d[float]
  origin: wp.array2d[wp.vec3]
  pressure_mref: wp.array2d[float]
  mass: wp.array2d[float]
  inv_dyn_mass: wp.array2d[float]
  vol: wp.array2d[float]
  vvec: wp.array2d[wp.vec3]
  cell_coord: wp.array2d[wp.vec3i]
  vert_valid: wp.array2d[int]
  sort_key: wp.array[wp.int64]
  sort_val: wp.array[int]
  cell_start: wp.array2d[int]
  cell_end: wp.array2d[int]
  sorted_vert: wp.array2d[int]
  sorted_coord: wp.array2d[wp.vec3i]
  sorted_pos: wp.array2d[wp.vec3]
  sorted_flexid: wp.array2d[int]


def sph_alloc_state(m: Model, d: Data) -> Optional[SphState]:
  """Allocates reusable per-world spatial-hash and SPH workspace for 0D viscous/pressure flexes."""
  if not (m.has_flex_viscosity or m.has_flex_pressure) or m.nflexvert < 2 or d.nworld == 0:
    return None
  dev = d.qfrc_damper.device
  total_v = d.nworld * m.nflexvert
  nbuckets = 64
  while nbuckets < 2 * m.nflexvert and nbuckets < (1 << 24):
    nbuckets <<= 1
  vshape = (d.nworld, m.nflexvert) if m.has_flex_viscosity else (0, 0)
  return SphState(
    mavg=wp.empty((d.nworld, m.nflex), dtype=float, device=dev),
    origin=wp.empty((d.nworld, m.nflex), dtype=wp.vec3, device=dev),
    pressure_mref=wp.empty((d.nworld, m.nflex), dtype=float, device=dev),
    mass=wp.empty(vshape, dtype=float, device=dev),
    inv_dyn_mass=wp.empty(vshape, dtype=float, device=dev),
    vol=wp.empty(vshape, dtype=float, device=dev),
    vvec=wp.empty(vshape, dtype=wp.vec3, device=dev),
    cell_coord=wp.empty((d.nworld, m.nflexvert), dtype=wp.vec3i, device=dev),
    vert_valid=wp.empty((d.nworld, m.nflexvert), dtype=int, device=dev),
    sort_key=wp.empty(total_v * 2, dtype=wp.int64, device=dev),
    sort_val=wp.empty(total_v * 2, dtype=int, device=dev),
    cell_start=wp.empty((d.nworld, nbuckets), dtype=int, device=dev),
    cell_end=wp.empty((d.nworld, nbuckets), dtype=int, device=dev),
    sorted_vert=wp.empty((d.nworld, m.nflexvert), dtype=int, device=dev),
    sorted_coord=wp.empty((d.nworld, m.nflexvert), dtype=wp.vec3i, device=dev),
    sorted_pos=wp.empty((d.nworld, m.nflexvert), dtype=wp.vec3, device=dev),
    sorted_flexid=wp.empty((d.nworld, m.nflexvert), dtype=int, device=dev),
  )


def sph_refresh_state(m: Model, d: Data, state: Optional[SphState]) -> Optional[SphState]:
  """Refreshes position-dependent O(N) spatial hash and SPH volumes in-place without allocating."""
  if state is None or not (m.has_flex_viscosity or m.has_flex_pressure) or m.nflexvert < 2 or d.nworld == 0:
    return state

  total_v = d.nworld * m.nflexvert
  nbuckets = state.cell_start.shape[1]
  mask = nbuckets - 1
  vert_bits = max(1, (m.nflexvert - 1).bit_length())

  state.cell_start.zero_()
  state.cell_end.zero_()

  wp.launch(
    _flex_visc_flex_prep,
    dim=(d.nworld, m.nflex),
    inputs=[
      m.opt.enableflags,
      m.body_weldid,
      m.body_dofnum,
      m.body_treeid,
      m.body_mass,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_viscosity,
      m.flex_restdensity,
      m.flex_rigid,
      d.flexvert_xpos,
      d.tree_awake,
    ],
    outputs=[state.mavg, state.origin, state.pressure_mref],
  )
  wp.launch(
    _flex_visc_hash_keys(m.has_flex_viscosity),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.nflexvert,
      m.body_weldid,
      m.body_dofnum,
      m.body_mass,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_vertflexid,
      d.flexvert_xpos,
      state.mavg,
      state.origin,
      state.pressure_mref,
      nbuckets,
      mask,
      vert_bits,
    ],
    outputs=[
      state.mass,
      state.inv_dyn_mass,
      state.cell_coord,
      state.vert_valid,
      state.sort_key,
      state.sort_val,
    ],
  )
  wp.utils.radix_sort_pairs(state.sort_key, state.sort_val, total_v)
  wp.launch(
    _flex_visc_bucket_bounds,
    dim=total_v,
    inputs=[
      m.nflexvert,
      m.flex_vertflexid,
      d.flexvert_xpos,
      state.cell_coord,
      state.sort_key,
      state.sort_val,
      nbuckets,
      vert_bits,
    ],
    outputs=[
      state.cell_start,
      state.cell_end,
      state.sorted_vert,
      state.sorted_coord,
      state.sorted_pos,
      state.sorted_flexid,
    ],
  )
  if m.has_flex_viscosity:
    wp.launch(
      _flex_visc_density,
      dim=(d.nworld, m.nflexvert),
      inputs=[
        m.flex_radius,
        m.flex_vertflexid,
        d.flexvert_xpos,
        state.mavg,
        state.mass,
        state.cell_coord,
        state.vert_valid,
        state.cell_start,
        state.cell_end,
        state.sorted_vert,
        state.sorted_coord,
        state.sorted_pos,
        state.sorted_flexid,
        mask,
      ],
      outputs=[state.vol],
    )
  return state


def sph_build_state(m: Model, d: Data) -> Optional[SphState]:
  """Allocates and populates position-dependent O(N) spatial hash and SPH volumes."""
  return sph_refresh_state(m, d, sph_alloc_state(m, d))


def flex_visc_mul_add(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  skip: Optional[wp.array] = None,
  det_atomics: bool = False,
  sph_state: Optional[SphState] = None,
):
  """Accumulates +h * D_sph * vec into res using prebuilt (or on-demand) SphState."""
  if not m.has_flex_viscosity or m.nflexvert < 2 or d.nworld == 0:
    return
  state = sph_state if sph_state is not None else sph_build_state(m, d)
  if state is None:
    return
  mask = state.cell_start.shape[1] - 1
  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  wp.launch(
    _flex_visc_gather_vel(check_skip),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      vec,
      state.mavg,
      skip_arr,
    ],
    outputs=[state.vvec],
  )
  wp.launch(
    _flex_visc_force(m.nv if det_atomics else 0, False, True, check_skip, det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.timestep,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_viscosity,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      state.mavg,
      state.vvec,
      state.vol,
      state.vol,  # unused when clipped=False
      state.cell_coord,
      state.vert_valid,
      state.cell_start,
      state.cell_end,
      state.sorted_vert,
      state.sorted_coord,
      state.sorted_pos,
      state.sorted_flexid,
      mask,
      skip_arr,
    ],
    outputs=[res],
  )


def flex_visc_add_qH_diag(
  m: Model,
  d: Data,
  qH: wp.array2d[float],
  det_atomics: bool = False,
  sph_state: Optional[SphState] = None,
):
  """Adds h * diag(D_sph) into d.qH using prebuilt (or on-demand) SphState."""
  if not m.has_flex_viscosity or m.nflexvert < 2 or d.nworld == 0:
    return
  state = sph_state if sph_state is not None else sph_build_state(m, d)
  if state is None:
    return
  mask = state.cell_start.shape[1] - 1
  wp.launch(
    _flex_visc_add_qH_diag(m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.timestep,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_viscosity,
      m.M_rownnz,
      m.M_rowadr,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      state.mavg,
      state.vol,
      state.cell_coord,
      state.vert_valid,
      state.cell_start,
      state.cell_end,
      state.sorted_vert,
      state.sorted_coord,
      state.sorted_pos,
      state.sorted_flexid,
      mask,
    ],
    outputs=[qH],
  )


def flex_visc_add_metric_h(
  m: Model,
  d: Data,
  h: wp.array3d[float],
  done: wp.array[bool],
  permuted: bool = False,
  sph_state: Optional[SphState] = None,
):
  """Adds strictly off-diagonal upper triangle of h * D_sph into Newton Hessian h."""
  if not m.has_flex_viscosity or m.nflexvert < 2 or d.nworld == 0:
    return
  state = sph_state if sph_state is not None else sph_build_state(m, d)
  if state is None:
    return
  mask = state.cell_start.shape[1] - 1
  wp.launch(
    _flex_visc_add_metric_h(permuted),
    dim=(d.nworld, m.nv),
    inputs=[
      m.opt.timestep,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_viscosity,
      m.h_perm,
      m.flex_vertflexid,
      m.flex_visc_dof_vertadr,
      m.flex_visc_dof_vertnum,
      m.flex_visc_dof_vert,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      state.mavg,
      state.vol,
      state.cell_coord,
      state.vert_valid,
      state.cell_start,
      state.cell_end,
      state.sorted_vert,
      state.sorted_coord,
      state.sorted_pos,
      state.sorted_flexid,
      mask,
      done,
    ],
    outputs=[h],
  )


def flex_viscosity(
  m: Model,
  d: Data,
  det_atomics: bool,
  sph_state: Optional[SphState] = None,
):
  """Adds O(N) meshless 3D cubic-spline SPH viscosity forces for dim=0 particle flexes."""
  if not m.has_flex_viscosity or m.nflexvert < 2 or d.nworld == 0:
    return
  state = sph_state if sph_state is not None else sph_build_state(m, d)
  if state is None:
    return
  mask = state.cell_start.shape[1] - 1
  wp.launch(
    _flex_visc_gather_vel(False),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      d.qvel,
      state.mavg,
      m.body_is_free,
    ],
    outputs=[state.vvec],
  )
  clip = m.opt.integrator != IntegratorType.DISCRETE
  if clip:
    visc_stab = wp.empty((d.nworld, m.nflexvert), dtype=float, device=d.qfrc_damper.device)
    wp.launch(
      _flex_visc_stab,
      dim=(d.nworld, m.nflexvert),
      inputs=[
        m.opt.timestep,
        m.body_weldid,
        m.flex_vertbodyid,
        m.flex_radius,
        m.flex_viscosity,
        m.flex_vertflexid,
        d.flexvert_xpos,
        state.mavg,
        state.inv_dyn_mass,
        state.vol,
        state.cell_coord,
        state.vert_valid,
        state.cell_start,
        state.cell_end,
        state.sorted_vert,
        state.sorted_coord,
        state.sorted_pos,
        state.sorted_flexid,
        mask,
      ],
      outputs=[visc_stab],
    )
  else:
    visc_stab = state.vol  # unused when clipped=False
  wp.launch(
    _flex_visc_force(m.nv if det_atomics else 0, clip, False, False, det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.timestep,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_viscosity,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      state.mavg,
      state.vvec,
      state.vol,
      visc_stab,
      state.cell_coord,
      state.vert_valid,
      state.cell_start,
      state.cell_end,
      state.sorted_vert,
      state.sorted_coord,
      state.sorted_pos,
      state.sorted_flexid,
      mask,
      m.body_is_free,
    ],
    outputs=[d.qfrc_damper],
  )



@dataclasses.dataclass
class PressureContext:
  """Per-solve workspace for matrix-free 0D SPH unilateral pressure constraints inside primal CG."""

  mass: wp.array2d[float]
  D: wp.array2d[float]
  aref: wp.array2d[float]
  Jaref: wp.array2d[float]
  Jp: wp.array2d[float]
  force: wp.array2d[float]
  x3: wp.array2d[wp.vec3]
  active_world: wp.array[bool]
  done_prep: wp.array[bool]


def alloc_pressure_context(m: types.Model, d: types.Data) -> PressureContext:
  """Allocates reusable SPH pressure workspace for primal CG."""
  dev = d.qacc.device
  nworld = d.nworld
  nv_fl = m.nflexvert
  return PressureContext(
    mass=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    D=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    aref=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    Jaref=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    Jp=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    force=wp.empty((nworld, nv_fl), dtype=float, device=dev),
    x3=wp.empty((nworld, nv_fl), dtype=wp.vec3, device=dev),
    active_world=wp.zeros((nworld,), dtype=bool, device=dev),
    done_prep=wp.zeros((nworld,), dtype=bool, device=dev),
  )


@cache_kernel
def _sph_density_and_diag(has_skip: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_simple: wp.array[int],
    body_mass: wp.array2d[float],
    body_invweight0: wp.array2d[wp.vec2],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_restdensity: wp.array[float],
    flex_vertflexid: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    pressure_mref_in: wp.array2d[float],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    skip_in: wp.array[int],
    # Out:
    mass_out: wp.array2d[float],
    D_out: wp.array2d[float],
    aref_out: wp.array2d[float],
    active_world_out: wp.array[bool],
  ):
    worldid, gvert = wp.tid()
    if wp.static(has_skip):
      if skip_in[worldid] != 0:
        mass_out[worldid, gvert] = 0.0
        D_out[worldid, gvert] = 0.0
        aref_out[worldid, gvert] = 0.0
        return

    dt = opt_timestep[worldid % opt_timestep.shape[0]]
    f = flex_vertflexid[gvert]
    mref = pressure_mref_in[worldid, f]
    if dt <= types.MJ_MINVAL or mref <= 0.0 or vert_valid_in[worldid, gvert] == 0:
      mass_out[worldid, gvert] = 0.0
      D_out[worldid, gvert] = 0.0
      aref_out[worldid, gvert] = 0.0
      return

    bm_wid = worldid % body_mass.shape[0]
    iw_wid = worldid % body_invweight0.shape[0]
    bi = flex_vertbodyid[gvert]
    m_i = float(0.0)
    inv_m_i = float(0.0)
    if bi >= 0:
      wi = body_weldid[bi]
      m_i = body_mass[bm_wid, wi]
      if body_simple[wi] == 2 and body_dofnum[wi] == 3:
        inv_m_i = 1.0 / m_i if m_i > types.MJ_MINVAL else 0.0
      elif body_dofnum[wi] > 0:
        inv_m_i = body_invweight0[iw_wid, wi][0]
    mass_out[worldid, gvert] = m_i

    h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
    h2 = h * h
    inv_h = 1.0 / h
    w_norm = 8.0 / (wp.static(wp.pi) * h2 * h)
    dw_norm = 48.0 / (wp.static(wp.pi) * h2 * h2)
    h8 = (h2 * h2) * (h2 * h2)
    rho0 = flex_restdensity[f]

    pi = flexvert_xpos_in[worldid, gvert]
    ci = cell_coord_in[worldid, gvert]
    rho_i = m_i * w_norm
    gx = float(0.0)
    gy = float(0.0)
    gz = float(0.0)
    sum_j = float(0.0)

    for cell_idx in range(27):
      nx = ci[0] + (cell_idx // 9) - 1
      ny = ci[1] + ((cell_idx // 3) % 3) - 1
      nz = ci[2] + (cell_idx % 3) - 1
      nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
      for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
        if sorted_flexid_in[worldid, s] != f:
          continue
        cj = sorted_coord_in[worldid, s]
        if cj[0] != nx or cj[1] != ny or cj[2] != nz:
          continue
        j = sorted_vert_in[worldid, s]
        if j == gvert:
          continue
        diff = pi - sorted_pos_in[worldid, s]
        r2 = wp.dot(diff, diff)
        if r2 >= h2:
          continue
        bj = flex_vertbodyid[j]
        mj = float(0.0)
        inv_m_j = float(0.0)
        if bj >= 0:
          wj = body_weldid[bj]
          mj = body_mass[bm_wid, wj]
          if body_simple[wj] == 2 and body_dofnum[wj] == 3:
            inv_m_j = 1.0 / mj if mj > types.MJ_MINVAL else 0.0
          elif body_dofnum[wj] > 0:
            inv_m_j = body_invweight0[iw_wid, wj][0]
        r = wp.sqrt(r2)
        q = r * inv_h
        rho_i += mj * w_norm * _sph_cubic_w(q)
        if r2 > types.MJ_MINVAL:
          dw = dw_norm * _sph_cubic_neg_dw(q) / r
          gw = dw * diff
          gx += mj * gw[0]
          gy += mj * gw[1]
          gz += mj * gw[2]
          sum_j += inv_m_j * (mj * mj) * wp.dot(gw, gw)

    A_val = inv_m_i * (gx * gx + gy * gy + gz * gz) + sum_j
    A_floor = 1.0e-5 * mref / h8
    if A_val > A_floor:
      inv_dt = 1.0 / dt
      D_out[worldid, gvert] = wp.static(_SPH_PRESSURE_GAMMA) / A_val
      aref_out[worldid, gvert] = (rho_i - rho0) * (inv_dt * inv_dt)
      active_world_out[worldid] = True
    else:
      D_out[worldid, gvert] = 0.0
      aref_out[worldid, gvert] = 0.0

  return kernel


@wp.kernel
def _sph_gather3_kernel(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vertflexid: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  pressure_mref_in: wp.array2d[float],
  vec_in: wp.array2d[float],
  done_in: wp.array[bool],
  # Out:
  x3_out: wp.array2d[wp.vec3],
):
  worldid, gvert = wp.tid()
  if done_in[worldid]:
    return
  f = flex_vertflexid[gvert]
  if pressure_mref_in[worldid, f] <= 0.0:
    x3_out[worldid, gvert] = wp.vec3(0.0, 0.0, 0.0)
    return
  x3_out[worldid, gvert] = support.flex_gather_vert(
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


@cache_kernel
def _sph_mul_j_kernel(sub_aref: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    flex_radius: wp.array[float],
    flex_vertflexid: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    mass_in: wp.array2d[float],
    D_in: wp.array2d[float],
    aref_in: wp.array2d[float],
    x3_in: wp.array2d[wp.vec3],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    done_in: wp.array[bool],
    # Out:
    out: wp.array2d[float],
  ):
    worldid, gvert = wp.tid()
    if done_in[worldid]:
      return
    if vert_valid_in[worldid, gvert] == 0 or D_in[worldid, gvert] <= 0.0:
      out[worldid, gvert] = 0.0
      return

    f = flex_vertflexid[gvert]
    h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
    h2 = h * h
    inv_h = 1.0 / h
    dw_norm = 48.0 / (wp.static(wp.pi) * h2 * h2)
    pi = flexvert_xpos_in[worldid, gvert]
    xi = x3_in[worldid, gvert]
    ci = cell_coord_in[worldid, gvert]

    acc = float(0.0)
    for cell_idx in range(27):
      nx = ci[0] + (cell_idx // 9) - 1
      ny = ci[1] + ((cell_idx // 3) % 3) - 1
      nz = ci[2] + (cell_idx % 3) - 1
      nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
      for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
        if sorted_flexid_in[worldid, s] != f:
          continue
        cj = sorted_coord_in[worldid, s]
        if cj[0] != nx or cj[1] != ny or cj[2] != nz:
          continue
        j = sorted_vert_in[worldid, s]
        if j == gvert:
          continue
        diff = pi - sorted_pos_in[worldid, s]
        r2 = wp.dot(diff, diff)
        if r2 < h2 and r2 > types.MJ_MINVAL:
          r = wp.sqrt(r2)
          dw = dw_norm * _sph_cubic_neg_dw(r * inv_h) / r
          gw = dw * diff
          acc += mass_in[worldid, j] * wp.dot(xi - x3_in[worldid, j], gw)

    if wp.static(sub_aref):
      acc -= aref_in[worldid, gvert]
    out[worldid, gvert] = acc

  return kernel


@wp.kernel
def _sph_sub_inv_dt_jv_kernel(
  # Model:
  opt_timestep: wp.array[float],
  # In:
  D_in: wp.array2d[float],
  Jv_in: wp.array2d[float],
  done_in: wp.array[bool],
  # Out:
  aref_out: wp.array2d[float],
):
  worldid, gvert = wp.tid()
  if done_in[worldid] or D_in[worldid, gvert] <= 0.0:
    return
  dt = opt_timestep[worldid % opt_timestep.shape[0]]
  if dt > types.MJ_MINVAL:
    aref_out[worldid, gvert] -= Jv_in[worldid, gvert] / dt


@cache_kernel
def _sph_mul_jt_add_kernel(nv: int, deterministic: bool = False):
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
    flex_radius: wp.array[float],
    flex_vertflexid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    mass_in: wp.array2d[float],
    force_in: wp.array2d[float],
    cell_coord_in: wp.array2d[wp.vec3i],
    vert_valid_in: wp.array2d[int],
    cell_start_in: wp.array2d[int],
    cell_end_in: wp.array2d[int],
    sorted_vert_in: wp.array2d[int],
    sorted_coord_in: wp.array2d[wp.vec3i],
    sorted_pos_in: wp.array2d[wp.vec3],
    sorted_flexid_in: wp.array2d[int],
    mask: int,
    done_in: wp.array[bool],
    # Out:
    qvec_out: wp.array2d[float],
  ):
    worldid, gvert = wp.tid()
    if done_in[worldid] or vert_valid_in[worldid, gvert] == 0:
      return

    f = flex_vertflexid[gvert]
    h = wp.static(_SPH_SUPPORT_RATIO) * flex_radius[f]
    h2 = h * h
    inv_h = 1.0 / h
    dw_norm = 48.0 / (wp.static(wp.pi) * h2 * h2)
    pi = flexvert_xpos_in[worldid, gvert]
    ci = cell_coord_in[worldid, gvert]
    fi = force_in[worldid, gvert]
    mi = mass_in[worldid, gvert]

    f_world = wp.vec3(0.0, 0.0, 0.0)
    for cell_idx in range(27):
      nx = ci[0] + (cell_idx // 9) - 1
      ny = ci[1] + ((cell_idx // 3) % 3) - 1
      nz = ci[2] + (cell_idx % 3) - 1
      nb = _spatial_hash_bucket(f, nx, ny, nz, mask)
      for s in range(cell_start_in[worldid, nb], cell_end_in[worldid, nb]):
        if sorted_flexid_in[worldid, s] != f:
          continue
        cj = sorted_coord_in[worldid, s]
        if cj[0] != nx or cj[1] != ny or cj[2] != nz:
          continue
        j = sorted_vert_in[worldid, s]
        if j == gvert:
          continue
        diff = pi - sorted_pos_in[worldid, s]
        r2 = wp.dot(diff, diff)
        if r2 < h2 and r2 > types.MJ_MINVAL:
          c = fi * mass_in[worldid, j] + force_in[worldid, j] * mi
          if c == 0.0:
            continue
          r = wp.sqrt(r2)
          dw = dw_norm * _sph_cubic_neg_dw(r * inv_h) / r
          f_world += (c * dw) * diff

    support.flex_scatter_vert(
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
      f_world,
      1.0,
      qvec_out,
    )

  return kernel


def sph_mul_j(
  m: types.Model,
  d: types.Data,
  sph_state: Optional[SphState],
  pressure: PressureContext,
  qvec: wp.array2d[float],
  out: wp.array2d[float],
  done: wp.array[bool],
  sub_aref: bool = False,
):
  """Computes out = J_p @ qvec (minus pressure.aref if sub_aref) for worlds where not done."""
  if sph_state is None or m.nflexvert < 2:
    out.zero_()
    return
  mask = sph_state.cell_start.shape[1] - 1
  wp.launch(
    _sph_gather3_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      sph_state.pressure_mref,
      qvec,
      done,
    ],
    outputs=[pressure.x3],
  )
  wp.launch(
    _sph_mul_j_kernel(sub_aref),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.flex_radius,
      m.flex_vertflexid,
      d.flexvert_xpos,
      pressure.mass,
      pressure.D,
      pressure.aref,
      pressure.x3,
      sph_state.cell_coord,
      sph_state.vert_valid,
      sph_state.cell_start,
      sph_state.cell_end,
      sph_state.sorted_vert,
      sph_state.sorted_coord,
      sph_state.sorted_pos,
      sph_state.sorted_flexid,
      mask,
      done,
    ],
    outputs=[out],
  )


def sph_prepare(
  m: types.Model,
  d: types.Data,
  sph_state: Optional[SphState],
  pressure: PressureContext,
  skip: wp.array | None = None,
):
  """Populates pressure.mass, pressure.D, pressure.aref, and pressure.active_world."""
  pressure.active_world.zero_()
  if sph_state is None or m.nflexvert < 2:
    pressure.D.zero_()
    pressure.aref.zero_()
    return
  mask = sph_state.cell_start.shape[1] - 1
  wp.launch(
    _sph_density_and_diag(skip is not None),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.timestep,
      m.body_weldid,
      m.body_dofnum,
      m.body_simple,
      m.body_mass,
      m.body_invweight0,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_restdensity,
      m.flex_vertflexid,
      d.flexvert_xpos,
      sph_state.pressure_mref,
      sph_state.cell_coord,
      sph_state.vert_valid,
      sph_state.cell_start,
      sph_state.cell_end,
      sph_state.sorted_vert,
      sph_state.sorted_coord,
      sph_state.sorted_pos,
      sph_state.sorted_flexid,
      mask,
      skip if skip is not None else d.nefc,
    ],
    outputs=[pressure.mass, pressure.D, pressure.aref, pressure.active_world],
  )
  # aref -= (J_p @ qvel) / dt (use pressure.Jp as scratch for J_p @ qvel)
  sph_mul_j(m, d, sph_state, pressure, d.qvel, pressure.Jp, pressure.done_prep)
  wp.launch(
    _sph_sub_inv_dt_jv_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[m.opt.timestep, pressure.D, pressure.Jp, pressure.done_prep],
    outputs=[pressure.aref],
  )


def sph_mul_jt_add(
  m: types.Model,
  d: types.Data,
  sph_state: Optional[SphState],
  pressure: PressureContext,
  force: wp.array2d[float],
  qvec_out: wp.array2d[float],
  done: wp.array[bool],
):
  """Accumulates +J_p^T @ force into qvec_out for worlds where not done."""
  if sph_state is None or m.nflexvert < 2:
    return
  mask = sph_state.cell_start.shape[1] - 1
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  wp.launch(
    _sph_mul_jt_add_kernel(m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_simple,
      m.dof_parentid,
      m.flex_vertbodyid,
      m.flex_radius,
      m.flex_vertflexid,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
      pressure.mass,
      force,
      sph_state.cell_coord,
      sph_state.vert_valid,
      sph_state.cell_start,
      sph_state.cell_end,
      sph_state.sorted_vert,
      sph_state.sorted_coord,
      sph_state.sorted_pos,
      sph_state.sorted_flexid,
      mask,
      done,
    ],
    outputs=[qvec_out],
  )
