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

"""Core collision types and utilities shared across collision modules."""

import dataclasses
from typing import Any, Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import upper_trid_index
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINMU
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import FricMix
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import SolMix
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


def speculative_enabled(m: Model) -> bool:
  """Return True when speculative contacts are enabled on the model."""
  return bool(m.opt.enableflags & EnableBit.SPECULATIVE) and not bool(m.opt.disableflags & DisableBit.NATIVECCD)


@wp.struct
class Geom:
  """Geom properties for pairwise collision detection.

  Bundles a geometry's pose, size, surface normal, and mesh topology data into
  a single struct that can be passed to Warp collision kernels.
  """

  pos: wp.vec3
  rot: wp.mat33
  normal: wp.vec3
  size: wp.vec3
  margin: float
  polyvert: mat63
  vertadr: int
  vertnum: int
  vert: wp.array[wp.vec3]
  graphadr: int
  graph: wp.array[int]
  graphvert: wp.array[wp.vec3]
  hullvertadr: int
  dataid: int
  extrema: wp.array2d[int]
  hullblk: wp.array[wp.vec2i]
  hulledge_vert: wp.array[vec12]
  hulledge_id: wp.array[wp.vec4i]
  mesh_polynum: int
  mesh_polyadr: int
  mesh_polynormal: wp.array[wp.vec3]
  mesh_polyvertadr: wp.array[int]
  mesh_polyvertnum: wp.array[int]
  mesh_polyvert: wp.array[int]
  mesh_polymapadr: wp.array[int]
  mesh_polymapnum: wp.array[int]
  mesh_polymap: wp.array[int]
  index: int


@wp.func
def mesh_extrema_index(local_dir: wp.vec3) -> int:
  """Returns the 3x3x3 grid index closest to local_dir."""
  cx = wp.where(local_dir[0] > 0.4, 2, wp.where(local_dir[0] < -0.4, 0, 1))
  cy = wp.where(local_dir[1] > 0.4, 2, wp.where(local_dir[1] < -0.4, 0, 1))
  cz = wp.where(local_dir[2] > 0.4, 2, wp.where(local_dir[2] < -0.4, 0, 1))
  return cx * 9 + cy * 3 + cz


@wp.func
def mesh_outline_support(geom: Geom, local_dir: wp.vec3, vertid: int) -> int:
  """Returns the mesh support vertex, moved off the interior of a merged polygon.

  A support vertex interior to a polygon merged from nearly coplanar faces (mapped to a single
  polygon but not on its outline) is not part of the polygonal geometry: it is replaced with the
  polygon outline vertex furthest along local_dir, which is the exact support with the polygon flat.
  """
  if geom.mesh_polynum <= 0:
    return vertid
  if geom.mesh_polymapnum[geom.vertadr + vertid] != 1:
    return vertid
  poly = geom.mesh_polymap[geom.mesh_polymapadr[geom.vertadr + vertid]]
  adr = geom.mesh_polyvertadr[geom.mesh_polyadr + poly]
  noutline = geom.mesh_polyvertnum[geom.mesh_polyadr + poly]

  best = vertid
  max_dist = float(-MJ_MAXVAL)
  for i in range(noutline):
    v = geom.mesh_polyvert[adr + i]
    # vertex on the outline: not interior
    if v == vertid:
      return vertid
    dist = wp.dot(local_dir, geom.vert[geom.vertadr + v])
    if dist > max_dist:
      max_dist = dist
      best = v
  return best


@wp.func
def hillclimb_hull(geom: Geom, local_dir: wp.vec3, imax: int) -> int:
  """Returns the local id of the hull vertex furthest along local_dir, starting from imax.

  Walks 4-wide SoA neighbor blocks (x0..3, y0..3, z0..3) using edge differences relative to
  the current vertex so float32 dot-product rounding ties do not stall on near-coincident
  vertices. Tail lanes repeat the owner vertex (zero edge difference), which never beats
  best_delta. Bounded by numvert steps to guarantee termination on rounding cycles.
  """
  numvert = geom.graph[geom.graphadr]
  vc = geom.graphvert[geom.vertadr + imax]
  for _ in range(numvert):
    prev = imax
    best_delta = float(0.0)
    blk = geom.hullblk[geom.hullvertadr + prev]
    for b in range(blk[0], blk[1]):
      ev = geom.hulledge_vert[b]
      # keep the vec4i load hoisted; indexing hulledge_id[b][k] inside the branch spills heavily
      ids = geom.hulledge_id[b]
      for k in range(4):
        delta = wp.dot(local_dir, wp.vec3(ev[k], ev[4 + k], ev[8 + k]) - vc)
        if delta > best_delta:
          best_delta = delta
          imax = ids[k]
    if imax == prev:
      break
    vc = geom.graphvert[geom.vertadr + imax]
  return imax


@wp.func
def make_gjk_geom(
  # Model:
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_graphadr: wp.array[int],
  mesh_hullvertadr: wp.array[int],
  mesh_extrema: wp.array2d[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_graph: wp.array[int],
  mesh_hullblk: wp.array[wp.vec2i],
  mesh_hulledge_vert: wp.array[vec12],
  mesh_hulledge_id: wp.array[wp.vec4i],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  mesh_polymapadr: wp.array[int],
  mesh_polymapnum: wp.array[int],
  mesh_polymap: wp.array[int],
  mesh_graphvert: wp.array[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  geomtype: int,
  geomid: int,
  worldid: int,
) -> Geom:
  """Build a Geom struct populated with pose, size, and mesh GJK support fields."""
  geom = Geom()
  geom.pos = geom_xpos_in[worldid, geomid]
  geom.rot = quat_to_mat(geom_xquat_in[worldid, geomid])
  # z-axis of the rotation matrix, used as the surface normal for plane collisions
  geom.normal = geom.rot[:, 2]
  geom.size = geom_size[worldid % geom_size.shape[0], geomid]
  geom.margin = 0.0
  geom.index = -1

  if geomtype == GeomType.MESH:
    dataid = geom_dataid[worldid % geom_dataid.shape[0], geomid]
    geom.dataid = dataid
    geom.vertadr = wp.where(dataid >= 0, mesh_vertadr[dataid], -1)
    geom.vertnum = wp.where(dataid >= 0, mesh_vertnum[dataid], -1)
    geom.graphadr = wp.where(dataid >= 0, mesh_graphadr[dataid], -1)
    geom.hullvertadr = wp.where(dataid >= 0, mesh_hullvertadr[dataid], -1)
    geom.extrema = mesh_extrema
    geom.vert = mesh_vert
    geom.graph = mesh_graph
    geom.hullblk = mesh_hullblk
    geom.hulledge_vert = mesh_hulledge_vert
    geom.hulledge_id = mesh_hulledge_id
    geom.mesh_polynum = wp.where(dataid >= 0, mesh_polynum[dataid], -1)
    geom.mesh_polyadr = wp.where(dataid >= 0, mesh_polyadr[dataid], -1)
    geom.mesh_polyvertadr = mesh_polyvertadr
    geom.mesh_polyvertnum = mesh_polyvertnum
    geom.mesh_polyvert = mesh_polyvert
    geom.mesh_polymapadr = mesh_polymapadr
    geom.mesh_polymapnum = mesh_polymapnum
    geom.mesh_polymap = mesh_polymap
    geom.graphvert = mesh_graphvert

  return geom


@wp.func
def geom_collision_pair_from_types(
  # Model:
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_graphadr: wp.array[int],
  mesh_hullvertadr: wp.array[int],
  mesh_extrema: wp.array2d[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_graph: wp.array[int],
  mesh_hullblk: wp.array[wp.vec2i],
  mesh_hulledge_vert: wp.array[vec12],
  mesh_hulledge_id: wp.array[wp.vec4i],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  mesh_polymapadr: wp.array[int],
  mesh_polymapnum: wp.array[int],
  mesh_polymap: wp.array[int],
  mesh_graphvert: wp.array[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  geom_type1: int,
  geom_type2: int,
  geoms: wp.vec2i,
  worldid: int,
) -> Tuple[Geom, Geom]:
  g1 = geoms[0]
  g2 = geoms[1]

  geom1 = make_gjk_geom(
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_vertnum,
    mesh_graphadr,
    mesh_hullvertadr,
    mesh_extrema,
    mesh_vert,
    mesh_graph,
    mesh_hullblk,
    mesh_hulledge_vert,
    mesh_hulledge_id,
    mesh_polynum,
    mesh_polyadr,
    mesh_polyvertadr,
    mesh_polyvertnum,
    mesh_polyvert,
    mesh_polymapadr,
    mesh_polymapnum,
    mesh_polymap,
    mesh_graphvert,
    geom_xpos_in,
    geom_xquat_in,
    geom_type1,
    g1,
    worldid,
  )
  geom2 = make_gjk_geom(
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_vertnum,
    mesh_graphadr,
    mesh_hullvertadr,
    mesh_extrema,
    mesh_vert,
    mesh_graph,
    mesh_hullblk,
    mesh_hulledge_vert,
    mesh_hulledge_id,
    mesh_polynum,
    mesh_polyadr,
    mesh_polyvertadr,
    mesh_polyvertnum,
    mesh_polyvert,
    mesh_polymapadr,
    mesh_polymapnum,
    mesh_polymap,
    mesh_graphvert,
    geom_xpos_in,
    geom_xquat_in,
    geom_type2,
    g2,
    worldid,
  )

  if geom_type1 == GeomType.MESH:
    geom1.mesh_polynormal = mesh_polynormal

  if geom_type2 == GeomType.MESH:
    geom2.mesh_polynormal = mesh_polynormal

  return geom1, geom2


@wp.func
def geom_collision_pair(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_graphadr: wp.array[int],
  mesh_hullvertadr: wp.array[int],
  mesh_extrema: wp.array2d[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_graph: wp.array[int],
  mesh_hullblk: wp.array[wp.vec2i],
  mesh_hulledge_vert: wp.array[vec12],
  mesh_hulledge_id: wp.array[wp.vec4i],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  mesh_polymapadr: wp.array[int],
  mesh_polymapnum: wp.array[int],
  mesh_polymap: wp.array[int],
  mesh_graphvert: wp.array[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  geoms: wp.vec2i,
  worldid: int,
) -> Tuple[Geom, Geom]:
  return geom_collision_pair_from_types(
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_vertnum,
    mesh_graphadr,
    mesh_hullvertadr,
    mesh_extrema,
    mesh_vert,
    mesh_graph,
    mesh_hullblk,
    mesh_hulledge_vert,
    mesh_hulledge_id,
    mesh_polynum,
    mesh_polyadr,
    mesh_polynormal,
    mesh_polyvertadr,
    mesh_polyvertnum,
    mesh_polyvert,
    mesh_polymapadr,
    mesh_polymapnum,
    mesh_polymap,
    mesh_graphvert,
    geom_xpos_in,
    geom_xquat_in,
    geom_type[geoms[0]],
    geom_type[geoms[1]],
    geoms,
    worldid,
  )


@wp.func
def write_contact_entry(
  # Data in:
  naconmax_in: int,
  # In:
  id_: int,
  dist_in: float,
  pos_in: wp.vec3,
  frame_in: wp.mat33,
  margin_in: float,
  condim_in: int,
  friction_in: vec5,
  solref_in: wp.vec2,
  solreffriction_in: wp.vec2,
  solimp_in: vec5,
  adhesion_in: float,
  geoms_in: wp.vec2i,
  worldid_in: int,
  ctype_in: int,
  # Data out:
  contact_dist_out: wp.array[float],
  contact_pos_out: wp.array[wp.vec3],
  contact_frame_out: wp.array[wp.mat33],
  contact_includemargin_out: wp.array[float],
  contact_friction_out: wp.array[vec5],
  contact_solref_out: wp.array[wp.vec2],
  contact_solreffriction_out: wp.array[wp.vec2],
  contact_solimp_out: wp.array[vec5],
  contact_dim_out: wp.array[int],
  contact_geom_out: wp.array[wp.vec2i],
  contact_efc_address_out: wp.array2d[int],
  contact_worldid_out: wp.array[int],
  contact_type_out: wp.array[int],
  contact_geomcollisionid_out: wp.array[int],
  contact_adhesion_out: wp.array[float],
  nacon_out: wp.array[int],
) -> bool:
  """Atomically allocate and write a contact entry. Returns True if within naconmax."""
  cid = wp.atomic_add(nacon_out, 0, 1)  # kernel_analyzer: ignore[atomic]
  if cid < naconmax_in:
    contact_dist_out[cid] = dist_in
    contact_pos_out[cid] = pos_in
    contact_frame_out[cid] = frame_in
    contact_geom_out[cid] = geoms_in
    contact_worldid_out[cid] = worldid_in
    contact_includemargin_out[cid] = margin_in
    contact_dim_out[cid] = condim_in
    contact_friction_out[cid] = friction_in
    contact_solref_out[cid] = solref_in
    contact_solreffriction_out[cid] = solreffriction_in
    contact_solimp_out[cid] = solimp_in
    contact_adhesion_out[cid] = adhesion_in
    contact_type_out[cid] = ctype_in
    contact_geomcollisionid_out[cid] = id_
    for i in range(contact_efc_address_out.shape[1]):
      contact_efc_address_out[cid, i] = -1
    return True
  return False


@wp.func
def write_contact(
  # Data in:
  naconmax_in: int,
  # In:
  id_: int,
  dist_in: float,
  pos_in: wp.vec3,
  frame_in: wp.mat33,
  margin_in: float,
  gap_in: float,
  condim_in: int,
  friction_in: vec5,
  solref_in: wp.vec2,
  solreffriction_in: wp.vec2,
  solimp_in: vec5,
  adhesion_in: float,
  geoms_in: wp.vec2i,
  pairid_in: wp.vec2i,
  worldid_in: int,
  # Data out:
  contact_dist_out: wp.array[float],
  contact_pos_out: wp.array[wp.vec3],
  contact_frame_out: wp.array[wp.mat33],
  contact_includemargin_out: wp.array[float],
  contact_friction_out: wp.array[vec5],
  contact_solref_out: wp.array[wp.vec2],
  contact_solreffriction_out: wp.array[wp.vec2],
  contact_solimp_out: wp.array[vec5],
  contact_dim_out: wp.array[int],
  contact_geom_out: wp.array[wp.vec2i],
  contact_efc_address_out: wp.array2d[int],
  contact_worldid_out: wp.array[int],
  contact_type_out: wp.array[int],
  contact_geomcollisionid_out: wp.array[int],
  contact_adhesion_out: wp.array[float],
  nacon_out: wp.array[int],
) -> int:
  """Atomically write a detected contact into the contact output arrays.

  Returns 1 if the contact is active (dist < margin or in-gap adhesive), 0 otherwise.
  """
  active = (dist_in < margin_in) or ((adhesion_in != 0.0) and (dist_in < margin_in + gap_in))
  detected = dist_in < margin_in + gap_in
  condim = wp.where((adhesion_in != 0.0) and (dist_in >= margin_in), 1, condim_in)

  # skip contact and no collision sensor
  if (pairid_in[0] == -2 or not detected) and pairid_in[1] == -1:
    return 0

  contact_type = 0

  if pairid_in[0] >= -1 and detected:
    contact_type |= ContactType.CONSTRAINT

  if pairid_in[1] >= 0:
    contact_type |= ContactType.SENSOR

  wrote = write_contact_entry(
    naconmax_in,
    id_,
    dist_in,
    pos_in,
    frame_in,
    margin_in,
    condim,
    friction_in,
    solref_in,
    solreffriction_in,
    solimp_in,
    adhesion_in,
    geoms_in,
    worldid_in,
    contact_type,
    contact_dist_out,
    contact_pos_out,
    contact_frame_out,
    contact_includemargin_out,
    contact_friction_out,
    contact_solref_out,
    contact_solreffriction_out,
    contact_solimp_out,
    contact_dim_out,
    contact_geom_out,
    contact_efc_address_out,
    contact_worldid_out,
    contact_type_out,
    contact_geomcollisionid_out,
    contact_adhesion_out,
    nacon_out,
  )
  if wrote:
    return int(active)
  return 0


@wp.func
def contact_margin(
  # Model:
  geom_margin: wp.array2d[float],
  pair_margin: wp.array2d[float],
  # In:
  geoms: wp.vec2i,
  pairid: int,
  worldid: int,
) -> float:
  """Resolve effective contact margin for a geom pair."""
  if pairid > -1:
    return pair_margin[worldid % pair_margin.shape[0], pairid]
  margin_id = worldid % geom_margin.shape[0]
  return geom_margin[margin_id, geoms[0]] + geom_margin[margin_id, geoms[1]]


@wp.func
def contact_margin_gap(
  # Model:
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  # In:
  geoms: wp.vec2i,
  pairid: int,
  worldid: int,
) -> Tuple[float, float]:
  margin = contact_margin(geom_margin, pair_margin, geoms, pairid, worldid)
  if pairid > -1:
    gap = pair_gap[worldid % pair_gap.shape[0], pairid]
  else:
    gap_id = worldid % geom_gap.shape[0]
    gap = geom_gap[gap_id, geoms[0]] + geom_gap[gap_id, geoms[1]]

  return margin, gap


@wp.func
def mix_friction(
  # In:
  f1: wp.vec3,
  f2: wp.vec3,
  fricmix: int,
) -> wp.vec3:
  """Combine two 3D friction vectors (slide, spin, roll) using the fricmix rule."""
  if fricmix == int(FricMix.GEOMETRIC.value):
    return wp.vec3(
      wp.sqrt(wp.max(0.0, f1[0]) * wp.max(0.0, f2[0])),
      wp.sqrt(wp.max(0.0, f1[1]) * wp.max(0.0, f2[1])),
      wp.sqrt(wp.max(0.0, f1[2]) * wp.max(0.0, f2[2])),
    )
  if fricmix == int(FricMix.MIN.value):
    return wp.min(f1, f2)
  return wp.max(f1, f2)


@wp.func
def mix_solref(
  # In:
  solref1: wp.vec2,
  solref2: wp.vec2,
  solmix: int,
) -> wp.vec2:
  """Mix contact solver reference parameters according to solmix rule."""
  r10 = solref1[0]
  r11 = solref1[1]
  r20 = solref2[0]
  r21 = solref2[1]

  if solmix == int(SolMix.SERIES.value):
    std1 = r10 > 0.0 and r11 > 0.0
    std2 = r20 > 0.0 and r21 > 0.0
    dir1 = r10 <= 0.0 and r11 <= 0.0
    dir2 = r20 <= 0.0 and r21 <= 0.0

    if (std1 or dir1) and (std2 or dir2):
      k1_zero = dir1 and r10 == 0.0
      k2_zero = dir2 and r20 == 0.0
      if k1_zero or k2_zero:
        b = float(0.0)
        if k1_zero and k2_zero:
          b1 = -r11
          b2 = -r21
          if b1 > 0.0 and b2 > 0.0:
            lo = wp.min(b1, b2)
            hi = wp.max(b1, b2)
            b = lo / (0.5 * (1.0 + lo / hi))
        elif k1_zero:
          b = -r11
        else:
          b = -r21
        return wp.vec2(0.0, wp.where(b > 0.0, -b, 0.0))

      s1 = float(0.0)
      z1 = float(0.0)
      if std1:
        s1 = r10 * r11
        z1 = r11
      else:
        s1 = 1.0 / wp.sqrt(-r10)
        z1 = 0.5 * (-r11) * s1

      s2 = float(0.0)
      z2 = float(0.0)
      if std2:
        s2 = r20 * r21
        z2 = r21
      else:
        s2 = 1.0 / wp.sqrt(-r20)
        z2 = 0.5 * (-r21) * s2

      smax = wp.max(s1, s2)
      if smax > 0.0:
        u1 = s1 / smax
        u2 = s2 / smax
        c1 = u1 * u1
        c2 = u2 * u2
        csum = c1 + c2
        zeta = (c1 * z1 + c2 * z2) / csum
        s = smax * wp.sqrt(0.5 * csum)
        if std1 and std2:
          return wp.vec2(s / zeta, zeta)
        inv_s = 1.0 / s
        b = 2.0 * inv_s * zeta
        return wp.vec2(-(inv_s * inv_s), wp.where(b > 0.0, -b, 0.0))

  if r10 > 0.0 and r20 > 0.0:
    return 0.5 * (solref1 + solref2)
  return wp.min(solref1, solref2)


@wp.func
def mix_solimp(
  # In:
  solimp1: vec5,
  solimp2: vec5,
  solmix: int,
) -> vec5:
  """Mix contact solver impedance parameters according to solmix rule."""
  if solmix == int(SolMix.SERIES.value):
    d0 = float(0.0)
    if solimp1[0] > 0.0 and solimp2[0] > 0.0:
      lo0 = wp.min(solimp1[0], solimp2[0])
      hi0 = wp.max(solimp1[0], solimp2[0])
      d0 = lo0 / (0.5 * (1.0 + lo0 / hi0))

    dw = float(0.0)
    if solimp1[1] > 0.0 and solimp2[1] > 0.0:
      lo1 = wp.min(solimp1[1], solimp2[1])
      hi1 = wp.max(solimp1[1], solimp2[1])
      dw = lo1 / (0.5 * (1.0 + lo1 / hi1))

    return vec5(
      d0,
      dw,
      0.5 * (solimp1[2] + solimp2[2]),
      0.5 * (solimp1[3] + solimp2[3]),
      0.5 * (solimp1[4] + solimp2[4]),
    )

  return 0.5 * (solimp1 + solimp2)


@wp.func
def contact_material_params(
  # Model:
  opt_fricmix: int,
  opt_solmix: int,
  geom_condim: wp.array[int],
  geom_priority: wp.array[int],
  geom_solref: wp.array2d[wp.vec2],
  geom_solimp: wp.array2d[vec5],
  geom_friction: wp.array2d[wp.vec3],
  geom_adhesion: wp.array2d[float],
  pair_dim: wp.array[int],
  pair_solref: wp.array2d[wp.vec2],
  pair_solreffriction: wp.array2d[wp.vec2],
  pair_solimp: wp.array2d[vec5],
  pair_adhesion: wp.array2d[float],
  pair_friction: wp.array2d[vec5],
  # In:
  geoms: wp.vec2i,
  pairid: int,
  worldid: int,
):
  if pairid > -1:
    condim = pair_dim[pairid]
    solref = pair_solref[worldid % pair_solref.shape[0], pairid]
    solreffriction = pair_solreffriction[worldid % pair_solreffriction.shape[0], pairid]
    solimp = pair_solimp[worldid % pair_solimp.shape[0], pairid]
    friction = pair_friction[worldid % pair_friction.shape[0], pairid]
    adhesion = pair_adhesion[worldid % pair_adhesion.shape[0], pairid]
  else:
    g1 = geoms[0]
    g2 = geoms[1]
    solref_id = worldid % geom_solref.shape[0]
    solimp_id = worldid % geom_solimp.shape[0]
    friction_id = worldid % geom_friction.shape[0]
    adhesion_id = worldid % geom_adhesion.shape[0]

    p1 = geom_priority[g1]
    p2 = geom_priority[g2]
    if p1 > p2:
      condim = geom_condim[g1]
      solref = geom_solref[solref_id, g1]
      solimp = geom_solimp[solimp_id, g1]
      mix_geom_friction = geom_friction[friction_id, g1]
      adhesion = geom_adhesion[adhesion_id, g1]
    elif p2 > p1:
      condim = geom_condim[g2]
      solref = geom_solref[solref_id, g2]
      solimp = geom_solimp[solimp_id, g2]
      mix_geom_friction = geom_friction[friction_id, g2]
      adhesion = geom_adhesion[adhesion_id, g2]
    else:
      condim = wp.max(geom_condim[g1], geom_condim[g2])
      mix_geom_friction = mix_friction(
        geom_friction[friction_id, g1],
        geom_friction[friction_id, g2],
        opt_fricmix,
      )
      adhesion = geom_adhesion[adhesion_id, g1] + geom_adhesion[adhesion_id, g2]
      solref = mix_solref(geom_solref[solref_id, g1], geom_solref[solref_id, g2], opt_solmix)
      solimp = mix_solimp(geom_solimp[solimp_id, g1], geom_solimp[solimp_id, g2], opt_solmix)

    friction = vec5(
      mix_geom_friction[0],
      mix_geom_friction[0],
      mix_geom_friction[1],
      mix_geom_friction[2],
      mix_geom_friction[2],
    )
    solreffriction = wp.vec2(0.0, 0.0)

  friction = vec5(
    wp.max(MJ_MINMU, friction[0]),
    wp.max(MJ_MINMU, friction[1]),
    wp.max(MJ_MINMU, friction[2]),
    wp.max(MJ_MINMU, friction[3]),
    wp.max(MJ_MINMU, friction[4]),
  )

  return condim, friction, solref, solreffriction, solimp, adhesion


# TODO(team): early return if collision sensor but no contact
@wp.func
def contact_params(
  # Model:
  opt_fricmix: int,
  opt_solmix: int,
  geom_condim: wp.array[int],
  geom_priority: wp.array[int],
  geom_solref: wp.array2d[wp.vec2],
  geom_solimp: wp.array2d[vec5],
  geom_friction: wp.array2d[wp.vec3],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  geom_adhesion: wp.array2d[float],
  pair_dim: wp.array[int],
  pair_solref: wp.array2d[wp.vec2],
  pair_solreffriction: wp.array2d[wp.vec2],
  pair_solimp: wp.array2d[vec5],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  pair_adhesion: wp.array2d[float],
  pair_friction: wp.array2d[vec5],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  cid: int,
  worldid: int,
):
  """Resolve contact parameters for a collision pair.

  Uses explicit pair overrides when available, otherwise mixes geom-level
  properties by priority.
  """
  geoms = collision_pair_in[cid]
  pairid = collision_pairid_in[cid][0]

  margin, gap = contact_margin_gap(geom_margin, geom_gap, pair_margin, pair_gap, geoms, pairid, worldid)
  condim, friction, solref, solreffriction, solimp, adhesion = contact_material_params(
    opt_fricmix,
    opt_solmix,
    geom_condim,
    geom_priority,
    geom_solref,
    geom_solimp,
    geom_friction,
    geom_adhesion,
    pair_dim,
    pair_solref,
    pair_solreffriction,
    pair_solimp,
    pair_adhesion,
    pair_friction,
    geoms,
    pairid,
    worldid,
  )

  return geoms, margin, gap, condim, friction, solref, solreffriction, solimp, adhesion


@dataclasses.dataclass
class FlexWorkspace:
  """GPU workspace buffers for flex collision detection, EPA CCD, and contact filtering."""

  # Candidate buffers
  dist: wp.array
  pos: wp.array
  nrm: wp.array
  geom: wp.array
  flex: wp.array
  elem: wp.array
  vert: wp.array
  worldid: wp.array
  ncand: wp.array

  # Filtering & FPS buffers
  filter_key: wp.array
  filter_val: wp.array
  cand_active: wp.array

  # Rod box buffers
  rod_box: wp.array
  rod_box_pos: wp.array
  rod_box_mat: wp.array
  rod_box_size: wp.array

  # EPA Narrowphase buffers
  epa_vert: wp.array
  epa_vert_index: wp.array
  epa_face: wp.array
  epa_pr: wp.array
  epa_norm2: wp.array
  epa_horizon: wp.array

  # Optional FPS, CCD, vertex-claim, BVH, and sleep buffers
  cand_active_sorted: wp.array | None = None
  flex_group_bounds: wp.array | None = None
  flex_fps_min_dist: wp.array | None = None
  flex_num_groups: wp.array | None = None
  nccd: wp.array | None = None
  nthread: int = 0  # the EPA kernels' threads when they stride with a row each, else 0
  vert_claim_key: wp.array | None = None
  vert_claim_win: wp.array | None = None
  cand_claim_slot: wp.array | None = None
  claim_mask: int = 0
  bvh_lower: wp.array | None = None
  bvh_upper: wp.array | None = None
  workspace_verts: wp.array | None = None
  bodyflex_awake: wp.array | None = None


@dataclasses.dataclass
class CollisionContext:
  """Collision driver intermediate arrays.

  The EPA and multiccd scratch has fewer than naccdmax rows when the CCD kernel has fewer threads,
  see collision_convex.prepare_convex_context.

  Attributes:
    collision_pair: collision pairs from broadphase (naconmax, 2)
    collision_pairid: ids from broadphase           (naconmax, 2)
    collision_worldid: collision world ids          (naconmax,)
    ncollision_inc: incremental pass pair count     (1,)
    woke: wake flag for incremental collision pass  (1,)
    awake_prev: body awake snapshot before wake     (nworld, nbody)
    sap_sort_index: sorted geom indices from the first SAP pass
                    (nworld, ngeom) or (2 * nworld, ngeom)
    sap_cumulative_sum: sweep work prefix sum       (nworld * ngeom,)
    nsdf: SDF collision candidate count             (1,)
    sdf_collisionid: SDF candidate collision ids    (max_sdf_pairs,)
    sdf_nseed: SDF raw seed counts (2 per pair)     (2 * max_sdf_pairs,)
    sdf_seed_pos: SDF seed world positions          (seed_cap,)
    sdf_seed_normal: SDF seed world normals         (seed_cap,)
    sdf_seed_dist: SDF seed signed distances        (seed_cap,)
    sdf_seed_xsrc: SDF seed local source points     (seed_cap,)
    sdf_seed_nsrc: SDF seed local source normals    (seed_cap,)
    sdf_seed_h: SDF seed local patch spacing        (seed_cap,)
    sdf_seed_mind2: SDF FPS min-distance scratch    (seed_cap,)
    sdf_total_cand: SDF flat polish pool count      (1,)
    sdf_cand_start: SDF polish slice start per pair (max_sdf_pairs,)
    sdf_ncand: SDF polish candidate count per pair  (max_sdf_pairs,)
    sdf_cand_idx: SDF polish candidate seed indices (cand_cap,)
    sdf_cand_pair: SDF owning pair per polish cand  (cand_cap,)
    nccd: CCD collider count per geom pair type     (ngeom_types * (ngeom_types + 1) // 2,)
    epa_vert: vertices in EPA polytope              (naccdmax, 10 + 2 * epa_iterations)
    epa_vert_index: vertex indices in EPA polytope  (naccdmax, 10 + 2 * epa_iterations)
    epa_face: polytope faces (three indices)        (naccdmax, 6 + MJ_MAX_EPAFACES * epa_iterations)
    epa_pr: projection of origin on polytope faces  (naccdmax, 6 + MJ_MAX_EPAFACES * epa_iterations)
    epa_norm2: epa_pr * epa_pr                      (naccdmax, 6 + MJ_MAX_EPAFACES * epa_iterations)
    epa_horizon: index pair (i, j) of horizon edges (naccdmax, MJ_MAX_EPAHORIZON)
    multiccd_polygon: clipped contact surface       (naccdmax, 2 * npolygonmax)
    multiccd_clipped: clipped contact surface (tmp) (naccdmax, 2 * npolygonmax)
    multiccd_pnormal: clipping polygon plane normal (naccdmax, npolygonmax)
    multiccd_pdist: clipping polygon plane distance (naccdmax, npolygonmax)
    multiccd_idx1: normal index candidates (Geom 1) (naccdmax, nmeshdegmax)
    multiccd_idx2: normal index candidates (Geom 2) (naccdmax, nmeshdegmax)
    multiccd_n1: normal candidates (Geom 1)         (naccdmax, nmeshdegmax)
    multiccd_n2: normal candidates (Geom 2)         (naccdmax, nmeshdegmax)
    multiccd_edge: edge direction candidates        (naccdmax, nmeshdegmax)
    multiccd_endvert: edge vertices candidates      (naccdmax, nmeshdegmax)
    multiccd_face1: contact face                    (naccdmax, npolygonmax)
    multiccd_face2: contact face                    (naccdmax, npolygonmax)
    geom_dx: per-geom step linear displacement      (nworld, ngeom)
    geom_dw: per-geom step angular displacement     (nworld, ngeom)
    geom_sweep: per-geom step surface sweep bound   (nworld, ngeom)
    spec_pair_table: open-addressed pair hash table (table_size,)
    spec_fast_cid: compacted fast broadphase pairs  (naconmax,)
    spec_pair_state: per-pair speculative state     (naconmax,)
    spec_state: speculative pass counters           (5,)
    spec_hit_meta: (cid, nx) per hitting fast pair  (naconmax,)
    spec_hit_normal: contact normal per hit pair    (naconmax,)
    spec_hit_params: (margin, t, closing_dist)      (naconmax,)
    spec_hit_x1_0: geom 1 initial-pose witnesses    (naconmax, 4)
    spec_hit_x1_t: geom 1 TOI-pose witnesses        (naconmax, 4)
    spec_hit_x2_0: geom 2 initial-pose witnesses    (naconmax, 4)
    spec_hit_x2_t: geom 2 TOI-pose witnesses        (naconmax, 4)
    sensor_collision_due: per-world due mask        (nworld,)
    packed_candidate_indices: broadphase ids by pair type (naconmax,)
    bucket_offsets: CSR offsets into packed candidates    (npairtype + 1,)
    epa_collisionid: queued broadphase collision ids      (naccdmax,)
    epa_meta: (needs_epa, dim, index1, index2) per pair   (naccdmax,)
    epa_dist: GJK distance per queued pair                (naccdmax,)
    epa_x1: GJK witness 1 per queued pair                 (naccdmax,)
    epa_x2: GJK witness 2 per queued pair                 (naccdmax,)
    epa_simplex1: GJK simplex vertices on geom 1          (4, naccdmax)
    epa_simplex2: GJK simplex vertices on geom 2          (4, naccdmax)
    epa_simplex_index1: simplex vertex indices on geom 1  (naccdmax,)
    epa_simplex_index2: simplex vertex indices on geom 2  (naccdmax,)
    hf_counts: heightfield [hit, active pair] counters    (2,)
    hf_hit_next: next hit index in per-pair linked list   (nhitmax,)
    hf_hit_prism: hitting prism id (r * nc + c) * 2 + tri (nhitmax,)
    hf_hit_dist: inflated GJK/EPA distance per prism hit  (nhitmax,)
    hf_hit_w1: hfield-local witness on prism per hit      (nhitmax,)
    hf_hit_w2: hfield-local witness on geom 2 per hit     (nhitmax,)
    hf_hit_v1: packed prism feature flag & vertex ids     (nhitmax,)
    hf_hit_v2: geom 2 simplex vertex indices per hit      (nhitmax,) or (0,)
    hf_pair_cid: active heightfield broadphase pair ids   (naccdmax,)
    hf_pair_ccdid: active heightfield CCD scratch ids     (naccdmax,)
    hf_pair_head: head hit index per active hfield pair   (naccdmax,)
    flex_ws: pre-allocated flex collision scratch buffers (or None)
  """

  collision_pair: wp.array
  collision_pairid: wp.array
  collision_worldid: wp.array
  ncollision_inc: wp.array = None
  woke: wp.array = None
  awake_prev: wp.array = None
  sap_sort_index: wp.array = None
  sap_cumulative_sum: wp.array = None
  nsdf: wp.array = None
  sdf_collisionid: wp.array = None
  sdf_nseed: wp.array = None
  sdf_seed_pos: wp.array = None
  sdf_seed_normal: wp.array = None
  sdf_seed_dist: wp.array = None
  sdf_seed_xsrc: wp.array = None
  sdf_seed_nsrc: wp.array = None
  sdf_seed_h: wp.array = None
  sdf_seed_mind2: wp.array = None
  sdf_total_cand: wp.array = None
  sdf_cand_start: wp.array = None
  sdf_ncand: wp.array = None
  sdf_cand_idx: wp.array = None
  sdf_cand_pair: wp.array = None
  nccd: wp.array = None
  epa_vert: wp.array = None
  epa_vert_index: wp.array = None
  epa_face: wp.array = None
  epa_pr: wp.array = None
  epa_norm2: wp.array = None
  epa_horizon: wp.array = None
  multiccd_polygon: wp.array = None
  multiccd_clipped: wp.array = None
  multiccd_pnormal: wp.array = None
  multiccd_pdist: wp.array = None
  multiccd_idx1: wp.array = None
  multiccd_idx2: wp.array = None
  multiccd_n1: wp.array = None
  multiccd_n2: wp.array = None
  multiccd_edge: wp.array = None
  multiccd_endvert: wp.array = None
  multiccd_face1: wp.array = None
  multiccd_face2: wp.array = None
  geom_dx: wp.array = None
  geom_dw: wp.array = None
  geom_sweep: wp.array = None
  spec_pair_table: wp.array = None
  spec_fast_cid: wp.array = None
  spec_pair_state: wp.array = None
  spec_state: wp.array = None
  spec_hit_meta: wp.array = None
  spec_hit_normal: wp.array = None
  spec_hit_params: wp.array = None
  spec_hit_x1_0: wp.array = None
  spec_hit_x1_t: wp.array = None
  spec_hit_x2_0: wp.array = None
  spec_hit_x2_t: wp.array = None
  sensor_collision_due: wp.array = None
  packed_candidate_indices: wp.array = None
  bucket_offsets: wp.array = None
  # Compacted Stage 2 (EPA / MultiCCD) SoA queue
  epa_collisionid: wp.array = None
  epa_meta: wp.array = None
  epa_dist: wp.array = None
  epa_x1: wp.array = None
  epa_x2: wp.array = None
  epa_simplex1: wp.array = None
  epa_simplex2: wp.array = None
  epa_simplex_index1: wp.array = None
  epa_simplex_index2: wp.array = None
  # Compacted Stage 2 heightfield hit pool and active-pair queue
  hf_counts: wp.array = None
  hf_hit_next: wp.array = None
  hf_hit_prism: wp.array = None
  hf_hit_dist: wp.array = None
  hf_hit_w1: wp.array = None
  hf_hit_w2: wp.array = None
  hf_hit_v1: wp.array = None
  hf_hit_v2: wp.array = None
  hf_pair_cid: wp.array = None
  hf_pair_ccdid: wp.array = None
  hf_pair_head: wp.array = None
  flex_ws: FlexWorkspace | None = None


@wp.func
def sap_binary_search(values: wp.array[Any], value: Any, lower: int, upper: int) -> int:
  """Binary search for the first element > value in sorted array."""
  while lower < upper:
    mid = (lower + upper) >> 1
    if values[mid] > value:
      upper = mid
    else:
      lower = mid + 1
  return upper


@wp.kernel
def sap_range(
  # In:
  n: int,
  lower_in: wp.array2d[float],
  upper_in: wp.array2d[float],
  sort_index_in: wp.array2d[int],
  # Out:
  range_out: wp.array2d[int],
):
  """Compute the sweep range for each sorted element."""
  worldid, sortedid = wp.tid()

  idx = sort_index_in[worldid, sortedid]
  upper = upper_in[worldid, idx]

  limit = sap_binary_search(lower_in[worldid], upper, sortedid + 1, n)
  limit = wp.min(n - 1, limit)

  range_out[worldid, sortedid] = limit - sortedid


def multiccd_scratch_dims(
  m: Model,
  convex_pairs: list[tuple[GeomType, GeomType]] | None = None,
  speculative: bool = False,
) -> Tuple[int, int]:
  """Compute (npolygonmax, nmeshdegmax) for discrete convex or speculative multicontact."""
  use_multiccd = (m.opt.disableflags & DisableBit.MULTICCD) == 0
  geom_dims = {
    GeomType.PLANE: (1, 1),
    GeomType.HFIELD: (4, 3),
    GeomType.CAPSULE: (2, 2),
    GeomType.CYLINDER: (16, 3),
    GeomType.BOX: (4, 3),
    GeomType.MESH: (max(m.npolygonmax, 1), max(m.nmeshdegmax, 3)),
  }
  convex_set = {(min(a, b), max(a, b)) for a, b in convex_pairs} if convex_pairs is not None else set()
  types_list = tuple(geom_dims)
  ngeom_types = len(GeomType)
  npolygonmax = 0
  nmeshdegmax = 0
  for idx1, g1 in enumerate(types_list):
    for g2 in types_list[idx1:]:
      if (
        (g1 == GeomType.PLANE and g2 == GeomType.PLANE)
        or (g1 == GeomType.CAPSULE and g2 == GeomType.CAPSULE)
        or (g1 == GeomType.HFIELD and g2 == GeomType.HFIELD)
        or (g1 == GeomType.PLANE and g2 == GeomType.HFIELD)
        or (g1 == GeomType.HFIELD and g2 == GeomType.CAPSULE)
        or (g1 == GeomType.CAPSULE and g2 == GeomType.HFIELD)
      ):
        continue
      if m.geom_pair_type_count[upper_trid_index(ngeom_types, g1.value, g2.value)] == 0:
        continue
      has_plane = (g1 == GeomType.PLANE) or (g2 == GeomType.PLANE)
      has_hfield = (g1 == GeomType.HFIELD) or (g2 == GeomType.HFIELD)
      need_conv = (g1, g2) in convex_set and ((g1 == GeomType.BOX and g2 == GeomType.BOX) or use_multiccd)
      need_spec = speculative and not has_hfield and (has_plane or use_multiccd)
      if need_conv or need_spec:
        p1, d1 = geom_dims[g1]
        p2, d2 = geom_dims[g2]
        npolygonmax = max(npolygonmax, p1, p2)
        nmeshdegmax = max(nmeshdegmax, d1, d2)
  return npolygonmax, nmeshdegmax


def allocate_multiccd_scratch(ctx: CollisionContext, naccdmax: int, npolygonmax: int, nmeshdegmax: int):
  """Allocate or grow multicontact scratch arrays on ctx to cover the requested dimensions."""
  existing_ccd = ctx.multiccd_polygon.shape[0] if ctx.multiccd_polygon is not None else -1
  existing_poly = ctx.multiccd_polygon.shape[1] // 2 if ctx.multiccd_polygon is not None else -1
  existing_deg = ctx.multiccd_n1.shape[1] if ctx.multiccd_n1 is not None else -1
  if (
    ctx.multiccd_polygon is not None
    and naccdmax <= existing_ccd
    and npolygonmax <= existing_poly
    and nmeshdegmax <= existing_deg
  ):
    return

  naccdmax = max(naccdmax, max(existing_ccd, 0))
  npolygonmax = max(npolygonmax, max(existing_poly, 0))
  nmeshdegmax = max(nmeshdegmax, max(existing_deg, 0))
  ctx.multiccd_polygon = wp.empty(shape=(naccdmax, 2 * npolygonmax), dtype=wp.vec3)
  ctx.multiccd_clipped = wp.empty(shape=(naccdmax, 2 * npolygonmax), dtype=wp.vec3)
  ctx.multiccd_pnormal = wp.empty(shape=(naccdmax, npolygonmax), dtype=wp.vec3)
  ctx.multiccd_pdist = wp.empty(shape=(naccdmax, npolygonmax), dtype=float)
  ctx.multiccd_idx1 = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=int)
  ctx.multiccd_idx2 = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=int)
  ctx.multiccd_n1 = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=wp.vec3)
  ctx.multiccd_n2 = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=wp.vec3)
  ctx.multiccd_edge = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=wp.vec3)
  ctx.multiccd_endvert = wp.empty(shape=(naccdmax, nmeshdegmax), dtype=wp.vec3)
  ctx.multiccd_face1 = wp.empty(shape=(naccdmax, npolygonmax), dtype=wp.vec3)
  ctx.multiccd_face2 = wp.empty(shape=(naccdmax, npolygonmax), dtype=wp.vec3)


@wp.kernel
def flex_bvh_refit(
  # Model:
  nbvhstatic: int,
  bvh_child: wp.array[wp.vec2i],
  flex_bvhadr: wp.array[int],
  flex_bvhflexid: wp.array[int],
  # In:
  level: wp.array[int],
  # Out:
  bvh_lower_out: wp.array2d[wp.vec3],
  bvh_upper_out: wp.array2d[wp.vec3],
):
  worldid, levelid = wp.tid()

  bvhid = level[levelid]
  nodeid = bvhid - nbvhstatic
  child = bvh_child[bvhid]
  adr = flex_bvhadr[flex_bvhflexid[nodeid]] - nbvhstatic
  child1 = adr + child[0]
  child2 = adr + child[1]
  bvh_lower_out[worldid, nodeid] = wp.min(bvh_lower_out[worldid, child1], bvh_lower_out[worldid, child2])
  bvh_upper_out[worldid, nodeid] = wp.max(bvh_upper_out[worldid, child1], bvh_upper_out[worldid, child2])


def create_collision_context(naconmax: int) -> CollisionContext:
  """Create a CollisionContext with allocated arrays."""
  return CollisionContext(
    collision_pair=wp.empty(naconmax, dtype=wp.vec2i),
    collision_pairid=wp.empty(naconmax, dtype=wp.vec2i),
    collision_worldid=wp.empty(naconmax, dtype=int),
    ncollision_inc=wp.empty(1, dtype=int),
    sensor_collision_due=wp.empty(0, dtype=bool),
  )
