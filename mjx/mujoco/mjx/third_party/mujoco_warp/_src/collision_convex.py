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

from typing import Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.collision_core import CollisionContext
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import Geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import allocate_multiccd_scratch
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_margin_gap
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_material_params
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_params
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import geom_collision_pair
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import geom_collision_pair_from_types
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import make_gjk_geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import multiccd_scratch_dims
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import sap_binary_search
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import write_contact
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import GJKResult
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import _gjk_simplex_to_epa
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import ccd
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import epa_phase
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import gjk_phase
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import multicontact
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import support
from mujoco.mjx.third_party.mujoco_warp._src.math import make_frame
from mujoco.mjx.third_party.mujoco_warp._src.math import normalize_with_norm
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import upper_trid_index
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAFACES
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAHORIZON
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXCONPAIR
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

# TODO(team): improve compile time to enable backward pass
wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

vec_maxconpair = wp.types.vector(length=MJ_MAXCONPAIR, dtype=float)
mat_maxconpair = wp.types.matrix(shape=(MJ_MAXCONPAIR, 3), dtype=float)


@wp.func
def _hfield_filter(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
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
  hfield_size: wp.array[wp.vec4],
  mesh_graphvert: wp.array[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  g1: int,
  g2: int,
) -> Tuple[bool, float, float, float, float, float, float]:
  """Filter for height field collisions.

  See MuJoCo mjc_ConvexHField.
  """
  # height field info
  dataid_setid = worldid % geom_dataid.shape[0]
  hfdataid = geom_dataid[dataid_setid, g1]
  size1 = hfield_size[hfdataid]

  # geom info
  rbound_id = worldid % geom_rbound.shape[0]
  margin_id = worldid % geom_margin.shape[0]

  pos1 = geom_xpos_in[worldid, g1]
  mat1 = quat_to_mat(geom_xquat_in[worldid, g1])
  mat1T = wp.transpose(mat1)
  pos2 = geom_xpos_in[worldid, g2]
  pos = mat1T @ (pos2 - pos1)
  r2 = geom_rbound[rbound_id, g2]

  # TODO(team): margin?
  margin = geom_margin[margin_id, g1] + geom_margin[margin_id, g2]

  # box-sphere test: horizontal plane
  for i in range(2):
    if (size1[i] < pos[i] - r2 - margin) or (-size1[i] > pos[i] + r2 + margin):
      return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL

  # box-sphere test: vertical direction
  if size1[2] < pos[2] - r2 - margin:  # up
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL

  if -size1[3] > pos[2] + r2 + margin:  # down
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL

  # create geom in height field frame for support function queries
  geomtype2 = geom_type[g2]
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
    geomtype2,
    g2,
    worldid,
  )
  geom2.pos = pos
  geom2.rot = mat1T @ geom2.rot

  # use support functions for tight AABB bounds
  xmax = support(geom2, geomtype2, wp.vec3(1.0, 0.0, 0.0)).point[0]
  xmin = support(geom2, geomtype2, wp.vec3(-1.0, 0.0, 0.0)).point[0]
  ymax = support(geom2, geomtype2, wp.vec3(0.0, 1.0, 0.0)).point[1]
  ymin = support(geom2, geomtype2, wp.vec3(0.0, -1.0, 0.0)).point[1]
  zmax = support(geom2, geomtype2, wp.vec3(0.0, 0.0, 1.0)).point[2]
  zmin = support(geom2, geomtype2, wp.vec3(0.0, 0.0, -1.0)).point[2]

  # box-box test
  if (
    (xmin - margin > size1[0])
    or (xmax + margin < -size1[0])
    or (ymin - margin > size1[1])
    or (ymax + margin < -size1[1])
    or (zmin - margin > size1[2])
    or (zmax + margin < -size1[3])
  ):
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL
  else:
    return False, xmin, xmax, ymin, ymax, zmin, zmax


@cache_kernel
def ccd_hfield_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  epa_iterations: int,
  geomgeomid: int,
  warn_overflow: int,
):
  """Kernel builder for heightfield CCD collisions (no multiccd args)."""

  # runs convex collision on a set of geom pairs to recover contact info
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def ccd_hfield_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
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
    hfield_size: wp.array[wp.vec4],
    hfield_nrow: wp.array[int],
    hfield_ncol: wp.array[int],
    hfield_adr: wp.array[int],
    hfield_data: wp.array[float],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    nccd_in: wp.array[int],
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
    # Data out:
    overflow_out: wp.array[int],
  ):
    collisionid = wp.tid()
    if collisionid >= ncollision_in[0]:
      return

    geoms = collision_pair_in[collisionid]
    g1 = geoms[0]
    g2 = geoms[1]

    if geom_type[g1] != geomtype1 or geom_type[g2] != geomtype2:
      return

    worldid = collision_worldid_in[collisionid]

    # height field filter
    no_hf_collision, xmin, xmax, ymin, ymax, zmin, zmax = _hfield_filter(
      geom_type,
      geom_dataid,
      geom_size,
      geom_rbound,
      geom_margin,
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
      hfield_size,
      mesh_graphvert,
      geom_xpos_in,
      geom_xquat_in,
      worldid,
      g1,
      g2,
    )
    if no_hf_collision:
      return

    ccdid = wp.atomic_add(nccd_in, wp.static(geomgeomid), 1)  # kernel_analyzer: ignore[atomic]
    if ccdid >= naccdmax_in:
      if wp.static(bool(warn_overflow & OverflowType.CCD)):
        wp.printf(
          "CCD overflow - please increase naccdmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
          naccdmax_in,
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.CCD))
      return

    _, margin, gap, condim, friction, solref, solreffriction, solimp, adhesion = contact_params(
      opt_fricmix,
      opt_solmix,
      geom_condim,
      geom_priority,
      geom_solref,
      geom_solimp,
      geom_friction,
      geom_margin,
      geom_gap,
      geom_adhesion,
      pair_dim,
      pair_solref,
      pair_solreffriction,
      pair_solimp,
      pair_margin,
      pair_gap,
      pair_adhesion,
      pair_friction,
      collision_pair_in,
      collision_pairid_in,
      collisionid,
      worldid,
    )

    geom1, geom2 = geom_collision_pair(
      geom_type,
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
      geoms,
      worldid,
    )

    # transform geom2 into heightfield frame
    hf_pos = geom_xpos_in[worldid, g1]
    hf_mat = quat_to_mat(geom_xquat_in[worldid, g1])
    hf_matT = wp.transpose(hf_mat)

    geom2.pos = hf_matT @ (geom2.pos - hf_pos)
    geom2.rot = hf_matT @ geom2.rot

    # geom1 has identity pose
    geom1.pos = wp.vec3(0.0, 0.0, 0.0)
    geom1.rot = wp.identity(n=3, dtype=float)

    # see MuJoCo mjc_ConvexHField
    geom1_dataid = geom_dataid[worldid % geom_dataid.shape[0], g1]

    # height field subgrid
    nrow = hfield_nrow[geom1_dataid]
    ncol = hfield_ncol[geom1_dataid]
    size = hfield_size[geom1_dataid]

    # subgrid
    x_scale = 0.5 * float(ncol - 1) / size[0]
    y_scale = 0.5 * float(nrow - 1) / size[1]
    cmin = wp.max(0, int(wp.floor((xmin + size[0]) * x_scale)))
    cmax = wp.min(ncol - 1, int(wp.ceil((xmax + size[0]) * x_scale)))
    rmin = wp.max(0, int(wp.floor((ymin + size[1]) * y_scale)))
    rmax = wp.min(nrow - 1, int(wp.ceil((ymax + size[1]) * y_scale)))

    dx = (2.0 * size[0]) / float(ncol - 1)
    dy = (2.0 * size[1]) / float(nrow - 1)
    dr = wp.vec2i(1, 0)

    prism = mat63()

    # set zbottom value using base size
    prism[0, 2] = -size[3]
    prism[1, 2] = -size[3]
    prism[2, 2] = -size[3]

    adr = hfield_adr[geom1_dataid]

    hfield_contact_dist = vec_maxconpair()
    hfield_contact_pos = mat_maxconpair()
    hfield_contact_normal = mat_maxconpair()
    min_dist = float(MJ_MAXVAL)
    min_normal = wp.vec3(MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL)
    min_pos = wp.vec3(MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL)
    min_id = int(-1)

    # geom1 margin added to z-axis of hfield prism top points below
    geom2.margin = margin

    # EPA memory
    epa_vert = epa_vert_in[ccdid]
    epa_vert_index = epa_vert_index_in[ccdid]
    epa_face = epa_face_in[ccdid]
    epa_pr = epa_pr_in[ccdid]
    epa_norm2 = epa_norm2_in[ccdid]
    epa_horizon = epa_horizon_in[ccdid]

    collision_pairid = collision_pairid_in[collisionid]

    # process all prisms in subgrid
    count = int(0)
    noverflow = int(0)
    for r in range(rmin, rmax):
      if noverflow > 0:
        break

      # pre-initialize first 2 vertices
      for init_i in range(2):
        x = dx * float(cmin) - size[0]
        y = dy * float(r + dr[init_i]) - size[1]
        z = hfield_data[adr + (r + dr[init_i]) * ncol + cmin] * size[2] + margin

        prism[0] = prism[1]
        prism[1] = prism[2]
        prism[3] = prism[4]
        prism[4] = prism[5]

        prism[2, 0] = x
        prism[5, 0] = x
        prism[2, 1] = y
        prism[5, 1] = y
        prism[5, 2] = z

      for c in range(cmin + 1, cmax + 1):
        if noverflow > 0:
          break

        # add both triangles from this cell
        for i in range(2):
          if count >= MJ_MAXCONPAIR:
            noverflow = 1
            break

          # add vert
          x = dx * float(c) - size[0]
          y = dy * float(r + dr[i]) - size[1]
          z = hfield_data[adr + (r + dr[i]) * ncol + c] * size[2] + margin

          prism[0] = prism[1]
          prism[1] = prism[2]
          prism[3] = prism[4]
          prism[4] = prism[5]

          prism[2, 0] = x
          prism[5, 0] = x
          prism[2, 1] = y
          prism[5, 1] = y
          prism[5, 2] = z

          # prism height test
          if prism[3, 2] < zmin and prism[4, 2] < zmin and prism[5, 2] < zmin:
            continue

          geom1.polyvert = prism

          # prism center
          x1 = geom1.pos + geom1.rot @ (prism[0] + prism[1] + prism[2] + prism[3] + prism[4] + prism[5]) * wp.static(1.0 / 6.0)

          dist, ncontact, w1, w2, idx = ccd(
            opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]],
            0.0,
            gjk_iterations,
            epa_iterations,
            geom1,
            geom2,
            geomtype1,
            geomtype2,
            x1,
            geom2.pos,
            epa_vert,
            epa_vert_index,
            epa_face,
            epa_pr,
            epa_norm2,
            epa_horizon,
            wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
            worldid,
            overflow_out,
          )

          # skip prisms not in contact: ccd reports ncontact == 1 for separated geoms
          if ncontact == 0 or dist >= margin + gap:
            continue

          # cache contact information
          hfield_contact_dist[count] = dist

          # transform contact to global frame
          pos_local = 0.5 * (w1 + w2)
          pos = hf_mat @ pos_local + hf_pos
          hfield_contact_pos[count, 0] = pos[0]
          hfield_contact_pos[count, 1] = pos[1]
          hfield_contact_pos[count, 2] = pos[2]

          frame_local = make_frame(w1 - w2)
          normal_local = wp.vec3(frame_local[0, 0], frame_local[0, 1], frame_local[0, 2])
          normal = hf_mat @ normal_local
          hfield_contact_normal[count, 0] = normal[0]
          hfield_contact_normal[count, 1] = normal[1]
          hfield_contact_normal[count, 2] = normal[2]

          # contact with minimum distance
          if dist < min_dist:
            min_dist = dist
            min_normal = normal
            min_pos = pos
            min_id = count

          count += 1

    # warn once per pair rather than once per prism that did not fit
    if noverflow > 0:
      if wp.static(bool(warn_overflow & OverflowType.HFIELD)):
        wp.printf(
          "height field collision overflow, number of collisions >= %u - please adjust resolution: \n"
          "decrease the number of hfield rows/cols or modify size of colliding geom\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.HFIELD (or = 0 for all)\n",
          MJ_MAXCONPAIR,
        )
      wp.atomic_or(overflow_out, worldid, OverflowType.HFIELD)

    # skip write when no prisms collide
    if count == 0:
      return

    # contact 0: minimum distance
    write_contact(
      naconmax_in,
      0,
      min_dist,
      min_pos,
      make_frame(min_normal),
      margin,
      gap,
      condim,
      friction,
      solref,
      solreffriction,
      solimp,
      adhesion,
      geoms,
      collision_pairid,
      worldid,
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

    # TODO(team): routine for select subset of contacts
    if wp.static(True):
      MIN_DIST_TO_NEXT_CONTACT = 1.0e-3

      # contact 1: furthest from minimum distance contact
      id1 = int(-1)
      dist1 = float(-MJ_MAXVAL)
      for i in range(count):
        if i == min_id:
          continue

        hf_pos = wp.vec3(hfield_contact_pos[i, 0], hfield_contact_pos[i, 1], hfield_contact_pos[i, 2])
        dist = wp.norm_l2(hf_pos - min_pos)

        if dist > dist1:
          id1 = i
          dist1 = dist

      if id1 == -1 or dist1 <= MIN_DIST_TO_NEXT_CONTACT:
        return

      pos1 = wp.vec3(hfield_contact_pos[id1, 0], hfield_contact_pos[id1, 1], hfield_contact_pos[id1, 2])
      normal1 = wp.vec3(hfield_contact_normal[id1, 0], hfield_contact_normal[id1, 1], hfield_contact_normal[id1, 2])

      write_contact(
        naconmax_in,
        1,
        hfield_contact_dist[id1],
        pos1,
        make_frame(normal1),
        margin,
        gap,
        condim,
        friction,
        solref,
        solreffriction,
        solimp,
        adhesion,
        geoms,
        collision_pairid,
        worldid,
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

      # contact 2: point furthest from min_pos - pos1 line
      dist_min1, dist_min1_norm = normalize_with_norm(wp.cross(min_normal, min_pos - pos1))
      if dist_min1_norm <= MJ_MINVAL:
        return

      id2 = int(-1)
      dist_12 = float(-MJ_MAXVAL)
      for i in range(count):
        if i == min_id or i == id1:
          continue

        hf_pos = wp.vec3(hfield_contact_pos[i, 0], hfield_contact_pos[i, 1], hfield_contact_pos[i, 2])
        dist = wp.abs(wp.dot(hf_pos - min_pos, dist_min1))

        if dist > dist_12:
          id2 = i
          dist_12 = dist

      if id2 == -1 or dist_12 <= MIN_DIST_TO_NEXT_CONTACT:
        return

      pos2 = wp.vec3(hfield_contact_pos[id2, 0], hfield_contact_pos[id2, 1], hfield_contact_pos[id2, 2])
      normal2 = wp.vec3(hfield_contact_normal[id2, 0], hfield_contact_normal[id2, 1], hfield_contact_normal[id2, 2])

      write_contact(
        naconmax_in,
        2,
        hfield_contact_dist[id2],
        pos2,
        make_frame(normal2),
        margin,
        gap,
        condim,
        friction,
        solref,
        solreffriction,
        solimp,
        adhesion,
        geoms,
        collision_pairid,
        worldid,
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

      # contact 3: point furthest from other triangle edge
      vec_min2, vec_min2_norm = normalize_with_norm(wp.cross(min_normal, min_pos - pos2))
      vec_12, vec_12_norm = normalize_with_norm(wp.cross(min_normal, pos1 - pos2))
      if vec_min2_norm <= MJ_MINVAL or vec_12_norm <= MJ_MINVAL:
        return

      id3 = int(-1)
      dist3 = float(-MJ_MAXVAL)
      for i in range(count):
        if i == min_id or i == id1 or i == id2:
          continue

        hf_pos = wp.vec3(hfield_contact_pos[i, 0], hfield_contact_pos[i, 1], hfield_contact_pos[i, 2])
        dist = wp.abs(wp.dot(hf_pos - min_pos, vec_min2)) + wp.abs(wp.dot(pos1 - hf_pos, vec_12))

        if dist > dist3:
          id3 = i
          dist3 = dist

      if id3 == -1 or dist3 <= MIN_DIST_TO_NEXT_CONTACT:
        return

      pos3 = wp.vec3(hfield_contact_pos[id3, 0], hfield_contact_pos[id3, 1], hfield_contact_pos[id3, 2])
      normal3 = wp.vec3(hfield_contact_normal[id3, 0], hfield_contact_normal[id3, 1], hfield_contact_normal[id3, 2])

      write_contact(
        naconmax_in,
        3,
        hfield_contact_dist[id3],
        pos3,
        make_frame(normal3),
        margin,
        gap,
        condim,
        friction,
        solref,
        solreffriction,
        solimp,
        adhesion,
        geoms,
        collision_pairid,
        worldid,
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

  return ccd_hfield_kernel


_CCD_OVERSUBSCRIBE_WAVES = 2
_CCD_MIN_BLOCKS = 8
_PACK_BLOCK_DIM = 256
_PACK_MIN_CONVEX_PAIRS = 64
_SPLIT_MIN_NCONMAX = 128
# TODO(team): remove this cap once multi-type CCD kernels dispatch geom types at runtime
# or per-bucket to avoid super-linear NVRTC compile times with many active pair types.
_MAX_FUSED_PAIR_TYPES = 3
_PAIR_TYPE_COUNT = len(GeomType) * (len(GeomType) + 1) // 2


def _pair_uses_multiccd(geomtype1: int, geomtype2: int, use_multiccd: bool) -> bool:
  has_face1 = geomtype1 in (GeomType.BOX, GeomType.MESH, GeomType.CYLINDER)
  has_face2 = geomtype2 in (GeomType.BOX, GeomType.MESH, GeomType.CYLINDER)
  has_edge1 = geomtype1 == GeomType.CAPSULE
  has_edge2 = geomtype2 == GeomType.CAPSULE
  return (geomtype1 == GeomType.BOX and geomtype2 == GeomType.BOX) or (
    use_multiccd and ((has_face1 and has_face2) or (has_edge1 and has_face2) or (has_face1 and has_edge2))
  )


def _ccd_mode(m: Model, d: Data, convex_types: tuple[tuple[int, int, int], ...]) -> Tuple[bool, bool]:
  """Returns (use_packed, use_split) for non-heightfield convex CCD."""
  total_pairs = sum(int(m.geom_pair_type_count[b]) for _, _, b in convex_types)
  can_fuse = len(convex_types) <= _MAX_FUSED_PAIR_TYPES
  use_packed = can_fuse and len(convex_types) > 1 and total_pairs >= _PACK_MIN_CONVEX_PAIRS
  use_split = can_fuse and total_pairs >= _PACK_MIN_CONVEX_PAIRS and (d.naconmax // max(1, d.nworld)) >= _SPLIT_MIN_NCONMAX
  return use_packed, use_split


def should_use_mesh_extrema(hullvert_p75: int, hullvert_max: int, is_cuda: bool, arch: int) -> bool:
  """Returns whether to enable compile-time mesh_extrema seeding in CCD kernels.

  Seeding reduces hill-climbing iterations across all hull sizes, but on CUDA sm < 100
  it adds local-memory spill inside the register-capped CCD kernel (~200 B/thread for
  MESH-MESH), regressing small-hull models. On sm >= 100 the local stack delta is zero
  and seeding wins down to 16-vertex hulls; CPU has no register-spill penalty.
  """
  if hullvert_max <= 0:
    return False
  if not is_cuda:
    return True
  if arch >= 100:
    return hullvert_max >= 16
  return hullvert_p75 >= 32


@cache_kernel
def _ccd_overflow_reporter(warn: bool):
  """Build a CCD overflow reporter with compile-time warning elimination."""

  @wp.func
  def report_ccd_overflow(
    # Data in:
    naccdmax_in: int,
    # In:
    worldid: int,
    # Data out:
    overflow_out: wp.array[int],
  ):
    if wp.static(warn):
      wp.printf(
        "CCD overflow - please increase naccdmax beyond %u\n"
        "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
        naccdmax_in,
      )
    wp.atomic_or(overflow_out, worldid, OverflowType.CCD)

  return report_ccd_overflow


@wp.func
def _emit_ccd_contacts(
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
  # Data in:
  naconmax_in: int,
  # In:
  ncon: int,
  dist: float,
  dists: wp.vec4,
  witness1: mat43,
  witness2: mat43,
  origin: wp.vec3,
  margin: float,
  gap: float,
  geoms: wp.vec2i,
  pairid: wp.vec2i,
  worldid: int,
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
):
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
    pairid[0],
    worldid,
  )

  # When shapes overlap (inflated dist <= 0), witness1 has crossed past witness2, so
  # witness1 - witness2 points from geom[0] to geom[1]. When shapes are separated in
  # the gap band (inflated dist > 0), witness1 is on geom[0] and witness2 is on
  # geom[1], so witness2 - witness1 points from geom[0] to geom[1].
  if dist <= 0.0:
    frame = make_frame(witness1[0] - witness2[0])
  else:
    frame = make_frame(witness2[0] - witness1[0])

  for i in range(ncon):
    write_contact(
      naconmax_in,
      i,
      dists[i] + margin,
      0.5 * (witness1[i] + witness2[i]) + origin,
      frame,
      margin,
      gap,
      condim,
      friction,
      solref,
      solreffriction,
      solimp,
      adhesion,
      geoms,
      pairid,
      worldid,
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


# 1-stage fused convex CCD


@cache_kernel
def _ccd_contact_evaluator(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  epa_iterations: int,
  use_multiccd: bool,
  nccd_counter_slot: int,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the contact evaluator for one convex geom type pair."""
  report_ccd_overflow = _ccd_overflow_reporter(bool(warn_overflow & OverflowType.CCD))

  @wp.func
  def eval_ccd_write_contact(
    # Model:
    opt_ccd_tolerance: wp.array[float],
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
    # Data in:
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    geom1: Geom,
    geom2: Geom,
    geoms: wp.vec2i,
    worldid: int,
    nccd_in: wp.array[int],
    margin: float,
    gap: float,
    pairid: wp.vec2i,
    tid: int,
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
    overflow_out: wp.array[int],
  ):
    geom1.margin = margin
    geom2.margin = margin
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0
    if is_collision_sensor:
      cutoff = 1.0e32
    else:
      cutoff = gap
    # Shift origin to geom1 position for translation invariance with numerical precision.
    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin
    needs_epa, dist, ncollision, w1, w2, gjk_result, geom1, geom2 = gjk_phase(
      tolerance,
      cutoff,
      gjk_iterations,
      geom1,
      geom2,
      wp.static(geomtype1),
      wp.static(geomtype2),
      geom1.pos,
      geom2.pos,
      wp.static(bool(enable_extrema)),
    )

    row = int(-1)
    multiccd_idx = int(-1)

    if needs_epa:
      ccdid = wp.atomic_add(nccd_in, wp.static(nccd_counter_slot), 1)  # kernel_analyzer: ignore[atomic]
      if ccdid >= naccdmax_in:
        report_ccd_overflow(naccdmax_in, worldid, overflow_out)
        return
      # the thread's own scratch row when there are fewer rows than candidates
      row = wp.where(epa_vert_in.shape[0] < naccdmax_in, tid, ccdid)
      dist, ncollision, w1, w2, multiccd_idx = epa_phase(
        tolerance,
        epa_iterations,
        gjk_result,
        geom1,
        geom2,
        wp.static(geomtype1),
        wp.static(geomtype2),
        epa_vert_in[row],
        epa_vert_index_in[row],
        epa_face_in[row],
        epa_pr_in[row],
        epa_norm2_in[row],
        epa_horizon_in[row],
        wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
        wp.static(bool(enable_extrema)),
        worldid,
        overflow_out,
      )

    if dist >= gap and not is_collision_sensor:
      return

    # CCD operates on margin-inflated shapes (support() inflates each geom by
    # 0.5 * margin).  The returned dist is therefore relative to the inflated
    # geometry.  Correct back to the true surface-to-surface distance so that
    # the constraint pipeline (pos = dist - includemargin) works consistently
    # with the primitive narrowphase, which reports un-inflated distances.
    witness1 = mat43()
    witness2 = mat43()
    dists = wp.vec4()
    witness1[0] = w1
    witness2[0] = w2
    dists[0] = dist

    if wp.static(_pair_uses_multiccd(geomtype1, geomtype2, use_multiccd)):
      if not needs_epa and dist < 0.0 and gjk_result.dim > 0:
        ccdid = wp.atomic_add(nccd_in, wp.static(nccd_counter_slot), 1)  # kernel_analyzer: ignore[atomic]
        if ccdid >= naccdmax_in:
          report_ccd_overflow(naccdmax_in, worldid, overflow_out)
          return
        row = wp.where(epa_vert_in.shape[0] < naccdmax_in, tid, ccdid)
        multiccd_idx = _gjk_simplex_to_epa(gjk_result, epa_vert_in[row], epa_vert_index_in[row], epa_face_in[row])

      if wp.static(geomtype1 == GeomType.MESH):
        # verify that geom1 mesh data is present for multicontact
        if geom1.mesh_polyadr < 0:
          multiccd_idx = -1

      if wp.static(geomtype2 == GeomType.MESH):
        # verify that geom2 mesh data is present for multicontact
        if geom2.mesh_polyadr < 0:
          multiccd_idx = -1

      if multiccd_idx > -1:
        ncollision, witness1, witness2, dists = multicontact(
          multiccd_polygon_in[row],
          multiccd_clipped_in[row],
          multiccd_pnormal_in[row],
          multiccd_pdist_in[row],
          multiccd_idx1_in[row],
          multiccd_idx2_in[row],
          multiccd_n1_in[row],
          multiccd_n2_in[row],
          multiccd_edge_in[row],
          multiccd_endvert_in[row],
          multiccd_face1_in[row],
          multiccd_face2_in[row],
          epa_vert_index_in[row],
          epa_face_in[row, multiccd_idx],
          w1,
          w2,
          dists[0],
          geom1,
          geom2,
          wp.static(geomtype1),
          wp.static(geomtype2),
        )

    _emit_ccd_contacts(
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
      naconmax_in,
      ncollision,
      dist,
      dists,
      witness1,
      witness2,
      origin,
      margin,
      gap,
      geoms,
      pairid,
      worldid,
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

  return eval_ccd_write_contact


@cache_kernel
def ccd_kernel_builder(
  gjk_iterations: int,
  epa_iterations: int,
  use_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  pair_types: tuple[tuple[int, int, int], ...],
  packed: bool,
  enable_extrema: bool = True,
):
  """Kernel builder for non-heightfield CCD collisions (no hfield args)."""
  assert packed or len(pair_types) == 1
  geomtype1, geomtype2, geomgeomid = pair_types[0]
  evaluators = tuple(
    _ccd_contact_evaluator(
      g1,
      g2,
      gjk_iterations,
      epa_iterations,
      use_multiccd,
      0 if packed else bucket,
      warn_overflow,
      enable_extrema and (g1 == GeomType.MESH or g2 == GeomType.MESH),
    )
    for g1, g2, bucket in pair_types
  )

  # Compile occupancy queries and launches with the same block dimension.
  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def ccd_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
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
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    nccd_in: wp.array[int],
    packed_candidate_indices_in: wp.array[int],
    bucket_offsets_in: wp.array[int],
    bucket_block_offsets_in: wp.array[int],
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
    # Data out:
    overflow_out: wp.array[int],
  ):
    tid = wp.tid()
    start = tid
    stride = grid_stride_in
    stop = int(0)
    if wp.static(packed):
      start = tid // wp.static(block_dim)
      stride = grid_stride_in // wp.static(block_dim)
      stop = bucket_block_offsets_in[_PAIR_TYPE_COUNT]
    else:
      stop = wp.min(ncollision_in[0], naconmax_in)

    for work_index in range(start, stop, stride):
      collisionid = work_index
      bucket = int(geomgeomid)
      if wp.static(packed):
        bucket = sap_binary_search(bucket_block_offsets_in, work_index, 1, _PAIR_TYPE_COUNT + 1) - 1
        block_in_bucket = work_index - bucket_block_offsets_in[bucket]
        index_in_bucket = block_in_bucket * wp.static(block_dim) + tid % wp.static(block_dim)
        bucket_start = bucket_offsets_in[bucket]
        if index_in_bucket >= bucket_offsets_in[bucket + 1] - bucket_start:
          continue
        collisionid = packed_candidate_indices_in[bucket_start + index_in_bucket]

      geoms = collision_pair_in[collisionid]
      if wp.static(not packed):
        if geom_type[geoms[0]] != wp.static(geomtype1) or geom_type[geoms[1]] != wp.static(geomtype2):
          continue

      worldid = collision_worldid_in[collisionid]
      pairid = collision_pairid_in[collisionid]
      margin, gap = contact_margin_gap(
        geom_margin,
        geom_gap,
        pair_margin,
        pair_gap,
        geoms,
        pairid[0],
        worldid,
      )

      for i in range(wp.static(len(pair_types))):
        if bucket == wp.static(pair_types[i][2]):
          geom1, geom2 = geom_collision_pair_from_types(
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
            wp.static(pair_types[i][0]),
            wp.static(pair_types[i][1]),
            geoms,
            worldid,
          )

          wp.static(evaluators[i])(
            opt_ccd_tolerance,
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
            naconmax_in,
            naccdmax_in,
            epa_vert_in,
            epa_vert_index_in,
            epa_face_in,
            epa_pr_in,
            epa_norm2_in,
            epa_horizon_in,
            multiccd_polygon_in,
            multiccd_clipped_in,
            multiccd_pnormal_in,
            multiccd_pdist_in,
            multiccd_idx1_in,
            multiccd_idx2_in,
            multiccd_n1_in,
            multiccd_n2_in,
            multiccd_edge_in,
            multiccd_endvert_in,
            multiccd_face1_in,
            multiccd_face2_in,
            geom1,
            geom2,
            geoms,
            worldid,
            nccd_in,
            margin,
            gap,
            pairid,
            tid,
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
            overflow_out,
          )

  return ccd_kernel


# 2-stage split convex CCD (GJK -> EPA/MultiCCD)


@cache_kernel
def _gjk_pair_evaluator(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  pair_multiccd: bool,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the Stage 1 GJK evaluator for one convex geom type pair."""
  report_ccd_overflow = _ccd_overflow_reporter(bool(warn_overflow & OverflowType.CCD))

  @wp.func
  def eval_gjk_pair(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_adhesion: wp.array2d[float],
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
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    collisionid: int,
    bucket: int,
    geoms: wp.vec2i,
    worldid: int,
    pairid: wp.vec2i,
    margin: float,
    gap: float,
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
    overflow_out: wp.array[int],
    # Out:
    nepa_out: wp.array[int],
    epa_collisionid_out: wp.array[int],
    epa_meta_out: wp.array[wp.vec4i],
    epa_dist_out: wp.array[float],
    epa_x1_out: wp.array[wp.vec3],
    epa_x2_out: wp.array[wp.vec3],
    epa_simplex1_out: wp.array2d[wp.vec3],
    epa_simplex2_out: wp.array2d[wp.vec3],
    epa_simplex_index1_out: wp.array[wp.vec4i],
    epa_simplex_index2_out: wp.array[wp.vec4i],
  ):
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
      wp.static(geomtype1),
      geoms[0],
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
      wp.static(geomtype2),
      geoms[1],
      worldid,
    )
    geom1.margin = margin
    geom2.margin = margin
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0
    if is_collision_sensor:
      cutoff = 1.0e32
    else:
      cutoff = gap

    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin
    needs_epa, dist, _, w1, w2, gjk_result, geom1, geom2 = gjk_phase(
      tolerance,
      cutoff,
      gjk_iterations,
      geom1,
      geom2,
      wp.static(geomtype1),
      wp.static(geomtype2),
      geom1.pos,
      geom2.pos,
      wp.static(bool(enable_extrema)),
    )

    needs_stage2 = needs_epa
    if wp.static(pair_multiccd):
      if not needs_epa and (dist < gap or is_collision_sensor) and dist < 0.0 and gjk_result.dim > 0:
        has_poly = True
        if wp.static(geomtype1 == GeomType.MESH):
          if geom1.mesh_polyadr < 0:
            has_poly = False
        if wp.static(geomtype2 == GeomType.MESH):
          if geom2.mesh_polyadr < 0:
            has_poly = False
        if has_poly:
          needs_stage2 = True

    if needs_stage2:
      qid = wp.atomic_add(nepa_out, 0, 1)  # kernel_analyzer: ignore[atomic]
      if qid >= naccdmax_in:
        report_ccd_overflow(naccdmax_in, worldid, overflow_out)
      else:
        # Keep packed GJKResult fields mirrored with eval_epa_pair unpack.
        epa_collisionid_out[qid] = collisionid
        raw_bucket = bucket if needs_epa else -(bucket + 1)
        epa_meta_out[qid] = wp.vec4i(raw_bucket, gjk_result.dim, geom1.index, geom2.index)
        epa_dist_out[qid] = dist
        epa_x1_out[qid] = w1
        epa_x2_out[qid] = w2
        for k in range(gjk_result.dim):
          epa_simplex1_out[k, qid] = gjk_result.simplex1[k]
          epa_simplex2_out[k, qid] = gjk_result.simplex2[k]
        epa_simplex_index1_out[qid] = gjk_result.simplex_index1
        epa_simplex_index2_out[qid] = gjk_result.simplex_index2
      return

    if dist >= gap and not is_collision_sensor:
      return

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
      pairid[0],
      worldid,
    )

    if dist <= 0.0:
      frame = make_frame(w1 - w2)
    else:
      frame = make_frame(w2 - w1)

    write_contact(
      naconmax_in,
      0,
      dist + margin,
      0.5 * (w1 + w2) + origin,
      frame,
      margin,
      gap,
      condim,
      friction,
      solref,
      solreffriction,
      solimp,
      adhesion,
      geoms,
      pairid,
      worldid,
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

  return eval_gjk_pair


@cache_kernel
def _gjk_kernel_builder(
  gjk_iterations: int,
  use_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  pair_types: tuple[tuple[int, int, int], ...],
  packed: bool,
  enable_extrema: bool = True,
):
  """Stage 1 kernel builder: GJK-only + shallow contact write + SoA queue compaction."""
  assert packed or len(pair_types) == 1
  geomtype1, geomtype2, geomgeomid = pair_types[0]
  evaluators = tuple(
    _gjk_pair_evaluator(
      g1,
      g2,
      gjk_iterations,
      _pair_uses_multiccd(g1, g2, use_multiccd),
      warn_overflow,
      enable_extrema and (g1 == GeomType.MESH or g2 == GeomType.MESH),
    )
    for g1, g2, _ in pair_types
  )

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def gjk_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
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
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    packed_candidate_indices_in: wp.array[int],
    bucket_offsets_in: wp.array[int],
    bucket_block_offsets_in: wp.array[int],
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
    overflow_out: wp.array[int],
    # Out:
    nepa_out: wp.array[int],
    epa_collisionid_out: wp.array[int],
    epa_meta_out: wp.array[wp.vec4i],
    epa_dist_out: wp.array[float],
    epa_x1_out: wp.array[wp.vec3],
    epa_x2_out: wp.array[wp.vec3],
    epa_simplex1_out: wp.array2d[wp.vec3],
    epa_simplex2_out: wp.array2d[wp.vec3],
    epa_simplex_index1_out: wp.array[wp.vec4i],
    epa_simplex_index2_out: wp.array[wp.vec4i],
  ):
    tid = wp.tid()
    start = tid
    stride = grid_stride_in
    stop = int(0)
    if wp.static(packed):
      start = tid // wp.static(block_dim)
      stride = grid_stride_in // wp.static(block_dim)
      stop = bucket_block_offsets_in[_PAIR_TYPE_COUNT]
    else:
      stop = wp.min(ncollision_in[0], naconmax_in)

    for work_index in range(start, stop, stride):
      collisionid = work_index
      bucket = int(geomgeomid)
      if wp.static(packed):
        bucket = sap_binary_search(bucket_block_offsets_in, work_index, 1, _PAIR_TYPE_COUNT + 1) - 1
        block_in_bucket = work_index - bucket_block_offsets_in[bucket]
        index_in_bucket = block_in_bucket * wp.static(block_dim) + tid % wp.static(block_dim)
        bucket_start = bucket_offsets_in[bucket]
        if index_in_bucket >= bucket_offsets_in[bucket + 1] - bucket_start:
          continue
        collisionid = packed_candidate_indices_in[bucket_start + index_in_bucket]

      geoms = collision_pair_in[collisionid]
      if wp.static(not packed):
        if geom_type[geoms[0]] != wp.static(geomtype1) or geom_type[geoms[1]] != wp.static(geomtype2):
          continue

      worldid = collision_worldid_in[collisionid]
      pairid = collision_pairid_in[collisionid]
      margin, gap = contact_margin_gap(
        geom_margin,
        geom_gap,
        pair_margin,
        pair_gap,
        geoms,
        pairid[0],
        worldid,
      )

      for i in range(wp.static(len(pair_types))):
        if bucket == wp.static(pair_types[i][2]):
          wp.static(evaluators[i])(
            opt_ccd_tolerance,
            opt_fricmix,
            opt_solmix,
            geom_condim,
            geom_dataid,
            geom_priority,
            geom_solref,
            geom_solimp,
            geom_size,
            geom_friction,
            geom_adhesion,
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
            pair_dim,
            pair_solref,
            pair_solreffriction,
            pair_solimp,
            pair_adhesion,
            pair_friction,
            mesh_graphvert,
            geom_xpos_in,
            geom_xquat_in,
            naconmax_in,
            naccdmax_in,
            collisionid,
            bucket,
            geoms,
            worldid,
            pairid,
            margin,
            gap,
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
            overflow_out,
            nepa_out,
            epa_collisionid_out,
            epa_meta_out,
            epa_dist_out,
            epa_x1_out,
            epa_x2_out,
            epa_simplex1_out,
            epa_simplex2_out,
            epa_simplex_index1_out,
            epa_simplex_index2_out,
          )

  return gjk_kernel


@cache_kernel
def _epa_pair_evaluator(
  geomtype1: int,
  geomtype2: int,
  epa_iterations: int,
  pair_multiccd: bool,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the Stage 2 EPA + MultiCCD evaluator for one convex geom type pair."""

  @wp.func
  def eval_epa_pair(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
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
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    # In:
    slot: int,
    qid: int,
    collisionid: int,
    needs_epa: bool,
    meta: wp.vec4i,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    epa_dist_in: wp.array[float],
    epa_x1_in: wp.array[wp.vec3],
    epa_x2_in: wp.array[wp.vec3],
    epa_simplex1_in: wp.array2d[wp.vec3],
    epa_simplex2_in: wp.array2d[wp.vec3],
    epa_simplex_index1_in: wp.array[wp.vec4i],
    epa_simplex_index2_in: wp.array[wp.vec4i],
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
    overflow_out: wp.array[int],
  ):
    # Keep unpacked GJKResult fields mirrored with eval_gjk_pair pack.
    gjk_result = GJKResult()
    gjk_result.separated = False
    gjk_result.dist = epa_dist_in[qid]
    gjk_result.x1 = epa_x1_in[qid]
    gjk_result.x2 = epa_x2_in[qid]
    gjk_result.dim = meta[1]
    gjk_result.index1 = meta[2]
    gjk_result.index2 = meta[3]
    for k in range(gjk_result.dim):
      s1 = epa_simplex1_in[k, qid]
      s2 = epa_simplex2_in[k, qid]
      gjk_result.simplex1[k] = s1
      gjk_result.simplex2[k] = s2
      gjk_result.simplex[k] = s1 - s2
    gjk_result.simplex_index1 = epa_simplex_index1_in[qid]
    gjk_result.simplex_index2 = epa_simplex_index2_in[qid]

    geoms = collision_pair_in[collisionid]
    worldid = collision_worldid_in[collisionid]
    pairid = collision_pairid_in[collisionid]
    margin, gap = contact_margin_gap(
      geom_margin,
      geom_gap,
      pair_margin,
      pair_gap,
      geoms,
      pairid[0],
      worldid,
    )
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0

    geom1, geom2 = geom_collision_pair_from_types(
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
      wp.static(geomtype1),
      wp.static(geomtype2),
      geoms,
      worldid,
    )
    geom1.margin = margin
    geom2.margin = margin
    geom1.index = gjk_result.index1
    geom2.index = gjk_result.index2
    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin

    dist = gjk_result.dist
    ncollision = int(1)
    w1 = gjk_result.x1
    w2 = gjk_result.x2
    multiccd_idx = int(-1)
    run_epa = True
    # Keep wp.static(pair_multiccd) as a sole top-level condition so Warp drops
    # _gjk_simplex_to_epa and multicontact from non-multiccd specializations.
    if wp.static(pair_multiccd):
      run_epa = needs_epa
      if not needs_epa:
        multiccd_idx = _gjk_simplex_to_epa(gjk_result, epa_vert_in[slot], epa_vert_index_in[slot], epa_face_in[slot])
    if run_epa:
      dist, ncollision, w1, w2, multiccd_idx = epa_phase(
        tolerance,
        epa_iterations,
        gjk_result,
        geom1,
        geom2,
        wp.static(geomtype1),
        wp.static(geomtype2),
        epa_vert_in[slot],
        epa_vert_index_in[slot],
        epa_face_in[slot],
        epa_pr_in[slot],
        epa_norm2_in[slot],
        epa_horizon_in[slot],
        wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
        wp.static(bool(enable_extrema)),
        worldid,
        overflow_out,
      )

    if (dist >= gap and not is_collision_sensor) or ncollision == 0:
      return

    witness1 = mat43()
    witness2 = mat43()
    dists = wp.vec4()
    witness1[0] = w1
    witness2[0] = w2
    dists[0] = dist
    if wp.static(pair_multiccd):
      if wp.static(geomtype1 == GeomType.MESH):
        if geom1.mesh_polyadr < 0:
          multiccd_idx = -1
      if wp.static(geomtype2 == GeomType.MESH):
        if geom2.mesh_polyadr < 0:
          multiccd_idx = -1
      if multiccd_idx > -1:
        ncollision, witness1, witness2, dists = multicontact(
          multiccd_polygon_in[slot],
          multiccd_clipped_in[slot],
          multiccd_pnormal_in[slot],
          multiccd_pdist_in[slot],
          multiccd_idx1_in[slot],
          multiccd_idx2_in[slot],
          multiccd_n1_in[slot],
          multiccd_n2_in[slot],
          multiccd_edge_in[slot],
          multiccd_endvert_in[slot],
          multiccd_face1_in[slot],
          multiccd_face2_in[slot],
          epa_vert_index_in[slot],
          epa_face_in[slot, multiccd_idx],
          w1,
          w2,
          dists[0],
          geom1,
          geom2,
          wp.static(geomtype1),
          wp.static(geomtype2),
        )

    _emit_ccd_contacts(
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
      naconmax_in,
      ncollision,
      dist,
      dists,
      witness1,
      witness2,
      origin,
      margin,
      gap,
      geoms,
      pairid,
      worldid,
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

  return eval_epa_pair


@cache_kernel
def _epa_kernel_builder(
  epa_iterations: int,
  use_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  pair_types: tuple[tuple[int, int, int], ...],
  enable_extrema: bool = True,
):
  """Stage 2 kernel builder: Compacted EPA + MultiCCD with per-thread scratch reuse."""
  evaluators = tuple(
    _epa_pair_evaluator(
      g1,
      g2,
      epa_iterations,
      _pair_uses_multiccd(g1, g2, use_multiccd),
      warn_overflow,
      enable_extrema and (g1 == GeomType.MESH or g2 == GeomType.MESH),
    )
    for g1, g2, _ in pair_types
  )

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def epa_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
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
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    # In (Stage 2 SoA queue):
    nepa_in: wp.array[int],
    epa_collisionid_in: wp.array[int],
    epa_meta_in: wp.array[wp.vec4i],
    epa_dist_in: wp.array[float],
    epa_x1_in: wp.array[wp.vec3],
    epa_x2_in: wp.array[wp.vec3],
    epa_simplex1_in: wp.array2d[wp.vec3],
    epa_simplex2_in: wp.array2d[wp.vec3],
    epa_simplex_index1_in: wp.array[wp.vec4i],
    epa_simplex_index2_in: wp.array[wp.vec4i],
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
    overflow_out: wp.array[int],
  ):
    slot = wp.tid()
    nepa = wp.min(nepa_in[0], naccdmax_in)
    if slot >= nepa:
      return

    for qid in range(slot, nepa, grid_stride_in):
      collisionid = epa_collisionid_in[qid]
      meta = epa_meta_in[qid]
      raw_bucket = meta[0]
      needs_epa = raw_bucket >= 0
      bucket = raw_bucket if needs_epa else -raw_bucket - 1

      for i in range(wp.static(len(pair_types))):
        if bucket == wp.static(pair_types[i][2]):
          wp.static(evaluators[i])(
            opt_ccd_tolerance,
            opt_fricmix,
            opt_solmix,
            geom_condim,
            geom_dataid,
            geom_priority,
            geom_solref,
            geom_solimp,
            geom_size,
            geom_friction,
            geom_margin,
            geom_gap,
            geom_adhesion,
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
            pair_dim,
            pair_solref,
            pair_solreffriction,
            pair_solimp,
            pair_margin,
            pair_gap,
            pair_adhesion,
            pair_friction,
            mesh_graphvert,
            geom_xpos_in,
            geom_xquat_in,
            naconmax_in,
            slot,
            qid,
            collisionid,
            needs_epa,
            meta,
            collision_pair_in,
            collision_pairid_in,
            collision_worldid_in,
            epa_vert_in,
            epa_vert_index_in,
            epa_face_in,
            epa_pr_in,
            epa_norm2_in,
            epa_horizon_in,
            multiccd_polygon_in,
            multiccd_clipped_in,
            multiccd_pnormal_in,
            multiccd_pdist_in,
            multiccd_idx1_in,
            multiccd_idx2_in,
            multiccd_n1_in,
            multiccd_n2_in,
            multiccd_edge_in,
            multiccd_endvert_in,
            multiccd_face1_in,
            multiccd_face2_in,
            epa_dist_in,
            epa_x1_in,
            epa_x2_in,
            epa_simplex1_in,
            epa_simplex2_in,
            epa_simplex_index1_in,
            epa_simplex_index2_in,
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
            overflow_out,
          )

  return epa_kernel


# Block-aligned bucket packing for convex CCD


@wp.func
def _convex_pair_bucket(geom_type: wp.array[int], candidate: wp.vec2i, eligible: wp.uint64) -> int:
  # Inline upper_trid_index since math.upper_trid_index is a plain Python host helper.
  g1 = geom_type[candidate[0]]
  g2 = geom_type[candidate[1]]
  lo = wp.min(g1, g2)
  hi = wp.max(g1, g2)
  bucket = (lo * (2 * wp.static(len(GeomType)) - lo - 1)) // 2 + hi
  if bucket >= 0 and bucket < 64 and (eligible & (wp.uint64(1) << wp.uint64(bucket))) != wp.uint64(0):
    return bucket
  return -1


@wp.kernel(enable_backward=False, module="unique")
def _count_convex_pairs(
  # Model:
  geom_type: wp.array[int],
  # Data in:
  ncollision_in: wp.array[int],
  # In:
  candidates_in: wp.array[wp.vec2i],
  eligible_in: wp.uint64,
  # Out:
  bucket_offsets_out: wp.array[int],
):
  block_idx, lane = wp.tid()
  ncand = wp.min(ncollision_in[0], candidates_in.shape[0])
  block_start = block_idx * wp.block_dim()
  if block_start >= ncand:
    return
  index = block_start + lane
  bucket = int(-1)
  if index < ncand:
    bucket = _convex_pair_bucket(geom_type, candidates_in[index], eligible_in)
  bins = wp.tile_zeros(shape=_PAIR_TYPE_COUNT, dtype=int, storage="shared")
  wp.tile_scatter_add(bins, bucket, 1, bucket >= 0)
  # bucket_offsets_out is in CSR layout, thus offset 1.
  wp.tile_atomic_add(bucket_offsets_out, bins, offset=1)


@wp.kernel(enable_backward=False)
def _convex_bucket_offsets(
  # In:
  block_size_in: int,
  # Out:
  bucket_offsets_out: wp.array[int],
  bucket_block_offsets_out: wp.array[int],
):
  # Serial exclusive scan.
  offset = int(0)
  block_offset = int(0)
  bucket_block_offsets_out[0] = 0
  for bucket in range(_PAIR_TYPE_COUNT):
    count = bucket_offsets_out[bucket + 1]
    bucket_offsets_out[bucket + 1] = offset
    offset += count
    block_offset += (count + block_size_in - 1) // block_size_in
    bucket_block_offsets_out[bucket + 1] = block_offset


@cache_kernel
def _scatter_convex_pairs(active_buckets: tuple[int, ...]):
  @wp.kernel(enable_backward=False, module="unique")
  def _scatter_kernel(
    # Model:
    geom_type: wp.array[int],
    # Data in:
    ncollision_in: wp.array[int],
    # In:
    candidates_in: wp.array[wp.vec2i],
    eligible_in: wp.uint64,
    # Out:
    bucket_offsets_out: wp.array[int],
    packed_out: wp.array[int],
  ):
    block_idx, lane = wp.tid()
    ncand = wp.min(ncollision_in[0], candidates_in.shape[0])
    block_start = block_idx * wp.block_dim()
    if block_start >= ncand:
      return
    index = block_start + lane
    bucket = int(-1)
    if index < ncand:
      bucket = _convex_pair_bucket(geom_type, candidates_in[index], eligible_in)

    last_lane = wp.block_dim() - 1
    for i in range(wp.static(len(active_buckets))):
      b = wp.static(active_buckets[i])
      is_b = int(bucket == b)
      ranks = wp.tile_scan_exclusive(wp.tile(is_b))
      local_rank = wp.untile(ranks)

      # The last lane of a block atomically increments the global bucket offset to find base offset.
      block_base = int(0)
      if lane == last_lane:
        block_count = local_rank + is_b
        if block_count > 0:
          block_base = wp.atomic_add(bucket_offsets_out, b + 1, block_count)  # kernel_analyzer: ignore[atomic]

      base = wp.tile_from_thread(shape=1, value=block_base, thread_idx=last_lane, storage="shared")[0]
      if is_b != 0:
        packed_out[base + local_rank] = index

  return _scatter_kernel


# Scratch allocation and narrowphase dispatch


def _pair_count(m: Model, p1: int, p2: int) -> Tuple[int, int]:
  idx = upper_trid_index(len(GeomType), p1, p2)
  return m.geom_pair_type_count[idx], idx


def _active_convex_pair_types(m: Model, collision_table: list[tuple[GeomType, GeomType]]) -> tuple[tuple[int, int, int], ...]:
  types = []
  for first, second in collision_table:
    if GeomType.HFIELD in (first, second):
      continue
    count, bucket = _pair_count(m, first.value, second.value)
    if count:
      types.append((first.value, second.value, bucket))
  return tuple(types)


def ccd_grid_size(kernel, naconmax: int, device) -> int:
  # Grid-stride launch width for the CCD kernel: a few device waves, capped at the contact
  # capacity. The kernel strides over the actual candidate count, so we avoid launching one
  # (mostly idle) thread per naconmax slot.
  if device.is_cpu:
    # Warp forces CPU block_dim to 1 and has no CUDA occupancy information.
    return naconmax

  block_size, min_grid_size = wp.get_suggested_block_size(kernel, device)
  return max(1, min(naconmax, _CCD_OVERSUBSCRIBE_WAVES * block_size * min_grid_size))


def _ccd_scratch_rows(m: Model, d: Data) -> int:
  """Returns the number of EPA and multiccd scratch rows."""
  device = d.ncollision.device
  # the height field kernel runs a thread per candidate
  if device.is_cpu or m.nhfield:
    return d.naccdmax
  # a thread of the CCD kernel finishes a candidate before it takes the next, so a row per thread
  # of the grid its launch bounds guarantee is enough
  return min(d.naccdmax, _CCD_OVERSUBSCRIBE_WAVES * m.block_dim.convex_ccd * _CCD_MIN_BLOCKS * device.sm_count)


def _convex_scratch_dims(m: Model, collision_table: list[tuple[GeomType, GeomType]]) -> Tuple[int, int, bool, int, int]:
  ncollision = sum(_pair_count(m, g[0].value, g[1].value)[0] for g in collision_table)
  if ncollision == 0:
    return 0, 0, False, 0, 0

  nboxbox, _ = _pair_count(m, GeomType.BOX.value, GeomType.BOX.value)
  if (GeomType.BOX, GeomType.BOX) not in collision_table:
    nboxbox = 0

  epa_iterations = 16 if nboxbox == ncollision else m.opt.ccd_iterations
  use_multiccd = (m.opt.disableflags & DisableBit.MULTICCD) == 0
  npolygonmax, nmeshdegmax = multiccd_scratch_dims(m, collision_table, speculative=False)
  return ncollision, epa_iterations, use_multiccd, npolygonmax, nmeshdegmax


def prepare_convex_context(m: Model, d: Data, ctx: CollisionContext, collision_table: list[tuple[GeomType, GeomType]]):
  """Allocates EPA, multiccd, bucket, and Stage 2 scratch arrays on ctx for convex_narrowphase."""
  ncollision, epa_iterations, _, npolygonmax, nmeshdegmax = _convex_scratch_dims(m, collision_table)
  if ncollision == 0:
    return

  # Atomic row allocators into the EPA/multiccd scratch pool, indexed by geomgeomid
  # (the upper-triangular geom pair type index). Serial convex and heightfield kernels
  # each use their own geomgeomid slot; packed convex CCD runs all pair types together
  # so it shares slot 0 (unused PLANE-PLANE).
  ctx.nccd = wp.empty(_PAIR_TYPE_COUNT, dtype=int)
  nrow = _ccd_scratch_rows(m, d)
  ctx.epa_vert = wp.empty(shape=(nrow, 10 + 2 * epa_iterations), dtype=wp.vec3)
  ctx.epa_vert_index = wp.empty(shape=(nrow, 10 + 2 * epa_iterations), dtype=int)
  ctx.epa_face = wp.empty(shape=(nrow, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=int)
  ctx.epa_pr = wp.empty(shape=(nrow, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=wp.vec3)
  ctx.epa_norm2 = wp.empty(shape=(nrow, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=float)
  ctx.epa_horizon = wp.empty(shape=(nrow, MJ_MAX_EPAHORIZON), dtype=int)
  allocate_multiccd_scratch(ctx, nrow, npolygonmax, nmeshdegmax)
  convex_types = _active_convex_pair_types(m, collision_table)
  use_packed, use_split = _ccd_mode(m, d, convex_types)
  if use_packed:
    ctx.packed_candidate_indices = wp.empty(d.naconmax, dtype=int)
    ctx.bucket_offsets = wp.empty(_PAIR_TYPE_COUNT + 1, dtype=int)
    ctx.bucket_block_offsets = wp.empty(_PAIR_TYPE_COUNT + 1, dtype=int)
  if use_split:
    ctx.nepa = wp.empty(1, dtype=int)
    ctx.epa_collisionid = wp.empty(d.naccdmax, dtype=int)
    ctx.epa_meta = wp.empty(d.naccdmax, dtype=wp.vec4i)
    ctx.epa_dist = wp.empty(d.naccdmax, dtype=float)
    ctx.epa_x1 = wp.empty(d.naccdmax, dtype=wp.vec3)
    ctx.epa_x2 = wp.empty(d.naccdmax, dtype=wp.vec3)
    ctx.epa_simplex1 = wp.empty(shape=(4, d.naccdmax), dtype=wp.vec3)
    ctx.epa_simplex2 = wp.empty(shape=(4, d.naccdmax), dtype=wp.vec3)
    ctx.epa_simplex_index1 = wp.empty(d.naccdmax, dtype=wp.vec4i)
    ctx.epa_simplex_index2 = wp.empty(d.naccdmax, dtype=wp.vec4i)


@event_scope
def convex_narrowphase(m: Model, d: Data, ctx: CollisionContext, collision_table: list[tuple[GeomType, GeomType]]):
  """Runs narrowphase collision detection for convex geom pairs.

  This function handles collision detection for pairs of convex geometries that were
  identified during the broadphase. It uses the Gilbert-Johnson-Keerthi (GJK) algorithm to
  determine the distance between shapes and the Expanding Polytope Algorithm (EPA) to find
  the penetration depth and contact normal for colliding pairs.

  The convex geom types handled by this function are `SPHERE`, `CAPSULE`, `ELLIPSOID`, `CYLINDER`,
  `BOX`, `MESH`, `HFIELD`.

  Non-heightfield convex pairs dispatch across three regimes:
  - Direct 1-stage: models with a single active pair type or fewer than 64 total convex pairs
    launch one fused CCD kernel per pair type directly to avoid packing overhead.
  - Packed 1-stage: multi-type models with at least 64 convex pairs and low per-world contact
    capacity group candidates into block-aligned buckets for a single fused CCD kernel launch.
  - 2-stage split: models with at least 64 convex pairs and high per-world contact capacity
    separate Stage 1 GJK (writing shallow contacts directly and compacting deep/multiccd pairs
    into an SoA queue) from Stage 2 EPA/MultiCCD.
  """
  ncollision, epa_iterations, use_multiccd, _, _ = _convex_scratch_dims(m, collision_table)
  # no convex collisions, early return
  if ncollision == 0:
    return

  if ctx.epa_vert is None:
    prepare_convex_context(m, d, ctx, collision_table)

  convex_types = _active_convex_pair_types(m, collision_table)
  use_packed, use_split = _ccd_mode(m, d, convex_types)
  # Skip zeroing nccd when only the 2-stage split path runs (Stage 1 uses ctx.nepa).
  if m.nhfield or (convex_types and not use_split):
    ctx.nccd.zero_()

  # Launch heightfield collision kernels (no multiccd args, 74 args total)
  for geom_pair in collision_table:
    g1 = geom_pair[0].value
    g2 = geom_pair[1].value
    count, geomgeomid = _pair_count(m, g1, g2)
    if (g1 == GeomType.HFIELD or g2 == GeomType.HFIELD) and count:
      wp.launch(
        ccd_hfield_kernel_builder(g1, g2, m.opt.ccd_iterations, epa_iterations, geomgeomid, int(m.opt.warn_overflow)),
        dim=d.naconmax,
        inputs=[
          m.opt.ccd_tolerance,
          m.opt.fricmix,
          m.opt.solmix,
          m.geom_type,
          m.geom_condim,
          m.geom_dataid,
          m.geom_priority,
          m.geom_solref,
          m.geom_solimp,
          m.geom_size,
          m.geom_rbound,
          m.geom_friction,
          m.geom_margin,
          m.geom_gap,
          m.geom_adhesion,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_graphadr,
          m.mesh_hullvertadr,
          m.mesh_extrema,
          m.mesh_vert,
          m.mesh_graph,
          m.mesh_hullblk,
          m.mesh_hulledge_vert,
          m.mesh_hulledge_id,
          m.mesh_polynum,
          m.mesh_polyadr,
          m.mesh_polynormal,
          m.mesh_polyvertadr,
          m.mesh_polyvertnum,
          m.mesh_polyvert,
          m.mesh_polymapadr,
          m.mesh_polymapnum,
          m.mesh_polymap,
          m.hfield_size,
          m.hfield_nrow,
          m.hfield_ncol,
          m.hfield_adr,
          m.hfield_data,
          m.pair_dim,
          m.pair_solref,
          m.pair_solreffriction,
          m.pair_solimp,
          m.pair_margin,
          m.pair_gap,
          m.pair_adhesion,
          m.pair_friction,
          m.mesh_graphvert,
          d.geom_xpos,
          d.geom_xquat,
          d.naconmax,
          d.naccdmax,
          d.ncollision,
          ctx.collision_pair,
          ctx.collision_pairid,
          ctx.collision_worldid,
          ctx.epa_vert,
          ctx.epa_vert_index,
          ctx.epa_face,
          ctx.epa_pr,
          ctx.epa_norm2,
          ctx.epa_horizon,
          ctx.nccd,
        ],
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
          d.contact.efc_address,
          d.contact.worldid,
          d.contact.type,
          d.contact.geomcollisionid,
          d.contact.adhesion,
          d.nacon,
          d.overflow,
        ],
      )

  if not convex_types:
    return

  device = d.ncollision.device
  use_extrema = should_use_mesh_extrema(m.mesh_hullvert_p75, m.mesh_hullvert_max, device.is_cuda, device.arch)

  if use_packed:
    # Zero on every call because ctx is reused across steps; bucket_offsets holds
    # per-bucket counts, then exclusive-scan write cursors, then final CSR offsets
    # after scatter advances each cursor to its end.
    ctx.bucket_offsets.zero_()
    pack_block_dim = 1 if device.is_cpu else _PACK_BLOCK_DIM
    num_blocks = (d.naconmax + pack_block_dim - 1) // pack_block_dim
    assert all(0 <= bucket < 64 for _, _, bucket in convex_types)
    eligible = wp.uint64(sum(1 << bucket for _, _, bucket in convex_types))
    wp.launch_tiled(
      _count_convex_pairs,
      dim=num_blocks,
      inputs=[m.geom_type, d.ncollision, ctx.collision_pair, eligible],
      outputs=[ctx.bucket_offsets],
      block_dim=pack_block_dim,
    )
    wp.launch(
      _convex_bucket_offsets,
      dim=1,
      inputs=[m.block_dim.convex_ccd],
      outputs=[ctx.bucket_offsets, ctx.bucket_block_offsets],
    )
    active_buckets = tuple(bucket for _, _, bucket in convex_types)
    wp.launch_tiled(
      _scatter_convex_pairs(active_buckets),
      dim=num_blocks,
      inputs=[m.geom_type, d.ncollision, ctx.collision_pair, eligible],
      outputs=[ctx.bucket_offsets, ctx.packed_candidate_indices],
      block_dim=pack_block_dim,
    )

  if use_split:
    ctx.nepa.zero_()
    split_use_extrema = use_extrema and any(g1 == GeomType.MESH or g2 == GeomType.MESH for g1, g2, _ in convex_types)
    gjk_k = _gjk_kernel_builder(
      m.opt.ccd_iterations,
      use_multiccd,
      m.block_dim.convex_ccd,
      int(m.opt.warn_overflow),
      convex_types,
      use_packed,
      split_use_extrema,
    )
    gjk_grid = ccd_grid_size(gjk_k, d.naconmax, device)
    if use_packed:
      gjk_grid = ((gjk_grid + m.block_dim.convex_ccd - 1) // m.block_dim.convex_ccd) * m.block_dim.convex_ccd
    wp.launch(
      gjk_k,
      dim=gjk_grid,
      block_dim=m.block_dim.convex_ccd,
      inputs=[
        m.opt.ccd_tolerance,
        m.opt.fricmix,
        m.opt.solmix,
        m.geom_type,
        m.geom_condim,
        m.geom_dataid,
        m.geom_priority,
        m.geom_solref,
        m.geom_solimp,
        m.geom_size,
        m.geom_friction,
        m.geom_margin,
        m.geom_gap,
        m.geom_adhesion,
        m.mesh_vertadr,
        m.mesh_vertnum,
        m.mesh_graphadr,
        m.mesh_hullvertadr,
        m.mesh_extrema,
        m.mesh_vert,
        m.mesh_graph,
        m.mesh_hullblk,
        m.mesh_hulledge_vert,
        m.mesh_hulledge_id,
        m.mesh_polynum,
        m.mesh_polyadr,
        m.mesh_polyvertadr,
        m.mesh_polyvertnum,
        m.mesh_polyvert,
        m.mesh_polymapadr,
        m.mesh_polymapnum,
        m.mesh_polymap,
        m.pair_dim,
        m.pair_solref,
        m.pair_solreffriction,
        m.pair_solimp,
        m.pair_margin,
        m.pair_gap,
        m.pair_adhesion,
        m.pair_friction,
        m.mesh_graphvert,
        d.geom_xpos,
        d.geom_xquat,
        d.naconmax,
        d.naccdmax,
        d.ncollision,
        gjk_grid,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        # Unused non-None placeholder when packed buffers are not allocated.
        ctx.packed_candidate_indices if use_packed else ctx.nccd,
        ctx.bucket_offsets if use_packed else ctx.nccd,
        ctx.bucket_block_offsets if use_packed else ctx.nccd,
      ],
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
        d.contact.efc_address,
        d.contact.worldid,
        d.contact.type,
        d.contact.geomcollisionid,
        d.contact.adhesion,
        d.nacon,
        d.overflow,
        ctx.nepa,
        ctx.epa_collisionid,
        ctx.epa_meta,
        ctx.epa_dist,
        ctx.epa_x1,
        ctx.epa_x2,
        ctx.epa_simplex1,
        ctx.epa_simplex2,
        ctx.epa_simplex_index1,
        ctx.epa_simplex_index2,
      ],
    )
    epa_k = _epa_kernel_builder(
      epa_iterations,
      use_multiccd,
      m.block_dim.convex_ccd,
      int(m.opt.warn_overflow),
      convex_types,
      split_use_extrema,
    )
    epa_grid = min(ccd_grid_size(epa_k, d.naccdmax, device), ctx.epa_vert.shape[0])
    wp.launch(
      epa_k,
      dim=epa_grid,
      block_dim=m.block_dim.convex_ccd,
      inputs=[
        m.opt.ccd_tolerance,
        m.opt.fricmix,
        m.opt.solmix,
        m.geom_condim,
        m.geom_dataid,
        m.geom_priority,
        m.geom_solref,
        m.geom_solimp,
        m.geom_size,
        m.geom_friction,
        m.geom_margin,
        m.geom_gap,
        m.geom_adhesion,
        m.mesh_vertadr,
        m.mesh_vertnum,
        m.mesh_graphadr,
        m.mesh_hullvertadr,
        m.mesh_extrema,
        m.mesh_vert,
        m.mesh_graph,
        m.mesh_hullblk,
        m.mesh_hulledge_vert,
        m.mesh_hulledge_id,
        m.mesh_polynum,
        m.mesh_polyadr,
        m.mesh_polynormal,
        m.mesh_polyvertadr,
        m.mesh_polyvertnum,
        m.mesh_polyvert,
        m.mesh_polymapadr,
        m.mesh_polymapnum,
        m.mesh_polymap,
        m.pair_dim,
        m.pair_solref,
        m.pair_solreffriction,
        m.pair_solimp,
        m.pair_margin,
        m.pair_gap,
        m.pair_adhesion,
        m.pair_friction,
        m.mesh_graphvert,
        d.geom_xpos,
        d.geom_xquat,
        d.naconmax,
        d.naccdmax,
        epa_grid,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.epa_vert,
        ctx.epa_vert_index,
        ctx.epa_face,
        ctx.epa_pr,
        ctx.epa_norm2,
        ctx.epa_horizon,
        ctx.multiccd_polygon,
        ctx.multiccd_clipped,
        ctx.multiccd_pnormal,
        ctx.multiccd_pdist,
        ctx.multiccd_idx1,
        ctx.multiccd_idx2,
        ctx.multiccd_n1,
        ctx.multiccd_n2,
        ctx.multiccd_edge,
        ctx.multiccd_endvert,
        ctx.multiccd_face1,
        ctx.multiccd_face2,
        ctx.nepa,
        ctx.epa_collisionid,
        ctx.epa_meta,
        ctx.epa_dist,
        ctx.epa_x1,
        ctx.epa_x2,
        ctx.epa_simplex1,
        ctx.epa_simplex2,
        ctx.epa_simplex_index1,
        ctx.epa_simplex_index2,
      ],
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
        d.contact.efc_address,
        d.contact.worldid,
        d.contact.type,
        d.contact.geomcollisionid,
        d.contact.adhesion,
        d.nacon,
        d.overflow,
      ],
    )
    return

  # 1-stage fused path: single packed launch when use_packed, else direct per-pair-type launch
  launch_batches = (convex_types,) if use_packed else tuple((pt,) for pt in convex_types)
  for pair_types in launch_batches:
    pair_has_mesh = any(g1 == GeomType.MESH or g2 == GeomType.MESH for g1, g2, _ in pair_types)
    ccd_k = ccd_kernel_builder(
      m.opt.ccd_iterations,
      epa_iterations,
      use_multiccd,
      m.block_dim.convex_ccd,
      int(m.opt.warn_overflow),
      pair_types,
      use_packed,
      use_extrema and pair_has_mesh,
    )
    ccd_grid = ccd_grid_size(ccd_k, d.naconmax, device)
    if use_packed:
      ccd_grid = ((ccd_grid + m.block_dim.convex_ccd - 1) // m.block_dim.convex_ccd) * m.block_dim.convex_ccd
    if ctx.epa_vert.shape[0] < d.naccdmax:
      # a scratch row per thread; _ccd_scratch_rows is a multiple of block_dim when < naccdmax
      ccd_grid = min(ccd_grid, ctx.epa_vert.shape[0])
    assert not use_packed or (ccd_grid >= m.block_dim.convex_ccd and ccd_grid % m.block_dim.convex_ccd == 0)
    wp.launch(
      ccd_k,
      dim=ccd_grid,
      block_dim=m.block_dim.convex_ccd,
      inputs=[
        m.opt.ccd_tolerance,
        m.opt.fricmix,
        m.opt.solmix,
        m.geom_type,
        m.geom_condim,
        m.geom_dataid,
        m.geom_priority,
        m.geom_solref,
        m.geom_solimp,
        m.geom_size,
        m.geom_friction,
        m.geom_margin,
        m.geom_gap,
        m.geom_adhesion,
        m.mesh_vertadr,
        m.mesh_vertnum,
        m.mesh_graphadr,
        m.mesh_hullvertadr,
        m.mesh_extrema,
        m.mesh_vert,
        m.mesh_graph,
        m.mesh_hullblk,
        m.mesh_hulledge_vert,
        m.mesh_hulledge_id,
        m.mesh_polynum,
        m.mesh_polyadr,
        m.mesh_polynormal,
        m.mesh_polyvertadr,
        m.mesh_polyvertnum,
        m.mesh_polyvert,
        m.mesh_polymapadr,
        m.mesh_polymapnum,
        m.mesh_polymap,
        m.pair_dim,
        m.pair_solref,
        m.pair_solreffriction,
        m.pair_solimp,
        m.pair_margin,
        m.pair_gap,
        m.pair_adhesion,
        m.pair_friction,
        m.mesh_graphvert,
        d.geom_xpos,
        d.geom_xquat,
        d.naconmax,
        d.naccdmax,
        d.ncollision,
        ccd_grid,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.epa_vert,
        ctx.epa_vert_index,
        ctx.epa_face,
        ctx.epa_pr,
        ctx.epa_norm2,
        ctx.epa_horizon,
        ctx.multiccd_polygon,
        ctx.multiccd_clipped,
        ctx.multiccd_pnormal,
        ctx.multiccd_pdist,
        ctx.multiccd_idx1,
        ctx.multiccd_idx2,
        ctx.multiccd_n1,
        ctx.multiccd_n2,
        ctx.multiccd_edge,
        ctx.multiccd_endvert,
        ctx.multiccd_face1,
        ctx.multiccd_face2,
        ctx.nccd,
        # Unused non-None placeholder when packed buffers are not allocated.
        ctx.packed_candidate_indices if use_packed else ctx.nccd,
        ctx.bucket_offsets if use_packed else ctx.nccd,
        ctx.bucket_block_offsets if use_packed else ctx.nccd,
      ],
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
        d.contact.efc_address,
        d.contact.worldid,
        d.contact.type,
        d.contact.geomcollisionid,
        d.contact.adhesion,
        d.nacon,
        d.overflow,
      ],
    )
