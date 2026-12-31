# Copyright 2026 DeepMind Technologies Limited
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
"""MJX Warp types.

DO NOT EDIT. This file is auto-generated.
"""

import dataclasses
import typing
from typing import Tuple
import jax
from jax import tree_util
from jax.interpreters import batching
from mujoco.mjx._src import dataclasses as mjx_dataclasses
import numpy as np

if typing.TYPE_CHECKING:
  GraphMode = int

  @dataclasses.dataclass
  class Callback:
    pass

else:
  try:
    import warp as wp

    GraphMode = wp.JaxCallableGraphMode
    from mujoco.mjx.third_party.mujoco_warp._src import types as mjwp_types

    Callback = mjwp_types.Callback
  except (ImportError, AttributeError):
    GraphMode = int
    Callback = None
PyTreeNode = mjx_dataclasses.PyTreeNode


@dataclasses.dataclass(frozen=True)
@tree_util.register_pytree_node_class
class LaneSet:
  """Lanes of one kinematics launch.

  A lane is one thread. It computes one joint of a body, or a body without
  joints, and reads the
  poses of its ancestors from the other lanes of its group.

  Attributes:
    lane: (body id, joint id or -1, 1 if the lane starts its body | 2 if it ends
      it | 4 if its joint is free, id of a parent body whose pose an earlier
      launch stored or -1); body id -1 pads a group
    ancestorid: lane of the ancestor 2**i lanes up within the group, -1 if none
      (nround, nlane)
    group: number of lanes per group
  """

  lane: np.ndarray
  ancestorid: np.ndarray
  group: int

  def __eq__(self, other) -> bool:
    if self.__class__ is not other.__class__:
      return NotImplemented
    return (
        self.group == other.group
        and np.array_equal(np.asarray(self.lane), np.asarray(other.lane))
        and np.array_equal(
            np.asarray(self.ancestorid), np.asarray(other.ancestorid)
        )
    )

  def __hash__(self) -> int:
    lane = np.asarray(self.lane)
    ancestorid = np.asarray(self.ancestorid)
    return hash((
        self.group,
        lane.dtype.str,
        lane.shape,
        lane.tobytes(),
        ancestorid.dtype.str,
        ancestorid.shape,
        ancestorid.tobytes(),
    ))

  def tree_flatten(self):
    children = list(getattr(self, k) for k in self.__dataclass_fields__)
    return (children, None)

  @classmethod
  def tree_unflatten(cls, aux_data, children):
    del aux_data
    return cls(*children)


@dataclasses.dataclass(frozen=True)
@tree_util.register_pytree_node_class
class TileSet:
  """Tiling configuration for decomposable block diagonal matrix.

  For non-square, non-block-diagonal tiles, use two tilesets.

  Attributes:
    adr: address of each tile in the set
    size: size of all the tiles in this set
    elemid: flat CSR gather indices for tiled blocks; empty selects the
      native-layout scalar path
  """

  adr: np.ndarray
  size: int
  elemid: np.ndarray = dataclasses.field(
      default_factory=lambda: np.array([], dtype=np.int32)
  )

  def __eq__(self, other) -> bool:
    if self.__class__ is not other.__class__:
      return NotImplemented
    return self.size == other.size and np.array_equal(
        np.asarray(self.adr), np.asarray(other.adr)
    )

  def __hash__(self) -> int:
    adr = np.asarray(self.adr)
    return hash((self.size, adr.dtype.str, adr.shape, adr.tobytes()))

  def tree_flatten(self):
    children = list(getattr(self, k) for k in self.__dataclass_fields__)
    return (children, None)

  @classmethod
  def tree_unflatten(cls, aux_data, children):
    del aux_data
    return cls(*children)


@dataclasses.dataclass(frozen=True)
@tree_util.register_pytree_node_class
class BlockDim:
  """Block dimension settings for kernel launches.

  TODO(team): experimental and may be removed

  Attributes:
    segmented_sort: segmented sort block dimension (collision_driver)
    nxn_broadphase: NXN broadphase block dimension (collision_driver)
    convex_ccd: convex CCD kernel block dimension (collision_convex)
    flex_fps: flex contact FPS block dimension (collision_flex)
    flex_broadphase_bounds: flex bounding box block dimension (collision_flex)
    flex_bvh_query: flex BVH query block dimension (collision_flex)
    island_dsu: island discovery DSU block dimension (island)
    flex_elasticity: flex elasticity block dimension (passive)
    ray: ray block dimension (ray)
    contact_sort: contact sort block dimension (sensor)
    energy_vel_kinetic: energy velocity kinetic block dimension (sensor)
    kinematics_branch: kinematics branch block dimension (smooth)
    cacc_branch: cacc branch block dimension (smooth)
    comvel_branch: comvel branch block dimension (smooth)
    cholesky_factorize: block-dense Cholesky factorize block dimension (smooth)
    cholesky_factorize_solve: block-dense Cholesky factorize+solve block
      dimension (smooth)
    cholesky_solve: Cholesky solve block dimension (smooth)
    small_cholesky: scalar small-block Cholesky block dimension (smooth)
    factor_LD_sparse_fused: sparse LDL factorization block dimension (smooth)
    kinematics_lanes: most kinematics lanes of a block that holds several groups
      (smooth)
    solve_LD_sparse_fused: solve LD sparse fused block dimension (smooth)
    spatial_geom_tendon: spatial tendon geom wrapping block dimension (smooth)
    spatial_tendon_wrap: spatial tendon wrap assembly block dimension (smooth)
    update_gradient_cholesky: update gradient Cholesky block dimension (solver)
    update_gradient_cholesky_blocked: update gradient Cholesky blocked block
      dimension (solver)
    update_gradient_JTDAJ_sparse: update gradient JTDAJ sparse block dimension
      (solver)
    update_gradient_JTDAJ_dense: largest update gradient JTDAJ dense block
      dimension (solver)
    linesearch_iterative: linesearch iterative block dimension (solver)
    update_constraint_qfrc_gradient_sparse_tiled: sparse gradient block
      dimension (solver)
    update_gradient_grad: update gradient grad block dimension (solver)
    solve_search_update_cg: solve search update CG block dimension (solver)
    solve_init_search_cg: solve init search CG block dimension (solver)
    contact_jac_tiled: contact Jacobian tiled block dimension (solver)
    noslip_solve: noslip solve block dimension, one thread per world (solver)
    solve_megakernel: Newton iteration loop per world block dimension (solver)
    warmstart_cost: discrete warmstart cost comparison block dimension (solver)
    contact_jac_sparse: sparse contact Jacobian block dimension (constraint)
    eff_pcg: effective-metric PCG block dimension (derivative)
    discrete_free_gyro: discrete free-body gyroscopic solve block dimension
      (forward)
    ipc_merit: IPC merit function reduction block dimension (ipc)
    ipc_publish: IPC working-set row assignment block dimension (ipc)
    render: render block dimension (render)
  """

  segmented_sort: int = 128
  nxn_broadphase: int = 128
  convex_ccd: int = 64
  flex_fps: int = 256
  flex_broadphase_bounds: int = 64
  flex_bvh_query: int = 64
  island_dsu: int = 32
  flex_elasticity: int = 32
  ray: int = 64
  contact_sort: int = 64
  energy_vel_kinetic: int = 32
  kinematics_branch: int = 32
  cacc_branch: int = 32
  comvel_branch: int = 32
  cholesky_factorize: int = 32
  cholesky_factorize_solve: int = 32
  cholesky_solve: int = 64
  small_cholesky: int = 64
  factor_LD_sparse_fused: int = 64
  kinematics_lanes: int = 64
  solve_LD_sparse_fused: int = 128
  spatial_geom_tendon: int = 32
  spatial_tendon_wrap: int = 32
  update_gradient_cholesky: int = 32
  update_gradient_cholesky_blocked: int = 32
  update_gradient_JTDAJ_sparse: int = 128
  update_gradient_JTDAJ_dense: int = 128
  linesearch_iterative: int = 32
  update_constraint_qfrc_gradient_sparse_tiled: int = 32
  update_gradient_grad: int = 256
  solve_search_update_cg: int = 256
  solve_init_search_cg: int = 256
  contact_jac_tiled: int = 32
  noslip_solve: int = 32
  solve_megakernel: int = 32
  warmstart_cost: int = 256
  contact_jac_sparse: int = 128
  eff_pcg: int = 128
  discrete_free_gyro: int = 128
  ipc_merit: int = 64
  ipc_publish: int = 256
  render: int = 64

  def tree_flatten(self):
    children = list(getattr(self, k) for k in self.__dataclass_fields__)
    return (children, None)

  @classmethod
  def tree_unflatten(cls, aux_data, children):
    del aux_data
    return cls(*children)


class OptionWarp(PyTreeNode):
  """Derived fields from Option."""

  broadphase: int
  broadphase_filter: int
  ccd_iterations: int
  ccd_tolerance: jax.Array
  contact_sensor_maxmatch: int
  deterministic: int
  disableactuator: int
  graph_conditional: bool
  graph_mode: GraphMode
  impratio_invsqrt: jax.Array
  noslip_iterations: int
  noslip_tolerance: jax.Array
  run_collision_detection: bool
  run_qacc_smooth: bool
  run_rne_postconstraint: bool
  sdf_initpoints: int
  sdf_iterations: int
  sleep_tolerance: jax.Array
  warn_overflow: int


class ModelWarp(PyTreeNode):
  """Derived fields from Model."""

  D_colind: np.ndarray
  D_diag: np.ndarray
  D_rowadr: np.ndarray
  D_rownnz: np.ndarray
  M_elemid: np.ndarray
  M_hinit_i: np.ndarray
  M_mulm_entry: np.ndarray
  M_mulm_rowadr: np.ndarray
  M_tile_colmask: np.ndarray
  M_tile_full: bool
  M_tile_has_efmK: bool
  M_tile_offdiag: np.ndarray
  M_tile_size: int
  M_tiles: Tuple[TileSet, ...]
  Minv_block_adr: np.ndarray
  Minv_block_dofmax: int
  Minv_block_total: int
  actuator_armature: jax.Array
  actuator_ctrladr: np.ndarray
  actuator_ctrlnum: np.ndarray
  actuator_ctrlspec: np.ndarray
  actuator_damping: jax.Array
  actuator_dampingpoly: jax.Array
  actuator_delay: jax.Array
  actuator_history: jax.Array
  actuator_historyadr: jax.Array
  actuator_trntype_body_adr: np.ndarray
  block_dim: BlockDim
  body_branch_start: np.ndarray
  body_branches: np.ndarray
  body_fluid_box_adr: np.ndarray
  body_fluid_ellipsoid: np.ndarray
  body_fluid_ellipsoid_adr: np.ndarray
  body_freeadr: np.ndarray
  body_is_free: np.ndarray
  body_isdofancestor: np.ndarray
  body_subtree_treeid: np.ndarray
  body_subtreenum: np.ndarray
  body_tree: Tuple[np.ndarray, ...]
  bvh_aabb: np.ndarray
  bvh_child: np.ndarray
  bvh_nodeid: np.ndarray
  callback: Callback
  cam_distortion: jax.Array
  cam_projection: np.ndarray
  cap_tendonid: np.ndarray
  capblock_tendonid: np.ndarray
  collision_sensor_adr: np.ndarray
  dof_length: jax.Array
  dof_subtreenum: np.ndarray
  efm_BT_adr: np.ndarray
  efm_BT_off: np.ndarray
  efm_BT_row: np.ndarray
  efm_K_colind: np.ndarray
  efm_K_rowadr: np.ndarray
  efm_K_rownnz: np.ndarray
  efm_L_K_src: np.ndarray
  efm_L_M_src: np.ndarray
  efm_L_colind: np.ndarray
  efm_L_comp_adr: np.ndarray
  efm_L_dofid: np.ndarray
  efm_L_rowadr: np.ndarray
  efm_L_rownnz: np.ndarray
  efm_all_covered_or_twist: bool
  efm_chol_active: bool
  efm_dof2blk: np.ndarray
  efm_dofid: np.ndarray
  efm_general_csr: bool
  efm_max_chain: int
  efm_prec_exact: bool
  efm_tree_id: np.ndarray
  efm_tree_off: np.ndarray
  efm_tree_row_off: int
  eq_connect_adr: np.ndarray
  eq_flex_adr: np.ndarray
  eq_flexstrain_adr: np.ndarray
  eq_jnt_adr: np.ndarray
  eq_ten_adr: np.ndarray
  eq_wld_adr: np.ndarray
  flex_activelayers: np.ndarray
  flex_adhesion: np.ndarray
  flex_bending: np.ndarray
  flex_bendingadr: np.ndarray
  flex_bvh_leaf: np.ndarray
  flex_bvh_tree: Tuple[np.ndarray, ...]
  flex_bvhadr: np.ndarray
  flex_bvhflexid: np.ndarray
  flex_bvhnum: np.ndarray
  flex_cagediag: np.ndarray
  flex_cageedge: np.ndarray
  flex_cageedgeadr: np.ndarray
  flex_cageedgeflap: np.ndarray
  flex_cageedgeflexid: np.ndarray
  flex_cageedgelen0: np.ndarray
  flex_cageedgenum: np.ndarray
  flex_cageelem: np.ndarray
  flex_cageelemadr: np.ndarray
  flex_cageelemedge: np.ndarray
  flex_cageelemflexid: np.ndarray
  flex_cageelemnum: np.ndarray
  flex_cagevertadr: np.ndarray
  flex_cell_map: np.ndarray
  flex_celladr: np.ndarray
  flex_cellempty: np.ndarray
  flex_cellnum: np.ndarray
  flex_centered: np.ndarray
  flex_conaffinity: np.ndarray
  flex_condim: np.ndarray
  flex_contype: np.ndarray
  flex_damping: np.ndarray
  flex_dim: np.ndarray
  flex_edge: np.ndarray
  flex_edgeadr: np.ndarray
  flex_edgedamping: np.ndarray
  flex_edgeequality: np.ndarray
  flex_edgeflap: np.ndarray
  flex_edgeflexid: np.ndarray
  flex_edgenum: np.ndarray
  flex_edgestiffness: np.ndarray
  flex_efcnnz: np.ndarray
  flex_efcnum: np.ndarray
  flex_eff_possible: np.ndarray
  flex_elem: np.ndarray
  flex_elem_rodedge: np.ndarray
  flex_elemadr: np.ndarray
  flex_elemdataadr: np.ndarray
  flex_elemedge: np.ndarray
  flex_elemedgeadr: np.ndarray
  flex_elemflexid: np.ndarray
  flex_elemlayer: np.ndarray
  flex_elemnum: np.ndarray
  flex_friction: np.ndarray
  flex_gap: np.ndarray
  flex_geom_id: np.ndarray
  flex_interp_assemblable: bool
  flex_ipc: np.ndarray
  flex_margin: np.ndarray
  flex_node: np.ndarray
  flex_nodeflexid: np.ndarray
  flex_plane_id: np.ndarray
  flex_plasticadr: np.ndarray
  flex_plasticmode: np.ndarray
  flex_priority: np.ndarray
  flex_radius: np.ndarray
  flex_restdensity: np.ndarray
  flex_rigid: np.ndarray
  flex_rod_box_size: np.ndarray
  flex_rod_edgeadr: np.ndarray
  flex_rod_edgenum: np.ndarray
  flex_rod_has_twist: np.ndarray
  flex_rod_hingeadr: np.ndarray
  flex_rod_is_box: np.ndarray
  flex_rod_is_chain: np.ndarray
  flex_rod_root_clamped: np.ndarray
  flex_rod_tail_clamped: np.ndarray
  flex_rodedge_jnt: np.ndarray
  flex_rodedge_vert: np.ndarray
  flex_rodhinge_map: np.ndarray
  flex_selfcollide: np.ndarray
  flex_shell: np.ndarray
  flex_shelladr: np.ndarray
  flex_shelldataadr: np.ndarray
  flex_shellflexid: np.ndarray
  flex_shellnum: np.ndarray
  flex_simple: np.ndarray
  flex_size: np.ndarray
  flex_solimp: np.ndarray
  flex_solref: np.ndarray
  flex_stiff_possible: np.ndarray
  flex_stiffness: np.ndarray
  flex_stiffnessadr: np.ndarray
  flex_vert: np.ndarray
  flex_vert_rodelem: np.ndarray
  flex_vertbodyid: np.ndarray
  flex_vertcell: np.ndarray
  flex_vertflexid: np.ndarray
  flex_vertnode: np.ndarray
  flex_vertweight: np.ndarray
  flex_visc_dof_vert: np.ndarray
  flex_visc_dof_vertadr: np.ndarray
  flex_visc_dof_vertnum: np.ndarray
  flex_viscosity: np.ndarray
  flex_yield: np.ndarray
  flexedge_J_colind: np.ndarray
  flexedge_J_rowadr: np.ndarray
  flexedge_J_rownnz: np.ndarray
  flexedge_efcadr: np.ndarray
  flexedge_efcnnzadr: np.ndarray
  flexedge_invweight0: np.ndarray
  flexedge_length0: np.ndarray
  flexedge_rigid: np.ndarray
  flexelem_weight0: np.ndarray
  flexstrain_J_colind: np.ndarray
  flexstrain_J_rowadr: np.ndarray
  flexstrain_J_rownnz: np.ndarray
  flexvert_weight0: np.ndarray
  flg_adhesion: bool
  geom_adhesion: jax.Array
  geom_pair_type_count: Tuple[int, ...]
  geom_plugin_index: np.ndarray
  geom_surfacevel: jax.Array
  h_invperm: np.ndarray
  h_perm: np.ndarray
  has_0d_flex: bool
  has_1d_flex: bool
  has_2d_flex: bool
  has_3d_flex: bool
  has_actuator_dcmotor: bool
  has_actuator_wrap: bool
  has_cylinder_geom: bool
  has_efm_actuator: bool
  has_ellipsoid_geom: bool
  has_flex_2d_bending: bool
  has_flex_edge_stiff_damp: bool
  has_flex_elasticity: bool
  has_flex_elem_geom_3d: bool
  has_flex_elem_geom_3d_ipc: bool
  has_flex_elem_geom_contact: bool
  has_flex_elem_geom_contact_ipc: bool
  has_flex_flex_collide: bool
  has_flex_flex_contact: bool
  has_flex_flex_contact_ipc: bool
  has_flex_geom_contact: bool
  has_flex_geom_contact_ipc: bool
  has_flex_ipc: bool
  has_flex_ipc_interp: bool
  has_flex_pressure: bool
  has_flex_rod_box: bool
  has_flex_selfcollide: bool
  has_flex_selfcollide_ipc: bool
  has_flex_selfcollide_native: bool
  has_flex_snh: bool
  has_flex_stiff: bool
  has_flex_viscosity: bool
  has_fluid: bool
  has_h_perm: bool
  has_ipc_eligible_flex: bool
  has_ipc_interp_flex: bool
  has_non_ipc_flex: bool
  has_non_ipc_global_flex: bool
  has_non_simple_flex: bool
  has_plane_geom: bool
  has_reducible_flex: bool
  has_reducible_flex_pair: bool
  has_sdf_geom: bool
  has_sensor_collision_interval: bool
  has_sensor_delay: bool
  has_sensor_history: bool
  has_tendon_damping: bool
  has_tendon_stiffness: bool
  has_unsupported_flex_interp: bool
  ipc_edge: np.ndarray
  ipc_edge_tri: np.ndarray
  ipc_flex_error: int
  ipc_fric_max_dof: int
  ipc_max_nge: int
  ipc_max_ngv: int
  ipc_max_pin_dofs: int
  ipc_node_emass: np.ndarray
  ipc_tet_adr: np.ndarray
  ipc_tet_tri: np.ndarray
  ipc_tri: np.ndarray
  ipc_tri_adr: np.ndarray
  ipc_tri_edge: np.ndarray
  ipc_vert_cell_hi: np.ndarray
  ipc_vert_cell_lo: np.ndarray
  ipc_vert_is_surf: np.ndarray
  ipc_vert_varea: np.ndarray
  is_sparse: bool
  island_tree_nv: int
  jnt_actuatorid: np.ndarray
  jnt_limited_ball_adr: np.ndarray
  jnt_limited_slide_hinge_adr: np.ndarray
  jnt_plasticadr: np.ndarray
  jnt_springyield: jax.Array
  kinematics_lanes: Tuple[LaneSet, ...]
  light_bodyid: np.ndarray
  light_targetbodyid: np.ndarray
  mapD2M: np.ndarray
  mapM2D: np.ndarray
  mapM2M: np.ndarray
  mat_texrepeat: jax.Array
  mat_texuniform: jax.Array
  max_efc_J_rownnz: int
  max_flex_dim: int
  max_flex_interp_npc: int
  max_ten_J_rownnz: int
  max_wrap_chain: int
  mesh_extrema: np.ndarray
  mesh_graphvert: np.ndarray
  mesh_hullblk: np.ndarray
  mesh_hulledge_id: np.ndarray
  mesh_hulledge_vert: np.ndarray
  mesh_hullvert_max: int
  mesh_hullvert_p75: int
  mesh_hullvertadr: np.ndarray
  mesh_polyadr: np.ndarray
  mesh_polymap: np.ndarray
  mesh_polymapadr: np.ndarray
  mesh_polymapnum: np.ndarray
  mesh_polynormal: np.ndarray
  mesh_polynum: np.ndarray
  mesh_polyvert: np.ndarray
  mesh_polyvertadr: np.ndarray
  mesh_polyvertnum: np.ndarray
  mocap_bodyid: np.ndarray
  nJfe: int
  nJfs: int
  nJtenslip: int
  nacttrnbody: int
  nactuator: int
  nbranch: int
  nbvh: int
  nbvhdynamic: int
  nbvhstatic: int
  ncap: int
  ncapblock: int
  nefmBT: int
  nefmK: int
  nefmL: int
  nefm_tree_blk: int
  nefm_tree_val: int
  nefmdof: int
  neq_flexstrain: int
  nflexbending: int
  nflexcageedge: int
  nflexcageelem: int
  nflexcagevert: int
  nflexcell: int
  nflexedge: int
  nflexelem: int
  nflexelemdata: int
  nflexelemedge: int
  nflexintcell: int
  nflexnode: int
  nflexrodedge: int
  nflexrodhinge: int
  nflexshelldata: int
  nflexstiffness: int
  nflexvert: int
  nflexviscdof: int
  nflexviscdofvert: int
  nmaxcondim: int
  nmaxpyramid: int
  nmeshdegmax: int
  nmeshhullblk: int
  nmeshhullvert: int
  noct: int
  nplugin: int
  npolygonmax: int
  nrangefinder: int
  nsensor_contact_sort_acc: int
  nsensor_contact_sort_pos: int
  nsensor_contact_sort_vel: int
  nsensorcollision: int
  nsensortaxel: int
  ntactileweld: int
  ntree: int
  nv_pad: int
  nxn_geom_pair: np.ndarray
  nxn_geom_pair_body: np.ndarray
  nxn_geom_pair_filtered: np.ndarray
  nxn_pairid: np.ndarray
  nxn_pairid_filtered: np.ndarray
  nxn_treepair_adr: np.ndarray
  nxn_treepair_body: np.ndarray
  oct_aabb: np.ndarray
  oct_child: np.ndarray
  oct_coeff: np.ndarray
  pair_adhesion: jax.Array
  plugin: np.ndarray
  plugin_attr: np.ndarray
  qD_fullm_i: np.ndarray
  qD_fullm_j: np.ndarray
  qLD_all_updates: np.ndarray
  qLD_block_adr: np.ndarray
  qLD_block_total: int
  qLD_fused_level_adr: np.ndarray
  qLD_fused_pair_adr: np.ndarray
  qLD_fused_pairs: np.ndarray
  qLD_level_offsets: np.ndarray
  qLD_updates: Tuple[np.ndarray, ...]
  rangefinder_sensor_adr: np.ndarray
  sensor_acc_adr: np.ndarray
  sensor_collision_start_adr: np.ndarray
  sensor_contact_acc_adr: np.ndarray
  sensor_contact_pos_adr: np.ndarray
  sensor_contact_vel_adr: np.ndarray
  sensor_delay: jax.Array
  sensor_delayed_stages: int
  sensor_delayed_types: int
  sensor_e_kinetic: bool
  sensor_e_potential: bool
  sensor_history: jax.Array
  sensor_history_stages: int
  sensor_historyadr: jax.Array
  sensor_interval: jax.Array
  sensor_limitfrc_adr: np.ndarray
  sensor_limitpos_adr: np.ndarray
  sensor_limitvel_adr: np.ndarray
  sensor_maybe_plain_types: int
  sensor_plain_stages: int
  sensor_plain_types: int
  sensor_pos_adr: np.ndarray
  sensor_rangefinder_adr: np.ndarray
  sensor_rangefinder_bodyid: np.ndarray
  sensor_rne_postconstraint: bool
  sensor_stage_acc_adr: np.ndarray
  sensor_stage_pos_adr: np.ndarray
  sensor_stage_vel_adr: np.ndarray
  sensor_subtree_vel: bool
  sensor_tendonactfrc_adr: np.ndarray
  sensor_touch_adr: np.ndarray
  sensor_user_stages: int
  sensor_vel_adr: np.ndarray
  taxel_sensorid: np.ndarray
  taxel_vertadr: np.ndarray
  ten_J_colind: np.ndarray
  ten_J_rowadr: np.ndarray
  ten_J_rownnz: np.ndarray
  tendon_actuatorid: np.ndarray
  tendon_capadr: np.ndarray
  tendon_capnum: np.ndarray
  tendon_geom_adr: np.ndarray
  tendon_geom_wrapadr: np.ndarray
  tendon_jnt_adr: np.ndarray
  tendon_limited_adr: np.ndarray
  tendon_plasticadr: np.ndarray
  tendon_site_pair_adr: np.ndarray
  tendon_slipadr: np.ndarray
  tendon_springyield: jax.Array
  tendon_tensionref: np.ndarray
  tendon_treeid: np.ndarray
  tendon_treenum: np.ndarray
  tree_bodynum: np.ndarray
  tree_dofadr: np.ndarray
  tree_dofnum: np.ndarray
  tree_sleep_policy: jax.Array
  weld_tactile_id: np.ndarray
  wrap_capstan: jax.Array
  wrap_chain_adr: np.ndarray
  wrap_geom_adr: np.ndarray
  wrap_geom_lca: np.ndarray
  wrap_jnt_adr: np.ndarray
  wrap_pulley_adr: np.ndarray
  wrap_site_adr: np.ndarray
  wrap_site_pair_adr: np.ndarray
  wrap_site_pair_lca: np.ndarray


class DataWarp(PyTreeNode):
  """Derived fields from Data."""

  M: jax.Array
  actuator_moment: jax.Array
  actuator_velocity: jax.Array
  body_awake: jax.Array
  body_awake_ind: jax.Array
  cacc: jax.Array
  cap_beta: jax.Array
  cap_weight: jax.Array
  capblock_beta: jax.Array
  capblock_efcadr: jax.Array
  capblock_num: jax.Array
  capblock_weight: jax.Array
  cfrc_ext: jax.Array
  cfrc_int: jax.Array
  cinert: jax.Array
  contact__adhesion: jax.Array
  contact__dim: jax.Array
  contact__dist: jax.Array
  contact__efc_address: jax.Array
  contact__elem: jax.Array
  contact__flex: jax.Array
  contact__frame: jax.Array
  contact__friction: jax.Array
  contact__geom: jax.Array
  contact__geomcollisionid: jax.Array
  contact__includemargin: jax.Array
  contact__pos: jax.Array
  contact__solimp: jax.Array
  contact__solref: jax.Array
  contact__solreffriction: jax.Array
  contact__surfacevel: jax.Array
  contact__type: jax.Array
  contact__vert: jax.Array
  contact__worldid: jax.Array
  crb: jax.Array
  dof_awake_ind: jax.Array
  dof_frictionadr: jax.Array
  dof_island: jax.Array
  dof_islandid: jax.Array
  efc__D: jax.Array
  efc__J: jax.Array
  efc__J_colind: jax.Array
  efc__J_rowadr: jax.Array
  efc__J_rownnz: jax.Array
  efc__Jqvel: jax.Array
  efc__Ma: jax.Array
  efc__aref: jax.Array
  efc__force: jax.Array
  efc__frictionloss: jax.Array
  efc__id: jax.Array
  efc__island: jax.Array
  efc__jtdaj_adr: jax.Array
  efc__jtdaj_nblock: jax.Array
  efc__jtdaj_nrow: jax.Array
  efc__margin: jax.Array
  efc__pos: jax.Array
  efc__state: jax.Array
  efc__type: jax.Array
  efc__vel: jax.Array
  efc_islandid: jax.Array
  efm_K_val: jax.Array
  efm_L_val: jax.Array
  efm_as: jax.Array
  efm_c: jax.Array
  efm_ca: jax.Array
  efm_diag: jax.Array
  efm_fluid: jax.Array
  efm_ts: jax.Array
  energy: jax.Array
  flex_aabb_max: jax.Array
  flex_aabb_min: jax.Array
  flex_hessian_valid: jax.Array
  flex_rod_chain_ok: jax.Array
  flex_rod_chain_valid: jax.Array
  flex_rod_end_torque: jax.Array
  flex_rod_frame0_loc: jax.Array
  flex_rod_frame0_ref: jax.Array
  flex_rod_ref_ok: jax.Array
  flex_rod_tail_loc: jax.Array
  flex_rodedge_frc: jax.Array
  flex_rodedge_grad: jax.Array
  flex_rodedge_ktheta: jax.Array
  flex_rodedge_tridiag: jax.Array
  flex_rodhinge_Wd: jax.Array
  flex_rodhinge_Wk: jax.Array
  flex_rodhinge_g: jax.Array
  flex_rodhinge_om0: jax.Array
  flexedge_J: jax.Array
  flexedge_hessian: jax.Array
  flexedge_length: jax.Array
  flexedge_velocity: jax.Array
  flexnode_xpos: jax.Array
  flexvert_conage: jax.Array
  flexvert_hessian: jax.Array
  flexvert_lambda: jax.Array
  flexvert_xpos: jax.Array
  geom_xquat: jax.Array
  island_dofadr: jax.Array
  island_groups__dof_densecol: jax.Array
  island_groups__dof_group: jax.Array
  island_groups__efc_group: jax.Array
  island_groups__group_asleep: jax.Array
  island_groups__group_dense: jax.Array
  island_groups__group_idofadr: jax.Array
  island_groups__group_iefcadr: jax.Array
  island_groups__group_island0: jax.Array
  island_groups__group_nefc: jax.Array
  island_groups__group_nisland: jax.Array
  island_groups__group_nv: jax.Array
  island_groups__island_acc: jax.Array
  island_groups__island_count: jax.Array
  island_groups__island_cursor: jax.Array
  island_groups__island_group: jax.Array
  island_groups__island_parent: jax.Array
  island_groups__island_rowadr: jax.Array
  island_groups__ngroup: jax.Array
  island_groups__njmax: int
  island_groups__ntree: int
  island_groups__nv: int
  island_groups__nworld: int
  island_groups__tree_group: jax.Array
  island_groups__tree_iofs: jax.Array
  island_groups__tree_nrow: jax.Array
  island_groups__width: int
  island_idofadr: jax.Array
  island_iefcadr: jax.Array
  island_ne: jax.Array
  island_nefc: jax.Array
  island_nf: jax.Array
  island_nv: jax.Array
  island_order: bool
  light_xdir: jax.Array
  light_xpos: jax.Array
  map_dof2idof: jax.Array
  map_efc2iefc: jax.Array
  map_idof2dof: jax.Array
  map_iefc2efc: jax.Array
  moment_colind: jax.Array
  moment_rowadr: jax.Array
  moment_rownnz: jax.Array
  naccdmax: int
  nacon: jax.Array
  naconmax: int
  nbody_awake: jax.Array
  ncollision: jax.Array
  ne: jax.Array
  nefc: jax.Array
  nf: jax.Array
  nidof: jax.Array
  nisland: jax.Array
  njmax: int
  njmax_nnz: int
  njmax_pad: int
  nl: jax.Array
  ntree_awake: jax.Array
  nv_awake: jax.Array
  nworld: int
  nxn_awake_tp_count: jax.Array
  nxn_awake_tp_id: jax.Array
  nxn_awake_tp_prefix: jax.Array
  overflow: jax.Array
  qH: jax.Array
  qHDiagInv: jax.Array
  qHLD: jax.Array
  qLD: jax.Array
  qLDiagInv: jax.Array
  qLU: jax.Array
  qfrc_adhesion: jax.Array
  qfrc_damper: jax.Array
  qfrc_spring: jax.Array
  site_xquat: jax.Array
  solver_niter: jax.Array
  subtree_angmom: jax.Array
  subtree_linvel: jax.Array
  ten_J: jax.Array
  ten_Jslip: jax.Array
  ten_tref: jax.Array
  ten_velocity: jax.Array
  ten_wrapadr: jax.Array
  ten_wrapnum: jax.Array
  tree_asleep: jax.Array
  tree_awake: jax.Array
  tree_island: jax.Array
  wrap_obj: jax.Array
  wrap_xpos: jax.Array
  xiquat: jax.Array
  _jax_token: jax.Array = dataclasses.field(
      default_factory=lambda: jax.numpy.zeros((), dtype=jax.numpy.int32)
  )
  shape = property(lambda self: self.cacc.shape)


DATA_NON_VMAP = {
    'contact__adhesion',
    'contact__dim',
    'contact__dist',
    'contact__efc_address',
    'contact__elem',
    'contact__flex',
    'contact__frame',
    'contact__friction',
    'contact__geom',
    'contact__geomcollisionid',
    'contact__includemargin',
    'contact__pos',
    'contact__solimp',
    'contact__solref',
    'contact__solreffriction',
    'contact__surfacevel',
    'contact__type',
    'contact__vert',
    'contact__worldid',
    'island_groups__njmax',
    'island_groups__ntree',
    'island_groups__nv',
    'island_groups__nworld',
    'island_groups__width',
    'island_order',
    'naccdmax',
    'nacon',
    'naconmax',
    'ncollision',
    'njmax',
    'njmax_nnz',
    'njmax_pad',
    'nworld',
}


def _to_elt(cont, _, d, axis):
  return DataWarp(**{
      f.name: (
          cont(getattr(d, f.name), axis)
          if f.name not in DATA_NON_VMAP
          else getattr(d, f.name)
      )
      for f in DataWarp.fields()
  })


def _from_elt(cont, axis_size, d, axis_dest):
  return DataWarp(**{
      f.name: (
          cont(axis_size, getattr(d, f.name), axis_dest)
          if f.name not in DATA_NON_VMAP
          else getattr(d, f.name)
      )
      for f in DataWarp.fields()
  })


batching.register_vmappable(DataWarp, int, int, _to_elt, _from_elt, None)

_NDIM = {
    'Data': {
        'M': 2,
        '_jax_token': 1,
        'act': 2,
        'act_dot': 2,
        'actuator_force': 2,
        'actuator_length': 2,
        'actuator_moment': 2,
        'actuator_velocity': 2,
        'body_awake': 2,
        'body_awake_ind': 2,
        'cacc': 3,
        'cam_xmat': 4,
        'cam_xpos': 3,
        'cap_beta': 2,
        'cap_weight': 2,
        'capblock_beta': 3,
        'capblock_efcadr': 2,
        'capblock_num': 2,
        'capblock_weight': 3,
        'cdof': 3,
        'cdof_dot': 3,
        'cfrc_ext': 3,
        'cfrc_int': 3,
        'cinert': 3,
        'contact__adhesion': 1,
        'contact__dim': 1,
        'contact__dist': 1,
        'contact__efc_address': 2,
        'contact__elem': 2,
        'contact__flex': 2,
        'contact__frame': 3,
        'contact__friction': 2,
        'contact__geom': 2,
        'contact__geomcollisionid': 1,
        'contact__includemargin': 1,
        'contact__pos': 2,
        'contact__solimp': 2,
        'contact__solref': 2,
        'contact__solreffriction': 2,
        'contact__surfacevel': 2,
        'contact__type': 1,
        'contact__vert': 2,
        'contact__worldid': 1,
        'crb': 3,
        'ctrl': 2,
        'cvel': 3,
        'dof_awake_ind': 2,
        'dof_frictionadr': 2,
        'dof_island': 2,
        'dof_islandid': 2,
        'efc__D': 2,
        'efc__J': 3,
        'efc__J_colind': 3,
        'efc__J_rowadr': 2,
        'efc__J_rownnz': 2,
        'efc__Jqvel': 2,
        'efc__Ma': 2,
        'efc__aref': 2,
        'efc__force': 2,
        'efc__frictionloss': 2,
        'efc__id': 2,
        'efc__island': 2,
        'efc__jtdaj_adr': 2,
        'efc__jtdaj_nblock': 1,
        'efc__jtdaj_nrow': 2,
        'efc__margin': 2,
        'efc__pos': 2,
        'efc__state': 2,
        'efc__type': 2,
        'efc__vel': 2,
        'efc_islandid': 2,
        'efm_K_val': 2,
        'efm_L_val': 2,
        'efm_as': 2,
        'efm_c': 2,
        'efm_ca': 2,
        'efm_diag': 2,
        'efm_fluid': 2,
        'efm_ts': 2,
        'energy': 2,
        'eq_active': 2,
        'flex_aabb_max': 3,
        'flex_aabb_min': 3,
        'flex_hessian_valid': 2,
        'flex_rod_chain_ok': 2,
        'flex_rod_chain_valid': 2,
        'flex_rod_end_torque': 3,
        'flex_rod_frame0_loc': 4,
        'flex_rod_frame0_ref': 4,
        'flex_rod_ref_ok': 2,
        'flex_rod_tail_loc': 4,
        'flex_rodedge_frc': 3,
        'flex_rodedge_grad': 2,
        'flex_rodedge_ktheta': 2,
        'flex_rodedge_tridiag': 3,
        'flex_rodhinge_Wd': 4,
        'flex_rodhinge_Wk': 4,
        'flex_rodhinge_g': 3,
        'flex_rodhinge_om0': 3,
        'flexedge_J': 2,
        'flexedge_hessian': 4,
        'flexedge_length': 2,
        'flexedge_velocity': 2,
        'flexnode_xpos': 3,
        'flexvert_conage': 2,
        'flexvert_hessian': 3,
        'flexvert_lambda': 2,
        'flexvert_xpos': 3,
        'geom_xpos': 3,
        'geom_xquat': 3,
        'history': 2,
        'island_dofadr': 2,
        'island_groups__dof_densecol': 2,
        'island_groups__dof_group': 2,
        'island_groups__efc_group': 2,
        'island_groups__group_asleep': 2,
        'island_groups__group_dense': 3,
        'island_groups__group_idofadr': 2,
        'island_groups__group_iefcadr': 2,
        'island_groups__group_island0': 2,
        'island_groups__group_nefc': 2,
        'island_groups__group_nisland': 2,
        'island_groups__group_nv': 2,
        'island_groups__island_acc': 2,
        'island_groups__island_count': 2,
        'island_groups__island_cursor': 2,
        'island_groups__island_group': 2,
        'island_groups__island_parent': 2,
        'island_groups__island_rowadr': 2,
        'island_groups__ngroup': 1,
        'island_groups__njmax': 0,
        'island_groups__ntree': 0,
        'island_groups__nv': 0,
        'island_groups__nworld': 0,
        'island_groups__tree_group': 2,
        'island_groups__tree_iofs': 2,
        'island_groups__tree_nrow': 2,
        'island_groups__width': 0,
        'island_idofadr': 2,
        'island_iefcadr': 2,
        'island_ne': 2,
        'island_nefc': 2,
        'island_nf': 2,
        'island_nv': 2,
        'island_order': 0,
        'light_xdir': 3,
        'light_xpos': 3,
        'map_dof2idof': 2,
        'map_efc2iefc': 2,
        'map_idof2dof': 2,
        'map_iefc2efc': 2,
        'mocap_pos': 3,
        'mocap_quat': 3,
        'moment_colind': 2,
        'moment_rowadr': 2,
        'moment_rownnz': 2,
        'naccdmax': 0,
        'nacon': 1,
        'naconmax': 0,
        'nbody_awake': 1,
        'ncollision': 1,
        'ne': 1,
        'nefc': 1,
        'nf': 1,
        'nidof': 1,
        'nisland': 1,
        'njmax': 0,
        'njmax_nnz': 0,
        'njmax_pad': 0,
        'nl': 1,
        'ntree_awake': 1,
        'nv_awake': 1,
        'nworld': 0,
        'nxn_awake_tp_count': 1,
        'nxn_awake_tp_id': 2,
        'nxn_awake_tp_prefix': 2,
        'overflow': 1,
        'plastic': 2,
        'qH': 2,
        'qHDiagInv': 2,
        'qHLD': 2,
        'qLD': 2,
        'qLDiagInv': 2,
        'qLU': 2,
        'qacc': 2,
        'qacc_smooth': 2,
        'qacc_warmstart': 2,
        'qfrc_actuator': 2,
        'qfrc_adhesion': 2,
        'qfrc_applied': 2,
        'qfrc_bias': 2,
        'qfrc_constraint': 2,
        'qfrc_damper': 2,
        'qfrc_fluid': 2,
        'qfrc_gravcomp': 2,
        'qfrc_inverse': 2,
        'qfrc_passive': 2,
        'qfrc_smooth': 2,
        'qfrc_spring': 2,
        'qpos': 2,
        'qvel': 2,
        'sensordata': 2,
        'site_xpos': 3,
        'site_xquat': 3,
        'solver_niter': 1,
        'subtree_angmom': 3,
        'subtree_com': 3,
        'subtree_linvel': 3,
        'ten_J': 2,
        'ten_Jslip': 2,
        'ten_length': 2,
        'ten_tref': 2,
        'ten_velocity': 2,
        'ten_wrapadr': 2,
        'ten_wrapnum': 2,
        'time': 1,
        'tree_asleep': 2,
        'tree_awake': 2,
        'tree_island': 2,
        'userdata': 2,
        'wrap_obj': 3,
        'wrap_xpos': 3,
        'xanchor': 3,
        'xaxis': 3,
        'xfrc_applied': 3,
        'xipos': 3,
        'xiquat': 3,
        'xpos': 3,
        'xquat': 3,
    },
    'Model': {
        'D_colind': 1,
        'D_diag': 1,
        'D_rowadr': 1,
        'D_rownnz': 1,
        'M_colind': 1,
        'M_elemid': 2,
        'M_hinit_i': 1,
        'M_mulm_entry': 2,
        'M_mulm_rowadr': 1,
        'M_rowadr': 1,
        'M_rownnz': 1,
        'M_tile_colmask': 3,
        'M_tile_full': 0,
        'M_tile_has_efmK': 0,
        'M_tile_offdiag': 1,
        'M_tile_size': 0,
        'M_tiles': -1,
        'Minv_block_adr': 1,
        'Minv_block_dofmax': 0,
        'Minv_block_total': 0,
        'actuator_acc0': 2,
        'actuator_actadr': 1,
        'actuator_actearly': 1,
        'actuator_actlimited': 1,
        'actuator_actnum': 1,
        'actuator_actrange': 3,
        'actuator_armature': 2,
        'actuator_biasprm': 3,
        'actuator_biastype': 1,
        'actuator_cranklength': 2,
        'actuator_ctrladr': 1,
        'actuator_ctrllimited': 1,
        'actuator_ctrlnum': 1,
        'actuator_ctrlrange': 3,
        'actuator_ctrlspec': 1,
        'actuator_damping': 2,
        'actuator_dampingpoly': 3,
        'actuator_delay': 2,
        'actuator_dynprm': 3,
        'actuator_dyntype': 1,
        'actuator_efficiency': 3,
        'actuator_forcelimited': 1,
        'actuator_forcerange': 3,
        'actuator_gainprm': 3,
        'actuator_gaintype': 1,
        'actuator_gear': 3,
        'actuator_gravcomp': 1,
        'actuator_group': 1,
        'actuator_history': 3,
        'actuator_historyadr': 2,
        'actuator_lengthrange': 3,
        'actuator_trnid': 2,
        'actuator_trntype': 1,
        'actuator_trntype_body_adr': 1,
        'block_dim__cacc_branch': 0,
        'block_dim__cholesky_factorize': 0,
        'block_dim__cholesky_factorize_solve': 0,
        'block_dim__cholesky_solve': 0,
        'block_dim__comvel_branch': 0,
        'block_dim__contact_jac_sparse': 0,
        'block_dim__contact_jac_tiled': 0,
        'block_dim__contact_sort': 0,
        'block_dim__convex_ccd': 0,
        'block_dim__discrete_free_gyro': 0,
        'block_dim__eff_pcg': 0,
        'block_dim__energy_vel_kinetic': 0,
        'block_dim__factor_LD_sparse_fused': 0,
        'block_dim__flex_broadphase_bounds': 0,
        'block_dim__flex_bvh_query': 0,
        'block_dim__flex_elasticity': 0,
        'block_dim__flex_fps': 0,
        'block_dim__ipc_merit': 0,
        'block_dim__ipc_publish': 0,
        'block_dim__island_dsu': 0,
        'block_dim__kinematics_branch': 0,
        'block_dim__kinematics_lanes': 0,
        'block_dim__linesearch_iterative': 0,
        'block_dim__noslip_solve': 0,
        'block_dim__nxn_broadphase': 0,
        'block_dim__ray': 0,
        'block_dim__render': 0,
        'block_dim__segmented_sort': 0,
        'block_dim__small_cholesky': 0,
        'block_dim__solve_LD_sparse_fused': 0,
        'block_dim__solve_init_search_cg': 0,
        'block_dim__solve_megakernel': 0,
        'block_dim__solve_search_update_cg': 0,
        'block_dim__spatial_geom_tendon': 0,
        'block_dim__spatial_tendon_wrap': 0,
        'block_dim__update_constraint_qfrc_gradient_sparse_tiled': 0,
        'block_dim__update_gradient_JTDAJ_dense': 0,
        'block_dim__update_gradient_JTDAJ_sparse': 0,
        'block_dim__update_gradient_cholesky': 0,
        'block_dim__update_gradient_cholesky_blocked': 0,
        'block_dim__update_gradient_grad': 0,
        'block_dim__warmstart_cost': 0,
        'body_branch_start': 1,
        'body_branches': 1,
        'body_conaffinity': 1,
        'body_contype': 1,
        'body_dofadr': 1,
        'body_dofnum': 1,
        'body_fluid_box_adr': 1,
        'body_fluid_ellipsoid': 1,
        'body_fluid_ellipsoid_adr': 1,
        'body_freeadr': 1,
        'body_geomadr': 1,
        'body_geomnum': 1,
        'body_gravcomp': 2,
        'body_inertia': 3,
        'body_invweight0': 3,
        'body_ipos': 3,
        'body_iquat': 3,
        'body_is_free': 1,
        'body_isdofancestor': 2,
        'body_jntadr': 1,
        'body_jntnum': 1,
        'body_mass': 2,
        'body_mocapid': 1,
        'body_parentid': 1,
        'body_pos': 3,
        'body_quat': 3,
        'body_rootid': 1,
        'body_simple': 1,
        'body_subtree_treeid': 1,
        'body_subtreemass': 2,
        'body_subtreenum': 1,
        'body_tree': -1,
        'body_treeid': 1,
        'body_weldid': 1,
        'bvh_aabb': 3,
        'bvh_child': 2,
        'bvh_nodeid': 1,
        'cam_bodyid': 1,
        'cam_distortion': 3,
        'cam_fovy': 2,
        'cam_intrinsic': 3,
        'cam_mat0': 4,
        'cam_mode': 1,
        'cam_pos': 3,
        'cam_pos0': 3,
        'cam_poscom0': 3,
        'cam_projection': 1,
        'cam_quat': 3,
        'cam_resolution': 2,
        'cam_sensorsize': 3,
        'cam_targetbodyid': 1,
        'cap_tendonid': 1,
        'capblock_tendonid': 1,
        'collision_sensor_adr': 1,
        'dof_Madr': 1,
        'dof_armature': 2,
        'dof_bodyid': 1,
        'dof_damping': 2,
        'dof_dampingpoly': 3,
        'dof_frictionloss': 2,
        'dof_invweight0': 2,
        'dof_jntid': 1,
        'dof_length': 2,
        'dof_parentid': 1,
        'dof_solimp': 3,
        'dof_solref': 3,
        'dof_subtreenum': 1,
        'dof_treeid': 1,
        'efm_BT_adr': 1,
        'efm_BT_off': 1,
        'efm_BT_row': 1,
        'efm_K_colind': 1,
        'efm_K_rowadr': 1,
        'efm_K_rownnz': 1,
        'efm_L_K_src': 1,
        'efm_L_M_src': 1,
        'efm_L_colind': 1,
        'efm_L_comp_adr': 1,
        'efm_L_dofid': 1,
        'efm_L_rowadr': 1,
        'efm_L_rownnz': 1,
        'efm_all_covered_or_twist': 0,
        'efm_chol_active': 0,
        'efm_dof2blk': 1,
        'efm_dofid': 1,
        'efm_general_csr': 0,
        'efm_max_chain': 0,
        'efm_prec_exact': 0,
        'efm_tree_id': 1,
        'efm_tree_off': 1,
        'efm_tree_row_off': 0,
        'eq_active0': 1,
        'eq_connect_adr': 1,
        'eq_data': 3,
        'eq_flex_adr': 1,
        'eq_flexstrain_adr': 1,
        'eq_jnt_adr': 1,
        'eq_obj1id': 1,
        'eq_obj2id': 1,
        'eq_objtype': 1,
        'eq_solimp': 3,
        'eq_solref': 3,
        'eq_ten_adr': 1,
        'eq_type': 1,
        'eq_wld_adr': 1,
        'exclude_signature': 1,
        'flex_activelayers': 1,
        'flex_adhesion': 1,
        'flex_bending': 1,
        'flex_bendingadr': 1,
        'flex_bvh_leaf': 1,
        'flex_bvh_tree': -1,
        'flex_bvhadr': 1,
        'flex_bvhflexid': 1,
        'flex_bvhnum': 1,
        'flex_cagediag': 1,
        'flex_cageedge': 2,
        'flex_cageedgeadr': 1,
        'flex_cageedgeflap': 2,
        'flex_cageedgeflexid': 1,
        'flex_cageedgelen0': 1,
        'flex_cageedgenum': 1,
        'flex_cageelem': 2,
        'flex_cageelemadr': 1,
        'flex_cageelemedge': 2,
        'flex_cageelemflexid': 1,
        'flex_cageelemnum': 1,
        'flex_cagevertadr': 1,
        'flex_cell_map': 2,
        'flex_celladr': 1,
        'flex_cellempty': 1,
        'flex_cellnum': 2,
        'flex_centered': 1,
        'flex_conaffinity': 1,
        'flex_condim': 1,
        'flex_contype': 1,
        'flex_damping': 1,
        'flex_dim': 1,
        'flex_edge': 2,
        'flex_edgeadr': 1,
        'flex_edgedamping': 1,
        'flex_edgeequality': 1,
        'flex_edgeflap': 2,
        'flex_edgeflexid': 1,
        'flex_edgenum': 1,
        'flex_edgestiffness': 1,
        'flex_efcnnz': 1,
        'flex_efcnum': 1,
        'flex_eff_possible': 1,
        'flex_elem': 1,
        'flex_elem_rodedge': 2,
        'flex_elemadr': 1,
        'flex_elemdataadr': 1,
        'flex_elemedge': 1,
        'flex_elemedgeadr': 1,
        'flex_elemflexid': 1,
        'flex_elemlayer': 1,
        'flex_elemnum': 1,
        'flex_friction': 2,
        'flex_gap': 1,
        'flex_geom_id': 1,
        'flex_interp': 1,
        'flex_interp_assemblable': 0,
        'flex_ipc': 1,
        'flex_margin': 1,
        'flex_node': 2,
        'flex_node0': 2,
        'flex_nodeadr': 1,
        'flex_nodebodyid': 1,
        'flex_nodeflexid': 1,
        'flex_nodenum': 1,
        'flex_plane_id': 1,
        'flex_plasticadr': 1,
        'flex_plasticmode': 1,
        'flex_priority': 1,
        'flex_radius': 1,
        'flex_restdensity': 1,
        'flex_rigid': 1,
        'flex_rod_box_size': 2,
        'flex_rod_edgeadr': 1,
        'flex_rod_edgenum': 1,
        'flex_rod_has_twist': 1,
        'flex_rod_hingeadr': 1,
        'flex_rod_is_box': 1,
        'flex_rod_is_chain': 1,
        'flex_rod_root_clamped': 1,
        'flex_rod_tail_clamped': 1,
        'flex_rodedge_jnt': 1,
        'flex_rodedge_vert': 2,
        'flex_rodhinge_map': 2,
        'flex_selfcollide': 1,
        'flex_shell': 1,
        'flex_shelladr': 1,
        'flex_shelldataadr': 1,
        'flex_shellflexid': 1,
        'flex_shellnum': 1,
        'flex_simple': 1,
        'flex_size': 2,
        'flex_solimp': 2,
        'flex_solref': 2,
        'flex_stiff_possible': 1,
        'flex_stiffness': 1,
        'flex_stiffnessadr': 1,
        'flex_vert': 2,
        'flex_vert0': 2,
        'flex_vert_rodelem': 1,
        'flex_vertadr': 1,
        'flex_vertbodyid': 1,
        'flex_vertcell': 1,
        'flex_vertflexid': 1,
        'flex_vertnode': 2,
        'flex_vertnum': 1,
        'flex_vertweight': 2,
        'flex_visc_dof_vert': 1,
        'flex_visc_dof_vertadr': 1,
        'flex_visc_dof_vertnum': 1,
        'flex_viscosity': 1,
        'flex_yield': 2,
        'flexedge_J_colind': 1,
        'flexedge_J_rowadr': 1,
        'flexedge_J_rownnz': 1,
        'flexedge_efcadr': 1,
        'flexedge_efcnnzadr': 1,
        'flexedge_invweight0': 1,
        'flexedge_length0': 1,
        'flexedge_rigid': 1,
        'flexelem_weight0': 1,
        'flexstrain_J_colind': 1,
        'flexstrain_J_rowadr': 1,
        'flexstrain_J_rownnz': 1,
        'flexvert_weight0': 1,
        'flg_adhesion': 0,
        'flg_efficiency': 0,
        'flg_gravcomp': 1,
        'flg_surfacevel': 0,
        'geom_aabb': 4,
        'geom_adhesion': 2,
        'geom_bodyid': 1,
        'geom_conaffinity': 1,
        'geom_condim': 1,
        'geom_contype': 1,
        'geom_dataid': 2,
        'geom_fluid': 3,
        'geom_friction': 3,
        'geom_gap': 2,
        'geom_group': 1,
        'geom_margin': 2,
        'geom_matid': 2,
        'geom_pair_type_count': -1,
        'geom_plugin_index': 1,
        'geom_pos': 3,
        'geom_priority': 1,
        'geom_quat': 3,
        'geom_rbound': 2,
        'geom_rgba': 3,
        'geom_size': 3,
        'geom_solimp': 3,
        'geom_solref': 3,
        'geom_surfacevel': 3,
        'geom_type': 1,
        'h_invperm': 1,
        'h_perm': 1,
        'has_0d_flex': 0,
        'has_1d_flex': 0,
        'has_2d_flex': 0,
        'has_3d_flex': 0,
        'has_actuator_dcmotor': 0,
        'has_actuator_wrap': 0,
        'has_cylinder_geom': 0,
        'has_efm_actuator': 0,
        'has_ellipsoid_geom': 0,
        'has_flex_2d_bending': 0,
        'has_flex_edge_stiff_damp': 0,
        'has_flex_elasticity': 0,
        'has_flex_elem_geom_3d': 0,
        'has_flex_elem_geom_3d_ipc': 0,
        'has_flex_elem_geom_contact': 0,
        'has_flex_elem_geom_contact_ipc': 0,
        'has_flex_flex_collide': 0,
        'has_flex_flex_contact': 0,
        'has_flex_flex_contact_ipc': 0,
        'has_flex_geom_contact': 0,
        'has_flex_geom_contact_ipc': 0,
        'has_flex_ipc': 0,
        'has_flex_ipc_interp': 0,
        'has_flex_pressure': 0,
        'has_flex_rod_box': 0,
        'has_flex_selfcollide': 0,
        'has_flex_selfcollide_ipc': 0,
        'has_flex_selfcollide_native': 0,
        'has_flex_snh': 0,
        'has_flex_stiff': 0,
        'has_flex_viscosity': 0,
        'has_fluid': 0,
        'has_h_perm': 0,
        'has_ipc_eligible_flex': 0,
        'has_ipc_interp_flex': 0,
        'has_non_ipc_flex': 0,
        'has_non_ipc_global_flex': 0,
        'has_non_simple_flex': 0,
        'has_plane_geom': 0,
        'has_reducible_flex': 0,
        'has_reducible_flex_pair': 0,
        'has_sdf_geom': 0,
        'has_sensor_collision_interval': 0,
        'has_sensor_delay': 0,
        'has_sensor_history': 0,
        'has_tendon_damping': 0,
        'has_tendon_stiffness': 0,
        'has_unsupported_flex_interp': 0,
        'hfield_adr': 1,
        'hfield_data': 1,
        'hfield_ncol': 1,
        'hfield_nrow': 1,
        'hfield_size': 2,
        'ipc_edge': 2,
        'ipc_edge_tri': 1,
        'ipc_flex_error': 0,
        'ipc_fric_max_dof': 0,
        'ipc_max_nge': 0,
        'ipc_max_ngv': 0,
        'ipc_max_pin_dofs': 0,
        'ipc_node_emass': 1,
        'ipc_tet_adr': 1,
        'ipc_tet_tri': 2,
        'ipc_tri': 2,
        'ipc_tri_adr': 1,
        'ipc_tri_edge': 2,
        'ipc_vert_cell_hi': 2,
        'ipc_vert_cell_lo': 2,
        'ipc_vert_is_surf': 1,
        'ipc_vert_varea': 1,
        'is_sparse': 0,
        'island_tree_nv': 0,
        'jnt_actfrclimited': 1,
        'jnt_actfrcrange': 3,
        'jnt_actgravcomp': 1,
        'jnt_actuatorid': 1,
        'jnt_axis': 3,
        'jnt_bodyid': 1,
        'jnt_dofadr': 1,
        'jnt_limited': 1,
        'jnt_limited_ball_adr': 1,
        'jnt_limited_slide_hinge_adr': 1,
        'jnt_margin': 2,
        'jnt_plasticadr': 1,
        'jnt_pos': 3,
        'jnt_qposadr': 1,
        'jnt_range': 3,
        'jnt_solimp': 3,
        'jnt_solref': 3,
        'jnt_springyield': 2,
        'jnt_stiffness': 2,
        'jnt_stiffnesspoly': 3,
        'jnt_type': 1,
        'key_act': 2,
        'key_ctrl': 2,
        'key_mpos': 3,
        'key_mquat': 3,
        'key_plastic': 2,
        'key_qpos': 2,
        'key_qvel': 2,
        'key_time': 1,
        'kinematics_lanes': -1,
        'light_active': 2,
        'light_ambient': 3,
        'light_attenuation': 3,
        'light_bodyid': 1,
        'light_castshadow': 2,
        'light_cutoff': 2,
        'light_diffuse': 3,
        'light_dir': 3,
        'light_dir0': 3,
        'light_exponent': 2,
        'light_mode': 1,
        'light_pos': 3,
        'light_pos0': 3,
        'light_poscom0': 3,
        'light_specular': 3,
        'light_targetbodyid': 1,
        'light_type': 2,
        'mapD2M': 1,
        'mapM2D': 1,
        'mapM2M': 1,
        'mat_emission': 2,
        'mat_rgba': 3,
        'mat_shininess': 2,
        'mat_specular': 2,
        'mat_texid': 3,
        'mat_texrepeat': 3,
        'mat_texuniform': 2,
        'max_efc_J_rownnz': 0,
        'max_flex_dim': 0,
        'max_flex_interp_npc': 0,
        'max_ten_J_rownnz': 0,
        'max_wrap_chain': 0,
        'mesh_bvhadr': 1,
        'mesh_extrema': 2,
        'mesh_face': 2,
        'mesh_faceadr': 1,
        'mesh_graph': 1,
        'mesh_graphadr': 1,
        'mesh_graphvert': 2,
        'mesh_hullblk': 2,
        'mesh_hulledge_id': 2,
        'mesh_hulledge_vert': 2,
        'mesh_hullvert_max': 0,
        'mesh_hullvert_p75': 0,
        'mesh_hullvertadr': 1,
        'mesh_normal': 2,
        'mesh_normaladr': 1,
        'mesh_normalnum': 1,
        'mesh_octadr': 1,
        'mesh_polyadr': 1,
        'mesh_polymap': 1,
        'mesh_polymapadr': 1,
        'mesh_polymapnum': 1,
        'mesh_polynormal': 2,
        'mesh_polynum': 1,
        'mesh_polyvert': 1,
        'mesh_polyvertadr': 1,
        'mesh_polyvertnum': 1,
        'mesh_pos': 2,
        'mesh_quat': 2,
        'mesh_vert': 2,
        'mesh_vertadr': 1,
        'mesh_vertnum': 1,
        'mocap_bodyid': 1,
        'nC': 0,
        'nD': 0,
        'nJfe': 0,
        'nJfs': 0,
        'nJmom': 0,
        'nJten': 0,
        'nJtenslip': 0,
        'nM': 0,
        'na': 0,
        'nacttrnbody': 0,
        'nactuator': 0,
        'nbody': 0,
        'nbranch': 0,
        'nbvh': 0,
        'nbvhdynamic': 0,
        'nbvhstatic': 0,
        'ncam': 0,
        'ncap': 0,
        'ncapblock': 0,
        'nefmBT': 0,
        'nefmK': 0,
        'nefmL': 0,
        'nefm_tree_blk': 0,
        'nefm_tree_val': 0,
        'nefmdof': 0,
        'neq': 0,
        'neq_flexstrain': 0,
        'nexclude': 0,
        'nflex': 0,
        'nflexbending': 0,
        'nflexcageedge': 0,
        'nflexcageelem': 0,
        'nflexcagevert': 0,
        'nflexcell': 0,
        'nflexedge': 0,
        'nflexelem': 0,
        'nflexelemdata': 0,
        'nflexelemedge': 0,
        'nflexintcell': 0,
        'nflexnode': 0,
        'nflexrodedge': 0,
        'nflexrodhinge': 0,
        'nflexshelldata': 0,
        'nflexstiffness': 0,
        'nflexvert': 0,
        'nflexviscdof': 0,
        'nflexviscdofvert': 0,
        'ngeom': 0,
        'nhfield': 0,
        'nhfielddata': 0,
        'nhistory': 0,
        'njnt': 0,
        'nkey': 0,
        'nlight': 0,
        'nmat': 0,
        'nmaxcondim': 0,
        'nmaxpyramid': 0,
        'nmesh': 0,
        'nmeshdegmax': 0,
        'nmeshface': 0,
        'nmeshgraph': 0,
        'nmeshhullblk': 0,
        'nmeshhullvert': 0,
        'nmeshnormal': 0,
        'nmeshpoly': 0,
        'nmeshpolymap': 0,
        'nmeshpolyvert': 0,
        'nmeshvert': 0,
        'nmocap': 0,
        'noct': 0,
        'npair': 0,
        'nplastic': 0,
        'nplugin': 0,
        'npolygonmax': 0,
        'nq': 0,
        'nrangefinder': 0,
        'nsensor': 0,
        'nsensor_contact_sort_acc': 0,
        'nsensor_contact_sort_pos': 0,
        'nsensor_contact_sort_vel': 0,
        'nsensorcollision': 0,
        'nsensordata': 0,
        'nsensortaxel': 0,
        'nsite': 0,
        'ntactileweld': 0,
        'ntendon': 0,
        'ntree': 0,
        'nu': 0,
        'nuserdata': 0,
        'nv': 0,
        'nv_pad': 0,
        'nwrap': 0,
        'nxn_geom_pair': 2,
        'nxn_geom_pair_body': 2,
        'nxn_geom_pair_filtered': 2,
        'nxn_pairid': 2,
        'nxn_pairid_filtered': 2,
        'nxn_treepair_adr': 1,
        'nxn_treepair_body': 2,
        'oct_aabb': 3,
        'oct_child': 2,
        'oct_coeff': 2,
        'opt__ccd_iterations': 0,
        'opt__ccd_tolerance': 1,
        'opt__cone': 0,
        'opt__contact_sensor_maxmatch': 0,
        'opt__density': 1,
        'opt__deterministic': 0,
        'opt__disableactuator': 0,
        'opt__disableflags': 0,
        'opt__enableflags': 0,
        'opt__fricmix': 0,
        'opt__graph_conditional': 0,
        'opt__gravity': 2,
        'opt__impratio_invsqrt': 1,
        'opt__integrator': 0,
        'opt__iterations': 0,
        'opt__ls_iterations': 0,
        'opt__ls_tolerance': 1,
        'opt__magnetic': 2,
        'opt__noslip_iterations': 0,
        'opt__noslip_tolerance': 1,
        'opt__run_collision_detection': 0,
        'opt__run_qacc_smooth': 0,
        'opt__run_rne_postconstraint': 0,
        'opt__sdf_initpoints': 0,
        'opt__sdf_iterations': 0,
        'opt__sleep_tolerance': 1,
        'opt__solmix': 0,
        'opt__solver': 0,
        'opt__timestep': 1,
        'opt__tolerance': 1,
        'opt__viscosity': 1,
        'opt__warn_overflow': 0,
        'opt__wind': 2,
        'pair_adhesion': 2,
        'pair_dim': 1,
        'pair_friction': 3,
        'pair_gap': 2,
        'pair_geom1': 1,
        'pair_geom2': 1,
        'pair_margin': 2,
        'pair_solimp': 3,
        'pair_solref': 3,
        'pair_solreffriction': 3,
        'plugin': 1,
        'plugin_attr': 2,
        'qD_fullm_i': 1,
        'qD_fullm_j': 1,
        'qLD_all_updates': 2,
        'qLD_block_adr': 1,
        'qLD_block_total': 0,
        'qLD_fused_level_adr': 1,
        'qLD_fused_pair_adr': 1,
        'qLD_fused_pairs': 2,
        'qLD_level_offsets': 1,
        'qLD_updates': -1,
        'qpos0': 2,
        'qpos_spring': 2,
        'rangefinder_sensor_adr': 1,
        'sensor_acc_adr': 1,
        'sensor_adr': 1,
        'sensor_collision_start_adr': 1,
        'sensor_contact_acc_adr': 1,
        'sensor_contact_pos_adr': 1,
        'sensor_contact_vel_adr': 1,
        'sensor_cutoff': 2,
        'sensor_datatype': 1,
        'sensor_delay': 2,
        'sensor_delayed_stages': 0,
        'sensor_delayed_types': 0,
        'sensor_dim': 1,
        'sensor_e_kinetic': 0,
        'sensor_e_potential': 0,
        'sensor_history': 3,
        'sensor_history_stages': 0,
        'sensor_historyadr': 2,
        'sensor_interval': 3,
        'sensor_intprm': 2,
        'sensor_limitfrc_adr': 1,
        'sensor_limitpos_adr': 1,
        'sensor_limitvel_adr': 1,
        'sensor_maybe_plain_types': 0,
        'sensor_objid': 1,
        'sensor_objtype': 1,
        'sensor_plain_stages': 0,
        'sensor_plain_types': 0,
        'sensor_pos_adr': 1,
        'sensor_rangefinder_adr': 1,
        'sensor_rangefinder_bodyid': 1,
        'sensor_refid': 1,
        'sensor_reftype': 1,
        'sensor_rne_postconstraint': 0,
        'sensor_stage_acc_adr': 1,
        'sensor_stage_pos_adr': 1,
        'sensor_stage_vel_adr': 1,
        'sensor_subtree_vel': 0,
        'sensor_tendonactfrc_adr': 1,
        'sensor_touch_adr': 1,
        'sensor_type': 1,
        'sensor_user_stages': 0,
        'sensor_vel_adr': 1,
        'site_bodyid': 1,
        'site_pos': 3,
        'site_quat': 3,
        'site_size': 3,
        'site_type': 1,
        'taxel_sensorid': 1,
        'taxel_vertadr': 1,
        'ten_J_colind': 1,
        'ten_J_rowadr': 1,
        'ten_J_rownnz': 1,
        'tendon_actfrclimited': 1,
        'tendon_actfrcrange': 3,
        'tendon_actuatorid': 1,
        'tendon_adr': 1,
        'tendon_armature': 2,
        'tendon_capadr': 1,
        'tendon_capnum': 1,
        'tendon_damping': 2,
        'tendon_dampingpoly': 3,
        'tendon_frictionloss': 2,
        'tendon_geom_adr': 1,
        'tendon_geom_wrapadr': 1,
        'tendon_invweight0': 2,
        'tendon_jnt_adr': 1,
        'tendon_length0': 2,
        'tendon_lengthspring': 3,
        'tendon_limited': 1,
        'tendon_limited_adr': 1,
        'tendon_margin': 2,
        'tendon_num': 1,
        'tendon_plasticadr': 1,
        'tendon_range': 3,
        'tendon_site_pair_adr': 1,
        'tendon_slipadr': 1,
        'tendon_solimp_fri': 3,
        'tendon_solimp_lim': 3,
        'tendon_solref_fri': 3,
        'tendon_solref_lim': 3,
        'tendon_springyield': 2,
        'tendon_stiffness': 2,
        'tendon_stiffnesspoly': 3,
        'tendon_tensionref': 1,
        'tendon_treeid': 2,
        'tendon_treenum': 1,
        'tendon_type': 1,
        'tree_bodynum': 1,
        'tree_dofadr': 1,
        'tree_dofnum': 1,
        'tree_sleep_policy': 2,
        'weld_tactile_id': 1,
        'wrap_capstan': 2,
        'wrap_chain_adr': 1,
        'wrap_geom_adr': 1,
        'wrap_geom_lca': 2,
        'wrap_jnt_adr': 1,
        'wrap_objid': 1,
        'wrap_prm': 2,
        'wrap_pulley_adr': 1,
        'wrap_site_adr': 1,
        'wrap_site_pair_adr': 1,
        'wrap_site_pair_lca': 1,
        'wrap_type': 1,
    },
    'Option': {
        'ccd_iterations': 0,
        'ccd_tolerance': 1,
        'cone': 0,
        'contact_sensor_maxmatch': 0,
        'density': 1,
        'deterministic': 0,
        'disableactuator': 0,
        'disableflags': 0,
        'enableflags': 0,
        'fricmix': 0,
        'graph_conditional': 0,
        'gravity': 2,
        'impratio_invsqrt': 1,
        'integrator': 0,
        'iterations': 0,
        'ls_iterations': 0,
        'ls_tolerance': 1,
        'magnetic': 2,
        'noslip_iterations': 0,
        'noslip_tolerance': 1,
        'run_collision_detection': 0,
        'run_qacc_smooth': 0,
        'run_rne_postconstraint': 0,
        'sdf_initpoints': 0,
        'sdf_iterations': 0,
        'sleep_tolerance': 1,
        'solmix': 0,
        'solver': 0,
        'timestep': 1,
        'tolerance': 1,
        'viscosity': 1,
        'warn_overflow': 0,
        'wind': 2,
    },
}
_BATCH_DIM = {
    'Data': {
        'M': True,
        '_jax_token': True,
        'act': True,
        'act_dot': True,
        'actuator_force': True,
        'actuator_length': True,
        'actuator_moment': True,
        'actuator_velocity': True,
        'body_awake': True,
        'body_awake_ind': True,
        'cacc': True,
        'cam_xmat': True,
        'cam_xpos': True,
        'cap_beta': True,
        'cap_weight': True,
        'capblock_beta': True,
        'capblock_efcadr': True,
        'capblock_num': True,
        'capblock_weight': True,
        'cdof': True,
        'cdof_dot': True,
        'cfrc_ext': True,
        'cfrc_int': True,
        'cinert': True,
        'contact__adhesion': False,
        'contact__dim': False,
        'contact__dist': False,
        'contact__efc_address': False,
        'contact__elem': False,
        'contact__flex': False,
        'contact__frame': False,
        'contact__friction': False,
        'contact__geom': False,
        'contact__geomcollisionid': False,
        'contact__includemargin': False,
        'contact__pos': False,
        'contact__solimp': False,
        'contact__solref': False,
        'contact__solreffriction': False,
        'contact__surfacevel': False,
        'contact__type': False,
        'contact__vert': False,
        'contact__worldid': False,
        'crb': True,
        'ctrl': True,
        'cvel': True,
        'dof_awake_ind': True,
        'dof_frictionadr': True,
        'dof_island': True,
        'dof_islandid': True,
        'efc__D': True,
        'efc__J': True,
        'efc__J_colind': True,
        'efc__J_rowadr': True,
        'efc__J_rownnz': True,
        'efc__Jqvel': True,
        'efc__Ma': True,
        'efc__aref': True,
        'efc__force': True,
        'efc__frictionloss': True,
        'efc__id': True,
        'efc__island': True,
        'efc__jtdaj_adr': True,
        'efc__jtdaj_nblock': True,
        'efc__jtdaj_nrow': True,
        'efc__margin': True,
        'efc__pos': True,
        'efc__state': True,
        'efc__type': True,
        'efc__vel': True,
        'efc_islandid': True,
        'efm_K_val': True,
        'efm_L_val': True,
        'efm_as': True,
        'efm_c': True,
        'efm_ca': True,
        'efm_diag': True,
        'efm_fluid': True,
        'efm_ts': True,
        'energy': True,
        'eq_active': True,
        'flex_aabb_max': True,
        'flex_aabb_min': True,
        'flex_hessian_valid': True,
        'flex_rod_chain_ok': True,
        'flex_rod_chain_valid': True,
        'flex_rod_end_torque': True,
        'flex_rod_frame0_loc': True,
        'flex_rod_frame0_ref': True,
        'flex_rod_ref_ok': True,
        'flex_rod_tail_loc': True,
        'flex_rodedge_frc': True,
        'flex_rodedge_grad': True,
        'flex_rodedge_ktheta': True,
        'flex_rodedge_tridiag': True,
        'flex_rodhinge_Wd': True,
        'flex_rodhinge_Wk': True,
        'flex_rodhinge_g': True,
        'flex_rodhinge_om0': True,
        'flexedge_J': True,
        'flexedge_hessian': True,
        'flexedge_length': True,
        'flexedge_velocity': True,
        'flexnode_xpos': True,
        'flexvert_conage': True,
        'flexvert_hessian': True,
        'flexvert_lambda': True,
        'flexvert_xpos': True,
        'geom_xpos': True,
        'geom_xquat': True,
        'history': True,
        'island_dofadr': True,
        'island_groups__dof_densecol': True,
        'island_groups__dof_group': True,
        'island_groups__efc_group': True,
        'island_groups__group_asleep': True,
        'island_groups__group_dense': True,
        'island_groups__group_idofadr': True,
        'island_groups__group_iefcadr': True,
        'island_groups__group_island0': True,
        'island_groups__group_nefc': True,
        'island_groups__group_nisland': True,
        'island_groups__group_nv': True,
        'island_groups__island_acc': True,
        'island_groups__island_count': True,
        'island_groups__island_cursor': True,
        'island_groups__island_group': True,
        'island_groups__island_parent': True,
        'island_groups__island_rowadr': True,
        'island_groups__ngroup': True,
        'island_groups__njmax': False,
        'island_groups__ntree': False,
        'island_groups__nv': False,
        'island_groups__nworld': False,
        'island_groups__tree_group': True,
        'island_groups__tree_iofs': True,
        'island_groups__tree_nrow': True,
        'island_groups__width': False,
        'island_idofadr': True,
        'island_iefcadr': True,
        'island_ne': True,
        'island_nefc': True,
        'island_nf': True,
        'island_nv': True,
        'island_order': False,
        'light_xdir': True,
        'light_xpos': True,
        'map_dof2idof': True,
        'map_efc2iefc': True,
        'map_idof2dof': True,
        'map_iefc2efc': True,
        'mocap_pos': True,
        'mocap_quat': True,
        'moment_colind': True,
        'moment_rowadr': True,
        'moment_rownnz': True,
        'naccdmax': False,
        'nacon': False,
        'naconmax': False,
        'nbody_awake': True,
        'ncollision': False,
        'ne': True,
        'nefc': True,
        'nf': True,
        'nidof': True,
        'nisland': True,
        'njmax': False,
        'njmax_nnz': False,
        'njmax_pad': False,
        'nl': True,
        'ntree_awake': True,
        'nv_awake': True,
        'nworld': False,
        'nxn_awake_tp_count': True,
        'nxn_awake_tp_id': True,
        'nxn_awake_tp_prefix': True,
        'overflow': True,
        'plastic': True,
        'qH': True,
        'qHDiagInv': True,
        'qHLD': True,
        'qLD': True,
        'qLDiagInv': True,
        'qLU': True,
        'qacc': True,
        'qacc_smooth': True,
        'qacc_warmstart': True,
        'qfrc_actuator': True,
        'qfrc_adhesion': True,
        'qfrc_applied': True,
        'qfrc_bias': True,
        'qfrc_constraint': True,
        'qfrc_damper': True,
        'qfrc_fluid': True,
        'qfrc_gravcomp': True,
        'qfrc_inverse': True,
        'qfrc_passive': True,
        'qfrc_smooth': True,
        'qfrc_spring': True,
        'qpos': True,
        'qvel': True,
        'sensordata': True,
        'site_xpos': True,
        'site_xquat': True,
        'solver_niter': True,
        'subtree_angmom': True,
        'subtree_com': True,
        'subtree_linvel': True,
        'ten_J': True,
        'ten_Jslip': True,
        'ten_length': True,
        'ten_tref': True,
        'ten_velocity': True,
        'ten_wrapadr': True,
        'ten_wrapnum': True,
        'time': True,
        'tree_asleep': True,
        'tree_awake': True,
        'tree_island': True,
        'userdata': True,
        'wrap_obj': True,
        'wrap_xpos': True,
        'xanchor': True,
        'xaxis': True,
        'xfrc_applied': True,
        'xipos': True,
        'xiquat': True,
        'xpos': True,
        'xquat': True,
    },
    'Model': {
        'D_colind': False,
        'D_diag': False,
        'D_rowadr': False,
        'D_rownnz': False,
        'M_colind': False,
        'M_elemid': False,
        'M_hinit_i': False,
        'M_mulm_entry': False,
        'M_mulm_rowadr': False,
        'M_rowadr': False,
        'M_rownnz': False,
        'M_tile_colmask': False,
        'M_tile_full': False,
        'M_tile_has_efmK': False,
        'M_tile_offdiag': False,
        'M_tile_size': False,
        'M_tiles': False,
        'Minv_block_adr': False,
        'Minv_block_dofmax': False,
        'Minv_block_total': False,
        'actuator_acc0': True,
        'actuator_actadr': False,
        'actuator_actearly': False,
        'actuator_actlimited': False,
        'actuator_actnum': False,
        'actuator_actrange': True,
        'actuator_armature': True,
        'actuator_biasprm': True,
        'actuator_biastype': False,
        'actuator_cranklength': True,
        'actuator_ctrladr': False,
        'actuator_ctrllimited': False,
        'actuator_ctrlnum': False,
        'actuator_ctrlrange': True,
        'actuator_ctrlspec': False,
        'actuator_damping': True,
        'actuator_dampingpoly': True,
        'actuator_delay': True,
        'actuator_dynprm': True,
        'actuator_dyntype': False,
        'actuator_efficiency': True,
        'actuator_forcelimited': False,
        'actuator_forcerange': True,
        'actuator_gainprm': True,
        'actuator_gaintype': False,
        'actuator_gear': True,
        'actuator_gravcomp': False,
        'actuator_group': False,
        'actuator_history': True,
        'actuator_historyadr': True,
        'actuator_lengthrange': True,
        'actuator_trnid': False,
        'actuator_trntype': False,
        'actuator_trntype_body_adr': False,
        'block_dim__cacc_branch': False,
        'block_dim__cholesky_factorize': False,
        'block_dim__cholesky_factorize_solve': False,
        'block_dim__cholesky_solve': False,
        'block_dim__comvel_branch': False,
        'block_dim__contact_jac_sparse': False,
        'block_dim__contact_jac_tiled': False,
        'block_dim__contact_sort': False,
        'block_dim__convex_ccd': False,
        'block_dim__discrete_free_gyro': False,
        'block_dim__eff_pcg': False,
        'block_dim__energy_vel_kinetic': False,
        'block_dim__factor_LD_sparse_fused': False,
        'block_dim__flex_broadphase_bounds': False,
        'block_dim__flex_bvh_query': False,
        'block_dim__flex_elasticity': False,
        'block_dim__flex_fps': False,
        'block_dim__ipc_merit': False,
        'block_dim__ipc_publish': False,
        'block_dim__island_dsu': False,
        'block_dim__kinematics_branch': False,
        'block_dim__kinematics_lanes': False,
        'block_dim__linesearch_iterative': False,
        'block_dim__noslip_solve': False,
        'block_dim__nxn_broadphase': False,
        'block_dim__ray': False,
        'block_dim__render': False,
        'block_dim__segmented_sort': False,
        'block_dim__small_cholesky': False,
        'block_dim__solve_LD_sparse_fused': False,
        'block_dim__solve_init_search_cg': False,
        'block_dim__solve_megakernel': False,
        'block_dim__solve_search_update_cg': False,
        'block_dim__spatial_geom_tendon': False,
        'block_dim__spatial_tendon_wrap': False,
        'block_dim__update_constraint_qfrc_gradient_sparse_tiled': False,
        'block_dim__update_gradient_JTDAJ_dense': False,
        'block_dim__update_gradient_JTDAJ_sparse': False,
        'block_dim__update_gradient_cholesky': False,
        'block_dim__update_gradient_cholesky_blocked': False,
        'block_dim__update_gradient_grad': False,
        'block_dim__warmstart_cost': False,
        'body_branch_start': False,
        'body_branches': False,
        'body_conaffinity': False,
        'body_contype': False,
        'body_dofadr': False,
        'body_dofnum': False,
        'body_fluid_box_adr': False,
        'body_fluid_ellipsoid': False,
        'body_fluid_ellipsoid_adr': False,
        'body_freeadr': False,
        'body_geomadr': False,
        'body_geomnum': False,
        'body_gravcomp': True,
        'body_inertia': True,
        'body_invweight0': True,
        'body_ipos': True,
        'body_iquat': True,
        'body_is_free': False,
        'body_isdofancestor': False,
        'body_jntadr': False,
        'body_jntnum': False,
        'body_mass': True,
        'body_mocapid': False,
        'body_parentid': False,
        'body_pos': True,
        'body_quat': True,
        'body_rootid': False,
        'body_simple': False,
        'body_subtree_treeid': False,
        'body_subtreemass': True,
        'body_subtreenum': False,
        'body_tree': False,
        'body_treeid': False,
        'body_weldid': False,
        'bvh_aabb': False,
        'bvh_child': False,
        'bvh_nodeid': False,
        'cam_bodyid': False,
        'cam_distortion': True,
        'cam_fovy': True,
        'cam_intrinsic': True,
        'cam_mat0': True,
        'cam_mode': False,
        'cam_pos': True,
        'cam_pos0': True,
        'cam_poscom0': True,
        'cam_projection': False,
        'cam_quat': True,
        'cam_resolution': False,
        'cam_sensorsize': True,
        'cam_targetbodyid': False,
        'cap_tendonid': False,
        'capblock_tendonid': False,
        'collision_sensor_adr': False,
        'dof_Madr': False,
        'dof_armature': True,
        'dof_bodyid': False,
        'dof_damping': True,
        'dof_dampingpoly': True,
        'dof_frictionloss': True,
        'dof_invweight0': True,
        'dof_jntid': False,
        'dof_length': True,
        'dof_parentid': False,
        'dof_solimp': True,
        'dof_solref': True,
        'dof_subtreenum': False,
        'dof_treeid': False,
        'efm_BT_adr': False,
        'efm_BT_off': False,
        'efm_BT_row': False,
        'efm_K_colind': False,
        'efm_K_rowadr': False,
        'efm_K_rownnz': False,
        'efm_L_K_src': False,
        'efm_L_M_src': False,
        'efm_L_colind': False,
        'efm_L_comp_adr': False,
        'efm_L_dofid': False,
        'efm_L_rowadr': False,
        'efm_L_rownnz': False,
        'efm_all_covered_or_twist': False,
        'efm_chol_active': False,
        'efm_dof2blk': False,
        'efm_dofid': False,
        'efm_general_csr': False,
        'efm_max_chain': False,
        'efm_prec_exact': False,
        'efm_tree_id': False,
        'efm_tree_off': False,
        'efm_tree_row_off': False,
        'eq_active0': False,
        'eq_connect_adr': False,
        'eq_data': True,
        'eq_flex_adr': False,
        'eq_flexstrain_adr': False,
        'eq_jnt_adr': False,
        'eq_obj1id': False,
        'eq_obj2id': False,
        'eq_objtype': False,
        'eq_solimp': True,
        'eq_solref': True,
        'eq_ten_adr': False,
        'eq_type': False,
        'eq_wld_adr': False,
        'exclude_signature': False,
        'flex_activelayers': False,
        'flex_adhesion': False,
        'flex_bending': False,
        'flex_bendingadr': False,
        'flex_bvh_leaf': False,
        'flex_bvh_tree': False,
        'flex_bvhadr': False,
        'flex_bvhflexid': False,
        'flex_bvhnum': False,
        'flex_cagediag': False,
        'flex_cageedge': False,
        'flex_cageedgeadr': False,
        'flex_cageedgeflap': False,
        'flex_cageedgeflexid': False,
        'flex_cageedgelen0': False,
        'flex_cageedgenum': False,
        'flex_cageelem': False,
        'flex_cageelemadr': False,
        'flex_cageelemedge': False,
        'flex_cageelemflexid': False,
        'flex_cageelemnum': False,
        'flex_cagevertadr': False,
        'flex_cell_map': False,
        'flex_celladr': False,
        'flex_cellempty': False,
        'flex_cellnum': False,
        'flex_centered': False,
        'flex_conaffinity': False,
        'flex_condim': False,
        'flex_contype': False,
        'flex_damping': False,
        'flex_dim': False,
        'flex_edge': False,
        'flex_edgeadr': False,
        'flex_edgedamping': False,
        'flex_edgeequality': False,
        'flex_edgeflap': False,
        'flex_edgeflexid': False,
        'flex_edgenum': False,
        'flex_edgestiffness': False,
        'flex_efcnnz': False,
        'flex_efcnum': False,
        'flex_eff_possible': False,
        'flex_elem': False,
        'flex_elem_rodedge': False,
        'flex_elemadr': False,
        'flex_elemdataadr': False,
        'flex_elemedge': False,
        'flex_elemedgeadr': False,
        'flex_elemflexid': False,
        'flex_elemlayer': False,
        'flex_elemnum': False,
        'flex_friction': False,
        'flex_gap': False,
        'flex_geom_id': False,
        'flex_interp': False,
        'flex_interp_assemblable': False,
        'flex_ipc': False,
        'flex_margin': False,
        'flex_node': False,
        'flex_node0': False,
        'flex_nodeadr': False,
        'flex_nodebodyid': False,
        'flex_nodeflexid': False,
        'flex_nodenum': False,
        'flex_plane_id': False,
        'flex_plasticadr': False,
        'flex_plasticmode': False,
        'flex_priority': False,
        'flex_radius': False,
        'flex_restdensity': False,
        'flex_rigid': False,
        'flex_rod_box_size': False,
        'flex_rod_edgeadr': False,
        'flex_rod_edgenum': False,
        'flex_rod_has_twist': False,
        'flex_rod_hingeadr': False,
        'flex_rod_is_box': False,
        'flex_rod_is_chain': False,
        'flex_rod_root_clamped': False,
        'flex_rod_tail_clamped': False,
        'flex_rodedge_jnt': False,
        'flex_rodedge_vert': False,
        'flex_rodhinge_map': False,
        'flex_selfcollide': False,
        'flex_shell': False,
        'flex_shelladr': False,
        'flex_shelldataadr': False,
        'flex_shellflexid': False,
        'flex_shellnum': False,
        'flex_simple': False,
        'flex_size': False,
        'flex_solimp': False,
        'flex_solref': False,
        'flex_stiff_possible': False,
        'flex_stiffness': False,
        'flex_stiffnessadr': False,
        'flex_vert': False,
        'flex_vert0': False,
        'flex_vert_rodelem': False,
        'flex_vertadr': False,
        'flex_vertbodyid': False,
        'flex_vertcell': False,
        'flex_vertflexid': False,
        'flex_vertnode': False,
        'flex_vertnum': False,
        'flex_vertweight': False,
        'flex_visc_dof_vert': False,
        'flex_visc_dof_vertadr': False,
        'flex_visc_dof_vertnum': False,
        'flex_viscosity': False,
        'flex_yield': False,
        'flexedge_J_colind': False,
        'flexedge_J_rowadr': False,
        'flexedge_J_rownnz': False,
        'flexedge_efcadr': False,
        'flexedge_efcnnzadr': False,
        'flexedge_invweight0': False,
        'flexedge_length0': False,
        'flexedge_rigid': False,
        'flexelem_weight0': False,
        'flexstrain_J_colind': False,
        'flexstrain_J_rowadr': False,
        'flexstrain_J_rownnz': False,
        'flexvert_weight0': False,
        'flg_adhesion': False,
        'flg_efficiency': False,
        'flg_gravcomp': False,
        'flg_surfacevel': False,
        'geom_aabb': True,
        'geom_adhesion': True,
        'geom_bodyid': False,
        'geom_conaffinity': False,
        'geom_condim': False,
        'geom_contype': False,
        'geom_dataid': True,
        'geom_fluid': True,
        'geom_friction': True,
        'geom_gap': True,
        'geom_group': False,
        'geom_margin': True,
        'geom_matid': True,
        'geom_pair_type_count': False,
        'geom_plugin_index': False,
        'geom_pos': True,
        'geom_priority': False,
        'geom_quat': True,
        'geom_rbound': True,
        'geom_rgba': True,
        'geom_size': True,
        'geom_solimp': True,
        'geom_solref': True,
        'geom_surfacevel': True,
        'geom_type': False,
        'h_invperm': False,
        'h_perm': False,
        'has_0d_flex': False,
        'has_1d_flex': False,
        'has_2d_flex': False,
        'has_3d_flex': False,
        'has_actuator_dcmotor': False,
        'has_actuator_wrap': False,
        'has_cylinder_geom': False,
        'has_efm_actuator': False,
        'has_ellipsoid_geom': False,
        'has_flex_2d_bending': False,
        'has_flex_edge_stiff_damp': False,
        'has_flex_elasticity': False,
        'has_flex_elem_geom_3d': False,
        'has_flex_elem_geom_3d_ipc': False,
        'has_flex_elem_geom_contact': False,
        'has_flex_elem_geom_contact_ipc': False,
        'has_flex_flex_collide': False,
        'has_flex_flex_contact': False,
        'has_flex_flex_contact_ipc': False,
        'has_flex_geom_contact': False,
        'has_flex_geom_contact_ipc': False,
        'has_flex_ipc': False,
        'has_flex_ipc_interp': False,
        'has_flex_pressure': False,
        'has_flex_rod_box': False,
        'has_flex_selfcollide': False,
        'has_flex_selfcollide_ipc': False,
        'has_flex_selfcollide_native': False,
        'has_flex_snh': False,
        'has_flex_stiff': False,
        'has_flex_viscosity': False,
        'has_fluid': False,
        'has_h_perm': False,
        'has_ipc_eligible_flex': False,
        'has_ipc_interp_flex': False,
        'has_non_ipc_flex': False,
        'has_non_ipc_global_flex': False,
        'has_non_simple_flex': False,
        'has_plane_geom': False,
        'has_reducible_flex': False,
        'has_reducible_flex_pair': False,
        'has_sdf_geom': False,
        'has_sensor_collision_interval': False,
        'has_sensor_delay': False,
        'has_sensor_history': False,
        'has_tendon_damping': False,
        'has_tendon_stiffness': False,
        'has_unsupported_flex_interp': False,
        'hfield_adr': False,
        'hfield_data': False,
        'hfield_ncol': False,
        'hfield_nrow': False,
        'hfield_size': False,
        'ipc_edge': False,
        'ipc_edge_tri': False,
        'ipc_flex_error': False,
        'ipc_fric_max_dof': False,
        'ipc_max_nge': False,
        'ipc_max_ngv': False,
        'ipc_max_pin_dofs': False,
        'ipc_node_emass': False,
        'ipc_tet_adr': False,
        'ipc_tet_tri': False,
        'ipc_tri': False,
        'ipc_tri_adr': False,
        'ipc_tri_edge': False,
        'ipc_vert_cell_hi': False,
        'ipc_vert_cell_lo': False,
        'ipc_vert_is_surf': False,
        'ipc_vert_varea': False,
        'is_sparse': False,
        'island_tree_nv': False,
        'jnt_actfrclimited': False,
        'jnt_actfrcrange': True,
        'jnt_actgravcomp': False,
        'jnt_actuatorid': False,
        'jnt_axis': True,
        'jnt_bodyid': False,
        'jnt_dofadr': False,
        'jnt_limited': False,
        'jnt_limited_ball_adr': False,
        'jnt_limited_slide_hinge_adr': False,
        'jnt_margin': True,
        'jnt_plasticadr': False,
        'jnt_pos': True,
        'jnt_qposadr': False,
        'jnt_range': True,
        'jnt_solimp': True,
        'jnt_solref': True,
        'jnt_springyield': True,
        'jnt_stiffness': True,
        'jnt_stiffnesspoly': True,
        'jnt_type': False,
        'key_act': False,
        'key_ctrl': False,
        'key_mpos': False,
        'key_mquat': False,
        'key_plastic': False,
        'key_qpos': False,
        'key_qvel': False,
        'key_time': False,
        'kinematics_lanes': False,
        'light_active': True,
        'light_ambient': True,
        'light_attenuation': True,
        'light_bodyid': False,
        'light_castshadow': True,
        'light_cutoff': True,
        'light_diffuse': True,
        'light_dir': True,
        'light_dir0': True,
        'light_exponent': True,
        'light_mode': False,
        'light_pos': True,
        'light_pos0': True,
        'light_poscom0': True,
        'light_specular': True,
        'light_targetbodyid': False,
        'light_type': True,
        'mapD2M': False,
        'mapM2D': False,
        'mapM2M': False,
        'mat_emission': True,
        'mat_rgba': True,
        'mat_shininess': True,
        'mat_specular': True,
        'mat_texid': True,
        'mat_texrepeat': True,
        'mat_texuniform': True,
        'max_efc_J_rownnz': False,
        'max_flex_dim': False,
        'max_flex_interp_npc': False,
        'max_ten_J_rownnz': False,
        'max_wrap_chain': False,
        'mesh_bvhadr': False,
        'mesh_extrema': False,
        'mesh_face': False,
        'mesh_faceadr': False,
        'mesh_graph': False,
        'mesh_graphadr': False,
        'mesh_graphvert': False,
        'mesh_hullblk': False,
        'mesh_hulledge_id': False,
        'mesh_hulledge_vert': False,
        'mesh_hullvert_max': False,
        'mesh_hullvert_p75': False,
        'mesh_hullvertadr': False,
        'mesh_normal': False,
        'mesh_normaladr': False,
        'mesh_normalnum': False,
        'mesh_octadr': False,
        'mesh_polyadr': False,
        'mesh_polymap': False,
        'mesh_polymapadr': False,
        'mesh_polymapnum': False,
        'mesh_polynormal': False,
        'mesh_polynum': False,
        'mesh_polyvert': False,
        'mesh_polyvertadr': False,
        'mesh_polyvertnum': False,
        'mesh_pos': False,
        'mesh_quat': False,
        'mesh_vert': False,
        'mesh_vertadr': False,
        'mesh_vertnum': False,
        'mocap_bodyid': False,
        'nC': False,
        'nD': False,
        'nJfe': False,
        'nJfs': False,
        'nJmom': False,
        'nJten': False,
        'nJtenslip': False,
        'nM': False,
        'na': False,
        'nacttrnbody': False,
        'nactuator': False,
        'nbody': False,
        'nbranch': False,
        'nbvh': False,
        'nbvhdynamic': False,
        'nbvhstatic': False,
        'ncam': False,
        'ncap': False,
        'ncapblock': False,
        'nefmBT': False,
        'nefmK': False,
        'nefmL': False,
        'nefm_tree_blk': False,
        'nefm_tree_val': False,
        'nefmdof': False,
        'neq': False,
        'neq_flexstrain': False,
        'nexclude': False,
        'nflex': False,
        'nflexbending': False,
        'nflexcageedge': False,
        'nflexcageelem': False,
        'nflexcagevert': False,
        'nflexcell': False,
        'nflexedge': False,
        'nflexelem': False,
        'nflexelemdata': False,
        'nflexelemedge': False,
        'nflexintcell': False,
        'nflexnode': False,
        'nflexrodedge': False,
        'nflexrodhinge': False,
        'nflexshelldata': False,
        'nflexstiffness': False,
        'nflexvert': False,
        'nflexviscdof': False,
        'nflexviscdofvert': False,
        'ngeom': False,
        'nhfield': False,
        'nhfielddata': False,
        'nhistory': False,
        'njnt': False,
        'nkey': False,
        'nlight': False,
        'nmat': False,
        'nmaxcondim': False,
        'nmaxpyramid': False,
        'nmesh': False,
        'nmeshdegmax': False,
        'nmeshface': False,
        'nmeshgraph': False,
        'nmeshhullblk': False,
        'nmeshhullvert': False,
        'nmeshnormal': False,
        'nmeshpoly': False,
        'nmeshpolymap': False,
        'nmeshpolyvert': False,
        'nmeshvert': False,
        'nmocap': False,
        'noct': False,
        'npair': False,
        'nplastic': False,
        'nplugin': False,
        'npolygonmax': False,
        'nq': False,
        'nrangefinder': False,
        'nsensor': False,
        'nsensor_contact_sort_acc': False,
        'nsensor_contact_sort_pos': False,
        'nsensor_contact_sort_vel': False,
        'nsensorcollision': False,
        'nsensordata': False,
        'nsensortaxel': False,
        'nsite': False,
        'ntactileweld': False,
        'ntendon': False,
        'ntree': False,
        'nu': False,
        'nuserdata': False,
        'nv': False,
        'nv_pad': False,
        'nwrap': False,
        'nxn_geom_pair': False,
        'nxn_geom_pair_body': False,
        'nxn_geom_pair_filtered': False,
        'nxn_pairid': False,
        'nxn_pairid_filtered': False,
        'nxn_treepair_adr': False,
        'nxn_treepair_body': False,
        'oct_aabb': False,
        'oct_child': False,
        'oct_coeff': False,
        'opt__ccd_iterations': False,
        'opt__ccd_tolerance': True,
        'opt__cone': False,
        'opt__contact_sensor_maxmatch': False,
        'opt__density': True,
        'opt__deterministic': False,
        'opt__disableactuator': False,
        'opt__disableflags': False,
        'opt__enableflags': False,
        'opt__fricmix': False,
        'opt__graph_conditional': False,
        'opt__gravity': True,
        'opt__impratio_invsqrt': True,
        'opt__integrator': False,
        'opt__iterations': False,
        'opt__ls_iterations': False,
        'opt__ls_tolerance': True,
        'opt__magnetic': True,
        'opt__noslip_iterations': False,
        'opt__noslip_tolerance': True,
        'opt__run_collision_detection': False,
        'opt__run_qacc_smooth': False,
        'opt__run_rne_postconstraint': False,
        'opt__sdf_initpoints': False,
        'opt__sdf_iterations': False,
        'opt__sleep_tolerance': True,
        'opt__solmix': False,
        'opt__solver': False,
        'opt__timestep': True,
        'opt__tolerance': True,
        'opt__viscosity': True,
        'opt__warn_overflow': False,
        'opt__wind': True,
        'pair_adhesion': True,
        'pair_dim': False,
        'pair_friction': True,
        'pair_gap': True,
        'pair_geom1': False,
        'pair_geom2': False,
        'pair_margin': True,
        'pair_solimp': True,
        'pair_solref': True,
        'pair_solreffriction': True,
        'plugin': False,
        'plugin_attr': False,
        'qD_fullm_i': False,
        'qD_fullm_j': False,
        'qLD_all_updates': False,
        'qLD_block_adr': False,
        'qLD_block_total': False,
        'qLD_fused_level_adr': False,
        'qLD_fused_pair_adr': False,
        'qLD_fused_pairs': False,
        'qLD_level_offsets': False,
        'qLD_updates': False,
        'qpos0': True,
        'qpos_spring': True,
        'rangefinder_sensor_adr': False,
        'sensor_acc_adr': False,
        'sensor_adr': False,
        'sensor_collision_start_adr': False,
        'sensor_contact_acc_adr': False,
        'sensor_contact_pos_adr': False,
        'sensor_contact_vel_adr': False,
        'sensor_cutoff': True,
        'sensor_datatype': False,
        'sensor_delay': True,
        'sensor_delayed_stages': False,
        'sensor_delayed_types': False,
        'sensor_dim': False,
        'sensor_e_kinetic': False,
        'sensor_e_potential': False,
        'sensor_history': True,
        'sensor_history_stages': False,
        'sensor_historyadr': True,
        'sensor_interval': True,
        'sensor_intprm': False,
        'sensor_limitfrc_adr': False,
        'sensor_limitpos_adr': False,
        'sensor_limitvel_adr': False,
        'sensor_maybe_plain_types': False,
        'sensor_objid': False,
        'sensor_objtype': False,
        'sensor_plain_stages': False,
        'sensor_plain_types': False,
        'sensor_pos_adr': False,
        'sensor_rangefinder_adr': False,
        'sensor_rangefinder_bodyid': False,
        'sensor_refid': False,
        'sensor_reftype': False,
        'sensor_rne_postconstraint': False,
        'sensor_stage_acc_adr': False,
        'sensor_stage_pos_adr': False,
        'sensor_stage_vel_adr': False,
        'sensor_subtree_vel': False,
        'sensor_tendonactfrc_adr': False,
        'sensor_touch_adr': False,
        'sensor_type': False,
        'sensor_user_stages': False,
        'sensor_vel_adr': False,
        'site_bodyid': False,
        'site_pos': True,
        'site_quat': True,
        'site_size': True,
        'site_type': False,
        'taxel_sensorid': False,
        'taxel_vertadr': False,
        'ten_J_colind': False,
        'ten_J_rowadr': False,
        'ten_J_rownnz': False,
        'tendon_actfrclimited': False,
        'tendon_actfrcrange': True,
        'tendon_actuatorid': False,
        'tendon_adr': False,
        'tendon_armature': True,
        'tendon_capadr': False,
        'tendon_capnum': False,
        'tendon_damping': True,
        'tendon_dampingpoly': True,
        'tendon_frictionloss': True,
        'tendon_geom_adr': False,
        'tendon_geom_wrapadr': False,
        'tendon_invweight0': True,
        'tendon_jnt_adr': False,
        'tendon_length0': True,
        'tendon_lengthspring': True,
        'tendon_limited': False,
        'tendon_limited_adr': False,
        'tendon_margin': True,
        'tendon_num': False,
        'tendon_plasticadr': False,
        'tendon_range': True,
        'tendon_site_pair_adr': False,
        'tendon_slipadr': False,
        'tendon_solimp_fri': True,
        'tendon_solimp_lim': True,
        'tendon_solref_fri': True,
        'tendon_solref_lim': True,
        'tendon_springyield': True,
        'tendon_stiffness': True,
        'tendon_stiffnesspoly': True,
        'tendon_tensionref': False,
        'tendon_treeid': False,
        'tendon_treenum': False,
        'tendon_type': False,
        'tree_bodynum': False,
        'tree_dofadr': False,
        'tree_dofnum': False,
        'tree_sleep_policy': True,
        'weld_tactile_id': False,
        'wrap_capstan': True,
        'wrap_chain_adr': False,
        'wrap_geom_adr': False,
        'wrap_geom_lca': False,
        'wrap_jnt_adr': False,
        'wrap_objid': False,
        'wrap_prm': True,
        'wrap_pulley_adr': False,
        'wrap_site_adr': False,
        'wrap_site_pair_adr': False,
        'wrap_site_pair_lca': False,
        'wrap_type': False,
    },
    'Option': {
        'ccd_iterations': False,
        'ccd_tolerance': True,
        'cone': False,
        'contact_sensor_maxmatch': False,
        'density': True,
        'deterministic': False,
        'disableactuator': False,
        'disableflags': False,
        'enableflags': False,
        'fricmix': False,
        'graph_conditional': False,
        'gravity': True,
        'impratio_invsqrt': True,
        'integrator': False,
        'iterations': False,
        'ls_iterations': False,
        'ls_tolerance': True,
        'magnetic': True,
        'noslip_iterations': False,
        'noslip_tolerance': True,
        'run_collision_detection': False,
        'run_qacc_smooth': False,
        'run_rne_postconstraint': False,
        'sdf_initpoints': False,
        'sdf_iterations': False,
        'sleep_tolerance': True,
        'solmix': False,
        'solver': False,
        'timestep': True,
        'tolerance': True,
        'viscosity': True,
        'warn_overflow': False,
        'wind': True,
    },
}
