# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The per-simulation model fields a batched simulation streams to the viewer.

Shared by the sim side (`batch_source`, `viewer_handle`) and the viewer side
(`batch`), so it depends on nothing but MuJoCo.
"""

from collections.abc import Iterable
import math

import mujoco

# Model fields BatchedModelScene applies per simulation (its allowlist); others
# are dropped so they never cross the wire.
SUPPORTED_MODEL_FIELDS = frozenset({
    'qpos0',
    'body_pos',
    'body_quat',
    'body_ipos',
    'body_iquat',
    'jnt_pos',
    'jnt_axis',
    'geom_pos',
    'geom_quat',
    'geom_size',
    'geom_rgba',
    'geom_group',
    'geom_matid',
    'geom_dataid',
    'site_pos',
    'site_quat',
    'site_size',
    'site_rgba',
    'site_group',
    'site_matid',
    'cam_pos',
    'cam_quat',
    'cam_poscom0',
    'cam_pos0',
    'cam_mat0',
    'cam_fovy',
    'cam_intrinsic',
    'light_pos',
    'light_dir',
    'light_poscom0',
    'light_pos0',
    'light_dir0',
    'light_active',
    'light_castshadow',
    'light_bulbradius',
    'light_intensity',
    'light_range',
    'light_cutoff',
    'light_softness',
    'light_ambient',
    'light_diffuse',
    'light_specular',
    'mat_texid',
    'mat_texuniform',
    'mat_texrepeat',
    'mat_emission',
    'mat_specular',
    'mat_shininess',
    'mat_reflectance',
    'mat_metallic',
    'mat_roughness',
    'mat_rgba',
    'tendon_matid',
    'tendon_group',
    'tendon_width',
    'tendon_rgba',
})

# Local frames that mj_kinematics skips for bodies' inertial frames, geoms and
# sites whose compiled frame is the identity (the `*_sameframe` shortcuts).
_FRAME_MODEL_FIELDS = frozenset({
    'body_ipos',
    'body_iquat',
    'geom_pos',
    'geom_quat',
    'site_pos',
    'site_quat',
})


def clear_sameframe_shortcuts(
    model: mujoco.MjModel, fields: Iterable[str]
) -> None:
  """Makes `mj_kinematics` apply the local frames in `fields` in full.

  The compiler flags bodies' inertial frames, geoms and sites whose local frame
  is the identity (`*_sameframe`), and kinematics then copies the parent's pose
  instead of reading the frame; a per-simulation `geom_pos` written into such a
  model would be ignored. Clears the flags if `fields` names a local frame;
  nonzero to zero is the safe direction of change.

  Args:
    model: The model the fields are written into.
    fields: The names of the fields written.
  """
  if _FRAME_MODEL_FIELDS.isdisjoint(fields):
    return
  none = int(mujoco.mjtSameFrame.mjSAMEFRAME_NONE)
  model.body_sameframe[:] = none
  model.geom_sameframe[:] = none
  model.site_sameframe[:] = none


_RBOUND_MODEL_FIELDS = frozenset({'geom_size', 'geom_dataid'})


def update_geom_rbound(model: mujoco.MjModel, fields: Iterable[str]) -> None:
  """Refits `model.geom_rbound` when `fields` overrides geom size or asset ID.

  Keep in sync with `UpdateGeomRBound` in `studio/sim/batched_model.cc`.
  `mj_ray` culls geoms against `model.geom_rbound` (`ray_cull`), which is
  otherwise only recomputed by `mj_setConst`. Recomputes the bounding-sphere
  radius for primitives on `'geom_size'` and for heightfields and meshes on
  `'geom_dataid'`.

  Args:
    model: The model the fields were written into.
    fields: The names of the fields written.
  """
  # Exit early if neither size nor asset ID changed, and cache geom type enums.
  field_set = set(fields)
  if _RBOUND_MODEL_FIELDS.isdisjoint(field_set):
    return
  has_size = 'geom_size' in field_set
  has_dataid = 'geom_dataid' in field_set
  plane = int(mujoco.mjtGeom.mjGEOM_PLANE)
  sphere = int(mujoco.mjtGeom.mjGEOM_SPHERE)
  capsule = int(mujoco.mjtGeom.mjGEOM_CAPSULE)
  cylinder = int(mujoco.mjtGeom.mjGEOM_CYLINDER)
  cone = int(mujoco.mjtGeom.mjGEOM_CONE)
  ellipsoid = int(mujoco.mjtGeom.mjGEOM_ELLIPSOID)
  box = int(mujoco.mjtGeom.mjGEOM_BOX)
  hfield = int(mujoco.mjtGeom.mjGEOM_HFIELD)
  mesh = int(mujoco.mjtGeom.mjGEOM_MESH)

  for g in range(model.ngeom):
    gtype = int(model.geom_type[g])
    # Recompute bounding-sphere radii for primitive geoms (like mj_setConst).
    if has_size:
      sx, sy, sz = (
          float(model.geom_size[g, 0]),
          float(model.geom_size[g, 1]),
          float(model.geom_size[g, 2]),
      )
      if gtype == plane:
        model.geom_rbound[g] = 0.0
      elif gtype == sphere:
        model.geom_rbound[g] = sx
      elif gtype == capsule:
        model.geom_rbound[g] = sx + sy
      elif gtype == cylinder:
        model.geom_rbound[g] = math.hypot(sx, sy)
      elif gtype == cone:
        model.geom_rbound[g] = math.hypot(max(sx, sz), sy)
      elif gtype == ellipsoid:
        model.geom_rbound[g] = max(sx, sy, sz)
      elif gtype == box:
        model.geom_rbound[g] = math.sqrt(sx * sx + sy * sy + sz * sz)

    # Recompute heightfield and mesh bounds from the referenced asset's AABB.
    if has_dataid:
      dataid = int(model.geom_dataid[g])
      if gtype == hfield:
        if 0 <= dataid < model.nhfield:
          h0, h1, h2, h3 = (
              float(model.hfield_size[dataid, 0]),
              float(model.hfield_size[dataid, 1]),
              float(model.hfield_size[dataid, 2]),
              float(model.hfield_size[dataid, 3]),
          )
          model.geom_rbound[g] = math.sqrt(
              h0 * h0 + h1 * h1 + max(h2 * h2, h3 * h3)
          )
        else:
          model.geom_rbound[g] = 0.0
      elif gtype == mesh:
        if 0 <= dataid < model.nmesh and int(model.mesh_bvhadr[dataid]) >= 0:
          aabb = model.bvh_aabb[int(model.mesh_bvhadr[dataid])]
          hx = abs(float(aabb[0])) + float(aabb[3])
          hy = abs(float(aabb[1])) + float(aabb[4])
          hz = abs(float(aabb[2])) + float(aabb[5])
          model.geom_rbound[g] = math.sqrt(hx * hx + hy * hy + hz * hz)
        else:
          model.geom_rbound[g] = 0.0
