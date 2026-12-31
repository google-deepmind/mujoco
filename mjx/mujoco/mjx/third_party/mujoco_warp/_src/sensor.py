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

import dataclasses
from typing import Any, Callable, Optional, Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import history
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import ray
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import sort
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src.collision_sdf import get_sdf_params
from mujoco.mjx.third_party.mujoco_warp._src.collision_sdf import sdf
from mujoco.mjx.third_party.mujoco_warp._src.island import is_repeated_fixed_support_efc
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXCONPAIR
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import ROD_HINGE_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import ConDataField
from mujoco.mjx.third_party.mujoco_warp._src.types import ConeType
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintType
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DataType
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import JointType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import ProjectionType
from mujoco.mjx.third_party.mujoco_warp._src.types import RayDataField
from mujoco.mjx.third_party.mujoco_warp._src.types import SensorType
from mujoco.mjx.third_party.mujoco_warp._src.types import Stage
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8i
from mujoco.mjx.third_party.mujoco_warp._src.types import vec_pluginattr
from mujoco.mjx.third_party.mujoco_warp._src.util_misc import inside_geom
from mujoco.mjx.third_party.mujoco_warp._src.util_misc import poly_potential
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

_SUBTREE_VEL_MASK = (1 << int(SensorType.SUBTREELINVEL)) | (1 << int(SensorType.SUBTREEANGMOM))
_RNE_POST_MASK = (
  (1 << int(SensorType.ACCELEROMETER))
  | (1 << int(SensorType.FORCE))
  | (1 << int(SensorType.TORQUE))
  | (1 << int(SensorType.FRAMELINACC))
  | (1 << int(SensorType.FRAMEANGACC))
)


@wp.kernel
def _any_active_type(
  # Model:
  sensor_type: wp.array[int],
  # In:
  type_mask: wp.uint64,
  sensor_active: wp.array[int],
  # Out:
  any_active_out: wp.array[int],
):
  sid = wp.tid()
  if sensor_active[sid] == 0:
    return
  st = sensor_type[sid]
  if st >= 0 and st < 64 and (type_mask & (wp.uint64(1) << wp.uint64(st))) != wp.uint64(0):
    any_active_out[0] = 1


@wp.kernel
def _any_active_ids(
  # In:
  sensor_ids: wp.array[int],
  sensor_active: wp.array[int],
  # Out:
  any_active_out: wp.array[int],
):
  if sensor_active[sensor_ids[wp.tid()]] != 0:
    any_active_out[0] = 1


@wp.kernel
def _clear_unused_energy(
  # Model:
  sensor_type: wp.array[int],
  sensor_stage_pos_adr: wp.array[int],
  # In:
  sensor_compute: wp.array2d[bool],
  # Data out:
  energy_out: wp.array[wp.vec2],
):
  """Clear both energy components in worlds where no E_POTENTIAL sensor was evaluated."""
  worldid = wp.tid()
  for i in range(sensor_stage_pos_adr.shape[0]):
    sid = sensor_stage_pos_adr[i]
    if sensor_type[sid] == SensorType.E_POTENTIAL and (sensor_compute.shape[0] == 0 or sensor_compute[worldid, sid]):
      return
  energy_out[worldid] = wp.vec2(0.0, 0.0)


def _run_if_active(
  m: Model,
  sensor_active: wp.array[int],
  fn: Callable[[], None],
  type_mask: int = 0,
  sensor_ids: Optional[wp.array] = None,
):
  """Run fn unconditionally, or guard with wp.capture_if when matching sensors are active."""
  if m.opt.graph_conditional and sensor_active.size > 0:
    cond = wp.zeros(1, dtype=int)
    if sensor_ids is not None:
      wp.launch(_any_active_ids, dim=sensor_ids.size, inputs=[sensor_ids, sensor_active], outputs=[cond])
    else:
      wp.launch(_any_active_type, dim=m.nsensor, inputs=[m.sensor_type, wp.uint64(type_mask), sensor_active], outputs=[cond])
    wp.capture_if(cond, on_true=fn)
  else:
    fn()


def _schedule_stage(m: Model, d: Data, stage: Stage, stage_adr: wp.array) -> Tuple[wp.array, wp.array]:
  """Return compute mask and active sensor flags for a stage when history or sleep applies."""
  stage_has_history = bool(m.sensor_history_stages & (1 << int(stage)))
  if (stage_has_history or bool(m.opt.enableflags & EnableBit.SLEEP)) and stage_adr.size > 0:
    return history.schedule_sensor_stage(m, d, stage_adr, stage_has_history)
  return wp.empty((0, 0), dtype=bool), wp.empty(0, dtype=int)


def _run_user_sensor_callback(m: Model, d: Data, stage: Stage, stage_adr: wp.array):
  """Invoke the optional user sensor callback and clamp cutoff for stage USER sensors."""
  if m.callback.sensor:
    m.callback.sensor(m, d, stage)
    if m.sensor_user_stages & (1 << int(stage)):
      wp.launch(
        _user_sensor_cutoff,
        dim=(d.nworld, stage_adr.size),
        inputs=[
          m.sensor_type,
          m.sensor_datatype,
          m.sensor_dim,
          m.sensor_adr,
          m.sensor_cutoff,
          d.sensordata,
          stage_adr,
        ],
        outputs=[d.sensordata],
      )


@wp.kernel
def _user_sensor_cutoff(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  # Data in:
  sensordata_in: wp.array2d[float],
  # In:
  sensor_ids: wp.array[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  """Apply cutoff clamping to USER sensors after callback evaluation."""
  worldid, idx = wp.tid()
  sensorid = sensor_ids[idx]
  if sensor_type[sensorid] != SensorType.USER:
    return
  cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensorid]
  if cutoff <= 0.0:
    return
  datatype = sensor_datatype[sensorid]
  adr = sensor_adr[sensorid]
  for k in range(sensor_dim[sensorid]):
    val = sensordata_in[worldid, adr + k]
    if datatype == DataType.REAL:
      sensordata_out[worldid, adr + k] = wp.clamp(val, -cutoff, cutoff)
    elif datatype == DataType.POSITIVE:
      sensordata_out[worldid, adr + k] = wp.min(val, cutoff)


@wp.func
def _write_scalar(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  # In:
  worldid: int,
  sensorid: int,
  sensor: Any,
  # Out:
  out: wp.array[float],
):
  adr = sensor_adr[sensorid]
  cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensorid]

  if cutoff > 0.0 and not (sensor_type[sensorid] == int(SensorType.GEOMFROMTO.value)):
    datatype = sensor_datatype[sensorid]
    if datatype == DataType.REAL:
      out[adr] = wp.clamp(sensor, -cutoff, cutoff)
      return
    elif datatype == DataType.POSITIVE:
      out[adr] = wp.min(sensor, cutoff)
      return

  out[adr] = sensor


@wp.func
def _write_vector(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  # In:
  worldid: int,
  sensorid: int,
  sensordim: int,
  sensor: Any,
  # Out:
  out: wp.array[float],
):
  adr = sensor_adr[sensorid]
  cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensorid]

  if cutoff > 0.0 and not (sensor_type[sensorid] == int(SensorType.GEOMFROMTO.value)):
    datatype = sensor_datatype[sensorid]
    if datatype == DataType.REAL:
      for i in range(sensordim):
        out[adr + i] = wp.clamp(sensor[i], -cutoff, cutoff)
      return
    elif datatype == DataType.POSITIVE:
      for i in range(sensordim):
        out[adr + i] = wp.min(sensor[i], cutoff)
      return

  for i in range(sensordim):
    out[adr + i] = sensor[i]


@wp.func
def _clamp_real(val: float, cutoff: float) -> float:
  if cutoff > 0.0:
    return wp.clamp(val, -cutoff, cutoff)
  return val


@wp.func
def _magnetometer(
  # Model:
  opt_magnetic: wp.array[wp.vec3],
  # Data in:
  site_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  magnetic = opt_magnetic[worldid % opt_magnetic.shape[0]]
  return wp.transpose(math.quat_to_mat(site_xquat_in[worldid, objid])) @ magnetic


@wp.func
def _cam_projection(
  # Model:
  cam_fovy: wp.array2d[float],
  cam_resolution: wp.array[wp.vec2i],
  cam_sensorsize: wp.array2d[wp.vec2],
  cam_intrinsic: wp.array2d[wp.vec4],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  worldid: int,
  objid: int,
  refid: int,
) -> wp.vec2:
  sensorsize = cam_sensorsize[worldid % cam_sensorsize.shape[0], refid]
  intrinsic = cam_intrinsic[worldid % cam_intrinsic.shape[0], refid]
  fovy = cam_fovy[worldid % cam_fovy.shape[0], refid]
  res = cam_resolution[refid]

  target_xpos = site_xpos_in[worldid, objid]
  xpos = cam_xpos_in[worldid, refid]
  xmat = cam_xmat_in[worldid, refid]

  # Transform target position into camera-local frame: v = xmat^T @ (target - cam_pos)
  v = wp.transpose(xmat) @ (target_xpos - xpos)

  # Compute focal lengths
  if sensorsize[0] != 0.0 and sensorsize[1] != 0.0:
    fx = intrinsic[0] / (sensorsize[0] + MJ_MINVAL) * float(res[0])
    fy = intrinsic[1] / (sensorsize[1] + MJ_MINVAL) * float(res[1])
  else:
    f = 0.5 / wp.tan(fovy * wp.static(wp.pi / 360.0)) * float(res[1])
    fx = f
    fy = f

  # Compute homogeneous coordinates
  pixel_x = -fx * v[0]
  pixel_y = fy * v[1]

  denom = v[2]
  if wp.abs(denom) < MJ_MINVAL:
    if denom < 0.0:
      denom = -MJ_MINVAL
    else:
      denom = MJ_MINVAL

  return wp.vec2(pixel_x, pixel_y) / denom + 0.5 * wp.vec2(float(res[0]), float(res[1]))


# smoothing of curved rod references at zero curvature, relative to the reference curvature
_ROD_SMOOTH = 1.0e-4


@wp.func
def _rod_hinge_energy(kb: wp.vec3, k: float, kb0: float) -> float:
  """Bending energy of a single rod hinge: k |kb|^2 (straight) or smoothed k (|kb| - kb0)^2."""
  if kb0 == 0.0:
    return k * wp.dot(kb, kb)
  e2 = wp.static(_ROD_SMOOTH * _ROD_SMOOTH)
  gam = wp.static((1.0 + _ROD_SMOOTH * _ROD_SMOOTH) ** 0.5)
  c = wp.length(kb) / kb0
  rho = wp.sqrt(c * c + e2)
  diff = (rho - gam) * kb0
  return k * diff * diff


@wp.func
def _rod_pair_energy(
  # In:
  x0: wp.vec3,
  x1: wp.vec3,
  x2: wp.vec3,
  x3: wp.vec3,
  w0: float,
  w1: float,
  prm: wp.vec4,
) -> float:
  """Bending and dihedral torsion energy of a rod hinge pair."""
  r0a = prm[0]
  r0b = prm[1]
  tc = prm[2]
  ts = prm[3]
  kt = wp.sqrt(tc * tc + ts * ts)
  if w0 <= 0.0 and w1 <= 0.0 and kt <= 0.0:
    return 0.0

  oka, kba = support.rod_hinge_kb(x0, x1, x2)
  okb, kbb = support.rod_hinge_kb(x1, x2, x3)
  edge = x2 - x1
  ledge = wp.length(edge)
  if not oka or not okb or ledge < MJ_MINVAL:
    return 0.0

  u, v = math.orthogonals(edge / ledge)
  om0 = wp.dot(kba, u)
  om1 = wp.dot(kba, v)
  om2 = wp.dot(kbb, u)
  om3 = wp.dot(kbb, v)

  e2 = wp.static(_ROD_SMOOTH * _ROD_SMOOTH)
  gam = wp.static((1.0 + _ROD_SMOOTH * _ROD_SMOOTH) ** 0.5)
  energy = float(0.0)

  ra2 = om0 * om0 + om1 * om1
  rhoa = float(0.0)
  if r0a > 0.0:
    ca = wp.sqrt(ra2) / r0a
    rhoa = wp.sqrt(ca * ca + e2)
    da = (rhoa - gam) * r0a
    energy += w0 * da * da
  else:
    energy += w0 * ra2

  rb2 = om2 * om2 + om3 * om3
  rhob = float(0.0)
  if r0b > 0.0:
    cb = wp.sqrt(rb2) / r0b
    rhob = wp.sqrt(cb * cb + e2)
    db = (rhob - gam) * r0b
    energy += w1 * db * db
  else:
    energy += w1 * rb2

  if kt > 0.0:
    alpa = float(0.0)
    if r0a > 0.0:
      alpa = gam / (rhoa * r0a)
    alpb = float(0.0)
    if r0b > 0.0:
      alpb = gam / (rhob * r0b)
    nta0 = alpa * om0
    nta1 = alpa * om1
    ntb0 = alpb * om2
    ntb1 = alpb * om3
    inv_kt = 1.0 / kt
    dx = (tc * nta0 - ts * nta1) * inv_kt - ntb0
    dy = (ts * nta0 + tc * nta1) * inv_kt - ntb1
    energy += kt * (dx * dx + dy * dy)

  return energy


@wp.kernel
def _sensor_rangefinder_init(
  # Model:
  cam_projection: wp.array[int],
  cam_fovy: wp.array2d[float],
  cam_resolution: wp.array[wp.vec2i],
  cam_sensorsize: wp.array2d[wp.vec2],
  cam_intrinsic: wp.array2d[wp.vec4],
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_rangefinder_adr: wp.array[int],
  rangefinder_sensor_adr: wp.array[int],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  sensor_compute: wp.array2d[bool],
  # Out:
  pnt_out: wp.array2d[wp.vec3],
  vec_out: wp.array2d[wp.vec3],
):
  worldid, rfid = wp.tid()
  sensorid = sensor_rangefinder_adr[rfid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  objtype = sensor_objtype[sensorid]
  objid = sensor_objid[sensorid]

  if objtype == ObjType.SITE:
    # site-attached rangefinder: single ray from site origin along +z
    pnt_out[worldid, rfid] = site_xpos_in[worldid, objid]
    vec_out[worldid, rfid] = math.quat_to_mat(site_xquat_in[worldid, objid])[:, 2]
  else:
    # camera-attached rangefinder: row-major pixel index within sensor
    res = cam_resolution[objid]
    width = float(res[0])
    height = float(res[1])
    pixelid = rfid - rangefinder_sensor_adr[sensorid]
    row = pixelid // res[0]
    col = pixelid - row * res[0]

    cam_xpos = cam_xpos_in[worldid, objid]
    cam_xmat = cam_xmat_in[worldid, objid]
    proj = cam_projection[objid]

    # compute camera intrinsics (focal lengths and principal point in pixels)
    fx = 0.5 * width
    fy = 0.5 * height
    cx = fx
    cy = fy

    if proj == ProjectionType.PERSPECTIVE:
      sensorsize = cam_sensorsize[worldid % cam_sensorsize.shape[0], objid]
      if sensorsize[0] != 0.0 and sensorsize[1] != 0.0:
        intrinsic = cam_intrinsic[worldid % cam_intrinsic.shape[0], objid]
        inv_sx = math.safe_div(width, sensorsize[0])
        inv_sy = math.safe_div(height, sensorsize[1])
        fx = intrinsic[0] * inv_sx
        fy = intrinsic[1] * inv_sy
        cx = intrinsic[2] * inv_sx
        cy = intrinsic[3] * inv_sy
      else:
        fovy = cam_fovy[worldid % cam_fovy.shape[0], objid]
        fx = math.safe_div(fy, wp.tan(fovy * wp.static(wp.pi / 360.0)))
        fy = fx

    # normalized pixel ray offsets in camera frame (+x right, +y up, -z forward)
    dx = math.safe_div(float(col) + 0.5 - cx, fx)
    dy = -math.safe_div(float(row) + 0.5 - cy, fy)

    # perspective rays fan from camera origin; orthographic rays shift origin across image plane
    if proj == ProjectionType.PERSPECTIVE:
      pnt_out[worldid, rfid] = cam_xpos
      vec_out[worldid, rfid] = wp.normalize(cam_xmat @ wp.vec3(dx, dy, -1.0))
    else:
      half_extent = 0.5 * cam_fovy[worldid % cam_fovy.shape[0], objid]
      pnt_out[worldid, rfid] = cam_xpos + cam_xmat @ wp.vec3(dx * half_extent, dy * half_extent, 0.0)
      vec_out[worldid, rfid] = -cam_xmat[:, 2]


@wp.kernel
def _sensor_rangefinder(
  # Model:
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_intprm: wp.array2d[int],
  sensor_cutoff: wp.array2d[float],
  sensor_rangefinder_adr: wp.array[int],
  rangefinder_sensor_adr: wp.array[int],
  # Data in:
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  rangefinder_pnt_in: wp.array2d[wp.vec3],
  rangefinder_vec_in: wp.array2d[wp.vec3],
  rangefinder_dist_in: wp.array2d[float],
  rangefinder_normal_in: wp.array2d[wp.vec3],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, rfid = wp.tid()
  sensorid = sensor_rangefinder_adr[rfid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  dataspec = sensor_intprm[sensorid, 0]
  pixelid = rfid - rangefinder_sensor_adr[sensorid]

  # unpack requested ray data fields from bitmask
  has_dist = bool(dataspec & (1 << RayDataField.DIST))
  has_dir = bool(dataspec & (1 << RayDataField.DIR))
  has_origin = bool(dataspec & (1 << RayDataField.ORIGIN))
  has_point = bool(dataspec & (1 << RayDataField.POINT))
  has_normal = bool(dataspec & (1 << RayDataField.NORMAL))
  has_depth = bool(dataspec & (1 << RayDataField.DEPTH))

  # compute per-ray output stride and starting sensordata address
  stride = (
    (1 if has_dist else 0)
    + (3 if has_dir else 0)
    + (3 if has_origin else 0)
    + (3 if has_point else 0)
    + (3 if has_normal else 0)
    + (1 if has_depth else 0)
  )
  adr = sensor_adr[sensorid] + pixelid * stride
  ptr = adr
  out = sensordata_out[worldid]

  dist = rangefinder_dist_in[worldid, rfid]
  hit = dist >= 0.0
  is_camera = sensor_objtype[sensorid] == ObjType.CAMERA
  need_dir = has_dir or has_point or (has_depth and is_camera)

  # load ray direction and origin only when required by requested fields
  direction = rangefinder_vec_in[worldid, rfid] if (hit and need_dir) else wp.vec3(0.0)
  origin = rangefinder_pnt_in[worldid, rfid] if (has_origin or (hit and has_point)) else wp.vec3(0.0)
  point = origin + direction * dist if (hit and has_point) else wp.vec3(0.0)

  cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensorid]

  # write requested fields in ascending mjtRayDataField bit order, clamped to [-cutoff, cutoff]
  if has_dist:
    out[ptr] = _clamp_real(dist, cutoff)
    ptr += 1

  if has_dir:
    out[ptr + 0] = _clamp_real(direction[0], cutoff)
    out[ptr + 1] = _clamp_real(direction[1], cutoff)
    out[ptr + 2] = _clamp_real(direction[2], cutoff)
    ptr += 3

  if has_origin:
    out[ptr + 0] = _clamp_real(origin[0], cutoff)
    out[ptr + 1] = _clamp_real(origin[1], cutoff)
    out[ptr + 2] = _clamp_real(origin[2], cutoff)
    ptr += 3

  if has_point:
    out[ptr + 0] = _clamp_real(point[0], cutoff)
    out[ptr + 1] = _clamp_real(point[1], cutoff)
    out[ptr + 2] = _clamp_real(point[2], cutoff)
    ptr += 3

  if has_normal:
    normal = rangefinder_normal_in[worldid, rfid] if hit else wp.vec3(0.0)
    out[ptr + 0] = _clamp_real(normal[0], cutoff)
    out[ptr + 1] = _clamp_real(normal[1], cutoff)
    out[ptr + 2] = _clamp_real(normal[2], cutoff)
    ptr += 3

  if has_depth:
    # depth is z-distance along camera optical axis (-z), or ray distance for sites
    if not hit:
      depth = -1.0
    elif is_camera:
      objid = sensor_objid[sensorid]
      depth = -dist * wp.dot(direction, cam_xmat_in[worldid, objid][:, 2])
    else:
      depth = dist
    out[ptr] = _clamp_real(depth, cutoff)


@wp.func
def _joint_pos(jnt_qposadr: wp.array[int], qpos_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return qpos_in[worldid, jnt_qposadr[objid]]


@wp.func
def _tendon_pos(ten_length_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return ten_length_in[worldid, objid]


@wp.func
def _actuator_pos(actuator_length_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return actuator_length_in[worldid, objid]


@wp.func
def _ball_quat(jnt_qposadr: wp.array[int], qpos_in: wp.array2d[float], worldid: int, objid: int) -> wp.quat:
  adr = jnt_qposadr[objid]
  quat = wp.quat(
    qpos_in[worldid, adr + 0],
    qpos_in[worldid, adr + 1],
    qpos_in[worldid, adr + 2],
    qpos_in[worldid, adr + 3],
  )
  return wp.normalize(quat)


@wp.kernel
def _limit_pos(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  sensor_limitpos_adr: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_pos_in: wp.array2d[float],
  efc_margin_in: wp.array2d[float],
  # In:
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, efcid, limitposid = wp.tid()

  # limit rows are found by type: island solve orders rows by island, not by type
  if efcid >= nefc_in[worldid]:
    return

  sensorid = sensor_limitpos_adr[limitposid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  if efc_id_in[worldid, efcid] == sensor_objid[sensorid]:
    limit_type = (
      ConstraintType.LIMIT_JOINT if sensor_type[sensorid] == SensorType.JOINTLIMITPOS else ConstraintType.LIMIT_TENDON
    )
    if efc_type_in[worldid, efcid] == limit_type:
      # report the first row, the lower limit when both sides are active
      if is_repeated_fixed_support_efc(efc_type_in, efc_id_in, worldid, efcid):
        return
      val = efc_pos_in[worldid, efcid] - efc_margin_in[worldid, efcid]
      _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, sensordata_out[worldid])


@wp.func
def _get_pos(
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xipos_in: wp.array2d[wp.vec3],
  geom_xpos_in: wp.array2d[wp.vec3],
  site_xpos_in: wp.array2d[wp.vec3],
  cam_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
) -> wp.vec3:
  if objtype == ObjType.BODY:
    return xipos_in[worldid, objid]
  elif objtype == ObjType.XBODY:
    return xpos_in[worldid, objid]
  elif objtype == ObjType.GEOM:
    return geom_xpos_in[worldid, objid]
  elif objtype == ObjType.SITE:
    return site_xpos_in[worldid, objid]
  elif objtype == ObjType.CAMERA:
    return cam_xpos_in[worldid, objid]
  else:
    return wp.vec3(0.0)


@wp.func
def _get_mat(
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  xiquat_in: wp.array2d[wp.quat],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
) -> wp.mat33:
  if objtype == ObjType.BODY:
    return math.quat_to_mat(xiquat_in[worldid, objid])
  elif objtype == ObjType.XBODY:
    return math.quat_to_mat(xquat_in[worldid, objid])
  elif objtype == ObjType.GEOM:
    return math.quat_to_mat(geom_xquat_in[worldid, objid])
  elif objtype == ObjType.SITE:
    return math.quat_to_mat(site_xquat_in[worldid, objid])
  elif objtype == ObjType.CAMERA:
    return cam_xmat_in[worldid, objid]
  else:
    return wp.identity(3, dtype=wp.float32)


@wp.func
def _get_body_id(
  # Model:
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # In:
  objtype: int,
  objid: int,
) -> int:
  if objtype == ObjType.BODY or objtype == ObjType.XBODY:
    return objid
  elif objtype == ObjType.GEOM:
    return geom_bodyid[objid]
  elif objtype == ObjType.SITE:
    return site_bodyid[objid]
  elif objtype == ObjType.CAMERA:
    return cam_bodyid[objid]
  else:
    return 0


@wp.func
def _get_quat(
  # Model:
  cam_bodyid: wp.array[int],
  cam_quat: wp.array2d[wp.quat],
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  xiquat_in: wp.array2d[wp.quat],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
) -> wp.quat:
  if objtype == ObjType.BODY:
    return xiquat_in[worldid, objid]
  elif objtype == ObjType.XBODY:
    return xquat_in[worldid, objid]
  elif objtype == ObjType.GEOM:
    return geom_xquat_in[worldid, objid]
  elif objtype == ObjType.SITE:
    return site_xquat_in[worldid, objid]
  elif objtype == ObjType.CAMERA:
    cam_quat_id = worldid % cam_quat.shape[0]
    return math.mul_quat(xquat_in[worldid, cam_bodyid[objid]], cam_quat[cam_quat_id, objid])
  else:
    return wp.quat(1.0, 0.0, 0.0, 0.0)


@wp.func
def _frame_pos(
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
  refid: int,
  reftype: int,
) -> wp.vec3:
  xpos = _get_pos(xpos_in, xipos_in, geom_xpos_in, site_xpos_in, cam_xpos_in, worldid, objtype, objid)
  if refid == -1:
    return xpos

  xpos_ref = _get_pos(xpos_in, xipos_in, geom_xpos_in, site_xpos_in, cam_xpos_in, worldid, reftype, refid)
  xmat_ref = _get_mat(xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, cam_xmat_in, worldid, reftype, refid)
  return wp.transpose(xmat_ref) @ (xpos - xpos_ref)


@wp.func
def _frame_axis(
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  xiquat_in: wp.array2d[wp.quat],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xmat_in: wp.array2d[wp.mat33],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
  refid: int,
  reftype: int,
  frame_axis: int,
) -> wp.vec3:
  xmat = _get_mat(xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, cam_xmat_in, worldid, objtype, objid)
  axis = wp.vec3(xmat[0, frame_axis], xmat[1, frame_axis], xmat[2, frame_axis])

  if refid == -1:
    return axis

  xmat_ref = _get_mat(xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, cam_xmat_in, worldid, reftype, refid)
  return wp.transpose(xmat_ref) @ axis


@wp.func
def _frame_quat(
  # Model:
  cam_bodyid: wp.array[int],
  cam_quat: wp.array2d[wp.quat],
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  xiquat_in: wp.array2d[wp.quat],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
  refid: int,
  reftype: int,
) -> wp.quat:
  quat = _get_quat(cam_bodyid, cam_quat, xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, worldid, objtype, objid)

  if refid == -1:
    return quat

  refquat = _get_quat(cam_bodyid, cam_quat, xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, worldid, reftype, refid)

  return math.mul_quat(math.quat_inv(refquat), quat)


@wp.func
def _subtree_com(subtree_com_in: wp.array2d[wp.vec3], worldid: int, objid: int) -> wp.vec3:
  return subtree_com_in[worldid, objid]


@wp.func
def _clock(time_in: wp.array[float], worldid: int) -> float:
  return time_in[worldid]


@wp.kernel
def _sensor_pos(
  # Model:
  ngeom: int,
  opt_magnetic: wp.array[wp.vec3],
  body_geomnum: wp.array[int],
  body_geomadr: wp.array[int],
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  jnt_qposadr: wp.array[int],
  site_type: wp.array[int],
  site_size: wp.array2d[wp.vec3],
  cam_bodyid: wp.array[int],
  cam_quat: wp.array2d[wp.quat],
  cam_fovy: wp.array2d[float],
  cam_resolution: wp.array[wp.vec2i],
  cam_sensorsize: wp.array2d[wp.vec2],
  cam_intrinsic: wp.array2d[wp.vec4],
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_reftype: wp.array[int],
  sensor_refid: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  nxn_pairid: wp.array[wp.vec2i],
  sensor_pos_adr: wp.array[int],
  # Data in:
  time_in: wp.array[float],
  energy_in: wp.array[wp.vec2],
  qpos_in: wp.array2d[float],
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  subtree_com_in: wp.array2d[wp.vec3],
  ten_length_in: wp.array2d[float],
  actuator_length_in: wp.array2d[float],
  contact_dist_in: wp.array[float],
  contact_pos_in: wp.array[wp.vec3],
  contact_frame_in: wp.array[wp.mat33],
  contact_geom_in: wp.array[wp.vec2i],
  # In:
  sensor_collision_in: wp.array2d[wp.uint64],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, posid = wp.tid()
  sensorid = sensor_pos_adr[posid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  sensortype = sensor_type[sensorid]
  objid = sensor_objid[sensorid]
  out = sensordata_out[worldid]

  if sensortype == SensorType.MAGNETOMETER:
    vec3 = _magnetometer(opt_magnetic, site_xquat_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.CAMPROJECTION:
    refid = sensor_refid[sensorid]
    vec2 = _cam_projection(
      cam_fovy, cam_resolution, cam_sensorsize, cam_intrinsic, site_xpos_in, cam_xpos_in, cam_xmat_in, worldid, objid, refid
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 2, vec2, out)
  # rangefinder sensors are written by _sensor_rangefinder
  elif sensortype == SensorType.JOINTPOS:
    val = _joint_pos(jnt_qposadr, qpos_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.TENDONPOS:
    val = _tendon_pos(ten_length_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.ACTUATORPOS:
    val = _actuator_pos(actuator_length_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.BALLQUAT:
    quat = _ball_quat(jnt_qposadr, qpos_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 4, quat, out)
  elif sensortype == SensorType.FRAMEPOS:
    objtype = sensor_objtype[sensorid]
    refid = sensor_refid[sensorid]
    reftype = sensor_reftype[sensorid]
    vec3 = _frame_pos(
      xpos_in,
      xquat_in,
      xipos_in,
      xiquat_in,
      geom_xpos_in,
      geom_xquat_in,
      site_xpos_in,
      site_xquat_in,
      cam_xpos_in,
      cam_xmat_in,
      worldid,
      objid,
      objtype,
      refid,
      reftype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.FRAMEXAXIS or sensortype == SensorType.FRAMEYAXIS or sensortype == SensorType.FRAMEZAXIS:
    objtype = sensor_objtype[sensorid]
    refid = sensor_refid[sensorid]
    reftype = sensor_reftype[sensorid]
    if sensortype == SensorType.FRAMEXAXIS:
      axis = 0
    elif sensortype == SensorType.FRAMEYAXIS:
      axis = 1
    elif sensortype == SensorType.FRAMEZAXIS:
      axis = 2
    vec3 = _frame_axis(
      xquat_in, xiquat_in, geom_xquat_in, site_xquat_in, cam_xmat_in, worldid, objid, objtype, refid, reftype, axis
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.FRAMEQUAT:
    objtype = sensor_objtype[sensorid]
    refid = sensor_refid[sensorid]
    reftype = sensor_reftype[sensorid]
    quat = _frame_quat(
      cam_bodyid,
      cam_quat,
      xquat_in,
      xiquat_in,
      geom_xquat_in,
      site_xquat_in,
      worldid,
      objid,
      objtype,
      refid,
      reftype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 4, quat, out)
  elif sensortype == SensorType.SUBTREECOM:
    vec3 = _subtree_com(subtree_com_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.GEOMDIST or sensortype == SensorType.GEOMNORMAL or sensortype == SensorType.GEOMFROMTO:
    objtype = sensor_objtype[sensorid]
    objid = sensor_objid[sensorid]
    reftype = sensor_reftype[sensorid]
    refid = sensor_refid[sensorid]
    cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensorid]

    # initialize
    dist = float(cutoff)
    pos = wp.vec3()
    normal = wp.vec3()
    flip = bool(False)

    # check for flip direction
    if objtype == int(ObjType.BODY.value):
      n1 = body_geomnum[objid]
      id1 = body_geomadr[objid]
    else:
      n1 = 1
      id1 = objid
    if reftype == int(ObjType.BODY.value):
      n2 = body_geomnum[refid]
      id2 = body_geomadr[refid]
    else:
      n2 = 1
      id2 = refid

    for geom1 in range(n1):
      geomid1 = id1 + geom1
      for geom2 in range(n2):
        geomid2 = id2 + geom2

        if geomid1 <= geomid2:
          pairid = math.upper_tri_index(ngeom, geomid1, geomid2)
        else:
          pairid = math.upper_tri_index(ngeom, geomid2, geomid1)
        collisionid = nxn_pairid[pairid][1]
        packed = sensor_collision_in[worldid, collisionid]
        if packed != ~wp.uint64(0):
          conid = int(wp.uint32(packed))
          dist_new = contact_dist_in[conid]

          if dist_new < dist:
            dist = dist_new

            if sensortype == SensorType.GEOMFROMTO:
              pos = contact_pos_in[conid]
            if sensortype == SensorType.GEOMNORMAL or sensortype == SensorType.GEOMFROMTO:
              normal = contact_frame_in[conid][0]
              # contact normal points from contact.geom[0] to contact.geom[1]
              flip = contact_geom_in[conid][0] != geomid1
    # the segment from geom 1 to geom 2, which points along the contact normal or against it
    if dist >= cutoff or dist == 0.0:
      segment = wp.vec3()
    else:
      segment = wp.where(flip != (dist < 0.0), -normal, normal)

    if sensortype == int(SensorType.GEOMDIST.value):
      _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, dist, out)
    elif sensortype == int(SensorType.GEOMNORMAL.value):
      _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, segment, out)
    elif sensortype == int(SensorType.GEOMFROMTO.value):
      if dist < cutoff:
        half = 0.5 * wp.abs(dist) * segment
        fromto = vec6(
          pos[0] - half[0], pos[1] - half[1], pos[2] - half[2], pos[0] + half[0], pos[1] + half[1], pos[2] + half[2]
        )
      else:
        fromto = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
      _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 6, fromto, out)
  elif sensortype == SensorType.INSIDESITE:
    objtype = sensor_objtype[sensorid]
    if objtype == ObjType.XBODY:
      xpos = xpos_in[worldid, objid]
    elif objtype == ObjType.BODY:
      # for massless bodies with positive subtree mass (e.g., flex parents),
      # xipos is the static body frame origin; use subtree_com instead
      if objid > 0:
        if (
          body_mass[worldid % body_mass.shape[0], objid] < MJ_MINVAL
          and body_subtreemass[worldid % body_subtreemass.shape[0], objid] >= MJ_MINVAL
        ):
          xpos = subtree_com_in[worldid, objid]
        else:
          xpos = xipos_in[worldid, objid]
      else:
        xpos = xipos_in[worldid, objid]
    elif objtype == ObjType.GEOM:
      xpos = geom_xpos_in[worldid, objid]
    elif objtype == ObjType.SITE:
      xpos = site_xpos_in[worldid, objid]
    elif objtype == ObjType.CAMERA:
      xpos = cam_xpos_in[worldid, objid]
    else:
      return  # should not occur
    refid = sensor_refid[sensorid]
    val_bool = inside_geom(
      site_xpos_in[worldid, refid],
      math.quat_to_mat(site_xquat_in[worldid, refid]),
      site_size[worldid % site_size.shape[0], refid],
      site_type[refid],
      xpos,
    )
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, float(val_bool), out)
  elif sensortype == SensorType.E_POTENTIAL:
    val = energy_in[worldid][0]
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.E_KINETIC:
    val = energy_in[worldid][1]
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.CLOCK:
    val = _clock(time_in, worldid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.USER:
    adr = sensor_adr[sensorid]
    for k in range(sensor_dim[sensorid]):
      out[adr + k] = 0.0


@wp.kernel
def _sensor_collision(
  # Model:
  ngeom: int,
  nxn_pairid: wp.array[wp.vec2i],
  # Data in:
  contact_dist_in: wp.array[float],
  contact_geom_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  contact_type_in: wp.array[int],
  nacon_in: wp.array[int],
  # Out:
  sensor_collision_out: wp.array2d[wp.uint64],
):
  conid = wp.tid()

  if conid >= nacon_in[0]:
    return

  if not (contact_type_in[conid] & ContactType.SENSOR):
    return

  geom = contact_geom_in[conid]
  if geom[0] <= geom[1]:
    pairid = math.upper_tri_index(ngeom, geom[0], geom[1])
  else:
    pairid = math.upper_tri_index(ngeom, geom[1], geom[0])

  collisionid = nxn_pairid[pairid][1]

  # Pack ordered float32 distance bits above unique contact index for exact min reduction.
  worldid = contact_worldid_in[conid]
  dist_key = sort.float_key(wp.cast(contact_dist_in[conid], wp.uint32))
  key = (wp.uint64(dist_key) << wp.uint64(32)) | wp.uint64(conid)
  wp.atomic_min(sensor_collision_out, worldid, collisionid, key)  # kernel_analyzer: ignore[atomic]


def _compute_sensor_pos(
  m: Model,
  d: Data,
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  sensordata_out: wp.array2d[float],
  sensor_active: wp.array[int],
  skip_energy_pos: bool = False,
  skip_energy_vel: bool = False,
  type_mask: int = ~0,
):
  # rangefinder
  if m.nrangefinder > 0 and (type_mask & (1 << int(SensorType.RANGEFINDER))):
    rangefinder_pnt = wp.empty((d.nworld, m.nrangefinder), dtype=wp.vec3)
    rangefinder_vec = wp.empty((d.nworld, m.nrangefinder), dtype=wp.vec3)
    rangefinder_dist = wp.empty((d.nworld, m.nrangefinder), dtype=float)
    rangefinder_geomid = wp.empty((d.nworld, m.nrangefinder), dtype=int)
    rangefinder_normal = wp.empty((d.nworld, m.nrangefinder), dtype=wp.vec3)

    def _run_rangefinder():
      wp.launch(
        _sensor_rangefinder_init,
        dim=(d.nworld, m.nrangefinder),
        inputs=[
          m.cam_projection,
          m.cam_fovy,
          m.cam_resolution,
          m.cam_sensorsize,
          m.cam_intrinsic,
          m.sensor_objtype,
          m.sensor_objid,
          m.sensor_rangefinder_adr,
          m.rangefinder_sensor_adr,
          d.site_xpos,
          d.site_xquat,
          d.cam_xpos,
          d.cam_xmat,
          sensor_compute,
        ],
        outputs=[rangefinder_pnt, rangefinder_vec],
      )
      # TODO(team): use BVH for high-resolution camera rangefinders
      ray.rays(
        m,
        d,
        rangefinder_pnt,
        rangefinder_vec,
        vec6(MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL),
        True,
        m.sensor_rangefinder_bodyid,
        rangefinder_dist,
        rangefinder_geomid,
        rangefinder_normal,
        mask=sensor_compute if sensor_compute.shape[0] > 0 else None,
        mask_id=m.sensor_rangefinder_adr if sensor_compute.shape[0] > 0 else None,
      )
      wp.launch(
        _sensor_rangefinder,
        dim=(d.nworld, m.nrangefinder),
        inputs=[
          m.sensor_objtype,
          m.sensor_objid,
          m.sensor_intprm,
          m.sensor_cutoff,
          m.sensor_rangefinder_adr,
          m.rangefinder_sensor_adr,
          d.cam_xmat,
          rangefinder_pnt,
          rangefinder_vec,
          rangefinder_dist,
          rangefinder_normal,
          sensor_compute,
          out_adr,
        ],
        outputs=[sensordata_out],
      )

    _run_if_active(m, sensor_active, _run_rangefinder, type_mask=1 << int(SensorType.RANGEFINDER))

  if not skip_energy_pos and m.sensor_e_potential and (type_mask & (1 << int(SensorType.E_POTENTIAL))):

    def _run_energy_pos():
      energy_pos(m, d)

    _run_if_active(m, sensor_active, _run_energy_pos, type_mask=1 << int(SensorType.E_POTENTIAL))

  if not skip_energy_vel and m.sensor_e_kinetic and (type_mask & (1 << int(SensorType.E_KINETIC))):
    mv = wp.empty((d.nworld, m.nv), dtype=float)

    def _run_energy_vel():
      energy_vel(m, d, mv=mv)

    _run_if_active(m, sensor_active, _run_energy_vel, type_mask=1 << int(SensorType.E_KINETIC))

  # collision sensors (distance, normal, fromto)
  collision_mask = (1 << int(SensorType.GEOMDIST)) | (1 << int(SensorType.GEOMNORMAL)) | (1 << int(SensorType.GEOMFROMTO))
  if m.nsensorcollision and (type_mask & collision_mask):
    sensor_collision = wp.empty((d.nworld, m.nsensorcollision), dtype=wp.uint64)

    def _run_collision():
      sensor_collision.fill_(0xFFFFFFFFFFFFFFFF)
      wp.launch(
        _sensor_collision,
        dim=d.naconmax,
        inputs=[
          m.ngeom,
          m.nxn_pairid,
          d.contact.dist,
          d.contact.geom,
          d.contact.worldid,
          d.contact.type,
          d.nacon,
        ],
        outputs=[sensor_collision],
      )

    _run_if_active(m, sensor_active, _run_collision, type_mask=collision_mask)
  else:
    sensor_collision = wp.empty((0, 0), dtype=wp.uint64)

  wp.launch(
    _sensor_pos,
    dim=(d.nworld, m.sensor_pos_adr.size),
    inputs=[
      m.ngeom,
      m.opt.magnetic,
      m.body_geomnum,
      m.body_geomadr,
      m.body_mass,
      m.body_subtreemass,
      m.jnt_qposadr,
      m.site_type,
      m.site_size,
      m.cam_bodyid,
      m.cam_quat,
      m.cam_fovy,
      m.cam_resolution,
      m.cam_sensorsize,
      m.cam_intrinsic,
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objtype,
      m.sensor_objid,
      m.sensor_reftype,
      m.sensor_refid,
      m.sensor_dim,
      m.sensor_cutoff,
      m.nxn_pairid,
      m.sensor_pos_adr,
      d.time,
      d.energy,
      d.qpos,
      d.xpos,
      d.xquat,
      d.xipos,
      d.xiquat,
      d.geom_xpos,
      d.geom_xquat,
      d.site_xpos,
      d.site_xquat,
      d.cam_xpos,
      d.cam_xmat,
      d.subtree_com,
      d.ten_length,
      d.actuator_length,
      d.contact.dist,
      d.contact.pos,
      d.contact.frame,
      d.contact.geom,
      sensor_collision,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  # limit position sensors only write when a limit constraint is active, clear them first
  wp.launch(
    _zero_sensor,
    dim=(d.nworld, m.sensor_limitpos_adr.size),
    inputs=[m.sensor_limitpos_adr, sensor_compute, out_adr],
    outputs=[sensordata_out],
  )
  wp.launch(
    _limit_pos,
    dim=(d.nworld, d.njmax, m.sensor_limitpos_adr.size),
    inputs=[
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objid,
      m.sensor_cutoff,
      m.sensor_limitpos_adr,
      d.nefc,
      d.efc.type,
      d.efc.id,
      d.efc.pos,
      d.efc.margin,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  if type_mask & (1 << int(SensorType.CONTACT)):
    _eval_sensor_contact(
      m, d, m.sensor_contact_pos_adr, m.nsensor_contact_sort_pos, sensor_compute, out_adr, sensordata_out, sensor_active
    )


@event_scope
def sensor_pos(
  m: Model,
  d: Data,
  skip_energy_pos: bool = False,
  skip_energy_vel: bool = False,
  clear_energy_if_unused: bool = False,
):
  """Compute position-dependent sensor values."""
  if m.opt.disableflags & DisableBit.SENSOR:
    return

  sensor_compute, sensor_active = _schedule_stage(m, d, Stage.POS, m.sensor_stage_pos_adr)
  _compute_sensor_pos(
    m,
    d,
    sensor_compute,
    m.sensor_adr.reshape((1, m.nsensor)),
    d.sensordata,
    sensor_active,
    skip_energy_pos=skip_energy_pos,
    skip_energy_vel=skip_energy_vel,
  )
  _run_user_sensor_callback(m, d, Stage.POS, m.sensor_stage_pos_adr)
  if clear_energy_if_unused:
    if not m.sensor_e_potential:
      d.energy.zero_()
    elif not (m.sensor_plain_types & (1 << int(SensorType.E_POTENTIAL))):
      wp.launch(
        _clear_unused_energy,
        dim=d.nworld,
        inputs=[m.sensor_type, m.sensor_stage_pos_adr, sensor_compute],
        outputs=[d.energy],
      )


@wp.func
def _velocimeter(
  # Model:
  body_rootid: wp.array[int],
  site_bodyid: wp.array[int],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  bodyid = site_bodyid[objid]
  pos = site_xpos_in[worldid, objid]
  rot = math.quat_to_mat(site_xquat_in[worldid, objid])
  cvel = cvel_in[worldid, bodyid]
  ang = wp.spatial_top(cvel)
  lin = wp.spatial_bottom(cvel)
  subtree_com = subtree_com_in[worldid, body_rootid[bodyid]]
  dif = pos - subtree_com
  return wp.transpose(rot) @ (lin - wp.cross(dif, ang))


@wp.func
def _gyro(
  # Model:
  site_bodyid: wp.array[int],
  # Data in:
  site_xquat_in: wp.array2d[wp.quat],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  bodyid = site_bodyid[objid]
  rot = math.quat_to_mat(site_xquat_in[worldid, objid])
  cvel = cvel_in[worldid, bodyid]
  ang = wp.spatial_top(cvel)
  return wp.transpose(rot) @ ang


@wp.func
def _joint_vel(jnt_dofadr: wp.array[int], qvel_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return qvel_in[worldid, jnt_dofadr[objid]]


@wp.func
def _tendon_vel(ten_velocity_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return ten_velocity_in[worldid, objid]


@wp.func
def _actuator_vel(actuator_velocity_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return actuator_velocity_in[worldid, objid]


@wp.func
def _ball_ang_vel(jnt_dofadr: wp.array[int], qvel_in: wp.array2d[float], worldid: int, objid: int) -> wp.vec3:
  adr = jnt_dofadr[objid]
  return wp.vec3(qvel_in[worldid, adr + 0], qvel_in[worldid, adr + 1], qvel_in[worldid, adr + 2])


@wp.kernel
def _limit_vel(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  sensor_limitvel_adr: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_vel_in: wp.array2d[float],
  # In:
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, efcid, limitvelid = wp.tid()

  # limit rows are found by type: island solve orders rows by island, not by type
  if efcid >= nefc_in[worldid]:
    return

  sensorid = sensor_limitvel_adr[limitvelid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  if efc_id_in[worldid, efcid] == sensor_objid[sensorid]:
    limit_type = (
      ConstraintType.LIMIT_JOINT if sensor_type[sensorid] == SensorType.JOINTLIMITVEL else ConstraintType.LIMIT_TENDON
    )
    if efc_type_in[worldid, efcid] == limit_type:
      # report the first row, the lower limit when both sides are active
      if is_repeated_fixed_support_efc(efc_type_in, efc_id_in, worldid, efcid):
        return
      _write_scalar(
        sensor_type,
        sensor_datatype,
        sensor_adr,
        sensor_cutoff,
        worldid,
        sensorid,
        efc_vel_in[worldid, efcid],
        sensordata_out[worldid],
      )


@wp.func
def _cvel_offset(
  # Model:
  body_rootid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xipos_in: wp.array2d[wp.vec3],
  geom_xpos_in: wp.array2d[wp.vec3],
  site_xpos_in: wp.array2d[wp.vec3],
  cam_xpos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
) -> Tuple[wp.spatial_vector, wp.vec3]:
  if objtype == ObjType.BODY:
    pos = xipos_in[worldid, objid]
    bodyid = objid
  elif objtype == ObjType.XBODY:
    pos = xpos_in[worldid, objid]
    bodyid = objid
  elif objtype == ObjType.GEOM:
    pos = geom_xpos_in[worldid, objid]
    bodyid = geom_bodyid[objid]
  elif objtype == ObjType.SITE:
    pos = site_xpos_in[worldid, objid]
    bodyid = site_bodyid[objid]
  elif objtype == ObjType.CAMERA:
    pos = cam_xpos_in[worldid, objid]
    bodyid = cam_bodyid[objid]
  else:  # UNKNOWN
    pos = wp.vec3(0.0)
    bodyid = 0

  return cvel_in[worldid, bodyid], pos - subtree_com_in[worldid, body_rootid[bodyid]]


@wp.func
def _frame_linvel(
  # Model:
  body_rootid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
  refid: int,
  reftype: int,
) -> wp.vec3:
  if objtype == ObjType.BODY:
    xpos = xipos_in[worldid, objid]
  elif objtype == ObjType.XBODY:
    xpos = xpos_in[worldid, objid]
  elif objtype == ObjType.GEOM:
    xpos = geom_xpos_in[worldid, objid]
  elif objtype == ObjType.SITE:
    xpos = site_xpos_in[worldid, objid]
  elif objtype == ObjType.CAMERA:
    xpos = cam_xpos_in[worldid, objid]
  else:  # UNKNOWN
    xpos = wp.vec3(0.0)

  if reftype == ObjType.BODY:
    xposref = xipos_in[worldid, refid]
    xmatref = math.quat_to_mat(xiquat_in[worldid, refid])
  elif reftype == ObjType.XBODY:
    xposref = xpos_in[worldid, refid]
    xmatref = math.quat_to_mat(xquat_in[worldid, refid])
  elif reftype == ObjType.GEOM:
    xposref = geom_xpos_in[worldid, refid]
    xmatref = math.quat_to_mat(geom_xquat_in[worldid, refid])
  elif reftype == ObjType.SITE:
    xposref = site_xpos_in[worldid, refid]
    xmatref = math.quat_to_mat(site_xquat_in[worldid, refid])
  elif reftype == ObjType.CAMERA:
    xposref = cam_xpos_in[worldid, refid]
    xmatref = cam_xmat_in[worldid, refid]
  else:  # UNKNOWN
    xposref = wp.vec3(0.0)
    xmatref = wp.identity(3, dtype=float)

  cvel, offset = _cvel_offset(
    body_rootid,
    geom_bodyid,
    site_bodyid,
    cam_bodyid,
    xpos_in,
    xipos_in,
    geom_xpos_in,
    site_xpos_in,
    cam_xpos_in,
    subtree_com_in,
    cvel_in,
    worldid,
    objtype,
    objid,
  )
  cvelref, offsetref = _cvel_offset(
    body_rootid,
    geom_bodyid,
    site_bodyid,
    cam_bodyid,
    xpos_in,
    xipos_in,
    geom_xpos_in,
    site_xpos_in,
    cam_xpos_in,
    subtree_com_in,
    cvel_in,
    worldid,
    reftype,
    refid,
  )
  clinvel = wp.spatial_bottom(cvel)
  cangvel = wp.spatial_top(cvel)
  cangvelref = wp.spatial_top(cvelref)
  xlinvel = clinvel - wp.cross(offset, cangvel)

  if refid > -1:
    clinvelref = wp.spatial_bottom(cvelref)
    xlinvelref = clinvelref - wp.cross(offsetref, cangvelref)
    rvec = xpos - xposref
    rel_vel = xlinvel - xlinvelref + wp.cross(rvec, cangvelref)
    return wp.transpose(xmatref) @ rel_vel
  else:
    return xlinvel


@wp.func
def _frame_angvel(
  # Model:
  body_rootid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
  refid: int,
  reftype: int,
) -> wp.vec3:
  cvel, _ = _cvel_offset(
    body_rootid,
    geom_bodyid,
    site_bodyid,
    cam_bodyid,
    xpos_in,
    xipos_in,
    geom_xpos_in,
    site_xpos_in,
    cam_xpos_in,
    subtree_com_in,
    cvel_in,
    worldid,
    objtype,
    objid,
  )
  cangvel = wp.spatial_top(cvel)

  if refid > -1:
    if reftype == ObjType.BODY:
      xmatref = math.quat_to_mat(xiquat_in[worldid, refid])
    elif reftype == ObjType.XBODY:
      xmatref = math.quat_to_mat(xquat_in[worldid, refid])
    elif reftype == ObjType.GEOM:
      xmatref = math.quat_to_mat(geom_xquat_in[worldid, refid])
    elif reftype == ObjType.SITE:
      xmatref = math.quat_to_mat(site_xquat_in[worldid, refid])
    elif reftype == ObjType.CAMERA:
      xmatref = cam_xmat_in[worldid, refid]
    else:  # UNKNOWN
      xmatref = wp.identity(3, dtype=float)

    cvelref, _ = _cvel_offset(
      body_rootid,
      geom_bodyid,
      site_bodyid,
      cam_bodyid,
      xpos_in,
      xipos_in,
      geom_xpos_in,
      site_xpos_in,
      cam_xpos_in,
      subtree_com_in,
      cvel_in,
      worldid,
      reftype,
      refid,
    )
    cangvelref = wp.spatial_top(cvelref)

    return wp.transpose(xmatref) @ (cangvel - cangvelref)
  else:
    return cangvel


@wp.func
def _subtree_linvel(subtree_linvel_in: wp.array2d[wp.vec3], worldid: int, objid: int) -> wp.vec3:
  return subtree_linvel_in[worldid, objid]


@wp.func
def _subtree_angmom(subtree_angmom_in: wp.array2d[wp.vec3], worldid: int, objid: int) -> wp.vec3:
  return subtree_angmom_in[worldid, objid]


@wp.kernel
def _sensor_vel(
  # Model:
  body_rootid: wp.array[int],
  jnt_dofadr: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_reftype: wp.array[int],
  sensor_refid: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  sensor_vel_adr: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  cam_xmat_in: wp.array2d[wp.mat33],
  subtree_com_in: wp.array2d[wp.vec3],
  ten_velocity_in: wp.array2d[float],
  actuator_velocity_in: wp.array2d[float],
  cvel_in: wp.array2d[wp.spatial_vector],
  subtree_linvel_in: wp.array2d[wp.vec3],
  subtree_angmom_in: wp.array2d[wp.vec3],
  # In:
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, velid = wp.tid()
  sensorid = sensor_vel_adr[velid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  sensortype = sensor_type[sensorid]
  objid = sensor_objid[sensorid]
  out = sensordata_out[worldid]

  if sensortype == SensorType.VELOCIMETER:
    vec3 = _velocimeter(body_rootid, site_bodyid, site_xpos_in, site_xquat_in, subtree_com_in, cvel_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.GYRO:
    vec3 = _gyro(site_bodyid, site_xquat_in, cvel_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.JOINTVEL:
    val = _joint_vel(jnt_dofadr, qvel_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.TENDONVEL:
    val = _tendon_vel(ten_velocity_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.ACTUATORVEL:
    val = _actuator_vel(actuator_velocity_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.BALLANGVEL:
    vec3 = _ball_ang_vel(jnt_dofadr, qvel_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.FRAMELINVEL:
    objtype = sensor_objtype[sensorid]
    refid = sensor_refid[sensorid]
    reftype = sensor_reftype[sensorid]
    frame_linvel = _frame_linvel(
      body_rootid,
      geom_bodyid,
      site_bodyid,
      cam_bodyid,
      xpos_in,
      xquat_in,
      xipos_in,
      xiquat_in,
      geom_xpos_in,
      geom_xquat_in,
      site_xpos_in,
      site_xquat_in,
      cam_xpos_in,
      cam_xmat_in,
      subtree_com_in,
      cvel_in,
      worldid,
      objid,
      objtype,
      refid,
      reftype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, frame_linvel, out)
  elif sensortype == SensorType.FRAMEANGVEL:
    objtype = sensor_objtype[sensorid]
    refid = sensor_refid[sensorid]
    reftype = sensor_reftype[sensorid]
    frame_angvel = _frame_angvel(
      body_rootid,
      geom_bodyid,
      site_bodyid,
      cam_bodyid,
      xpos_in,
      xquat_in,
      xipos_in,
      xiquat_in,
      geom_xpos_in,
      geom_xquat_in,
      site_xpos_in,
      site_xquat_in,
      cam_xpos_in,
      cam_xmat_in,
      subtree_com_in,
      cvel_in,
      worldid,
      objid,
      objtype,
      refid,
      reftype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, frame_angvel, out)
  elif sensortype == SensorType.SUBTREELINVEL:
    vec3 = _subtree_linvel(subtree_linvel_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.SUBTREEANGMOM:
    vec3 = _subtree_angmom(subtree_angmom_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.USER:
    adr = sensor_adr[sensorid]
    for k in range(sensor_dim[sensorid]):
      out[adr + k] = 0.0


def _compute_sensor_vel(
  m: Model,
  d: Data,
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  sensordata_out: wp.array2d[float],
  sensor_active: wp.array[int],
  skip_subtree_vel: bool = False,
  force_subtree_vel: bool = False,
  body_mom: Optional[wp.array] = None,
  type_mask: int = ~0,
):
  if not skip_subtree_vel:
    if force_subtree_vel:
      smooth.subtree_vel(m, d)
    elif m.sensor_subtree_vel and (type_mask & _SUBTREE_VEL_MASK):
      if body_mom is None:
        body_mom = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector)

      def _run_subtree_vel():
        smooth.subtree_vel(m, d, body_mom=body_mom)

      _run_if_active(m, sensor_active, _run_subtree_vel, type_mask=_SUBTREE_VEL_MASK)

  wp.launch(
    _sensor_vel,
    dim=(d.nworld, m.sensor_vel_adr.size),
    inputs=[
      m.body_rootid,
      m.jnt_dofadr,
      m.geom_bodyid,
      m.site_bodyid,
      m.cam_bodyid,
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objtype,
      m.sensor_objid,
      m.sensor_reftype,
      m.sensor_refid,
      m.sensor_dim,
      m.sensor_cutoff,
      m.sensor_vel_adr,
      d.qvel,
      d.xpos,
      d.xquat,
      d.xipos,
      d.xiquat,
      d.geom_xpos,
      d.geom_xquat,
      d.site_xpos,
      d.site_xquat,
      d.cam_xpos,
      d.cam_xmat,
      d.subtree_com,
      d.ten_velocity,
      d.actuator_velocity,
      d.cvel,
      d.subtree_linvel,
      d.subtree_angmom,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  # limit velocity sensors only write when a limit constraint is active, clear them first
  wp.launch(
    _zero_sensor,
    dim=(d.nworld, m.sensor_limitvel_adr.size),
    inputs=[m.sensor_limitvel_adr, sensor_compute, out_adr],
    outputs=[sensordata_out],
  )
  wp.launch(
    _limit_vel,
    dim=(d.nworld, d.njmax, m.sensor_limitvel_adr.size),
    inputs=[
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objid,
      m.sensor_cutoff,
      m.sensor_limitvel_adr,
      d.nefc,
      d.efc.type,
      d.efc.id,
      d.efc.vel,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  if m.nsensortaxel and (type_mask & (1 << int(SensorType.TACTILE))):
    weld_geom_count = wp.empty((d.nworld, m.ntactileweld), dtype=int)
    weld_geom_list = wp.empty((d.nworld, m.ntactileweld, MJ_MAXCONPAIR), dtype=int)
    nwords = (m.ngeom + 31) // 32
    weld_geom_seen = wp.empty((d.nworld, m.ntactileweld, nwords), dtype=wp.uint32)

    def _run_tactile():
      weld_geom_seen.zero_()
      wp.launch(
        _mark_tactile_contacts,
        dim=d.naconmax,
        inputs=[
          m.body_weldid,
          m.geom_bodyid,
          m.weld_tactile_id,
          d.contact.geom,
          d.contact.worldid,
          d.contact.type,
          d.nacon,
        ],
        outputs=[weld_geom_seen],
      )
      wp.launch(
        _collect_tactile_contacts_kernel(int(m.opt.warn_overflow)),
        dim=(d.nworld, m.ntactileweld),
        inputs=[m.ngeom, weld_geom_seen],
        outputs=[
          d.overflow,
          weld_geom_count,
          weld_geom_list,
        ],
      )
      wp.launch(
        _sensor_tactile,
        dim=(d.nworld, m.nsensortaxel),
        inputs=[
          m.body_rootid,
          m.body_weldid,
          m.oct_child,
          m.oct_aabb,
          m.oct_coeff,
          m.geom_type,
          m.geom_bodyid,
          m.geom_dataid,
          m.geom_size,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_octadr,
          m.mesh_normaladr,
          m.mesh_normalnum,
          m.mesh_vert,
          m.mesh_normal,
          m.mesh_pos,
          m.mesh_quat,
          m.sensor_objid,
          m.sensor_refid,
          m.sensor_dim,
          m.sensor_cutoff,
          m.plugin,
          m.plugin_attr,
          m.geom_plugin_index,
          m.weld_tactile_id,
          m.taxel_vertadr,
          m.taxel_sensorid,
          d.geom_xpos,
          d.geom_xquat,
          d.subtree_com,
          d.cvel,
          weld_geom_count,
          weld_geom_list,
          sensor_compute,
          out_adr,
        ],
        outputs=[sensordata_out],
      )

    _run_if_active(m, sensor_active, _run_tactile, type_mask=1 << int(SensorType.TACTILE))

  if type_mask & (1 << int(SensorType.CONTACT)):
    _eval_sensor_contact(
      m, d, m.sensor_contact_vel_adr, m.nsensor_contact_sort_vel, sensor_compute, out_adr, sensordata_out, sensor_active
    )


@event_scope
def sensor_vel(m: Model, d: Data):
  """Compute velocity-dependent sensor values."""
  if m.opt.disableflags & DisableBit.SENSOR:
    return

  sensor_compute, sensor_active = _schedule_stage(m, d, Stage.VEL, m.sensor_stage_vel_adr)
  _compute_sensor_vel(
    m,
    d,
    sensor_compute,
    m.sensor_adr.reshape((1, m.nsensor)),
    d.sensordata,
    sensor_active,
    force_subtree_vel=bool(m.callback.sensor) and bool(m.sensor_user_stages & (1 << int(Stage.VEL))),
  )
  _run_user_sensor_callback(m, d, Stage.VEL, m.sensor_stage_vel_adr)


@wp.func
def _accelerometer(
  # Model:
  body_rootid: wp.array[int],
  site_bodyid: wp.array[int],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  cacc_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  bodyid = site_bodyid[objid]
  rot = math.quat_to_mat(site_xquat_in[worldid, objid])
  rotT = wp.transpose(rot)
  cvel = cvel_in[worldid, bodyid]
  cvel_top = wp.spatial_top(cvel)
  cvel_bottom = wp.spatial_bottom(cvel)
  cacc = cacc_in[worldid, bodyid]
  cacc_top = wp.spatial_top(cacc)
  cacc_bottom = wp.spatial_bottom(cacc)
  dif = site_xpos_in[worldid, objid] - subtree_com_in[worldid, body_rootid[bodyid]]
  ang = rotT @ cvel_top
  lin = rotT @ (cvel_bottom - wp.cross(dif, cvel_top))
  acc = rotT @ (cacc_bottom - wp.cross(dif, cacc_top))
  correction = wp.cross(ang, lin)
  return acc + correction


@wp.func
def _force(
  # Model:
  site_bodyid: wp.array[int],
  # Data in:
  site_xquat_in: wp.array2d[wp.quat],
  cfrc_int_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  bodyid = site_bodyid[objid]
  cfrc_int = cfrc_int_in[worldid, bodyid]
  site_xmat = math.quat_to_mat(site_xquat_in[worldid, objid])
  return wp.transpose(site_xmat) @ wp.spatial_bottom(cfrc_int)


@wp.func
def _torque(
  # Model:
  body_rootid: wp.array[int],
  site_bodyid: wp.array[int],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cfrc_int_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
) -> wp.vec3:
  bodyid = site_bodyid[objid]
  cfrc_int = cfrc_int_in[worldid, bodyid]
  site_xmat = math.quat_to_mat(site_xquat_in[worldid, objid])
  dif = site_xpos_in[worldid, objid] - subtree_com_in[worldid, body_rootid[bodyid]]
  return wp.transpose(site_xmat) @ (wp.spatial_top(cfrc_int) - wp.cross(dif, wp.spatial_bottom(cfrc_int)))


@wp.func
def _actuator_force(actuator_force_in: wp.array2d[float], worldid: int, objid: int) -> float:
  return actuator_force_in[worldid, objid]


@wp.func
def _joint_actuator_force(
  # Model:
  jnt_dofadr: wp.array[int],
  # Data in:
  qfrc_actuator_in: wp.array2d[float],
  # In:
  worldid: int,
  objid: int,
) -> float:
  return qfrc_actuator_in[worldid, jnt_dofadr[objid]]


@cache_kernel
def _tendon_actuator_force(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    sensor_objid: wp.array[int],
    sensor_tendonactfrc_adr: wp.array[int],
    # Data in:
    actuator_force_in: wp.array2d[float],
    # In:
    sensor_compute: wp.array2d[bool],
    out_adr: wp.array2d[int],
    # Data out:
    sensordata_out: wp.array2d[float],
  ):
    worldid, tenactfrcid, actid = wp.tid()
    sensorid = sensor_tendonactfrc_adr[tenactfrcid]
    if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
      return
    sensor_adr = out_adr[worldid % out_adr.shape[0]]

    if actuator_trntype[actid] == TrnType.TENDON and actuator_trnid[actid][0] == sensor_objid[sensorid]:
      adr = sensor_adr[sensorid]
      wp.atomic_add(sensordata_out, worldid, adr, actuator_force_in[worldid, actid])

  return kernel


@wp.kernel
def _sensor_cutoff(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  # Data in:
  sensordata_in: wp.array2d[float],
  # In:
  sensor_ids: wp.array[int],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, cutoffid = wp.tid()
  sensorid = sensor_ids[cutoffid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  adr = sensor_adr[sensorid]
  val = sensordata_in[worldid, adr]

  _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, sensordata_out[worldid])


@wp.kernel
def _limit_frc(
  # Model:
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  sensor_limitfrc_adr: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_force_in: wp.array2d[float],
  # In:
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, efcid, limitfrcid = wp.tid()

  # limit rows are found by type: island solve orders rows by island, not by type
  if efcid >= nefc_in[worldid]:
    return

  sensorid = sensor_limitfrc_adr[limitfrcid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  if efc_id_in[worldid, efcid] == sensor_objid[sensorid]:
    limit_type = (
      ConstraintType.LIMIT_JOINT if sensor_type[sensorid] == SensorType.JOINTLIMITFRC else ConstraintType.LIMIT_TENDON
    )
    if efc_type_in[worldid, efcid] == limit_type:
      # report the first row, the lower limit when both sides are active
      if is_repeated_fixed_support_efc(efc_type_in, efc_id_in, worldid, efcid):
        return
      _write_scalar(
        sensor_type,
        sensor_datatype,
        sensor_adr,
        sensor_cutoff,
        worldid,
        sensorid,
        efc_force_in[worldid, efcid],
        sensordata_out[worldid],
      )


@wp.func
def _framelinacc(
  # Model:
  body_rootid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xipos_in: wp.array2d[wp.vec3],
  geom_xpos_in: wp.array2d[wp.vec3],
  site_xpos_in: wp.array2d[wp.vec3],
  cam_xpos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  cacc_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
) -> wp.vec3:
  if objtype == ObjType.BODY:
    bodyid = objid
    pos = xipos_in[worldid, objid]
  elif objtype == ObjType.XBODY:
    bodyid = objid
    pos = xpos_in[worldid, objid]
  elif objtype == ObjType.GEOM:
    bodyid = geom_bodyid[objid]
    pos = geom_xpos_in[worldid, objid]
  elif objtype == ObjType.SITE:
    bodyid = site_bodyid[objid]
    pos = site_xpos_in[worldid, objid]
  elif objtype == ObjType.CAMERA:
    bodyid = cam_bodyid[objid]
    pos = cam_xpos_in[worldid, objid]
  else:  # UNKNOWN
    bodyid = 0
    pos = wp.vec3(0.0)

  cacc = cacc_in[worldid, bodyid]
  cvel = cvel_in[worldid, bodyid]
  offset = pos - subtree_com_in[worldid, body_rootid[bodyid]]
  ang = wp.spatial_top(cvel)
  lin = wp.spatial_bottom(cvel) - wp.cross(offset, ang)
  acc = wp.spatial_bottom(cacc) - wp.cross(offset, wp.spatial_top(cacc))
  correction = wp.cross(ang, lin)

  return acc + correction


@wp.func
def _frameangacc(
  # Model:
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  # Data in:
  cacc_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objid: int,
  objtype: int,
) -> wp.vec3:
  if objtype == ObjType.BODY or objtype == ObjType.XBODY:
    bodyid = objid
  elif objtype == ObjType.GEOM:
    bodyid = geom_bodyid[objid]
  elif objtype == ObjType.SITE:
    bodyid = site_bodyid[objid]
  elif objtype == ObjType.CAMERA:
    bodyid = cam_bodyid[objid]
  else:  # UNKNOWN
    bodyid = 0

  return wp.spatial_top(cacc_in[worldid, bodyid])


@wp.kernel
def _sensor_acc(
  # Model:
  body_rootid: wp.array[int],
  jnt_dofadr: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_bodyid: wp.array[int],
  sensor_type: wp.array[int],
  sensor_datatype: wp.array[int],
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  sensor_acc_adr: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xipos_in: wp.array2d[wp.vec3],
  geom_xpos_in: wp.array2d[wp.vec3],
  site_xpos_in: wp.array2d[wp.vec3],
  site_xquat_in: wp.array2d[wp.quat],
  cam_xpos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  actuator_force_in: wp.array2d[float],
  qfrc_actuator_in: wp.array2d[float],
  cacc_in: wp.array2d[wp.spatial_vector],
  cfrc_int_in: wp.array2d[wp.spatial_vector],
  # In:
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, accid = wp.tid()
  sensorid = sensor_acc_adr[accid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  sensortype = sensor_type[sensorid]
  objid = sensor_objid[sensorid]
  out = sensordata_out[worldid]

  if sensortype == SensorType.ACCELEROMETER:
    vec3 = _accelerometer(
      body_rootid, site_bodyid, site_xpos_in, site_xquat_in, subtree_com_in, cvel_in, cacc_in, worldid, objid
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.FORCE:
    vec3 = _force(site_bodyid, site_xquat_in, cfrc_int_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.TORQUE:
    vec3 = _torque(body_rootid, site_bodyid, site_xpos_in, site_xquat_in, subtree_com_in, cfrc_int_in, worldid, objid)
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.ACTUATORFRC:
    val = _actuator_force(actuator_force_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.JOINTACTFRC:
    val = _joint_actuator_force(jnt_dofadr, qfrc_actuator_in, worldid, objid)
    _write_scalar(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, val, out)
  elif sensortype == SensorType.FRAMELINACC:
    objtype = sensor_objtype[sensorid]
    vec3 = _framelinacc(
      body_rootid,
      geom_bodyid,
      site_bodyid,
      cam_bodyid,
      xpos_in,
      xipos_in,
      geom_xpos_in,
      site_xpos_in,
      cam_xpos_in,
      subtree_com_in,
      cvel_in,
      cacc_in,
      worldid,
      objid,
      objtype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.FRAMEANGACC:
    objtype = sensor_objtype[sensorid]
    vec3 = _frameangacc(
      geom_bodyid,
      site_bodyid,
      cam_bodyid,
      cacc_in,
      worldid,
      objid,
      objtype,
    )
    _write_vector(sensor_type, sensor_datatype, sensor_adr, sensor_cutoff, worldid, sensorid, 3, vec3, out)
  elif sensortype == SensorType.USER:
    adr = sensor_adr[sensorid]
    for k in range(sensor_dim[sensorid]):
      out[adr + k] = 0.0


@wp.kernel
def _zero_sensor(
  # In:
  sensorid_in: wp.array[int],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  """Zero scalar sensor entries scheduled for evaluation."""
  worldid, i = wp.tid()
  sensorid = sensorid_in[i]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensordata_out[worldid, out_adr[worldid % out_adr.shape[0], sensorid]] = 0.0


@wp.func
def _contact_bodyid(
  # Model:
  body_treeid: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  # Data in:
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  # In:
  conid: int,
  side: int,
  geomid: int,
) -> int:
  """Return body id for a contact side (0 or 1), resolving flex contacts."""
  if geomid >= 0:
    return geom_bodyid[geomid]

  # Resolve representative flex body, matching mj_flexBody.
  f = contact_flex_in[conid][side]
  if flex_interp[f] == 0:
    vert = contact_vert_in[conid][side]
    if vert >= 0:
      return flex_vertbodyid[flex_vertadr[f] + vert]

    elem = contact_elem_in[conid][side]
    if elem >= 0:
      dim = flex_dim[f]
      edata = flex_elemdataadr[f] + elem * (dim + 1)
      vadr = flex_vertadr[f]
      # Return the first dynamic vertex body, else fall back to the first vertex body.
      vbody0 = flex_vertbodyid[vadr + flex_elem[edata]]
      if body_treeid[vbody0] >= 0:
        return vbody0
      for j in range(1, dim + 1):
        b = flex_vertbodyid[vadr + flex_elem[edata + j]]
        if body_treeid[b] >= 0:
          return b
      return vbody0

  # Interpolated flex: return the first dynamic node body, else the first node body.
  nadr = flex_nodeadr[f]
  nbody0 = flex_nodebodyid[nadr]
  if body_treeid[nbody0] >= 0:
    return nbody0
  nodenum = flex_nodenum[f]
  for j in range(1, nodenum):
    b = flex_nodebodyid[nadr + j]
    if body_treeid[b] >= 0:
      return b
  return nbody0


@cache_kernel
def _sensor_touch(has_flex: bool, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_cone: int,
    body_treeid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_type: wp.array[int],
    site_bodyid: wp.array[int],
    site_size: wp.array2d[wp.vec3],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_elem: wp.array[int],
    sensor_objid: wp.array[int],
    sensor_touch_adr: wp.array[int],
    # Data in:
    site_xpos_in: wp.array2d[wp.vec3],
    site_xquat_in: wp.array2d[wp.quat],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_dim_in: wp.array[int],
    contact_geom_in: wp.array[wp.vec2i],
    contact_flex_in: wp.array[wp.vec2i],
    contact_elem_in: wp.array[wp.vec2i],
    contact_vert_in: wp.array[wp.vec2i],
    contact_efc_address_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    contact_adhesion_in: wp.array[float],
    efc_force_in: wp.array2d[float],
    nacon_in: wp.array[int],
    # In:
    sensor_compute: wp.array2d[bool],
    out_adr: wp.array2d[int],
    # Data out:
    sensordata_out: wp.array2d[float],
  ):
    conid, sensortouchadrid = wp.tid()

    if conid >= nacon_in[0]:
      return

    # skip excluded and non-constraint contacts before loading world or body metadata
    efc_address0 = contact_efc_address_in[conid, 0]
    if efc_address0 < 0:
      return

    sensorid = sensor_touch_adr[sensortouchadrid]
    worldid = contact_worldid_in[conid]
    if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
      return
    sensor_adr = out_adr[worldid % out_adr.shape[0]]

    objid = sensor_objid[sensorid]
    bodyid = site_bodyid[objid]

    # find contact in sensor zone, add normal force

    # contacting bodies
    geom = contact_geom_in[conid]
    if wp.static(has_flex):
      conbody = wp.vec2i(0, 0)
      for side in range(2):
        conbody[side] = _contact_bodyid(
          body_treeid,
          geom_bodyid,
          flex_dim,
          flex_interp,
          flex_nodeadr,
          flex_nodenum,
          flex_vertadr,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_elem,
          contact_flex_in,
          contact_elem_in,
          contact_vert_in,
          conid,
          side,
          geom[side],
        )
    else:
      conbody = wp.vec2i(geom_bodyid[geom[0]], geom_bodyid[geom[1]])

    # select contacts involving sensorized body
    if bodyid == conbody[0] or bodyid == conbody[1]:
      # get contact normal force
      normalforce = efc_force_in[worldid, efc_address0]

      if opt_cone == ConeType.PYRAMIDAL:
        dim = contact_dim_in[conid]
        for i in range(1, 2 * (dim - 1)):
          normalforce += efc_force_in[worldid, contact_efc_address_in[conid, i]]

      # report net interface force: solver cone force minus adhesive pull
      normalforce -= contact_adhesion_in[conid]

      if normalforce <= 0.0:
        return

      # convert contact normal force to global frame, normalize
      frame = contact_frame_in[conid]
      conray = wp.vec3(frame[0, 0], frame[0, 1], frame[0, 2]) * normalforce
      conray, _ = math.normalize_with_norm(conray)

      # flip ray direction if sensor is on body2
      if bodyid == conbody[1]:
        conray = -conray

      # add if ray-zone intersection (always true when contact.pos inside zone)
      dist, normal = ray.ray_geom(
        site_xpos_in[worldid, objid],
        math.quat_to_mat(site_xquat_in[worldid, objid]),
        site_size[worldid % site_size.shape[0], objid],
        contact_pos_in[conid],
        conray,
        site_type[objid],
      )
      if dist >= 0.0:
        adr = sensor_adr[sensorid]
        wp.atomic_add(sensordata_out[worldid], adr, normalforce)

  return kernel


@wp.func
def _transform_spatial(vec: wp.spatial_vector, dif: wp.vec3) -> wp.vec3:
  return wp.spatial_bottom(vec) - wp.cross(dif, wp.spatial_top(vec))


@wp.kernel(enable_backward=False, grid_stride=True)
def _mark_tactile_contacts(
  # Model:
  body_weldid: wp.array[int],
  geom_bodyid: wp.array[int],
  weld_tactile_id: wp.array[int],
  # Data in:
  contact_geom_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  contact_type_in: wp.array[int],
  nacon_in: wp.array[int],
  # Out:
  weld_geom_seen_out: wp.array3d[wp.uint32],
):
  conid = wp.tid()
  if conid >= wp.min(nacon_in[0], contact_geom_in.shape[0]):
    return
  if not (contact_type_in[conid] & ContactType.CONSTRAINT):
    return

  contact_geom = contact_geom_in[conid]
  geom1 = contact_geom[0]
  geom2 = contact_geom[1]

  # TODO(team): support flex body contacts (MuJoCo C resolves via mj_flexBody).
  # Flex body contacts have negative geom indices; skip for now.
  if geom1 < 0 or geom2 < 0:
    return

  worldid = contact_worldid_in[conid]
  weld1 = body_weldid[geom_bodyid[geom1]]
  weld2 = body_weldid[geom_bodyid[geom2]]

  for side in range(2):
    weld = weld1 if side == 0 else weld2
    geom = geom2 if side == 0 else geom1

    # Skip bodies without tactile sensors
    tactile_idx = weld_tactile_id[weld]
    if tactile_idx < 0:
      continue

    word_idx = geom // 32
    bit_mask = wp.uint32(1) << wp.uint32(geom % 32)
    wp.atomic_or(weld_geom_seen_out[worldid, tactile_idx], word_idx, bit_mask)


@cache_kernel
def _collect_tactile_contacts_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def _collect_tactile_contacts(
    # Model:
    ngeom: int,
    # In:
    weld_geom_seen_in: wp.array3d[wp.uint32],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    weld_geom_count_out: wp.array2d[int],
    weld_geom_list_out: wp.array3d[int],
  ):
    worldid, tactile_idx = wp.tid()
    idx = int(0)
    nwords = (ngeom + 31) // 32
    for word_idx in range(nwords):
      word = weld_geom_seen_in[worldid, tactile_idx, word_idx]
      if word == wp.uint32(0):
        continue
      for bit in range(32):
        geom = word_idx * 32 + bit
        if geom < ngeom and (word & (wp.uint32(1) << wp.uint32(bit))) != wp.uint32(0):
          if idx < MJ_MAXCONPAIR:
            weld_geom_list_out[worldid, tactile_idx, idx] = geom
          elif idx == MJ_MAXCONPAIR:
            if wp.static(bool(warn_overflow & OverflowType.TACTILE)):
              wp.printf(
                "tactile sensor collision pair overflow: number of contacting geoms >= %u\n"
                "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.TACTILE (or = 0 for all)\n",
                MJ_MAXCONPAIR,
              )
            wp.atomic_or(overflow_out, worldid, int(OverflowType.TACTILE))
          idx += 1
    weld_geom_count_out[worldid, tactile_idx] = idx

  return _collect_tactile_contacts


@wp.kernel
def _sensor_tactile(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  geom_type: wp.array[int],
  geom_bodyid: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_octadr: wp.array[int],
  mesh_normaladr: wp.array[int],
  mesh_normalnum: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_normal: wp.array[wp.vec3],
  mesh_pos: wp.array[wp.vec3],
  mesh_quat: wp.array[wp.quat],
  sensor_objid: wp.array[int],
  sensor_refid: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_cutoff: wp.array2d[float],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  weld_tactile_id: wp.array[int],
  taxel_vertadr: wp.array[int],
  taxel_sensorid: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  weld_geom_count_in: wp.array2d[int],
  weld_geom_list_in: wp.array3d[int],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, taxelid = wp.tid()

  sensor_id = taxel_sensorid[taxelid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensor_id]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  mesh_id = sensor_objid[sensor_id]
  geom_id = sensor_refid[sensor_id]
  parent_body = geom_bodyid[geom_id]
  parent_weld = body_weldid[parent_body]
  tactile_idx = weld_tactile_id[parent_weld]

  ncon = mesh_vertnum[mesh_id]
  nchannel = sensor_dim[sensor_id] // ncon
  vertid = taxel_vertadr[taxelid] - mesh_vertadr[mesh_id]

  # Always clear output for this taxel first (matching MuJoCo C mju_zero)
  for c in range(nchannel):
    sensordata_out[worldid, sensor_adr[sensor_id] + c * ncon + vertid] = 0.0

  if tactile_idx < 0:
    return

  geom_count = weld_geom_count_in[worldid, tactile_idx]
  if geom_count == 0:
    return

  # vertex local position
  pos = mesh_vert[vertid + mesh_vertadr[mesh_id]]

  # position in global frame
  sensor_mat = math.quat_to_mat(geom_xquat_in[worldid, geom_id])
  xpos = sensor_mat @ pos + geom_xpos_in[worldid, geom_id]

  has_frame = (mesh_normalnum[mesh_id] == 3 * ncon) and (nchannel >= 3)
  offset = int(0)
  if has_frame:
    offset = mesh_normaladr[mesh_id] + 3 * vertid

  vel_sensor = _transform_spatial(
    cvel_in[worldid, parent_weld],
    xpos - subtree_com_in[worldid, body_rootid[parent_weld]],
  )

  max_depth = float(0.0)
  tang1_acc = float(0.0)
  tang2_acc = float(0.0)

  max_geoms = wp.min(geom_count, MJ_MAXCONPAIR)
  for g in range(max_geoms):
    geom = weld_geom_list_in[worldid, tactile_idx, g]
    # Unlike MuJoCo C which excludes self-geom during preprocessing, weld_geom_list is shared
    # across all sensors on the same weld body. Skipping geom == geom_id here ensures each
    # sensor on the weld body filters its own geom without affecting others.
    if geom < 0 or geom == geom_id:
      continue

    contact_type = geom_type[geom]
    other_dataid = geom_dataid[worldid % geom_dataid.shape[0], geom]

    # Gracefully skip mesh geoms without octrees and heightfields (matches MuJoCo C)
    if (contact_type == GeomType.MESH and mesh_octadr[other_dataid] == -1) or contact_type == GeomType.HFIELD:
      continue

    body = geom_bodyid[geom]

    tmp = xpos - geom_xpos_in[worldid, geom]
    lpos = wp.transpose(math.quat_to_mat(geom_xquat_in[worldid, geom])) @ tmp

    plugin_id = geom_plugin_index[geom]
    # SDF plugins are in the original mesh frame (matches MuJoCo C)
    if contact_type == GeomType.SDF and plugin_id != -1 and other_dataid >= 0:
      lpos = math.rot_vec_quat(lpos, mesh_quat[other_dataid]) + mesh_pos[other_dataid]

    plugin_attributes, plugin_index, volume_data, mesh_data = get_sdf_params(
      oct_child,
      oct_aabb,
      oct_coeff,
      mesh_octadr,
      plugin,
      plugin_attr,
      contact_type,
      geom_size[worldid % geom_size.shape[0], geom],
      plugin_id,
      other_dataid,
    )

    depth = wp.min(sdf(contact_type, lpos, plugin_attributes, plugin_index, volume_data, mesh_data), 0.0)
    if depth >= 0.0:
      continue

    if -depth > max_depth:
      max_depth = -depth

    if has_frame:
      vel_other = _transform_spatial(
        cvel_in[worldid, body],
        xpos - subtree_com_in[worldid, body_rootid[body]],
      )
      vel_rel = vel_sensor - vel_other
      vel_rel_geom = wp.transpose(sensor_mat) @ vel_rel
      tang1_acc += wp.abs(wp.dot(vel_rel_geom, mesh_normal[offset + 1]))
      tang2_acc += wp.abs(wp.dot(vel_rel_geom, mesh_normal[offset + 2]))

  cutoff = sensor_cutoff[worldid % sensor_cutoff.shape[0], sensor_id]
  if cutoff > 0.0:
    max_depth = wp.clamp(max_depth, -cutoff, cutoff)
    tang1_acc = wp.clamp(tang1_acc, -cutoff, cutoff)
    tang2_acc = wp.clamp(tang2_acc, -cutoff, cutoff)

  sensordata_out[worldid, sensor_adr[sensor_id] + 0 * ncon + vertid] = max_depth
  if has_frame:
    sensordata_out[worldid, sensor_adr[sensor_id] + 1 * ncon + vertid] = tang1_acc
    sensordata_out[worldid, sensor_adr[sensor_id] + 2 * ncon + vertid] = tang2_acc


@wp.func
def _check_match(body_parentid: wp.array[int], body: int, geom: int, objtype: int, objid: int) -> bool:
  """Check if a contact body/geom matches a sensor spec (objtype, objid)."""
  if objtype == ObjType.UNKNOWN:
    return True
  if objtype == ObjType.SITE:
    return True  # already passed site filter test
  if objtype == ObjType.GEOM:
    return objid == geom
  if objtype == ObjType.BODY:
    return objid == body
  if objtype == ObjType.XBODY:
    # traverse up the tree from body, return true if we land on id
    while body > objid:
      body = body_parentid[body]
    return body == objid
  return False


@cache_kernel
def _contact_match_builder(warn_overflow: int, has_flex: bool, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def _contact_match(
    # Model:
    opt_cone: int,
    opt_contact_sensor_maxmatch: int,
    body_parentid: wp.array[int],
    body_treeid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_type: wp.array[int],
    site_size: wp.array2d[wp.vec3],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_elem: wp.array[int],
    sensor_objtype: wp.array[int],
    sensor_objid: wp.array[int],
    sensor_reftype: wp.array[int],
    sensor_refid: wp.array[int],
    sensor_intprm: wp.array2d[int],
    # Data in:
    site_xpos_in: wp.array2d[wp.vec3],
    site_xquat_in: wp.array2d[wp.quat],
    contact_dist_in: wp.array[float],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_friction_in: wp.array[vec5],
    contact_dim_in: wp.array[int],
    contact_geom_in: wp.array[wp.vec2i],
    contact_flex_in: wp.array[wp.vec2i],
    contact_elem_in: wp.array[wp.vec2i],
    contact_vert_in: wp.array[wp.vec2i],
    contact_efc_address_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    contact_type_in: wp.array[int],
    contact_adhesion_in: wp.array[float],
    efc_force_in: wp.array2d[float],
    nacon_in: wp.array[int],
    # In:
    sensor_contact_adr_in: wp.array[int],
    sensor_compute: wp.array2d[bool],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    sensor_contact_nmatch_out: wp.array2d[int],
    sensor_contact_matchid_out: wp.array3d[int],
    sensor_contact_criteria_out: wp.array3d[float],
  ):
    contactsensorid, contactid = wp.tid()
    sensorid = sensor_contact_adr_in[contactsensorid]

    if contactid >= wp.min(nacon_in[0], contact_geom_in.shape[0]):
      return

    if not (contact_type_in[contactid] & ContactType.CONSTRAINT):
      return

    worldid = contact_worldid_in[contactid]
    if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
      return

    # sensor information
    objtype = sensor_objtype[sensorid]
    objid = sensor_objid[sensorid]
    reftype = sensor_reftype[sensorid]
    refid = sensor_refid[sensorid]
    reduce = sensor_intprm[sensorid, 1]

    # site filter
    if objtype == ObjType.SITE:
      if not inside_geom(
        site_xpos_in[worldid, objid],
        math.quat_to_mat(site_xquat_in[worldid, objid]),
        site_size[worldid % site_size.shape[0], objid],
        site_type[objid],
        contact_pos_in[contactid],
      ):
        return

    # unknown-unknown match
    if objtype == ObjType.UNKNOWN and reftype == ObjType.UNKNOWN:
      dir = 1.0
    else:
      # contact information
      geom = contact_geom_in[contactid]
      geom1 = geom[0]
      geom2 = geom[1]
      if wp.static(has_flex):
        conbody = wp.vec2i(0, 0)
        for side in range(2):
          conbody[side] = _contact_bodyid(
            body_treeid,
            geom_bodyid,
            flex_dim,
            flex_interp,
            flex_nodeadr,
            flex_nodenum,
            flex_vertadr,
            flex_elemdataadr,
            flex_nodebodyid,
            flex_vertbodyid,
            flex_elem,
            contact_flex_in,
            contact_elem_in,
            contact_vert_in,
            contactid,
            side,
            geom[side],
          )
        body1 = conbody[0]
        body2 = conbody[1]
      else:
        body1 = geom_bodyid[geom1]
        body2 = geom_bodyid[geom2]

      # check match of sensor objects with contact objects
      match11 = _check_match(body_parentid, body1, geom1, objtype, objid)
      match12 = _check_match(body_parentid, body2, geom2, objtype, objid)
      match21 = _check_match(body_parentid, body1, geom1, reftype, refid)
      match22 = _check_match(body_parentid, body2, geom2, reftype, refid)

      # if a sensor object is specified, it must be involved in the contact
      if not match11 and not match12:
        return
      if not match21 and not match22:
        return

      # determine direction
      dir = 1.0
      if objtype != ObjType.UNKNOWN and reftype != ObjType.UNKNOWN:
        # both obj1 and obj2 specified: direction depends on order
        order_regular = match11 and match22
        order_reverse = match12 and match21
        if not order_regular and not order_reverse:
          return
        if order_reverse and not order_regular:
          dir = -1.0
      elif objtype != ObjType.UNKNOWN:
        if not match11:
          dir = -1.0
      elif reftype != ObjType.UNKNOWN:
        if not match22:
          dir = -1.0

    contactmatchid = wp.atomic_add(sensor_contact_nmatch_out[worldid], contactsensorid, 1)

    if contactmatchid >= opt_contact_sensor_maxmatch:
      if wp.static(bool(warn_overflow & OverflowType.CONTACT_MATCH)):
        wp.printf(
          "contact match overflow: please increase Option.contact_sensor_maxmatch beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CONTACT_MATCH (or = 0 for all)\n",
          opt_contact_sensor_maxmatch,
        )
      wp.atomic_or(overflow_out, worldid, OverflowType.CONTACT_MATCH)
      return

    # Keep direction attached to the ID through sorting without a second payload.
    # Complement encodes a negative direction even for contact zero (~0 == -1).
    sensor_contact_matchid_out[worldid, contactsensorid, contactmatchid] = ~contactid if dir < 0.0 else contactid

    if reduce == 1:  # mindist
      sensor_contact_criteria_out[worldid, contactsensorid, contactmatchid] = contact_dist_in[contactid]
    elif reduce == 2:  # maxforce
      contact_force = support.contact_force_fn(
        opt_cone,
        contact_frame_in,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        contact_adhesion_in,
        efc_force_in,
        nacon_in,
        worldid,
        contactid,
        False,
      )
      force_magnitude = (
        contact_force[0] * contact_force[0] + contact_force[1] * contact_force[1] + contact_force[2] * contact_force[2]
      )
      sensor_contact_criteria_out[worldid, contactsensorid, contactmatchid] = -force_magnitude

  return _contact_match


@cache_kernel
def _contact_sort(maxmatch: int):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def contact_sort(
    # In:
    sensor_contact_nmatch_in: wp.array2d[int],
    sensor_contact_matchid_in: wp.array3d[int],
    sensor_contact_criteria_in: wp.array3d[float],
    # Out:
    sensor_contact_matchid_out: wp.array3d[int],
  ):
    worldid, contactsensorid = wp.tid()
    nmatch = sensor_contact_nmatch_in[worldid, contactsensorid]

    # skip sort
    if nmatch <= 1:
      return

    criteria_tile = wp.tile_load(sensor_contact_criteria_in[worldid, contactsensorid], shape=maxmatch)
    matchid_tile = wp.tile_load(sensor_contact_matchid_in[worldid, contactsensorid], shape=maxmatch)
    wp.tile_sort(criteria_tile, matchid_tile)
    wp.tile_store(sensor_contact_matchid_out[worldid, contactsensorid], matchid_tile)

  return contact_sort


@wp.kernel
def _sensor_contact(
  # Model:
  opt_cone: int,
  opt_contact_sensor_maxmatch: int,
  body_rootid: wp.array[int],
  geom_bodyid: wp.array[int],
  sensor_intprm: wp.array2d[int],
  sensor_dim: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  contact_dist_in: wp.array[float],
  contact_pos_in: wp.array[wp.vec3],
  contact_frame_in: wp.array[wp.mat33],
  contact_friction_in: wp.array[vec5],
  contact_dim_in: wp.array[int],
  contact_geom_in: wp.array[wp.vec2i],
  contact_efc_address_in: wp.array2d[int],
  contact_adhesion_in: wp.array[float],
  efc_force_in: wp.array2d[float],
  nacon_in: wp.array[int],
  # In:
  sensor_contact_adr_in: wp.array[int],
  sensor_contact_nmatch_in: wp.array2d[int],
  sensor_contact_matchid_in: wp.array3d[int],
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  worldid, contactsensorid = wp.tid()
  sensorid = sensor_contact_adr_in[contactsensorid]
  if sensor_compute.shape[0] > 0 and not sensor_compute[worldid, sensorid]:
    return
  sensor_adr = out_adr[worldid % out_adr.shape[0]]
  out = sensordata_out[worldid]

  dataspec = sensor_intprm[sensorid, 0]
  reduce = sensor_intprm[sensorid, 1]
  dim = sensor_dim[sensorid]

  # TODO(thowell): precompute slot size
  found = bool(dataspec & (1 << ConDataField.FOUND))
  force = bool(dataspec & (1 << ConDataField.FORCE))
  torque = bool(dataspec & (1 << ConDataField.TORQUE))
  dist = bool(dataspec & (1 << ConDataField.DIST))
  pos = bool(dataspec & (1 << ConDataField.POS))
  normal = bool(dataspec & (1 << ConDataField.NORMAL))
  tangent = bool(dataspec & (1 << ConDataField.TANGENT))
  linvel = bool(dataspec & (1 << ConDataField.LINVEL))
  angvel = bool(dataspec & (1 << ConDataField.ANGVEL))

  size = (
    (1 if found else 0)
    + (3 if force else 0)
    + (3 if torque else 0)
    + (1 if dist else 0)
    + (3 if pos else 0)
    + (3 if normal else 0)
    + (3 if tangent else 0)
    + (3 if linvel else 0)
    + (3 if angvel else 0)
  )

  num = dim // size  # number of slots

  adr = sensor_adr[sensorid]
  nmatch_raw = sensor_contact_nmatch_in[worldid, contactsensorid]
  nmatch = wp.min(nmatch_raw, opt_contact_sensor_maxmatch)

  if reduce == 3:  # netforce
    if nmatch == 0:
      for i in range(dim):
        out[adr + i] = 0.0
      return

    net_pos = wp.vec3(0.0)
    net_force = wp.vec3(0.0)
    net_torque = wp.vec3(0.0)
    total_force_magnitude = float(0.0)

    for i in range(nmatch):
      matchid = sensor_contact_matchid_in[worldid, contactsensorid, i]
      cid = ~matchid if matchid < 0 else matchid
      dir = -1.0 if matchid < 0 else 1.0

      contact_forcetorque = support.contact_force_fn(
        opt_cone,
        contact_frame_in,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        contact_adhesion_in,
        efc_force_in,
        nacon_in,
        worldid,
        cid,
        False,
      )

      # Accumulate for centroid computation (unsigned force magnitude)
      weight = wp.norm_l2(wp.spatial_top(contact_forcetorque))
      contact_pos = contact_pos_in[cid]
      net_pos += weight * contact_pos
      total_force_magnitude += weight

      # Apply direction and transform to global frame
      contact_forcetorque *= dir
      force_local = wp.spatial_top(contact_forcetorque)
      torque_local = wp.spatial_bottom(contact_forcetorque)

      frame = contact_frame_in[cid]
      frameT = wp.transpose(frame)

      force_global = frameT @ force_local
      torque_global = frameT @ torque_local

      # Accumulate force and torque (about origin for now)
      net_force += force_global
      net_torque += torque_global
      # Accumulate moment contribution: will adjust after centroid is computed
      net_torque += wp.cross(contact_pos, force_global)

    # Finalize centroid
    net_pos /= wp.max(total_force_magnitude, MJ_MINVAL)

    # Adjust torque: subtract moment from centroid (since we accumulated about origin)
    # torque_about_centroid = torque_about_origin - centroid x total_force
    net_torque -= wp.cross(net_pos, net_force)

    adr_slot = adr

    if found:
      out[adr_slot] = float(nmatch_raw)
      adr_slot += 1
    if force:
      out[adr_slot + 0] = net_force[0]
      out[adr_slot + 1] = net_force[1]
      out[adr_slot + 2] = net_force[2]
      adr_slot += 3
    if torque:
      out[adr_slot + 0] = net_torque[0]
      out[adr_slot + 1] = net_torque[1]
      out[adr_slot + 2] = net_torque[2]
      adr_slot += 3
    if dist:
      out[adr_slot] = 0.0
      adr_slot += 1
    if pos:
      out[adr_slot + 0] = net_pos[0]
      out[adr_slot + 1] = net_pos[1]
      out[adr_slot + 2] = net_pos[2]
      adr_slot += 3
    if normal:
      out[adr_slot + 0] = 1.0
      out[adr_slot + 1] = 0.0
      out[adr_slot + 2] = 0.0
      adr_slot += 3
    if tangent:
      out[adr_slot + 0] = 0.0
      out[adr_slot + 1] = 1.0
      out[adr_slot + 2] = 0.0

    # zero remaining slots
    for i in range(size, dim):
      out[adr + i] = 0.0
  else:
    nslots = wp.min(nmatch, num)
    for i in range(nslots):
      # Decode only valid matches; unused padded slots are bounded by nslots.
      matchid = sensor_contact_matchid_in[worldid, contactsensorid, i]
      cid = ~matchid if matchid < 0 else matchid
      dir = -1.0 if matchid < 0 else 1.0

      adr_slot = adr + i * size

      if found:
        out[adr_slot] = float(nmatch_raw)
        adr_slot += 1
      if force or torque:
        contact_forcetorque = support.contact_force_fn(
          opt_cone,
          contact_frame_in,
          contact_friction_in,
          contact_dim_in,
          contact_efc_address_in,
          contact_adhesion_in,
          efc_force_in,
          nacon_in,
          worldid,
          cid,
          False,
        )
      if force:
        out[adr_slot + 0] = contact_forcetorque[0]
        out[adr_slot + 1] = contact_forcetorque[1]
        out[adr_slot + 2] = dir * contact_forcetorque[2]
        adr_slot += 3
      if torque:
        out[adr_slot + 0] = contact_forcetorque[3]
        out[adr_slot + 1] = contact_forcetorque[4]
        out[adr_slot + 2] = dir * contact_forcetorque[5]
        adr_slot += 3
      if dist:
        out[adr_slot] = contact_dist_in[cid]
        adr_slot += 1
      if pos or linvel:
        contact_pos = contact_pos_in[cid]
      if pos:
        out[adr_slot + 0] = contact_pos[0]
        out[adr_slot + 1] = contact_pos[1]
        out[adr_slot + 2] = contact_pos[2]
        adr_slot += 3
      if normal or tangent or linvel or angvel:
        frame = contact_frame_in[cid]
      if normal:
        contact_normal = frame[0]
        out[adr_slot + 0] = dir * contact_normal[0]
        out[adr_slot + 1] = dir * contact_normal[1]
        out[adr_slot + 2] = dir * contact_normal[2]
        adr_slot += 3
      if tangent:
        contact_tangent = frame[1]
        out[adr_slot + 0] = dir * contact_tangent[0]
        out[adr_slot + 1] = dir * contact_tangent[1]
        out[adr_slot + 2] = dir * contact_tangent[2]
        adr_slot += 3
      if linvel or angvel:
        # velocity of geom[1] relative to geom[0] at the contact point, in the contact frame
        con_geom = contact_geom_in[cid]
        body0 = geom_bodyid[con_geom[0]]
        body1 = geom_bodyid[con_geom[1]]
        cvel0 = cvel_in[worldid, body0]
        cvel1 = cvel_in[worldid, body1]
      if linvel:
        root0 = body_rootid[body0]
        root1 = body_rootid[body1]
        com0 = subtree_com_in[worldid, root0]
        if root1 == root0:
          com1 = com0
        else:
          com1 = subtree_com_in[worldid, root1]
        rel_lin = _transform_spatial(cvel1, contact_pos - com1) - _transform_spatial(cvel0, contact_pos - com0)
        lin_local = frame @ rel_lin
        out[adr_slot + 0] = lin_local[0]
        out[adr_slot + 1] = lin_local[1]
        out[adr_slot + 2] = dir * lin_local[2]
        adr_slot += 3
      if angvel:
        ang_local = frame @ (wp.spatial_top(cvel1) - wp.spatial_top(cvel0))
        out[adr_slot + 0] = ang_local[0]
        out[adr_slot + 1] = ang_local[1]
        out[adr_slot + 2] = dir * ang_local[2]

    # zero remaining slots
    for i in range(nslots, num):
      for j in range(size):
        out[adr + i * size + j] = 0.0


def _eval_sensor_contact(
  m: Model,
  d: Data,
  sensor_contact_adr: wp.array[int],
  nsort: int,
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  sensordata_out: wp.array2d[float],
  sensor_active: wp.array[int],
):
  if not sensor_contact_adr.size:
    return

  ncontact = sensor_contact_adr.size
  maxmatch = m.opt.contact_sensor_maxmatch
  sensor_contact_nmatch = wp.empty((d.nworld, ncontact), dtype=int)
  sensor_contact_matchid = wp.empty((d.nworld, ncontact, maxmatch), dtype=int)
  sensor_contact_criteria = wp.empty((d.nworld, nsort, maxmatch), dtype=float)

  def _run_contact():
    sensor_contact_nmatch.zero_()
    sensor_contact_matchid.fill_(-1)
    sensor_contact_criteria.fill_(1.0e32)
    wp.launch(
      _contact_match_builder(int(m.opt.warn_overflow), bool(m.nflex > 0), bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(ncontact, d.naconmax),
      inputs=[
        m.opt.cone,
        maxmatch,
        m.body_parentid,
        m.body_treeid,
        m.geom_bodyid,
        m.site_type,
        m.site_size,
        m.flex_dim,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_nodenum,
        m.flex_vertadr,
        m.flex_elemdataadr,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.flex_elem,
        m.sensor_objtype,
        m.sensor_objid,
        m.sensor_reftype,
        m.sensor_refid,
        m.sensor_intprm,
        d.site_xpos,
        d.site_xquat,
        d.contact.dist,
        d.contact.pos,
        d.contact.frame,
        d.contact.friction,
        d.contact.dim,
        d.contact.geom,
        d.contact.flex,
        d.contact.elem,
        d.contact.vert,
        d.contact.efc_address,
        d.contact.worldid,
        d.contact.type,
        d.contact.adhesion,
        d.efc.force,
        d.nacon,
        sensor_contact_adr,
        sensor_compute,
      ],
      outputs=[d.overflow, sensor_contact_nmatch, sensor_contact_matchid, sensor_contact_criteria],
    )
    wp.launch_tiled(
      _contact_sort(maxmatch),
      dim=(d.nworld, nsort),
      inputs=[
        sensor_contact_nmatch,
        sensor_contact_matchid,
        sensor_contact_criteria,
      ],
      outputs=[sensor_contact_matchid],
      block_dim=m.block_dim.contact_sort,
    )
    wp.launch(
      _sensor_contact,
      dim=(d.nworld, ncontact),
      inputs=[
        m.opt.cone,
        maxmatch,
        m.body_rootid,
        m.geom_bodyid,
        m.sensor_intprm,
        m.sensor_dim,
        d.subtree_com,
        d.cvel,
        d.contact.dist,
        d.contact.pos,
        d.contact.frame,
        d.contact.friction,
        d.contact.dim,
        d.contact.geom,
        d.contact.efc_address,
        d.contact.adhesion,
        d.efc.force,
        d.nacon,
        sensor_contact_adr,
        sensor_contact_nmatch,
        sensor_contact_matchid,
        sensor_compute,
        out_adr,
      ],
      outputs=[sensordata_out],
    )

  _run_if_active(m, sensor_active, _run_contact, sensor_ids=sensor_contact_adr)


def _compute_sensor_acc(
  m: Model,
  d: Data,
  sensor_compute: wp.array2d[bool],
  out_adr: wp.array2d[int],
  sensordata_out: wp.array2d[float],
  sensor_active: wp.array[int],
  skip_rne_postconstraint: bool = False,
  force_rne_postconstraint: bool = False,
  ten_frc: Optional[wp.array] = None,
  cfrc_body: Optional[wp.array] = None,
  cap_f: Optional[wp.array] = None,
  type_mask: int = ~0,
):
  if m.sensor_touch_adr.size > 0 and (type_mask & (1 << int(SensorType.TOUCH))):

    def _run_touch():
      wp.launch(
        _zero_sensor,
        dim=(d.nworld, m.sensor_touch_adr.size),
        inputs=[m.sensor_touch_adr, sensor_compute, out_adr],
        outputs=[sensordata_out],
      )
      wp.launch(
        _sensor_touch(bool(m.nflex > 0), bool(m.opt.deterministic & DeterminismType.ATOMICS)),
        dim=(d.naconmax, m.sensor_touch_adr.size),
        inputs=[
          m.opt.cone,
          m.body_treeid,
          m.geom_bodyid,
          m.site_type,
          m.site_bodyid,
          m.site_size,
          m.flex_dim,
          m.flex_interp,
          m.flex_nodeadr,
          m.flex_nodenum,
          m.flex_vertadr,
          m.flex_elemdataadr,
          m.flex_nodebodyid,
          m.flex_vertbodyid,
          m.flex_elem,
          m.sensor_objid,
          m.sensor_touch_adr,
          d.site_xpos,
          d.site_xquat,
          d.contact.pos,
          d.contact.frame,
          d.contact.dim,
          d.contact.geom,
          d.contact.flex,
          d.contact.elem,
          d.contact.vert,
          d.contact.efc_address,
          d.contact.worldid,
          d.contact.adhesion,
          d.efc.force,
          d.nacon,
          sensor_compute,
          out_adr,
        ],
        outputs=[sensordata_out],
      )
      wp.launch(
        _sensor_cutoff,
        dim=(d.nworld, m.sensor_touch_adr.size),
        inputs=[
          m.sensor_type,
          m.sensor_datatype,
          m.sensor_cutoff,
          sensordata_out,
          m.sensor_touch_adr,
          sensor_compute,
          out_adr,
        ],
        outputs=[sensordata_out],
      )

    _run_if_active(m, sensor_active, _run_touch, sensor_ids=m.sensor_touch_adr)

  if type_mask & (1 << int(SensorType.CONTACT)):
    _eval_sensor_contact(
      m, d, m.sensor_contact_acc_adr, m.nsensor_contact_sort_acc, sensor_compute, out_adr, sensordata_out, sensor_active
    )

  if not skip_rne_postconstraint:
    if force_rne_postconstraint:
      smooth.rne_postconstraint(m, d)
    elif m.sensor_rne_postconstraint and (type_mask & _RNE_POST_MASK):
      if ten_frc is None and m.ntendon > 0:
        ten_frc = wp.empty((d.nworld, m.ntendon), dtype=float)
      if cap_f is None and m.ntendon > 0:
        cap_f = wp.empty((d.nworld, m.ncap), dtype=float)
      if cfrc_body is None:
        cfrc_body = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector)

      def _run_rne():
        smooth.rne_postconstraint(m, d, ten_frc=ten_frc, cfrc_body=cfrc_body, cap_f=cap_f)

      _run_if_active(m, sensor_active, _run_rne, type_mask=_RNE_POST_MASK)

  wp.launch(
    _sensor_acc,
    dim=(d.nworld, m.sensor_acc_adr.size),
    inputs=[
      m.body_rootid,
      m.jnt_dofadr,
      m.geom_bodyid,
      m.site_bodyid,
      m.cam_bodyid,
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objtype,
      m.sensor_objid,
      m.sensor_dim,
      m.sensor_cutoff,
      m.sensor_acc_adr,
      d.xpos,
      d.xipos,
      d.geom_xpos,
      d.site_xpos,
      d.site_xquat,
      d.cam_xpos,
      d.subtree_com,
      d.cvel,
      d.actuator_force,
      d.qfrc_actuator,
      d.cacc,
      d.cfrc_int,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  wp.launch(
    _zero_sensor,
    dim=(d.nworld, m.sensor_tendonactfrc_adr.size),
    inputs=[m.sensor_tendonactfrc_adr, sensor_compute, out_adr],
    outputs=[sensordata_out],
  )
  wp.launch(
    _tendon_actuator_force(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
    dim=(d.nworld, m.sensor_tendonactfrc_adr.size, m.nactuator),
    inputs=[
      m.actuator_trntype,
      m.actuator_trnid,
      m.sensor_objid,
      m.sensor_tendonactfrc_adr,
      d.actuator_force,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )
  wp.launch(
    _sensor_cutoff,
    dim=(d.nworld, m.sensor_tendonactfrc_adr.size),
    inputs=[
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_cutoff,
      sensordata_out,
      m.sensor_tendonactfrc_adr,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )

  wp.launch(
    _zero_sensor,
    dim=(d.nworld, m.sensor_limitfrc_adr.size),
    inputs=[m.sensor_limitfrc_adr, sensor_compute, out_adr],
    outputs=[sensordata_out],
  )
  wp.launch(
    _limit_frc,
    dim=(d.nworld, d.njmax, m.sensor_limitfrc_adr.size),
    inputs=[
      m.sensor_type,
      m.sensor_datatype,
      m.sensor_objid,
      m.sensor_cutoff,
      m.sensor_limitfrc_adr,
      d.nefc,
      d.efc.type,
      d.efc.id,
      d.efc.force,
      sensor_compute,
      out_adr,
    ],
    outputs=[sensordata_out],
  )


@event_scope
def sensor_acc(m: Model, d: Data, skip_rne_postconstraint: bool = False):
  """Compute acceleration-dependent sensor values."""
  if m.opt.disableflags & DisableBit.SENSOR:
    return

  sensor_compute, sensor_active = _schedule_stage(m, d, Stage.ACC, m.sensor_stage_acc_adr)
  _compute_sensor_acc(
    m,
    d,
    sensor_compute,
    m.sensor_adr.reshape((1, m.nsensor)),
    d.sensordata,
    sensor_active,
    skip_rne_postconstraint=skip_rne_postconstraint,
    force_rne_postconstraint=bool(m.callback.sensor) and bool(m.sensor_user_stages & (1 << int(Stage.ACC))),
  )
  _run_user_sensor_callback(m, d, Stage.ACC, m.sensor_stage_acc_adr)


def _compute_delayed_sensors(
  m: Model,
  d: Data,
  sensor_compute: wp.array,
  out_adr: wp.array,
  sensordata_out: wp.array,
  sensor_active: wp.array,
):
  """Evaluate scheduled delayed sensors across only stages and sensor types that may be delayed."""
  sensor_enabled = not (m.opt.disableflags & DisableBit.SENSOR)
  sleep_enabled = bool(m.opt.enableflags & EnableBit.SLEEP)
  energy_enabled = bool(m.opt.enableflags & EnableBit.ENERGY)
  has_plain_epot = bool(m.sensor_plain_types & (1 << int(SensorType.E_POTENTIAL)))
  has_plain_ekin = bool(m.sensor_plain_types & (1 << int(SensorType.E_KINETIC)))
  if m.sensor_delayed_stages & (1 << int(Stage.POS)):
    # When ENERGY is off and no e_potential ran, forward() clears d.energy after sensor_pos.
    _compute_sensor_pos(
      m,
      d,
      sensor_compute,
      out_adr,
      sensordata_out,
      sensor_active,
      skip_energy_pos=energy_enabled or (sensor_enabled and has_plain_epot),
      skip_energy_vel=energy_enabled or (sensor_enabled and has_plain_epot and has_plain_ekin),
      type_mask=m.sensor_delayed_types,
    )
  if m.sensor_delayed_stages & (1 << int(Stage.VEL)):
    skip_subtree_vel = sensor_enabled and (
      (bool(m.callback.sensor) and bool(m.sensor_user_stages & (1 << int(Stage.VEL))))
      or (not sleep_enabled and bool(m.sensor_plain_types & _SUBTREE_VEL_MASK))
    )
    _compute_sensor_vel(
      m,
      d,
      sensor_compute,
      out_adr,
      sensordata_out,
      sensor_active,
      skip_subtree_vel=skip_subtree_vel,
      type_mask=m.sensor_delayed_types,
    )
  if m.sensor_delayed_stages & (1 << int(Stage.ACC)):
    skip_rne = m.opt.run_rne_postconstraint or (
      sensor_enabled
      and (
        (bool(m.callback.sensor) and bool(m.sensor_user_stages & (1 << int(Stage.ACC))))
        or (not sleep_enabled and bool(m.sensor_plain_types & _RNE_POST_MASK))
      )
    )
    _compute_sensor_acc(
      m,
      d,
      sensor_compute,
      out_adr,
      sensordata_out,
      sensor_active,
      skip_rne_postconstraint=skip_rne,
      type_mask=m.sensor_delayed_types,
    )


def eval_delayed_sensors(m: Model, d: Data) -> Optional[wp.array]:
  """Pre-evaluate due delayed sensors at stage 0 (for RK4 before sub-stages overwrite d)."""
  if not m.has_sensor_delay:
    return None

  sensor_compute, sensor_active = history.schedule_delayed_sensors_rk4(m, d)
  sensordata_delay = wp.empty_like(d.sensordata)
  _compute_delayed_sensors(m, d, sensor_compute, m.sensor_adr.reshape((1, m.nsensor)), sensordata_delay, sensor_active)
  return sensordata_delay


def advance_sensor_history(
  m: Model,
  d: Data,
  sensordata_delay: Optional[wp.array] = None,
):
  """Advance sensor history buffers at pre-step state before integration."""
  if not m.has_sensor_history:
    return

  sensor_compute, sensor_active, slot_adr = history.advance_sensor_history_schedule(m, d, sensordata_delay)
  if sensordata_delay is not None or not m.has_sensor_delay:
    return

  _compute_delayed_sensors(m, d, sensor_compute, slot_adr, d.history, sensor_active)


def prepare_slept_sensor_refresh(m: Model, d: Data) -> Tuple[Optional[Callable[[], None]], bool]:
  """Allocate scratch and return (refresh_fn, can_capture) for newly-slept plain vel/acc sensors."""
  if m.opt.disableflags & DisableBit.SENSOR:
    return None, True
  has_plain_vel = bool(m.sensor_plain_stages & (1 << int(Stage.VEL)))
  has_plain_acc = bool(m.sensor_plain_stages & (1 << int(Stage.ACC)))
  if not (has_plain_vel or has_plain_acc):
    return None, True

  need_subtree_vel = has_plain_vel and m.sensor_subtree_vel and bool(m.sensor_maybe_plain_types & _SUBTREE_VEL_MASK)
  need_rne = has_plain_acc and m.sensor_rne_postconstraint and bool(m.sensor_maybe_plain_types & _RNE_POST_MASK)
  has_alloc_sensors = (
    has_plain_vel and m.nsensortaxel > 0 and bool(m.sensor_maybe_plain_types & (1 << int(SensorType.TACTILE)))
  ) or (
    bool(m.sensor_maybe_plain_types & (1 << int(SensorType.CONTACT)))
    and ((has_plain_vel and m.sensor_contact_vel_adr.size > 0) or (has_plain_acc and m.sensor_contact_acc_adr.size > 0))
  )
  world_slept = wp.empty(d.nworld, dtype=bool)
  tree_awake_next = wp.empty_like(d.tree_awake)
  body_awake_next = wp.empty_like(d.body_awake)
  sensor_compute = wp.empty((d.nworld, m.nsensor), dtype=bool)
  empty_active = wp.empty(0, dtype=int)
  body_mom = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector) if need_subtree_vel else None
  subtree_linvel = wp.empty_like(d.subtree_linvel) if need_subtree_vel else None
  subtree_angmom = wp.empty_like(d.subtree_angmom) if need_subtree_vel else None
  ten_frc = wp.empty((d.nworld, m.ntendon), dtype=float) if (need_rne and m.ntendon > 0) else None
  cap_f = wp.empty((d.nworld, m.ncap), dtype=float) if (need_rne and m.ntendon > 0) else None
  cfrc_body = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector) if need_rne else None
  cacc = wp.empty_like(d.cacc) if need_rne else None
  cfrc_ext = wp.empty_like(d.cfrc_ext) if need_rne else None
  cfrc_int = wp.empty_like(d.cfrc_int) if need_rne else None

  def _refresh():
    history.schedule_slept_sensors(m, d, world_slept, tree_awake_next, body_awake_next, sensor_compute, empty_active)
    out_adr = m.sensor_adr.reshape((1, m.nsensor))
    if has_plain_vel:
      d_vel = dataclasses.replace(d, subtree_linvel=subtree_linvel, subtree_angmom=subtree_angmom) if need_subtree_vel else d
      _compute_sensor_vel(
        m,
        d_vel,
        sensor_compute,
        out_adr,
        d.sensordata,
        empty_active,
        skip_subtree_vel=not need_subtree_vel,
        body_mom=body_mom,
        type_mask=m.sensor_maybe_plain_types,
      )
    if has_plain_acc:
      if need_rne:
        # Isolate RNE output scratch to preserve sleeping/sibling entries without host sync.
        wp.copy(cacc, d.cacc)
        wp.copy(cfrc_ext, d.cfrc_ext)
        wp.copy(cfrc_int, d.cfrc_int)
        d_acc = dataclasses.replace(d, cacc=cacc, cfrc_ext=cfrc_ext, cfrc_int=cfrc_int)
      else:
        d_acc = d
      _compute_sensor_acc(
        m,
        d_acc,
        sensor_compute,
        out_adr,
        d.sensordata,
        empty_active,
        skip_rne_postconstraint=not need_rne,
        ten_frc=ten_frc,
        cfrc_body=cfrc_body,
        cap_f=cap_f,
        type_mask=m.sensor_maybe_plain_types,
      )

  return _refresh, not has_alloc_sensors


@wp.kernel
def _energy_pos_zero(
  # Data out:
  energy_out: wp.array[wp.vec2],
):
  worldid = wp.tid()
  energy_out[worldid][0] = 0.0


@cache_kernel
def _energy_pos_gravity(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_gravity: wp.array[wp.vec3],
    body_mass: wp.array2d[float],
    # Data in:
    xipos_in: wp.array2d[wp.vec3],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    worldid, bodyid = wp.tid()
    gravity = opt_gravity[worldid % opt_gravity.shape[0]]
    bodyid += 1  # skip world body

    energy = wp.vec2(
      body_mass[worldid % body_mass.shape[0], bodyid] * wp.dot(gravity, xipos_in[worldid, bodyid]),
      0.0,
    )

    wp.atomic_sub(energy_out, worldid, energy)

  return kernel


@cache_kernel
def _energy_pos_passive_joint(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    qpos_spring: wp.array2d[float],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_plasticadr: wp.array[int],
    jnt_stiffness: wp.array2d[float],
    jnt_stiffnesspoly: wp.array2d[wp.vec2],
    # Data in:
    qpos_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    worldid, jntid = wp.tid()
    jnt_stiffness_id = worldid % jnt_stiffness.shape[0]
    stiffness = jnt_stiffness[jnt_stiffness_id, jntid]
    spoly = jnt_stiffnesspoly[worldid % jnt_stiffnesspoly.shape[0], jntid]

    if stiffness == 0.0 and spoly[0] == 0.0 and spoly[1] == 0.0:
      return

    padr = jnt_qposadr[jntid]
    plasticadr = jnt_plasticadr[jntid]
    jnttype = jnt_type[jntid]
    qpos_spring_id = worldid % qpos_spring.shape[0]

    if jnttype == JointType.FREE:
      if plasticadr >= 0:
        ref_pos = wp.vec3(
          plastic_in[worldid, plasticadr + 0],
          plastic_in[worldid, plasticadr + 1],
          plastic_in[worldid, plasticadr + 2],
        )
        quat_spring = wp.quat(
          plastic_in[worldid, plasticadr + 3],
          plastic_in[worldid, plasticadr + 4],
          plastic_in[worldid, plasticadr + 5],
          plastic_in[worldid, plasticadr + 6],
        )
      else:
        ref_pos = wp.vec3(
          qpos_spring[qpos_spring_id, padr + 0],
          qpos_spring[qpos_spring_id, padr + 1],
          qpos_spring[qpos_spring_id, padr + 2],
        )
        quat_spring = wp.quat(
          qpos_spring[qpos_spring_id, padr + 3],
          qpos_spring[qpos_spring_id, padr + 4],
          qpos_spring[qpos_spring_id, padr + 5],
          qpos_spring[qpos_spring_id, padr + 6],
        )

      dif0 = wp.vec3(
        qpos_in[worldid, padr + 0] - ref_pos[0],
        qpos_in[worldid, padr + 1] - ref_pos[1],
        qpos_in[worldid, padr + 2] - ref_pos[2],
      )

      # convert quaternion difference into angular "velocity"
      quat1 = wp.quat(
        qpos_in[worldid, padr + 3],
        qpos_in[worldid, padr + 4],
        qpos_in[worldid, padr + 5],
        qpos_in[worldid, padr + 6],
      )
      quat1 = wp.normalize(quat1)

      dif1 = math.quat_sub(quat1, quat_spring)

      r0 = wp.length(dif0)
      r1 = wp.length(dif1)

      energy = wp.vec2(
        poly_potential(stiffness, spoly, r0, 0) + poly_potential(stiffness, spoly, r1, 0),
        0.0,
      )

      wp.atomic_add(energy_out, worldid, energy)

    elif jnttype == JointType.BALL:
      quat = wp.quat(
        qpos_in[worldid, padr + 0],
        qpos_in[worldid, padr + 1],
        qpos_in[worldid, padr + 2],
        qpos_in[worldid, padr + 3],
      )
      quat = wp.normalize(quat)

      if plasticadr >= 0:
        quat_spring = wp.quat(
          plastic_in[worldid, plasticadr + 0],
          plastic_in[worldid, plasticadr + 1],
          plastic_in[worldid, plasticadr + 2],
          plastic_in[worldid, plasticadr + 3],
        )
      else:
        quat_spring = wp.quat(
          qpos_spring[qpos_spring_id, padr + 0],
          qpos_spring[qpos_spring_id, padr + 1],
          qpos_spring[qpos_spring_id, padr + 2],
          qpos_spring[qpos_spring_id, padr + 3],
        )

      dif = math.quat_sub(quat, quat_spring)
      r = wp.length(dif)
      energy = wp.vec2(
        poly_potential(stiffness, spoly, r, 0),
        0.0,
      )
      wp.atomic_add(energy_out, worldid, energy)
    elif jnttype == JointType.SLIDE or jnttype == JointType.HINGE:
      ref_scalar = plastic_in[worldid, plasticadr] if plasticadr >= 0 else qpos_spring[qpos_spring_id, padr]
      dif_ = qpos_in[worldid, padr] - ref_scalar
      energy = wp.vec2(
        poly_potential(stiffness, spoly, dif_, 0),
        0.0,
      )
      wp.atomic_add(energy_out, worldid, energy)

  return kernel


@cache_kernel
def _energy_pos_passive_tendon(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tendon_plasticadr: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_lengthspring: wp.array2d[wp.vec2],
    # Data in:
    plastic_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    worldid, tenid = wp.tid()

    tendon_stiffness_id = worldid % tendon_stiffness.shape[0]
    stiffness = tendon_stiffness[tendon_stiffness_id, tenid]
    spoly = tendon_stiffnesspoly[worldid % tendon_stiffnesspoly.shape[0], tenid]

    if stiffness == 0.0 and spoly[0] == 0.0 and spoly[1] == 0.0:
      return

    length = ten_length_in[worldid, tenid]

    # compute spring displacement
    padr = tendon_plasticadr[tenid]
    if padr >= 0:
      lower = plastic_in[worldid, padr + 0]
      upper = plastic_in[worldid, padr + 1]
    else:
      tendon_lengthspring_id = worldid % tendon_lengthspring.shape[0]
      lengthspring = tendon_lengthspring[tendon_lengthspring_id, tenid]
      lower = lengthspring[0]
      upper = lengthspring[1]

    if length > upper:
      x = length - upper
    elif length < lower:
      x = length - lower
    else:
      x = 0.0

    energy = wp.vec2(poly_potential(stiffness, spoly, x, 0), 0.0)
    wp.atomic_add(energy_out, worldid, energy)

  return kernel


@cache_kernel
def _energy_pos_passive_flex(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    flex_interp: wp.array[int],
    flexedge_length0: wp.array[float],
    flex_edgestiffness: wp.array[float],
    flexedge_rigid: wp.array[bool],
    flex_edgeflexid: wp.array[int],
    # Data in:
    flexedge_length_in: wp.array2d[float],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    worldid, edgeid = wp.tid()

    if flexedge_rigid[edgeid]:
      return

    f = flex_edgeflexid[edgeid]
    if flex_interp[f] != 0:
      return

    stiffness = flex_edgestiffness[f]
    if stiffness == 0.0:
      return

    displacement = flexedge_length0[edgeid] - flexedge_length_in[worldid, edgeid]
    if displacement == 0.0:
      return

    energy = wp.vec2(0.5 * stiffness * displacement * displacement, 0.0)
    wp.atomic_add(energy_out, worldid, energy)

  return kernel


@cache_kernel
def _energy_pos_passive_flex_rod(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    qpos0: wp.array2d[float],
    jnt_qposadr: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_rod_is_chain: wp.array[bool],
    flex_rod_has_twist: wp.array[bool],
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
    flex_rod_ref_ok_in: wp.array2d[bool],
    flex_rod_frame0_loc_in: wp.array3d[wp.vec3],
    flex_rod_frame0_ref_in: wp.array3d[wp.vec3],
    flex_rod_tail_loc_in: wp.array3d[wp.vec3],
    flex_rodhinge_om0_in: wp.array2d[wp.vec2],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    """Bending and twist potential energy of 1D discrete elastic rods (mj_rodEnergy)."""
    worldid, f = wp.tid()
    if flex_rigid[f] or flex_interp[f] != 0 or flex_dim[f] != 1:
      return
    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return
    nhinge = int(flex_bending[bendingadr])
    if nhinge <= 0:
      return

    va = flex_vertadr[f]
    hadr = flex_rod_hingeadr[f]
    eadr = flex_rod_edgeadr[f]
    nedge = flex_rod_edgenum[f]

    # open DER rod chain path (matches mj_rodChain)
    energy = float(0.0)
    chain_ok = bool(False)
    if flex_rod_is_chain[f] and flex_rod_ref_ok_in[worldid, f] and hadr >= 0 and eadr >= 0 and nedge == nhinge + 1:
      z3 = wp.vec3(0.0)
      ok0, anc0, _tp0, t0, u0, v0, _l0 = support.rod_chain_edge_director(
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
      if ok0:
        chain_ok = bool(True)
        padr = flex_plasticadr[f]
        has_bend_plastic = padr >= 0 and (flex_plasticmode[f] & 1) != 0
        bp_base = padr + 6 * nedge + nhinge
        q0_id = worldid % qpos0.shape[0]
        jnt0 = flex_rodedge_jnt[eadr]
        theta0 = float(0.0)
        if jnt0 >= 0:
          p0 = jnt_qposadr[jnt0]
          theta0 = qpos_in[worldid, p0] - qpos0[q0_id, p0]
        c0 = wp.cos(theta0)
        s0 = wp.sin(theta0)

        for h in range(nhinge):
          ok1, anc1, _tp1, t1, u1, v1, _l1 = support.rod_chain_edge_director(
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
            t0,
            u0,
          )
          if not ok1:
            chain_ok = bool(False)
            break
          ok_pth, u_trans, v_trans = support.rod_parallel_transport(t0, t1, u0)
          if not ok_pth:
            chain_ok = bool(False)
            break

          b_h = bendingadr + 1 + ROD_HINGE_SIZE * h
          v0_h = va + int(flex_bending[b_h + 0])
          v1_h = va + int(flex_bending[b_h + 1])
          v2_h = va + int(flex_bending[b_h + 2])
          ok_kb, kb_h = support.rod_hinge_kb(
            flexvert_xpos_in[worldid, v0_h],
            flexvert_xpos_in[worldid, v1_h],
            flexvert_xpos_in[worldid, v2_h],
          )
          if not ok_kb:
            chain_ok = bool(False)
            break

          dpsi_h = wp.atan2(wp.dot(u1, v_trans), wp.dot(u1, u_trans))
          if padr >= 0 and anc0 and anc1:
            psi_prev = plastic_in[worldid, padr + 6 * nedge + h]
            dpsi_h -= 2.0 * wp.pi * wp.round((dpsi_h - psi_prev) / (2.0 * wp.pi))

          jnt1 = flex_rodedge_jnt[eadr + h + 1]
          theta1 = float(0.0)
          if jnt1 >= 0:
            p1 = jnt_qposadr[jnt1]
            theta1 = qpos_in[worldid, p1] - qpos0[q0_id, p1]
          c1 = wp.cos(theta1)
          s1 = wp.sin(theta1)

          k1 = flex_bending[b_h + 4]
          k2 = k1 + flex_bending[b_h + 5]
          kt = flex_bending[b_h + 8]
          om0_h = flex_rodhinge_om0_in[worldid, hadr + h]
          w1_0 = om0_h[0] + (plastic_in[worldid, bp_base + 3 * h + 0] if has_bend_plastic else 0.0)
          w2_0 = om0_h[1] + (plastic_in[worldid, bp_base + 3 * h + 1] if has_bend_plastic else 0.0)

          om0_0 = wp.dot(kb_h, u0)
          om0_1 = wp.dot(kb_h, v0)
          dw1_0 = (c0 * om0_0 + s0 * om0_1) - w1_0
          dw2_0 = (-s0 * om0_0 + c0 * om0_1) - w2_0

          om1_0 = wp.dot(kb_h, u1)
          om1_1 = wp.dot(kb_h, v1)
          dw1_1 = (c1 * om1_0 + s1 * om1_1) - w1_0
          dw2_1 = (-s1 * om1_0 + c1 * om1_1) - w2_0

          dtheta_p = plastic_in[worldid, bp_base + 3 * h + 2] if has_bend_plastic else 0.0
          dtheta = theta1 - theta0 + dpsi_h - dtheta_p
          energy += 0.5 * (k1 * (dw1_0 * dw1_0 + dw1_1 * dw1_1) + k2 * (dw2_0 * dw2_0 + dw2_1 * dw2_1)) + kt * dtheta * dtheta

          anc0 = anc1
          t0 = t1
          u0 = u1
          v0 = v1
          theta0 = theta1
          c0 = c1
          s0 = s1

    if not chain_ok:
      energy = float(0.0)
      for h in range(nhinge):
        adr = bendingadr + 1 + ROD_HINGE_SIZE * h
        gv0 = va + int(flex_bending[adr + 0])
        gv1 = va + int(flex_bending[adr + 1])
        gv2 = va + int(flex_bending[adr + 2])
        v3_loc = int(flex_bending[adr + 3])
        if v3_loc < 0:
          ok_fkb, kb = support.rod_hinge_kb(
            flexvert_xpos_in[worldid, gv0],
            flexvert_xpos_in[worldid, gv1],
            flexvert_xpos_in[worldid, gv2],
          )
          if ok_fkb:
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
            energy += _rod_hinge_energy(kb, flex_bending[adr + 4], kb0)
        else:
          prm = support.rod_pair_prm(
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
          energy += _rod_pair_energy(
            flexvert_xpos_in[worldid, gv0],
            flexvert_xpos_in[worldid, gv1],
            flexvert_xpos_in[worldid, gv2],
            flexvert_xpos_in[worldid, va + v3_loc],
            flex_bending[adr + 4],
            flex_bending[adr + 5],
            prm,
          )

    if energy != 0.0:
      wp.atomic_add(energy_out, worldid, wp.vec2(energy, 0.0))

  return kernel


def energy_pos(m: Model, d: Data):
  """Position-dependent energy (potential)."""
  wp.launch(_energy_pos_zero, dim=d.nworld, outputs=[d.energy])

  # init potential energy: -sum_i(body_i.mass * dot(gravity, body_i.pos))
  if not (m.opt.disableflags & DisableBit.GRAVITY):
    wp.launch(
      _energy_pos_gravity(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, m.nbody - 1),
      inputs=[m.opt.gravity, m.body_mass, d.xipos],
      outputs=[d.energy],
    )

  if not (m.opt.disableflags & DisableBit.SPRING):
    # add joint-level springs
    wp.launch(
      _energy_pos_passive_joint(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, m.njnt),
      inputs=[
        m.qpos_spring,
        m.jnt_type,
        m.jnt_qposadr,
        m.jnt_plasticadr,
        m.jnt_stiffness,
        m.jnt_stiffnesspoly,
        d.qpos,
        d.plastic,
      ],
      outputs=[d.energy],
    )

    # add tendon-level springs
    if m.ntendon:
      wp.launch(
        _energy_pos_passive_tendon(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
        dim=(d.nworld, m.ntendon),
        inputs=[
          m.tendon_plasticadr,
          m.tendon_stiffness,
          m.tendon_stiffnesspoly,
          m.tendon_lengthspring,
          d.plastic,
          d.ten_length,
        ],
        outputs=[d.energy],
      )

    # add flex-level edge springs
    wp.launch(
      _energy_pos_passive_flex(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, m.nflexedge),
      inputs=[
        m.flex_interp,
        m.flexedge_length0,
        m.flex_edgestiffness,
        m.flexedge_rigid,
        m.flex_edgeflexid,
        d.flexedge_length,
      ],
      outputs=[d.energy],
    )

    # add 1D discrete elastic rod bending and twist energy
    if m.nflexrodhinge > 0:
      wp.launch(
        _energy_pos_passive_flex_rod(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.qpos0,
          m.jnt_qposadr,
          m.flex_dim,
          m.flex_interp,
          m.flex_vertadr,
          m.flex_vertnum,
          m.flex_edgenum,
          m.flex_bendingadr,
          m.flex_plasticadr,
          m.flex_plasticmode,
          m.flex_vertbodyid,
          m.flex_bending,
          m.flex_rigid,
          m.flex_rod_is_chain,
          m.flex_rod_has_twist,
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
          d.flex_rod_ref_ok,
          d.flex_rod_frame0_loc,
          d.flex_rod_frame0_ref,
          d.flex_rod_tail_loc,
          d.flex_rodhinge_om0,
        ],
        outputs=[d.energy],
      )


@wp.kernel
def _energy_vel_zero(
  # Data out:
  energy_out: wp.array[wp.vec2],
):
  worldid = wp.tid()
  energy_out[worldid][1] = 0.0


@cache_kernel
def _energy_vel_kinetic(nv: int):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def energy_vel_kinetic(
    # Data in:
    qvel_in: wp.array2d[float],
    # In:
    Mqvel: wp.array2d[float],
    # Data out:
    energy_out: wp.array[wp.vec2],
  ):
    worldid = wp.tid()

    qvel_tile = wp.tile_load(qvel_in[worldid], shape=wp.static(nv))
    Mqvel_tile = wp.tile_load(Mqvel[worldid], shape=wp.static(nv))

    # qvel * (M @ qvel)
    qvelMqvel_tile = wp.tile_map(wp.mul, qvel_tile, Mqvel_tile)

    # sum(qvel * (M @ qvel))
    quadratic_tile = wp.tile_reduce(wp.add, qvelMqvel_tile)

    energy_out[worldid][1] = 0.5 * quadratic_tile[0]

  return energy_vel_kinetic


def energy_vel(m: Model, d: Data, mv: Optional[wp.array] = None):
  """Velocity-dependent energy (kinetic)."""
  if m.nv == 0:
    wp.launch(_energy_vel_zero, dim=d.nworld, outputs=[d.energy])
    return

  # kinetic energy: 0.5 * qvel.T @ M @ qvel

  # M * qvel
  if mv is None:
    mv = wp.empty((d.nworld, m.nv), dtype=float)
  support.mul_m(m, d, mv, d.qvel)

  wp.launch_tiled(
    _energy_vel_kinetic(m.nv),
    dim=d.nworld,
    inputs=[d.qvel, mv],
    outputs=[d.energy],
    block_dim=m.block_dim.energy_vel_kinetic,
  )
