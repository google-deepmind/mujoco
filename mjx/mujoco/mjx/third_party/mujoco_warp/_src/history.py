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

from typing import Optional, Tuple, Union

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import sleep
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import CtrlChart
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GainType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import SensorType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import Stage
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


@wp.func
def _history_physical_index(cursor: int, n: int, logical: int) -> int:
  """Convert logical index (0=oldest, n-1=newest) to physical index."""
  return (cursor + 1 + logical) % n


@wp.func
def _history_find_index(
  # In:
  buf: wp.array2d[float],
  worldid: int,
  buf_offset: int,
  n: int,
  cursor: int,
  t: float,
) -> int:
  """Find logical index i such that times[i-1] < t <= times[i].

  Returns 0 if t <= times[oldest], n if t > times[newest].
  Uses circular binary search matching MuJoCo C historyFindIndex.
  """
  times_offset = buf_offset + 2

  oldest_phys = _history_physical_index(cursor, n, 0)
  newest_phys = _history_physical_index(cursor, n, n - 1)
  t_oldest = buf[worldid, times_offset + oldest_phys]
  t_newest = buf[worldid, times_offset + newest_phys]

  # before or at first element
  if t <= t_oldest:
    return 0

  # after last element
  if t > t_newest:
    return n

  # circular binary search: find smallest logical i such that times[phys(i)] >= t
  lo = int(0)
  hi = int(n - 1)
  while hi - lo > 1:
    mid = int((lo + hi) >> 1)
    mid_phys = _history_physical_index(cursor, n, mid)
    if buf[worldid, times_offset + mid_phys] < t:
      lo = mid
    else:
      hi = mid

  return hi


@wp.func
def _history_read_scalar(
  # In:
  buf: wp.array2d[float],
  worldid: int,
  buf_offset: int,
  n: int,
  t: float,
  interp: int,
) -> float:
  """Read a scalar value from history buffer at time t.

  interp: 0=zero-order-hold, 1=linear, 2=cubic (Catmull-Rom spline)
  """
  cursor = int(buf[worldid, buf_offset + 1])
  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + n

  oldest_phys = _history_physical_index(cursor, n, 0)
  newest_phys = _history_physical_index(cursor, n, n - 1)
  t_oldest = buf[worldid, times_offset + oldest_phys]
  t_newest = buf[worldid, times_offset + newest_phys]

  # extrapolate before oldest
  if t <= t_oldest + 1e-6:
    return buf[worldid, values_offset + oldest_phys]

  # extrapolate after newest
  if t >= t_newest - 1e-6:
    return buf[worldid, values_offset + newest_phys]

  # find bracketing index
  i = _history_find_index(buf, worldid, buf_offset, n, cursor, t)
  phys_i = _history_physical_index(cursor, n, i)

  # exact match
  if wp.abs(t - buf[worldid, times_offset + phys_i]) < 1e-6:
    return buf[worldid, values_offset + phys_i]

  phys_lo = _history_physical_index(cursor, n, i - 1)
  phys_hi = phys_i

  # zero-order hold
  if interp == 0:
    return buf[worldid, values_offset + phys_lo]

  dt = buf[worldid, times_offset + phys_hi] - buf[worldid, times_offset + phys_lo]
  alpha = (t - buf[worldid, times_offset + phys_lo]) / dt
  v_lo = buf[worldid, values_offset + phys_lo]
  v_hi = buf[worldid, values_offset + phys_hi]

  # linear interpolation
  if interp == 1:
    return v_lo + alpha * (v_hi - v_lo)

  # cubic spline interpolation (Catmull-Rom)
  alpha2 = alpha * alpha
  alpha3 = alpha2 * alpha
  h00 = 2.0 * alpha3 - 3.0 * alpha2 + 1.0
  h10 = alpha3 - 2.0 * alpha2 + alpha
  h01 = -2.0 * alpha3 + 3.0 * alpha2
  h11 = alpha3 - alpha2

  # finite-differenced Catmull-Rom slopes, 0 at endpoints
  m_lo = 0.0
  if i > 1:
    phys_lo_prev = _history_physical_index(cursor, n, i - 2)
    dt_lo = buf[worldid, times_offset + phys_hi] - buf[worldid, times_offset + phys_lo_prev]
    m_lo = (v_hi - buf[worldid, values_offset + phys_lo_prev]) / dt_lo

  m_hi = 0.0
  if i < n - 1:
    phys_hi_next = _history_physical_index(cursor, n, i + 1)
    dt_hi = buf[worldid, times_offset + phys_hi_next] - buf[worldid, times_offset + phys_lo]
    m_hi = (buf[worldid, values_offset + phys_hi_next] - v_lo) / dt_hi

  return h00 * v_lo + h10 * dt * m_lo + h01 * v_hi + h11 * dt * m_hi


@wp.func
def _history_time_eps(t: float) -> float:
  """Float32 timestamp comparison tolerance, scaling with |t| above 1."""
  return 1.0e-6 * wp.max(1.0, wp.abs(t))


@wp.func
def _history_read_bracket(
  # In:
  buf: wp.array2d[float],
  worldid: int,
  buf_offset: int,
  n: int,
  t: float,
  interp: int,
) -> Tuple[int, int, int, int, float, float, float, float]:
  """Compute physical slot indices and interpolation weights for time t.

  Returns (phys_lo, phys_hi, phys_lo_prev, phys_hi_next, c_lo, c_hi, w_lo, w_hi).
  When phys_hi < 0, the interpolated result is the exact sample at phys_lo.
  """
  cursor = int(buf[worldid, buf_offset + 1])
  times_offset = buf_offset + 2
  eps = _history_time_eps(t)

  oldest_phys = _history_physical_index(cursor, n, 0)
  if t <= buf[worldid, times_offset + oldest_phys] + eps:
    return oldest_phys, -1, -1, -1, 1.0, 0.0, 0.0, 0.0

  newest_phys = _history_physical_index(cursor, n, n - 1)
  if t >= buf[worldid, times_offset + newest_phys] - eps:
    return newest_phys, -1, -1, -1, 1.0, 0.0, 0.0, 0.0

  i = _history_find_index(buf, worldid, buf_offset, n, cursor, t)
  phys_hi = _history_physical_index(cursor, n, i)
  t_hi = buf[worldid, times_offset + phys_hi]
  if wp.abs(t - t_hi) < eps:
    return phys_hi, -1, -1, -1, 1.0, 0.0, 0.0, 0.0

  phys_lo = _history_physical_index(cursor, n, i - 1)
  if interp == 0:
    return phys_lo, -1, -1, -1, 1.0, 0.0, 0.0, 0.0

  t_lo = buf[worldid, times_offset + phys_lo]
  dt = t_hi - t_lo
  alpha = math.safe_div(t - t_lo, dt)
  if interp == 1:
    return phys_lo, phys_hi, -1, -1, 1.0 - alpha, alpha, 0.0, 0.0

  # cubic spline interpolation (Catmull-Rom)
  alpha2 = alpha * alpha
  alpha3 = alpha2 * alpha
  h00 = 2.0 * alpha3 - 3.0 * alpha2 + 1.0
  h10 = alpha3 - 2.0 * alpha2 + alpha
  h01 = -2.0 * alpha3 + 3.0 * alpha2
  h11 = alpha3 - alpha2
  phys_lo_prev = _history_physical_index(cursor, n, i - 2) if i > 1 else -1
  w_lo = math.safe_div(h10 * dt, t_hi - buf[worldid, times_offset + phys_lo_prev]) if phys_lo_prev >= 0 else 0.0
  phys_hi_next = _history_physical_index(cursor, n, i + 1) if i < n - 1 else -1
  w_hi = math.safe_div(h11 * dt, buf[worldid, times_offset + phys_hi_next] - t_lo) if phys_hi_next >= 0 else 0.0
  return phys_lo, phys_hi, phys_lo_prev, phys_hi_next, h00, h01, w_lo, w_hi


@wp.func
def _history_eval_bracket(
  # In:
  buf: wp.array2d[float],
  worldid: int,
  values_offset: int,
  dim: int,
  offset: int,
  phys_lo: int,
  phys_hi: int,
  phys_lo_prev: int,
  phys_hi_next: int,
  c_lo: float,
  c_hi: float,
  w_lo: float,
  w_hi: float,
) -> float:
  """Evaluate one element offset using precomputed bracket indices and weights."""
  v_lo = buf[worldid, values_offset + phys_lo * dim + offset]
  if phys_hi < 0:
    return v_lo
  v_hi = buf[worldid, values_offset + phys_hi * dim + offset]
  val = c_lo * v_lo + c_hi * v_hi
  if phys_lo_prev >= 0:
    val += w_lo * (v_hi - buf[worldid, values_offset + phys_lo_prev * dim + offset])
  if phys_hi_next >= 0:
    val += w_hi * (buf[worldid, values_offset + phys_hi_next * dim + offset] - v_lo)
  return val


@wp.func
def _history_read_vector(
  # In:
  adr: int,
  buf: wp.array2d[float],
  worldid: int,
  buf_offset: int,
  n: int,
  dim: int,
  t: float,
  interp: int,
  # Data out:
  sensordata_out: wp.array2d[float],
) -> int:
  """Read a vector value from history buffer at time t into sensordata.

  Returns 1 on success (value written to sensordata).
  interp: 0=zero-order-hold, 1=linear, 2=cubic (Catmull-Rom spline)
  """
  phys_lo, phys_hi, phys_lo_prev, phys_hi_next, c_lo, c_hi, w_lo, w_hi = _history_read_bracket(
    buf, worldid, buf_offset, n, t, interp
  )
  values_offset = buf_offset + 2 + n
  for d in range(dim):
    sensordata_out[worldid, adr + d] = _history_eval_bracket(
      buf, worldid, values_offset, dim, d, phys_lo, phys_hi, phys_lo_prev, phys_hi_next, c_lo, c_hi, w_lo, w_hi
    )
  return 1


@wp.func
def _history_insert_scalar(
  # In:
  worldid: int,
  buf_offset: int,
  n: int,
  t: float,
  value: float,
  # Out:
  buf_out: wp.array2d[float],
):
  """Insert a scalar value into history buffer at time t."""
  cursor = int(buf_out[worldid, buf_offset + 1])
  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + n

  i = _history_find_index(buf_out, worldid, buf_offset, n, cursor, t)

  # exact match
  if i < n:
    phys_i = _history_physical_index(cursor, n, i)
    if wp.abs(t - buf_out[worldid, times_offset + phys_i]) < 1e-6:
      buf_out[worldid, values_offset + phys_i] = value
      return

  # older than oldest: replace oldest
  if i == 0:
    oldest_phys = _history_physical_index(cursor, n, 0)
    buf_out[worldid, times_offset + oldest_phys] = t
    buf_out[worldid, values_offset + oldest_phys] = value
    return

  # newer than newest: advance cursor
  if i == n:
    cursor = (cursor + 1) % n
    buf_out[worldid, buf_offset + 1] = float(cursor)
    buf_out[worldid, times_offset + cursor] = t
    buf_out[worldid, values_offset + cursor] = value
    return

  # out-of-order: shift [1, i-1] left, insert at i-1
  for j in range(i - 1):
    src_phys = _history_physical_index(cursor, n, j + 1)
    dst_phys = _history_physical_index(cursor, n, j)
    buf_out[worldid, times_offset + dst_phys] = buf_out[worldid, times_offset + src_phys]
    buf_out[worldid, values_offset + dst_phys] = buf_out[worldid, values_offset + src_phys]
  insert_phys = _history_physical_index(cursor, n, i - 1)
  buf_out[worldid, times_offset + insert_phys] = t
  buf_out[worldid, values_offset + insert_phys] = value


@wp.func
def _history_advance_slot(
  # In:
  worldid: int,
  buf_offset: int,
  n: int,
  dim: int,
  t: float,
  # Out:
  buf_out: wp.array2d[float],
) -> int:
  """Advance history buffer cursor/timestamps for time t and return flat value offset."""
  cursor = int(buf_out[worldid, buf_offset + 1])
  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + n

  i = _history_find_index(buf_out, worldid, buf_offset, n, cursor, t)
  slot_phys = -1

  # exact match
  if i < n:
    phys_i = _history_physical_index(cursor, n, i)
    if wp.abs(t - buf_out[worldid, times_offset + phys_i]) < _history_time_eps(t):
      slot_phys = phys_i

  if slot_phys < 0:
    if i == 0:
      # older than oldest: replace oldest
      slot_phys = _history_physical_index(cursor, n, 0)
      buf_out[worldid, times_offset + slot_phys] = t
    elif i == n:
      # newer than newest: advance cursor
      cursor = (cursor + 1) % n
      buf_out[worldid, buf_offset + 1] = float(cursor)
      slot_phys = cursor
      buf_out[worldid, times_offset + slot_phys] = t
    else:
      # out-of-order: shift [1, i-1] left, insert at i-1
      for j in range(i - 1):
        src_phys = _history_physical_index(cursor, n, j + 1)
        dst_phys = _history_physical_index(cursor, n, j)
        buf_out[worldid, times_offset + dst_phys] = buf_out[worldid, times_offset + src_phys]
        for d in range(dim):
          buf_out[worldid, values_offset + dst_phys * dim + d] = buf_out[worldid, values_offset + src_phys * dim + d]
      slot_phys = _history_physical_index(cursor, n, i - 1)
      buf_out[worldid, times_offset + slot_phys] = t

  return values_offset + slot_phys * dim


@wp.func
def _history_insert_vector(
  # In:
  worldid: int,
  buf_offset: int,
  n: int,
  dim: int,
  t: float,
  src: wp.array2d[float],
  src_adr: int,
  # Out:
  buf_out: wp.array2d[float],
):
  """Insert a vector value from src[worldid, src_adr:src_adr+dim] into history buffer at time t."""
  val_offset = _history_advance_slot(worldid, buf_offset, n, dim, t, buf_out)
  for d in range(dim):
    buf_out[worldid, val_offset + d] = src[worldid, src_adr + d]


@wp.kernel
def _read_ctrl_delayed_kernel(
  # Model:
  actuator_ctrladr: wp.array[int],
  actuator_ctrlnum: wp.array[int],
  actuator_history: wp.array2d[wp.vec2i],
  actuator_historyadr: wp.array2d[int],
  actuator_delay: wp.array2d[float],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  ctrl_in: wp.array2d[float],
  # Data out:
  ctrl_out: wp.array2d[float],
):
  """Read delayed ctrl for each actuator."""
  worldid, uid = wp.tid()

  ctrlnum = actuator_ctrlnum[uid]
  if ctrlnum == 0:
    return

  uadr = actuator_ctrladr[uid]
  hist = actuator_history[worldid % actuator_history.shape[0], uid]
  nsample = hist[0]
  delay = actuator_delay[worldid % actuator_delay.shape[0], uid]

  if nsample == 0 or delay == 0.0:
    # no delay: direct copy
    for j in range(ctrlnum):
      ctrl_out[worldid, uadr + j] = ctrl_in[worldid, uadr + j]
  else:
    interp = hist[1]
    buf_offset = actuator_historyadr[worldid % actuator_historyadr.shape[0], uid]
    t = time_in[worldid] - delay
    _history_read_vector(
      uadr,
      history_in,
      worldid,
      buf_offset,
      nsample,
      ctrlnum,
      t,
      interp,
      ctrl_out,
    )


@wp.kernel
def _insert_ctrl_history_kernel(
  # Model:
  actuator_ctrladr: wp.array[int],
  actuator_ctrlnum: wp.array[int],
  actuator_history: wp.array2d[wp.vec2i],
  actuator_historyadr: wp.array2d[int],
  # Data in:
  time_in: wp.array[float],
  ctrl_in: wp.array2d[float],
  # Data out:
  history_out: wp.array2d[float],
):
  """Insert current ctrl into history buffers."""
  worldid, uid = wp.tid()

  ctrlnum = actuator_ctrlnum[uid]
  if ctrlnum == 0:
    return

  hist = actuator_history[worldid % actuator_history.shape[0], uid]
  nsample = hist[0]
  if nsample == 0:
    return

  uadr = actuator_ctrladr[uid]
  buf_offset = actuator_historyadr[worldid % actuator_historyadr.shape[0], uid]
  t = time_in[worldid]
  _history_insert_vector(worldid, buf_offset, nsample, ctrlnum, t, ctrl_in, uadr, history_out)


@wp.func
def interval_due(time_prev: float, period: float, t: float) -> bool:
  # float32 tolerance (capped at 1e-3 * period) matching float64 MuJoCo C on exact-multiple ticks
  eps = wp.min(1.0e-3 * period, 1.0e-6 * wp.max(period, wp.abs(t)))
  return time_prev + period <= t + eps


@wp.func
def _find_sensor_id(nsensor: int, sensor_adr: wp.array[int], elem: int) -> int:
  """Binary search sorted sensor_adr for the sensor containing flat element elem."""
  lo = int(0)
  hi = int(nsensor - 1)
  while lo < hi:
    mid = (lo + hi + 1) >> 1
    if sensor_adr[mid] <= elem:
      lo = mid
    else:
      hi = mid - 1
  return lo


@cache_kernel
def _schedule_sensor_stage_builder(enable_sleep: bool, slept_only: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nbody: int,
    body_mass: wp.array2d[float],
    body_subtreemass: wp.array2d[float],
    jnt_bodyid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_bodyid: wp.array[int],
    cam_mode: wp.array[int],
    cam_bodyid: wp.array[int],
    cam_targetbodyid: wp.array[int],
    light_mode: wp.array[int],
    light_bodyid: wp.array[int],
    light_targetbodyid: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    sensor_type: wp.array[int],
    sensor_objtype: wp.array[int],
    sensor_objid: wp.array[int],
    sensor_reftype: wp.array[int],
    sensor_refid: wp.array[int],
    sensor_history: wp.array2d[wp.vec2i],
    sensor_historyadr: wp.array2d[int],
    sensor_delay: wp.array2d[float],
    sensor_interval: wp.array2d[wp.vec2],
    body_subtreenum: wp.array[int],
    # Data in:
    nbody_awake_in: wp.array[int],
    time_in: wp.array[float],
    history_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    body_awake_in: wp.array2d[int],
    # In:
    world_slept_in: wp.array[bool],
    tree_awake_next_in: wp.array2d[int],
    body_awake_next_in: wp.array2d[int],
    sensor_ids: wp.array[int],
    # Out:
    sensor_compute_out: wp.array2d[bool],
    sensor_active_out: wp.array[int],
  ):
    """Mark stage sensors to evaluate, or plain sensors transitioning from awake to asleep."""
    worldid, idx = wp.tid()
    if wp.static(slept_only):
      if not world_slept_in[worldid]:
        return
    sid = sensor_ids[idx]
    if sensor_type[sid] == SensorType.USER:
      return

    nsample = sensor_history[worldid % sensor_history.shape[0], sid][0]
    if wp.static(slept_only):
      if nsample > 0:
        return

    if nsample <= 0:
      if wp.static(enable_sleep):
        if nbody_awake_in[worldid] < nbody:
          if (
            sleep.sensor_sleep_state(
              body_mass,
              body_subtreemass,
              jnt_bodyid,
              geom_bodyid,
              site_bodyid,
              cam_mode,
              cam_bodyid,
              cam_targetbodyid,
              light_mode,
              light_bodyid,
              light_targetbodyid,
              tendon_treenum,
              tendon_treeid,
              actuator_trntype,
              actuator_trnid,
              sensor_type,
              sensor_objtype,
              sensor_objid,
              sensor_reftype,
              sensor_refid,
              body_subtreenum,
              tree_awake_in,
              body_awake_in,
              worldid,
              sid,
            )
            == SleepState.ASLEEP
          ):
            if wp.static(not slept_only):
              sensor_compute_out[worldid, sid] = False
            return
      if wp.static(slept_only):
        # Refresh only sensors transitioning to ASLEEP so still-awake trees keep t state.
        if (
          sleep.sensor_sleep_state(
            body_mass,
            body_subtreemass,
            jnt_bodyid,
            geom_bodyid,
            site_bodyid,
            cam_mode,
            cam_bodyid,
            cam_targetbodyid,
            light_mode,
            light_bodyid,
            light_targetbodyid,
            tendon_treenum,
            tendon_treeid,
            actuator_trntype,
            actuator_trnid,
            sensor_type,
            sensor_objtype,
            sensor_objid,
            sensor_reftype,
            sensor_refid,
            body_subtreenum,
            tree_awake_next_in,
            body_awake_next_in,
            worldid,
            sid,
          )
          == SleepState.ASLEEP
        ):
          sensor_compute_out[worldid, sid] = True
        return
      sensor_active_out[sid] = 1
      return

    if sensor_delay[worldid % sensor_delay.shape[0], sid] > 0.0:
      sensor_compute_out[worldid, sid] = False
      return

    period = sensor_interval[worldid % sensor_interval.shape[0], sid][0]
    if period > 0.0:
      buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
      if not interval_due(history_in[worldid, buf_offset], period, time_in[worldid]):
        sensor_compute_out[worldid, sid] = False
        return

    sensor_active_out[sid] = 1

  return kernel


@wp.kernel
def _read_sensor_history_kernel(
  # Model:
  nsensor: int,
  sensor_dim: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_delay: wp.array2d[float],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  # In:
  sensor_compute_in: wp.array2d[bool],
  # Data out:
  sensordata_out: wp.array2d[float],
):
  """Coalesced per-element history read for skipped stage sensors."""
  worldid, elem = wp.tid()
  sid = _find_sensor_id(nsensor, sensor_adr, elem)
  if sensor_compute_in[worldid, sid]:
    return

  hist = sensor_history[worldid % sensor_history.shape[0], sid]
  if hist[0] <= 0:
    return
  delay = sensor_delay[worldid % sensor_delay.shape[0], sid]
  query_t = time_in[worldid] - delay if delay > 0.0 else time_in[worldid]
  buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
  phys_lo, phys_hi, phys_lo_prev, phys_hi_next, c_lo, c_hi, w_lo, w_hi = _history_read_bracket(
    history_in, worldid, buf_offset, hist[0], query_t, hist[1]
  )
  sensordata_out[worldid, elem] = _history_eval_bracket(
    history_in,
    worldid,
    buf_offset + 2 + hist[0],
    sensor_dim[sid],
    elem - sensor_adr[sid],
    phys_lo,
    phys_hi,
    phys_lo_prev,
    phys_hi_next,
    c_lo,
    c_hi,
    w_lo,
    w_hi,
  )


@wp.kernel
def _mark_slept_trees_kernel(
  # Data in:
  tree_asleep_in: wp.array2d[int],
  tree_awake_in: wp.array2d[int],
  # Out:
  world_slept_out: wp.array[bool],
  tree_awake_next_out: wp.array2d[int],
):
  """Compute post-sleep tree_awake and mark worlds where at least one tree just slept."""
  worldid, treeid = wp.tid()
  is_awake = int(tree_asleep_in[worldid, treeid] < 0)
  tree_awake_next_out[worldid, treeid] = is_awake
  if is_awake == 0 and tree_awake_in[worldid, treeid] != 0:
    world_slept_out[worldid] = True


@wp.kernel
def _mark_slept_bodies_kernel(
  # Model:
  body_treeid: wp.array[int],
  # Data in:
  tree_asleep_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # Out:
  body_awake_next_out: wp.array2d[int],
):
  """Compute post-sleep body_awake before update_sleep commits the transition."""
  worldid, bodyid = wp.tid()
  tree = body_treeid[bodyid]
  if tree < 0:
    body_awake_next_out[worldid, bodyid] = body_awake_in[worldid, bodyid]
  else:
    body_awake_next_out[worldid, bodyid] = SleepState.AWAKE if tree_asleep_in[worldid, tree] < 0 else SleepState.ASLEEP


@wp.kernel
def _schedule_delayed_sensors_rk4_kernel(
  # Model:
  sensor_type: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_delay: wp.array2d[float],
  sensor_interval: wp.array2d[wp.vec2],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  # Out:
  sensor_compute_out: wp.array2d[bool],
  sensor_active_out: wp.array[int],
):
  """Mark due delayed sensors to pre-evaluate at RK4 stage 0."""
  worldid, sid = wp.tid()
  if sensor_type[sid] == SensorType.USER:
    return

  nsample = sensor_history[worldid % sensor_history.shape[0], sid][0]
  if nsample <= 0:
    return

  delay = sensor_delay[worldid % sensor_delay.shape[0], sid]
  if delay <= 0.0:
    return

  period = sensor_interval[worldid % sensor_interval.shape[0], sid][0]
  if period > 0.0:
    buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
    if not interval_due(history_in[worldid, buf_offset], period, time_in[worldid]):
      return

  sensor_compute_out[worldid, sid] = True
  sensor_active_out[sid] = 1


@wp.kernel
def _advance_sensor_history_kernel(
  # Model:
  sensor_type: wp.array[int],
  sensor_dim: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_delay: wp.array2d[float],
  sensor_interval: wp.array2d[wp.vec2],
  # Data in:
  time_in: wp.array[float],
  sensordata_in: wp.array2d[float],
  # In:
  sensordata_delay_in: wp.array2d[float],
  # Data out:
  history_out: wp.array2d[float],
  # Out:
  sensor_compute_out: wp.array2d[bool],
  sensor_active_out: wp.array[int],
  slot_adr_out: wp.array2d[int],
):
  """Advance due sensor history slots, copying cached values or scheduling delayed evaluation."""
  worldid, sid = wp.tid()
  nsample = sensor_history[worldid % sensor_history.shape[0], sid][0]
  if nsample <= 0:
    return

  buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
  period = sensor_interval[worldid % sensor_interval.shape[0], sid][0]
  t = time_in[worldid]

  if period > 0.0:
    time_prev = history_out[worldid, buf_offset]
    if not interval_due(time_prev, period, t):
      return
    history_out[worldid, buf_offset] = time_prev + period

  dim = sensor_dim[sid]
  val_offset = _history_advance_slot(worldid, buf_offset, nsample, dim, t, history_out)
  delay = sensor_delay[worldid % sensor_delay.shape[0], sid]
  adr = sensor_adr[sid]
  # TODO(team): investigate coalesced per-element copies for high-rate wide sensors
  if delay <= 0.0 or sensor_type[sid] == SensorType.USER:
    for k in range(dim):
      history_out[worldid, val_offset + k] = sensordata_in[worldid, adr + k]
  elif sensordata_delay_in.shape[0] > 0:
    for k in range(dim):
      history_out[worldid, val_offset + k] = sensordata_delay_in[worldid, adr + k]
  else:
    sensor_compute_out[worldid, sid] = True
    sensor_active_out[sid] = 1
    slot_adr_out[worldid, sid] = val_offset


@wp.kernel
def _reset_actuator_history_kernel(
  # Model:
  opt_timestep: wp.array[float],
  actuator_gaintype: wp.array[int],
  actuator_ctrlnum: wp.array[int],
  actuator_ctrlspec: wp.array[int],
  actuator_history: wp.array2d[wp.vec2i],
  actuator_historyadr: wp.array2d[int],
  # In:
  reset_in: wp.array[bool],
  # Data out:
  history_out: wp.array2d[float],
):
  """Reset actuator history buffers to initial state matching MuJoCo C."""
  worldid, uid = wp.tid()
  if reset_in.shape[0] > 0 and not reset_in[worldid]:
    return

  nsample = actuator_history[worldid % actuator_history.shape[0], uid][0]
  if nsample <= 0:
    return

  dt = opt_timestep[worldid % opt_timestep.shape[0]]
  dim = actuator_ctrlnum[uid]

  buf_offset = actuator_historyadr[worldid % actuator_historyadr.shape[0], uid]
  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + nsample

  # user slot
  history_out[worldid, buf_offset] = 0.0
  # cursor points to newest (logical index nsample - 1)
  history_out[worldid, buf_offset + 1] = float(nsample - 1)

  for j in range(nsample):
    history_out[worldid, times_offset + j] = -float(nsample - j) * dt

  total_vals = nsample * dim
  for k in range(total_vals):
    history_out[worldid, values_offset + k] = 0.0

  if actuator_gaintype[uid] == GainType.SO3 and actuator_ctrlspec[uid] == CtrlChart.QUAT:
    for j in range(nsample):
      history_out[worldid, values_offset + 4 * j] = 1.0


@wp.kernel
def _reset_sensor_history_kernel(
  # Model:
  opt_timestep: wp.array[float],
  sensor_dim: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_interval: wp.array2d[wp.vec2],
  # In:
  reset_in: wp.array[bool],
  # Data out:
  history_out: wp.array2d[float],
):
  """Reset sensor history buffers to initial state matching MuJoCo C."""
  worldid, sid = wp.tid()
  if reset_in.shape[0] > 0 and not reset_in[worldid]:
    return

  nsample = sensor_history[worldid % sensor_history.shape[0], sid][0]
  if nsample <= 0:
    return

  dt = opt_timestep[worldid % opt_timestep.shape[0]]
  dim = sensor_dim[sid]
  interval_val = sensor_interval[worldid % sensor_interval.shape[0], sid]
  period = interval_val[0]
  phase = interval_val[1]

  buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + nsample

  # user slot: last compute time (phase=0 means -period, i.e. first compute at t=0)
  t0 = phase if phase != 0.0 else -period
  if period > 0.0:
    history_out[worldid, buf_offset] = t0
  else:
    history_out[worldid, buf_offset] = -dt

  # cursor points to newest (logical index nsample - 1)
  history_out[worldid, buf_offset + 1] = float(nsample - 1)

  # timestamps
  if period > 0.0:
    if dt <= 0.0:
      for j in range(nsample):
        history_out[worldid, times_offset + j] = t0 - float(nsample - 1 - j) * period
    elif period <= dt:
      offset = nsample if phase == 0.0 else nsample - 1
      for j in range(nsample):
        history_out[worldid, times_offset + j] = -float(offset - j) * dt
    else:
      # relative near-integer snap and k >= next_k clamp are floating-point safety nets
      inv_dt = 1.0 / dt
      next_k = float(0.0)
      for j in range(nsample - 1, -1, -1):
        r = (t0 - float(nsample - 1 - j) * period) * inv_dt
        r_round = wp.floor(r + 0.5)
        if wp.abs(r - r_round) <= 1.0e-6 * wp.max(1.0, wp.abs(r)):
          r = r_round
        k = wp.ceil(r)
        if j < nsample - 1 and k >= next_k:
          k = next_k - 1.0
        history_out[worldid, times_offset + j] = k * dt
        next_k = k
  else:
    for j in range(nsample):
      history_out[worldid, times_offset + j] = -float(nsample - j) * dt

  # clear values
  total_vals = nsample * dim
  for k in range(total_vals):
    history_out[worldid, values_offset + k] = 0.0


def reset_history(
  m: Model,
  d: Data,
  reset: Optional[wp.array] = None,
):
  """Reset all delay and history buffers to reference initial state matching MuJoCo C."""
  if m.nhistory == 0:
    return

  reset_in = reset if reset is not None else wp.empty(0, dtype=bool)

  wp.launch(
    _reset_actuator_history_kernel,
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.opt.timestep,
      m.actuator_gaintype,
      m.actuator_ctrlnum,
      m.actuator_ctrlspec,
      m.actuator_history,
      m.actuator_historyadr,
      reset_in,
    ],
    outputs=[d.history],
  )

  wp.launch(
    _reset_sensor_history_kernel,
    dim=(d.nworld, m.nsensor),
    inputs=[
      m.opt.timestep,
      m.sensor_dim,
      m.sensor_history,
      m.sensor_historyadr,
      m.sensor_interval,
      reset_in,
    ],
    outputs=[d.history],
  )


def read_ctrl_delayed(m: Model, d: Data, ctrl: wp.array2d[float]):
  """Read delayed ctrl values for all actuators."""
  if m.nhistory == 0:
    wp.copy(ctrl, d.ctrl)
    return

  wp.launch(
    _read_ctrl_delayed_kernel,
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.actuator_ctrladr,
      m.actuator_ctrlnum,
      m.actuator_history,
      m.actuator_historyadr,
      m.actuator_delay,
      d.time,
      d.history,
      d.ctrl,
    ],
    outputs=[ctrl],
  )


def insert_ctrl_history(m: Model, d: Data):
  """Insert current ctrl values into history buffers."""
  if m.nhistory == 0 or m.nactuator == 0:
    return

  wp.launch(
    _insert_ctrl_history_kernel,
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.actuator_ctrladr,
      m.actuator_ctrlnum,
      m.actuator_history,
      m.actuator_historyadr,
      d.time,
      d.ctrl,
    ],
    outputs=[d.history],
  )


def _launch_schedule_stage(
  m: Model,
  d: Data,
  sensor_stage_adr: wp.array,
  enable_sleep: bool,
  slept_only: bool,
  world_slept: wp.array,
  tree_awake_next: wp.array,
  body_awake_next: wp.array,
  sensor_compute: wp.array,
  sensor_active: wp.array,
):
  """Launch the shared sensor-stage scheduling kernel."""
  wp.launch(
    _schedule_sensor_stage_builder(enable_sleep, slept_only),
    dim=(d.nworld, sensor_stage_adr.size),
    inputs=[
      m.nbody,
      m.body_mass,
      m.body_subtreemass,
      m.jnt_bodyid,
      m.geom_bodyid,
      m.site_bodyid,
      m.cam_mode,
      m.cam_bodyid,
      m.cam_targetbodyid,
      m.light_mode,
      m.light_bodyid,
      m.light_targetbodyid,
      m.tendon_treenum,
      m.tendon_treeid,
      m.actuator_trntype,
      m.actuator_trnid,
      m.sensor_type,
      m.sensor_objtype,
      m.sensor_objid,
      m.sensor_reftype,
      m.sensor_refid,
      m.sensor_history,
      m.sensor_historyadr,
      m.sensor_delay,
      m.sensor_interval,
      m.body_subtreenum,
      d.nbody_awake,
      d.time,
      d.history,
      d.tree_awake,
      d.body_awake,
      world_slept,
      tree_awake_next,
      body_awake_next,
      sensor_stage_adr,
    ],
    outputs=[sensor_compute, sensor_active],
  )


def schedule_sensor_stage(
  m: Model,
  d: Data,
  sensor_stage_adr: wp.array,
  stage_has_history: bool,
) -> Tuple[wp.array2d[bool], wp.array[int]]:
  """Schedule stage sensors (history and sleep), reading history for skipped sensors."""
  sensor_compute = wp.full((d.nworld, m.nsensor), True, dtype=bool)
  sensor_active = wp.zeros(m.nsensor, dtype=int)
  _launch_schedule_stage(
    m,
    d,
    sensor_stage_adr,
    bool(m.opt.enableflags & EnableBit.SLEEP),
    False,
    wp.empty(0, dtype=bool),
    d.tree_awake,
    d.body_awake,
    sensor_compute,
    sensor_active,
  )
  if stage_has_history:
    wp.launch(
      _read_sensor_history_kernel,
      dim=(d.nworld, m.nsensordata),
      inputs=[
        m.nsensor,
        m.sensor_dim,
        m.sensor_adr,
        m.sensor_history,
        m.sensor_historyadr,
        m.sensor_delay,
        d.time,
        d.history,
        sensor_compute,
      ],
      outputs=[d.sensordata],
    )
  return sensor_compute, sensor_active


def schedule_slept_sensors(
  m: Model,
  d: Data,
  world_slept: wp.array,
  tree_awake_next: wp.array,
  body_awake_next: wp.array,
  sensor_compute: wp.array,
  empty_active: wp.array,
):
  """Populate pre-allocated sensor_compute for plain vel/acc sensors transitioning to asleep."""
  world_slept.zero_()
  sensor_compute.zero_()
  wp.launch(
    _mark_slept_trees_kernel,
    dim=(d.nworld, m.ntree),
    inputs=[d.tree_asleep, d.tree_awake],
    outputs=[world_slept, tree_awake_next],
  )
  wp.launch(
    _mark_slept_bodies_kernel,
    dim=(d.nworld, m.nbody),
    inputs=[m.body_treeid, d.tree_asleep, d.body_awake],
    outputs=[body_awake_next],
  )
  for stage, stage_adr in ((Stage.VEL, m.sensor_stage_vel_adr), (Stage.ACC, m.sensor_stage_acc_adr)):
    if m.sensor_plain_stages & (1 << int(stage)):
      _launch_schedule_stage(
        m, d, stage_adr, True, True, world_slept, tree_awake_next, body_awake_next, sensor_compute, empty_active
      )


def schedule_delayed_sensors_rk4(m: Model, d: Data) -> Tuple[wp.array2d[bool], wp.array[int]]:
  """Return compute mask and active flags for due delayed sensors at RK4 stage 0."""
  sensor_compute = wp.zeros((d.nworld, m.nsensor), dtype=bool)
  sensor_active = wp.zeros(m.nsensor, dtype=int)
  wp.launch(
    _schedule_delayed_sensors_rk4_kernel,
    dim=(d.nworld, m.nsensor),
    inputs=[
      m.sensor_type,
      m.sensor_history,
      m.sensor_historyadr,
      m.sensor_delay,
      m.sensor_interval,
      d.time,
      d.history,
    ],
    outputs=[sensor_compute, sensor_active],
  )
  return sensor_compute, sensor_active


def advance_sensor_history_schedule(
  m: Model,
  d: Data,
  sensordata_delay: Optional[wp.array] = None,
) -> Tuple[wp.array2d[bool], wp.array[int], wp.array2d[int]]:
  """Advance due sensor history slots and return delayed mask, active flags, and slot offsets."""
  need_delay = m.has_sensor_delay and sensordata_delay is None
  sensor_compute = wp.zeros((d.nworld, m.nsensor), dtype=bool) if need_delay else wp.empty((0, 0), dtype=bool)
  sensor_active = wp.zeros(m.nsensor, dtype=int) if need_delay else wp.empty(0, dtype=int)
  slot_adr = wp.empty((d.nworld, m.nsensor), dtype=int) if need_delay else wp.empty((0, 0), dtype=int)
  wp.launch(
    _advance_sensor_history_kernel,
    dim=(d.nworld, m.nsensor),
    inputs=[
      m.sensor_type,
      m.sensor_dim,
      m.sensor_adr,
      m.sensor_history,
      m.sensor_historyadr,
      m.sensor_delay,
      m.sensor_interval,
      d.time,
      d.sensordata,
      sensordata_delay if sensordata_delay is not None else wp.empty((0, 0), dtype=float),
    ],
    outputs=[d.history, sensor_compute, sensor_active, slot_adr],
  )
  return sensor_compute, sensor_active, slot_adr


@wp.kernel
def _read_ctrl_kernel(
  # Model:
  actuator_ctrladr: wp.array[int],
  actuator_ctrlnum: wp.array[int],
  actuator_history: wp.array2d[wp.vec2i],
  actuator_historyadr: wp.array2d[int],
  actuator_delay: wp.array2d[float],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  ctrl_in: wp.array2d[float],
  # In:
  uid: int,
  interp: int,
  # Out:
  result_out: wp.array2d[float],
):
  """Read delayed ctrl for 1 actuator across all worlds."""
  worldid = wp.tid()

  hist = actuator_history[worldid % actuator_history.shape[0], uid]
  nsample = hist[0]
  dim = actuator_ctrlnum[uid]
  adr = actuator_ctrladr[uid]

  if nsample == 0:
    for i in range(dim):
      result_out[worldid, i] = ctrl_in[worldid, adr + i]
  else:
    interp_val = interp
    if interp_val < 0:
      interp_val = hist[1]
    delay = actuator_delay[worldid % actuator_delay.shape[0], uid]
    buf_offset = actuator_historyadr[worldid % actuator_historyadr.shape[0], uid]
    t = time_in[worldid] - delay
    _history_read_vector(
      0,  # write to result_out starting at index 0
      history_in,
      worldid,
      buf_offset,
      nsample,
      dim,
      t,
      interp_val,
      result_out,
    )


def read_ctrl(
  m: Model,
  d: Data,
  ctrlid: int,
  time: wp.array[float],
  interp: int,
  result: wp.array,
):
  """Read delayed ctrl for 1 actuator across all worlds.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    ctrlid: actuator index.
    time: query time per world (nworld,).
    interp: interpolation mode (-1=model default, 0=ZOH, 1=linear, 2=cubic).
    result: output buffer (nworld, dim) or (nworld,) if dim == 1.
  """
  result_out = result.reshape((d.nworld, 1)) if result.ndim == 1 else result
  wp.launch(
    _read_ctrl_kernel,
    dim=(d.nworld,),
    inputs=[
      m.actuator_ctrladr,
      m.actuator_ctrlnum,
      m.actuator_history,
      m.actuator_historyadr,
      m.actuator_delay,
      time,
      d.history,
      d.ctrl,
      ctrlid,
      interp,
    ],
    outputs=[result_out],
  )


@wp.kernel
def _read_sensor_kernel(
  # Model:
  sensor_dim: wp.array[int],
  sensor_adr: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_delay: wp.array2d[float],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  sensordata_in: wp.array2d[float],
  # In:
  sid: int,
  interp: int,
  # Out:
  result_out: wp.array2d[float],
):
  """Read delayed sensor for 1 sensor across all worlds."""
  worldid = wp.tid()

  hist = sensor_history[worldid % sensor_history.shape[0], sid]
  nsample = hist[0]
  dim = sensor_dim[sid]
  adr = sensor_adr[sid]

  if nsample == 0:
    for i in range(dim):
      result_out[worldid, i] = sensordata_in[worldid, adr + i]
  else:
    interp_val = interp
    if interp_val < 0:
      interp_val = hist[1]
    delay = sensor_delay[worldid % sensor_delay.shape[0], sid]
    buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
    t = time_in[worldid] - delay
    _history_read_vector(
      0,  # write to result_out starting at index 0 (not global sensor adr)
      history_in,
      worldid,
      buf_offset,
      nsample,
      dim,
      t,
      interp_val,
      result_out,
    )


def read_sensor(
  m: Model,
  d: Data,
  sensorid: int,
  time: wp.array[float],
  interp: int,
  result: wp.array2d[float],
):
  """Read delayed sensor for 1 sensor across all worlds.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    sensorid: sensor index.
    time: query time per world (nworld,).
    interp: interpolation mode (-1=model default, 0=ZOH, 1=linear, 2=cubic).
    result: output buffer (nworld, dim).
  """
  wp.launch(
    _read_sensor_kernel,
    dim=(d.nworld,),
    inputs=[
      m.sensor_dim,
      m.sensor_adr,
      m.sensor_history,
      m.sensor_historyadr,
      m.sensor_delay,
      time,
      d.history,
      d.sensordata,
      sensorid,
      interp,
    ],
    outputs=[result],
  )


@wp.kernel
def _init_ctrl_history_kernel(
  # Model:
  actuator_ctrlnum: wp.array[int],
  actuator_history: wp.array2d[wp.vec2i],
  actuator_historyadr: wp.array2d[int],
  # In:
  ctrlid: int,
  times: wp.array[float],
  values: wp.array2d[float],
  has_times: int,
  # Data out:
  history_out: wp.array2d[float],
):
  """Initialize history buffer for 1 actuator across all worlds."""
  worldid = wp.tid()

  nsample = actuator_history[worldid % actuator_history.shape[0], ctrlid][0]
  dim = actuator_ctrlnum[ctrlid]
  buf_offset = actuator_historyadr[worldid % actuator_historyadr.shape[0], ctrlid]

  # preserve user slot
  user = history_out[worldid, buf_offset]

  # new times: cursor = nsample - 1 (samples in order, newest at index nsample-1)
  # existing times: preserve circular cursor
  cursor = nsample - 1
  if has_times == 0:
    buf_cursor = int(history_out[worldid, buf_offset + 1])
    if buf_cursor >= 0 and buf_cursor < nsample:
      cursor = buf_cursor
  history_out[worldid, buf_offset + 1] = float(cursor)

  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + nsample

  for i in range(nsample):
    phys = _history_physical_index(cursor, nsample, i)
    if has_times != 0:
      history_out[worldid, times_offset + phys] = times[i]
    for j in range(dim):
      history_out[worldid, values_offset + phys * dim + j] = values[worldid, i * dim + j]

  # restore user slot
  history_out[worldid, buf_offset] = user


def init_ctrl_history(
  m: Model,
  d: Data,
  ctrlid: int,
  times: Optional[wp.array],
  values: wp.array2d[float],
):
  """Initialize history buffer for 1 actuator across all worlds.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    ctrlid: actuator index.
    times: timestamps or None (nsample,).
    values: ctrl values (nworld, nsample * dim) or (nworld, nsample, dim).

  Raises:
    ValueError: If times are not strictly increasing.
  """
  if ctrlid < 0 or ctrlid >= m.nactuator:
    raise ValueError(f"ctrlid ({ctrlid}) must be in [0, {m.nactuator})")

  nsample = int(m.actuator_history.numpy()[0, ctrlid][0])
  if nsample == 0:
    raise ValueError(f"actuator {ctrlid} has no history buffer allocated")

  dim = int(m.actuator_ctrlnum.numpy()[ctrlid])
  if times is not None and times.shape != (nsample,):
    raise ValueError(f"times must have shape ({nsample},), got {times.shape}")

  expected_val_shape = (d.nworld, nsample * dim)
  if values.ndim == 3 and values.shape == (d.nworld, nsample, dim):
    values = values.reshape(expected_val_shape)
  elif values.shape != expected_val_shape:
    raise ValueError(f"values must have shape {expected_val_shape}, got {values.shape}")

  has_times = 0 if times is None else 1
  if times is not None:
    t_np = times.numpy()
    for i in range(len(t_np) - 1):
      if t_np[i + 1] - t_np[i] < MJ_MINVAL:
        raise ValueError(f"times must be strictly increasing, got times[{i}]={t_np[i]} >= times[{i + 1}]={t_np[i + 1]}")
  if times is None:
    times = wp.empty(0, dtype=float)

  wp.launch(
    _init_ctrl_history_kernel,
    dim=(d.nworld,),
    inputs=[
      m.actuator_ctrlnum,
      m.actuator_history,
      m.actuator_historyadr,
      ctrlid,
      times,
      values,
      has_times,
    ],
    outputs=[d.history],
  )


@wp.kernel
def _init_sensor_history_kernel(
  # Model:
  sensor_dim: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  # In:
  sensorid: int,
  times: wp.array[float],
  values: wp.array2d[float],
  phase: wp.array[float],
  has_phase: int,
  has_times: int,
  # Data out:
  history_out: wp.array2d[float],
):
  """Initialize history buffer for 1 sensor across all worlds."""
  worldid = wp.tid()

  nsample = sensor_history[worldid % sensor_history.shape[0], sensorid][0]
  dim = sensor_dim[sensorid]
  buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sensorid]

  # set user slot (phase = last computation time for interval sensors) if provided
  if has_phase != 0:
    history_out[worldid, buf_offset] = phase[worldid]

  # new times: cursor = nsample - 1 (samples in order, newest at index nsample-1)
  # existing times: preserve circular cursor
  cursor = nsample - 1
  if has_times == 0:
    buf_cursor = int(history_out[worldid, buf_offset + 1])
    if buf_cursor >= 0 and buf_cursor < nsample:
      cursor = buf_cursor
  history_out[worldid, buf_offset + 1] = float(cursor)

  times_offset = buf_offset + 2
  values_offset = buf_offset + 2 + nsample

  for i in range(nsample):
    phys = _history_physical_index(cursor, nsample, i)
    if has_times != 0:
      history_out[worldid, times_offset + phys] = times[i]
    for j in range(dim):
      history_out[worldid, values_offset + phys * dim + j] = values[worldid, i * dim + j]


def init_sensor_history(
  m: Model,
  d: Data,
  sensorid: int,
  times: Optional[wp.array],
  values: wp.array2d[float],
  phase: Optional[Union[float, wp.array]] = None,
):
  """Initialize history buffer for 1 sensor across all worlds.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    sensorid: sensor index.
    times: timestamps or None (nsample,).
    values: sensor values (nworld, nsample * dim).
    phase: user slot value per world (nworld,) or scalar float. If None,
      preserves the existing user slot in the buffer.

  Raises:
    ValueError: If times are not strictly increasing.
  """
  if sensorid < 0 or sensorid >= m.nsensor:
    raise ValueError(f"sensorid ({sensorid}) must be in [0, {m.nsensor})")

  nsample = int(m.sensor_history.numpy()[0, sensorid][0])
  if nsample == 0:
    raise ValueError(f"sensor {sensorid} has no history buffer allocated")

  dim = int(m.sensor_dim.numpy()[sensorid])
  if times is not None and times.shape != (nsample,):
    raise ValueError(f"times must have shape ({nsample},), got {times.shape}")

  expected_val_shape = (d.nworld, nsample * dim)
  if values.shape != expected_val_shape:
    raise ValueError(f"values must have shape {expected_val_shape}, got {values.shape}")

  has_times = 0 if times is None else 1
  if times is not None:
    t_np = times.numpy()
    for i in range(len(t_np) - 1):
      if t_np[i + 1] - t_np[i] < MJ_MINVAL:
        raise ValueError(f"times must be strictly increasing, got times[{i}]={t_np[i]} >= times[{i + 1}]={t_np[i + 1]}")
  if times is None:
    times = wp.empty(0, dtype=float)

  if phase is None:
    has_phase = 0
    phase_arr = wp.empty(0, dtype=float)
  elif isinstance(phase, wp.array):
    if phase.shape != (d.nworld,):
      raise ValueError(f"phase array must have shape ({d.nworld},), got {phase.shape}")
    has_phase = 1
    phase_arr = phase
  else:
    has_phase = 1
    phase_arr = wp.full(d.nworld, float(phase), dtype=float)

  wp.launch(
    _init_sensor_history_kernel,
    dim=(d.nworld,),
    inputs=[
      m.sensor_dim,
      m.sensor_history,
      m.sensor_historyadr,
      sensorid,
      times,
      values,
      phase_arr,
      has_phase,
      has_times,
    ],
    outputs=[d.history],
  )
