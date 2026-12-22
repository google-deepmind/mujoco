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
"""CPU vs. MJWarp flex benchmark reproducing ../references/mjwarp.md.

Measures 1000-step rollouts from qpos0 across all flex XML scenes under
model/flex/ and model/plastic/, comparing single-core C MuJoCo (float64) against
mujoco_warp (float32) at nworld=1 and nworld=64.
"""

from collections.abc import Sequence
import gc
import importlib
import json
import os
import pathlib
import time
from typing import Any

from absl import app
from absl import flags
import mujoco
import numpy as np

# Keep symlink path in runfiles intact (do not call .resolve()).
_DEFAULT_ROOT = pathlib.Path(__file__).absolute().parents[4]

_BACKEND = flags.DEFINE_enum(
    'backend', 'both', ['both', 'cpu', 'gpu'], 'Backends to benchmark.'
)
_MUJOCO_ROOT = flags.DEFINE_string(
    'mujoco_root',
    str(_DEFAULT_ROOT),
    'Root directory containing model/flex/ and model/plastic/.',
)
_SCENES = flags.DEFINE_list(
    'scenes', None, 'Optional subset of scene names (e.g. belt.xml,cable.xml).'
)
_STEPS = flags.DEFINE_integer('steps', 1000, 'Rollout steps from qpos0.')
_NWORLD_BATCH = flags.DEFINE_integer(
    'nworld_batch', 64, 'Batch world count for throughput timing.'
)
_SOLVER_OVERRIDE = flags.DEFINE_enum(
    'solver_override',
    'none',
    ['none', 'CG', 'Newton'],
    'Optional solver override applied after XML load.',
)
_NCONMAX = flags.DEFINE_integer('nconmax', 16384, 'Per-world nconmax.')
_NCCDMAX = flags.DEFINE_integer(
    'nccdmax', 16384, 'Per-world nccdmax (used when IPC is enabled).'
)
_NJMAX = flags.DEFINE_integer('njmax', 16384, 'Per-world njmax.')
_NJMAX_NNZ = flags.DEFINE_integer('njmax_nnz', 1048576, 'Per-world njmax_nnz.')
_REMAP_FLEX_IPC = flags.DEFINE_bool(
    'remap_flex_ipc',
    False,
    'Remap models where every flex has flex_ipc=1 to legacy mjENBL_IPC.',
)

# Heavy scenes pinned to distinct shards first for balanced multi-shard runs.
_PINNED_HEAVY = (
    'poncho_edgeequality.xml',
    'poncho.xml',
    'bag.xml',
    'drape.xml',
    'model/plastic/clay.xml',
    'model/plastic/paper.xml',
    'gripper.xml',
    'bag_hoop.xml',
    'model/plastic/foil.xml',
    'floppy.xml',
    'model/plastic/roller.xml',
    'basket.xml',
    'model/plastic/cable_knot.xml',
    'sphere_full.xml',
    'model/plastic/paperclip.xml',
    'model/plastic/torsion.xml',
)


def _discover_scenes(root: pathlib.Path) -> list[tuple[str, pathlib.Path]]:
  flex_dir = root / 'model' / 'flex'
  flex_xmls = sorted(
      p for p in flex_dir.rglob('*.xml') if 'asset' not in p.parts
  )
  scenes = [(p.relative_to(flex_dir).as_posix(), p) for p in flex_xmls]
  plastic_dir = root / 'model' / 'plastic'
  if plastic_dir.is_dir():
    plastic_xmls = sorted(
        p for p in plastic_dir.rglob('*.xml') if 'asset' not in p.parts
    )
    scenes.extend(
        (f'model/plastic/{p.relative_to(plastic_dir).as_posix()}', p)
        for p in plastic_xmls
    )
  return scenes


def _shard_scenes(
    scenes: list[tuple[str, pathlib.Path]], shard_idx: int, total_shards: int
) -> list[tuple[str, pathlib.Path]]:
  """Assigns scenes across shards with heavy scenes spread evenly."""
  if total_shards <= 1:
    return scenes
  buckets: list[list[tuple[str, pathlib.Path]]] = [
      [] for _ in range(total_shards)
  ]
  by_name = dict(scenes)
  assigned: set[str] = set()
  for i, name in enumerate(_PINNED_HEAVY):
    if name in by_name:
      buckets[i % total_shards].append((name, by_name[name]))
      assigned.add(name)
  rem = [item for item in scenes if item[0] not in assigned]
  for k, item in enumerate(rem):
    buckets[(total_shards - 1 - (k % total_shards)) % total_shards].append(item)
  return buckets[shard_idx]


def _group_name(mjm: mujoco.MjModel) -> str:
  """Returns the solver/integrator category name for mjm."""
  sol = int(mjm.opt.solver)
  integ = int(mjm.opt.integrator)
  if sol == int(mujoco.mjtSolver.mjSOL_NEWTON) and integ == int(
      mujoco.mjtIntegrator.mjINT_DISCRETE
  ):
    return 'newton_discrete'
  if sol == int(mujoco.mjtSolver.mjSOL_CG) and integ == int(
      mujoco.mjtIntegrator.mjINT_DISCRETE
  ):
    return 'cg_discrete'
  if sol == int(mujoco.mjtSolver.mjSOL_NEWTON) and integ == int(
      mujoco.mjtIntegrator.mjINT_EULER
  ):
    return 'newton_euler'
  if sol == int(mujoco.mjtSolver.mjSOL_CG) and integ == int(
      mujoco.mjtIntegrator.mjINT_EULER
  ):
    return 'cg_euler'
  if sol == int(mujoco.mjtSolver.mjSOL_CG) and integ == int(
      mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  ):
    return 'cg_implicitfast'
  return f'solver{sol}_integ{integ}'


_BAD_STATE_WARNINGS = (
    mujoco.mjtWarning.mjWARN_BADQPOS,
    mujoco.mjtWarning.mjWARN_BADQVEL,
    mujoco.mjtWarning.mjWARN_BADQACC,
)


def _bench_cpu(mjm: mujoco.MjModel, nsteps: int) -> dict[str, Any]:
  """Measures single-core C MuJoCo ms/step and active-contact fraction."""
  mjd = mujoco.MjData(mjm)
  mujoco.mj_step(mjm, mjd, 5)
  mujoco.mj_resetData(mjm, mjd)
  t0 = time.perf_counter()
  mujoco.mj_step(mjm, mjd, nsteps)
  c_ms = (time.perf_counter() - t0) * 1000.0 / nsteps

  mujoco.mj_resetData(mjm, mjd)
  con_steps = 0
  cap_steps = 0
  niter_sum = 0
  has_nan = False
  max_it = int(mjm.opt.iterations)
  tail_start = max(0, nsteps - max(1, nsteps // 10))
  tail_max_qvel = 0.0
  for step in range(nsteps):
    mujoco.mj_step(mjm, mjd)
    if mjd.ncon > 0:
      con_steps += 1
    nisland = max(1, int(mjd.nisland))
    step_it = int(np.max(mjd.solver_niter[:nisland]))
    niter_sum += step_it
    if step_it >= max_it > 0:
      cap_steps += 1
    # Default auto-reset restores finite state before mj_step returns, so check
    # MuJoCo warning counters alongside qacc finiteness.
    if any(
        mjd.warning[w].number > 0 for w in _BAD_STATE_WARNINGS
    ) or not np.all(np.isfinite(mjd.qacc)):
      has_nan = True
      break
    if step >= tail_start:
      tail_max_qvel = max(tail_max_qvel, float(np.max(np.abs(mjd.qvel))))
  end_max_qvel = (
      float(np.max(np.abs(mjd.qvel))) if not has_nan else float('nan')
  )
  return {
      'c_ms': c_ms,
      'con_pct': 100.0 * con_steps / nsteps,
      'c_niter_mean': niter_sum / nsteps,
      'c_cap_pct': 100.0 * cap_steps / nsteps,
      'c_end_max_qvel': end_max_qvel,
      'c_tail_max_qvel': tail_max_qvel,
      'c_has_nan': has_nan,
  }


def _short_unsupported_reason(stage: str, msg: str) -> str:
  low = msg.lower()
  if 'ipc' in low:
    return 'Unsupported (`ipc`)'
  if 'quadratic' in low:
    return 'Unsupported (`quadratic`)'
  if 'sdf' in low:
    return 'Unsupported (flex-`SDF`)'
  if 'rigid' in low:
    return 'Unsupported (`rigid`)'
  if stage in ('step', 'capture_step'):
    return 'Unsupported (`step` attachment)'
  return f'Unsupported ({msg})'


def _reset_gpu(mjw: Any, wp: Any, m: Any, d: Any, plastic0: Any) -> None:
  mjw.reset_data(m, d)
  if plastic0 is not None and plastic0.size > 0:
    tiled = np.tile(plastic0, (d.nworld, 1))
    wp.copy(
        d.plastic,
        wp.array(tiled, shape=(d.nworld, plastic0.shape[0]), dtype=wp.float32),
    )
  d.ncollision.zero_()
  d.overflow.zero_()
  d.qacc_warmstart.zero_()
  if hasattr(d, 'flexvert_lambda') and d.flexvert_lambda.shape[1] > 0:
    d.flexvert_lambda.zero_()
  if hasattr(d, 'efm_c') and d.efm_c.shape[1] > 0:
    d.efm_c.zero_()
  if hasattr(d, 'efm_ca') and d.efm_ca.shape[1] > 0:
    d.efm_ca.zero_()
  wp.synchronize()


def _bench_gpu(
    mjm: mujoco.MjModel,
    nsteps: int,
    nworld_batch: int,
    nconmax: int,
    njmax: int,
    njmax_nnz: int,
    nccdmax: int = 16384,
) -> dict[str, Any]:
  """Measures MJWarp nworld=1 (overall & 500+), nworld=64, and overflows."""
  mjw: Any = importlib.import_module('mujoco_warp')
  wp: Any = importlib.import_module('warp')

  non_cap_mask = (
      mjw.OverflowType.ITERATIONS
      | mjw.OverflowType.LS_ITERATIONS
      | mjw.OverflowType.BADQACC
  )
  cap_mask = int(mjw.OverflowType.ALL & ~non_cap_mask)
  flag_labels = (
      (mjw.OverflowType.NEFC, '`nefc`'),
      (mjw.OverflowType.NJMAX_NNZ, '`njmax_nnz`'),
      (mjw.OverflowType.NARROWPHASE, 'narrowphase'),
      (mjw.OverflowType.CCD, 'CCD'),
      (mjw.OverflowType.BROADPHASE, 'broadphase'),
      (mjw.OverflowType.HFIELD, 'hfield'),
      (mjw.OverflowType.CONTACT_MATCH, 'contact_match'),
      (mjw.OverflowType.NVMAX, '`nvmax`'),
      (mjw.OverflowType.EPA_HORIZON, 'epa_horizon'),
      (mjw.OverflowType.TACTILE, 'tactile'),
  )

  try:
    m = mjw.put_model(mjm)
  except Exception as exc:  # pylint: disable=broad-exception-caught
    return {
        'gpu_status': 'unsupported',
        'gpu_reason': _short_unsupported_reason('put_model', str(exc)),
    }

  d_def = mjw.make_data(mjm, nworld=1)
  plastic0 = None
  if getattr(mjm, 'nplastic', 0) > 0 and d_def.plastic.shape[1] > 0:
    plastic0 = d_def.plastic.numpy()[0].copy()

  is_ipc = bool(m.opt.enableflags & mjw.EnableBit.IPC)
  def_nacon = int(d_def.naconmax)
  def_nccd = int(d_def.naccdmax)
  def_njmax = int(d_def.njmax)
  def_nnz = int(d_def.njmax_nnz)

  try:
    mjw.step(m, d_def)
    wp.synchronize()
    with wp.ScopedCapture() as cap_def:
      mjw.step(m, d_def)
    wp.synchronize()
  except Exception as exc:  # pylint: disable=broad-exception-caught
    return {
        'gpu_status': 'unsupported',
        'gpu_reason': _short_unsupported_reason('step', str(exc)),
    }

  _reset_gpu(mjw, wp, m, d_def, plastic0)
  wp.capture_launch(cap_def.graph)
  wp.synchronize()
  def_mask = int(np.bitwise_or.reduce(d_def.overflow.numpy()))
  done = 1
  while done < nsteps and (def_mask & cap_mask) == 0:
    nxt = min(nsteps, done + 25)
    for _ in range(nxt - done):
      wp.capture_launch(cap_def.graph)
    wp.synchronize()
    done = nxt
    def_mask |= int(np.bitwise_or.reduce(d_def.overflow.numpy()))

  def_cap = def_mask & cap_mask
  overflow_names = [lbl for bit, lbl in flag_labels if def_cap & int(bit)]
  known_bits = 0
  for bit, _ in flag_labels:
    known_bits |= int(bit)
  rem_bits = def_cap & ~known_bits
  if rem_bits:
    for flag in mjw.OverflowType:
      if flag not in (mjw.OverflowType.NONE, mjw.OverflowType.ALL) and (
          rem_bits & int(flag)
      ):
        overflow_names.append(flag.name.lower())
  default_make_data = ', '.join(overflow_names) if overflow_names else 'ok'
  del cap_def, d_def
  gc.collect()

  # Sized nworld=1 timing in <=50-step CUDA event windows covering exact nsteps.
  win_steps_max = 50
  chunks: list[int] = []
  rem_steps = max(1, nsteps)
  while rem_steps > 0:
    chunk = min(win_steps_max, rem_steps)
    chunks.append(chunk)
    rem_steps -= chunk
  nwin = len(chunks)
  mk1: dict[str, Any] = {
      'nworld': 1,
      'nconmax': max(def_nacon, nconmax),
      'njmax': max(def_njmax, njmax),
  }
  if is_ipc:
    mk1['nccdmax'] = max(def_nccd, nccdmax)
  if m.is_sparse:
    mk1['njmax_nnz'] = max(def_nnz, njmax_nnz)
  d1 = mjw.make_data(mjm, **mk1)
  with wp.ScopedCapture() as cap1:
    mjw.step(m, d1)
  wp.synchronize()
  for _ in range(5):
    wp.capture_launch(cap1.graph)
  _reset_gpu(mjw, wp, m, d1, plastic0)

  beg1 = [wp.Event(enable_timing=True) for _ in range(nwin)]
  end1 = [wp.Event(enable_timing=True) for _ in range(nwin)]
  wp.synchronize()
  for w, chunk in enumerate(chunks):
    wp.record_event(beg1[w])
    for _ in range(chunk):
      wp.capture_launch(cap1.graph)
    wp.record_event(end1[w])
  wp.synchronize()

  win_elapsed_ms = [
      float(wp.get_event_elapsed_time(beg1[w], end1[w])) for w in range(nwin)
  ]
  nw1_ms = float(sum(win_elapsed_ms)) / float(sum(chunks))
  half = nwin // 2
  nw1_500_ms = (
      float(sum(win_elapsed_ms[half:])) / float(sum(chunks[half:]))
      if half > 0
      else nw1_ms
  )
  gpu_has_nan = bool(not np.all(np.isfinite(d1.qacc.numpy())))
  raw_ov1 = int(np.bitwise_or.reduce(d1.overflow.numpy()))
  nw1_overflow = raw_ov1 & cap_mask
  nw1_iter_overflow = bool(raw_ov1 & int(mjw.OverflowType.ITERATIONS))
  nw1_badqacc = bool(raw_ov1 & int(mjw.OverflowType.BADQACC))
  del cap1, d1
  gc.collect()

  # Sized nworld=64 throughput benchmark from qpos0.
  nsteps_64 = nsteps
  candidates = [
      (
          max(def_nacon, nconmax),
          max(def_njmax, njmax),
          max(def_nnz, njmax_nnz) if m.is_sparse else None,
      ),
      (
          max(def_nacon, 8192),
          max(def_njmax, 8192),
          max(def_nnz, 524288) if m.is_sparse else None,
      ),
      (
          max(def_nacon, 2048),
          max(def_njmax, 2048),
          max(def_nnz, 131072) if m.is_sparse else None,
      ),
  ]
  nw64_ms_per_w = None
  nw64_overflow = 0
  nw64_badqacc = False
  nw64_has_nan = False
  nw64_nconmax = None
  nw64_njmax = None
  nw64_njmax_nnz = None
  for nc64, nj64, nnz64 in candidates:
    d64 = None
    cap64 = None
    try:
      mk64: dict[str, Any] = {
          'nworld': nworld_batch,
          'nconmax': nc64,
          'njmax': nj64,
      }
      if is_ipc:
        mk64['nccdmax'] = max(def_nccd, min(nc64, nccdmax))
      if nnz64 is not None:
        mk64['njmax_nnz'] = nnz64
      d64 = mjw.make_data(mjm, **mk64)
      with wp.ScopedCapture() as cap64:
        mjw.step(m, d64)
      wp.synchronize()
    except (MemoryError, RuntimeError):
      cap64 = None
      d64 = None
      gc.collect()
      continue

    _reset_gpu(mjw, wp, m, d64, plastic0)
    for _ in range(5):
      wp.capture_launch(cap64.graph)
    _reset_gpu(mjw, wp, m, d64, plastic0)

    beg64 = wp.Event(enable_timing=True)
    end64 = wp.Event(enable_timing=True)
    wp.synchronize()
    wp.record_event(beg64)
    for _ in range(nsteps_64):
      wp.capture_launch(cap64.graph)
    wp.record_event(end64)
    wp.synchronize()
    elapsed_ms = float(wp.get_event_elapsed_time(beg64, end64))
    nw64_ms_per_w = elapsed_ms / (nsteps_64 * nworld_batch)
    nw64_nconmax = nc64
    nw64_njmax = nj64
    nw64_njmax_nnz = nnz64
    raw_ov64 = int(np.bitwise_or.reduce(d64.overflow.numpy()))
    nw64_overflow = raw_ov64 & cap_mask
    nw64_badqacc = bool(raw_ov64 & int(mjw.OverflowType.BADQACC))
    nw64_has_nan = bool(
        not np.all(np.isfinite(d64.qpos.numpy()))
        or not np.all(np.isfinite(d64.qvel.numpy()))
    )
    del cap64, d64
    gc.collect()
    break

  return {
      'gpu_status': 'ok',
      'nw1_ms': nw1_ms,
      'nw1_500_ms': nw1_500_ms,
      'nw64_ms_per_w': nw64_ms_per_w,
      'nsteps_64': nsteps_64,
      'default_make_data': default_make_data,
      'gpu_has_nan': gpu_has_nan,
      'nw1_overflow': nw1_overflow,
      'nw1_iter_overflow': nw1_iter_overflow,
      'nw1_badqacc': nw1_badqacc,
      'nw64_overflow': nw64_overflow,
      'nw64_badqacc': nw64_badqacc,
      'nw64_has_nan': nw64_has_nan,
      'nw64_nconmax': nw64_nconmax,
      'nw64_njmax': nw64_njmax,
      'nw64_njmax_nnz': nw64_njmax_nnz,
  }


def main(argv: Sequence[str]) -> None:
  if len(argv) > 1:
    raise app.UsageError('Too many command-line arguments.')

  status_file = os.environ.get('TEST_SHARD_STATUS_FILE')
  if status_file:
    pathlib.Path(status_file).touch()
  shard_idx = int(os.environ.get('TEST_SHARD_INDEX', '0'))
  total_shards = int(os.environ.get('TEST_TOTAL_SHARDS', '1'))

  root = pathlib.Path(_MUJOCO_ROOT.value)
  scenes = _discover_scenes(root)
  if _SCENES.value:
    wanted = set(_SCENES.value)
    scenes = [s for s in scenes if s[0] in wanted or s[1].name in wanted]
  scenes = _shard_scenes(scenes, shard_idx, total_shards)

  run_cpu = _BACKEND.value in ('both', 'cpu')
  run_gpu = _BACKEND.value in ('both', 'gpu')
  if run_gpu:
    wp: Any = importlib.import_module('warp')

    wp.init()
    dev = wp.get_device('cuda:0')
    print(f'GPU device: {dev.name} (sm_{dev.arch}, {dev.sm_count} SMs)')

  results: list[dict[str, Any]] = []
  for name, xml_path in scenes:
    mjm = mujoco.MjModel.from_xml_path(str(xml_path))
    if mjm.nflex == 0:
      continue
    if _SOLVER_OVERRIDE.value == 'CG':
      mjm.opt.solver = mujoco.mjtSolver.mjSOL_CG
    elif _SOLVER_OVERRIDE.value == 'Newton':
      mjm.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
    rec: dict[str, Any] = {
        'scene': name,
        'group': _group_name(mjm),
        'nv': int(mjm.nv),
    }
    if run_cpu:
      rec.update(_bench_cpu(mjm, _STEPS.value))
    # Only remap when every flex is IPC-eligible in MJWarp (dim=2 direct or
    # trilinear, or dim=3 trilinear with shell & BVH), so 1D-only or mixed
    # models are not silently skipped.
    ipc_eligible = (
        (mjm.flex_dim == 2) & ((mjm.flex_interp == 0) | (mjm.flex_interp == 1))
    ) | (
        (mjm.flex_dim == 3)
        & (mjm.flex_interp == 1)
        & (mjm.flex_shellnum > 0)
        & (mjm.flex_bvhadr >= 0)
    )
    if (
        _REMAP_FLEX_IPC.value
        and mjm.nflex > 0
        and hasattr(mjm, 'flex_ipc')
        and np.all(mjm.flex_ipc != 0)
        and np.all(ipc_eligible)
    ):
      mjm.flex_ipc[:] = 0
      mjm.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_IPC)
      rec['remapped_flex_ipc'] = True
    if run_gpu:
      rec.update(
          _bench_gpu(
              mjm,
              _STEPS.value,
              _NWORLD_BATCH.value,
              _NCONMAX.value,
              _NJMAX.value,
              _NJMAX_NNZ.value,
              _NCCDMAX.value,
          )
      )
    print(f'[{shard_idx + 1}/{total_shards}] {name}: {json.dumps(rec)}')
    results.append(rec)

  print('===BENCHMARK_MJWARP_JSON_START===')
  print(json.dumps(results, indent=2))
  print('===BENCHMARK_MJWARP_JSON_END===')


if __name__ == '__main__':
  app.run(main)
