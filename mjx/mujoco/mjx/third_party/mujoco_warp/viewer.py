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

"""mjwarp-viewer: load and simulate an MJCF with MuJoCo Warp.

Usage: mjwarp-viewer <mjcf XML path> [flags]

Example:
  mjwarp-viewer benchmarks/humanoid/humanoid.xml -o "opt.solver=cg"
"""

import copy
import enum
import sys
import time
from typing import Sequence

import mujoco
import numpy as np
import warp as wp
from absl import app
from absl import flags
from etils import epath

import mujoco.mjx.third_party.mujoco_warp as mjw


class EngineOptions(enum.IntEnum):
  """Engine option."""

  WARP = 0
  C = 1


_ENGINE = flags.DEFINE_enum_class("engine", EngineOptions.WARP, EngineOptions, "Simulation engine")
from mujoco.mjx.third_party.mujoco_warp._src import cli


def _compile_step(m, d):
  print("Compiling physics step...", end="", flush=True)
  start = time.time()
  # capture the whole step function as a CUDA graph
  with wp.ScopedCapture() as capture:
    mjw.step(m, d)
  elapsed = time.time() - start
  print(f"done ({elapsed:0.2g}s).")
  return capture.graph


def _make_warp_step_fn(mjm, m, d, graph, ctrls=None):
  ctrlid = 0
  opt = copy.deepcopy(mjm.opt)
  sig = int(mujoco.mjtState.mjSTATE_INTEGRATION) & ~int(mujoco.mjtState.mjSTATE_PLUGIN)
  state_size = mujoco.mj_stateSize(mjm, sig)
  cur_state = np.empty(state_size, dtype=np.float64)
  last_state: np.ndarray | None = None
  with wp.ScopedDevice(d.time.device):
    state_wp = wp.empty((1, state_size), dtype=float)
    active = wp.array([True] + [False] * (d.nworld - 1), dtype=bool) if d.nworld > 1 else None

  def step_fn(mjm, mjd):
    nonlocal ctrlid, opt, m, graph, last_state
    if ctrls is not None and ctrlid < len(ctrls):
      mjd.ctrl[:] = ctrls[ctrlid]
      ctrlid += 1
    mujoco.mj_getState(mjm, mjd, cur_state, sig)
    dirty = last_state is None or not np.array_equal(cur_state, last_state)
    with wp.ScopedDevice(d.time.device):
      if mjm.opt != opt:
        opt = copy.deepcopy(mjm.opt)
        m = mjw.put_model(mjm)
        graph = _compile_step(m, d)
      if dirty:
        state_wp.assign(cur_state[None, :])
        mjw.set_state(m, d, state_wp, sig, active=active)
      if graph is None:
        mjw.step(m, d)
      else:
        wp.capture_launch(graph)
        wp.synchronize()
    mjw.get_data_into(mjd, mjm, d)
    if last_state is None:
      last_state = np.empty(state_size, dtype=np.float64)
    mujoco.mj_getState(mjm, mjd, last_state, sig)

  return step_fn


def _make_c_step_fn(ctrls=None):
  if ctrls is None:
    return mujoco.mj_step

  ctrlid = 0

  def step_fn(mjm, mjd):
    nonlocal ctrlid
    if ctrlid < len(ctrls):
      mjd.ctrl[:] = ctrls[ctrlid]
      ctrlid += 1
    mujoco.mj_step(mjm, mjd)

  return step_fn


def _main(argv: Sequence[str]) -> None:
  """Runs viewer app."""
  if len(argv) < 2:
    raise app.UsageError("Missing required input: mjcf path.")
  elif len(argv) > 2:
    raise app.UsageError("Too many command-line arguments.")

  try:
    from mujoco.studio import app as studio_app
    from mujoco.studio import launch_web
    from mujoco.studio import messages
    from mujoco.studio import plugin
    from mujoco.studio import sim
    from mujoco.studio import sim_history
    from mujoco.studio import viewer_protocol
  except ModuleNotFoundError as e:
    raise ImportError(
      'MuJoCo Studio viewer requires `mujoco-studio`. Install it with `pip install "mujoco-warp[viewer]"`.'
    ) from e

  wp.config.log_level = wp.LOG_WARNING if flags.FLAGS["verbosity"].value < 1 else wp.LOG_INFO
  wp.init()

  mjm = cli.load_model(epath.Path(argv[1]))
  m, d, rc, ctrls = cli.init_structs(mjw.step, mjm)

  if _ENGINE.value == EngineOptions.C:
    print(
      f"  nbody: {mjm.nbody} nv: {mjm.nv} ngeom: {mjm.ngeom} nu: {mjm.nu}\n"
      f"  solver: {mujoco.mjtSolver(mjm.opt.solver).name} cone: {mujoco.mjtCone(mjm.opt.cone).name}"
      f" iterations: {mjm.opt.iterations} ls_iterations: {mjm.opt.ls_iterations}\n"
      f"  integrator: {mujoco.mjtIntegrator(mjm.opt.integrator).name}\n"
    )
    print(f"MuJoCo C simulating with dt = {mjm.opt.timestep:.3f}...")
  else:
    wp.set_device(cli.DEVICE.value)

    graph = _compile_step(m, d) if wp.get_device().is_cuda else None
    if graph is None:
      mjw.step(m, d)  # warmup step
      print("Running Warp unoptimized on CPU.")
    broadphase, filter = mjw.BroadphaseType(m.opt.broadphase).name, mjw.BroadphaseFilter(m.opt.broadphase_filter).name
    solver, cone = mjw.SolverType(m.opt.solver).name, mjw.ConeType(m.opt.cone).name
    integrator = mjw.IntegratorType(m.opt.integrator).name
    iterations, ls_iterations = m.opt.iterations, m.opt.ls_iterations
    ls_str = f"linesearch iterations: {ls_iterations}"
    print(
      f"  nbody: {m.nbody} nv: {m.nv} ngeom: {m.ngeom} nu: {m.nu} is_sparse: {m.is_sparse}\n"
      f"  broadphase: {broadphase} broadphase_filter: {filter}\n"
      f"  solver: {solver} cone: {cone} iterations: {iterations} {ls_str}\n"
      f"  integrator: {integrator} graph_conditional: {m.opt.graph_conditional}"
    )
    print(f"Data\n  nworld: {d.nworld} nconmax: {int(d.naconmax / d.nworld)} njmax: {d.njmax}\n")
    print(f"MuJoCo Warp simulating with dt = {m.opt.timestep.numpy()[0]:.3f}...")

  if _ENGINE.value == EngineOptions.WARP:
    step_fn = _make_warp_step_fn(mjm, m, d, graph, ctrls if cli.REPLAY.value else None)
  else:
    step_fn = _make_c_step_fn(ctrls if cli.REPLAY.value else None)

  mjd = mujoco.MjData(mjm)
  mjw.get_data_into(mjd, mjm, d)

  class _StepPlugin(plugin.SimPlugin):
    def __init__(self) -> None:
      self.paused = False
      self.speed = 100.0
      self.single_step = False

    @messages.handler
    def _on_step_control(self, snapshot: messages.StepControlSnapshot) -> None:
      self.paused = snapshot.pause_state != sim.PauseState.UNPAUSED
      self.speed = snapshot.speed

    @messages.handler
    def _on_single_step(self, _: messages.SingleStepEvent) -> None:
      self.single_step = True

    @messages.handler
    def _on_pause(self, event: messages.RequestPauseEvent) -> None:
      self.paused = event.pause_state != sim.PauseState.UNPAUSED
      self.handle.send_to_viewer(messages.StepControlSnapshot(pause_state=event.pause_state, speed=self.speed))

    @messages.handler
    def _on_step(self, event: messages.StepEvent) -> None:
      tick = time.perf_counter()
      if not self.paused or self.single_step:
        self.single_step = False
        step_fn(event.model, event.data)
      # Pace stepping to the requested speed while yielding the GIL to viewer threads.
      period = event.model.opt.timestep * 100.0 / max(0.1, self.speed)
      time.sleep(max(0.001, period - (time.perf_counter() - tick)))

  config = viewer_protocol.ViewerConfig(title="MuJoCo Warp", gfx="web", open_browser=True)
  launch_web.run(config, model=mjm, data=mjd, plugins=[studio_app.App(), _StepPlugin(), sim_history.SimHistory()])


def main():
  # absl flags assumes __main__ is the main running module for printing usage documentation
  # pyproject bin scripts break this assumption, so manually set argv and docstring
  sys.argv[0] = "mujoco_warp.viewer"
  sys.modules["__main__"].__doc__ = __doc__
  # default to single world with no noise
  flags.FLAGS.set_default("nworld", 1)
  app.run(_main)


if __name__ == "__main__":
  main()
