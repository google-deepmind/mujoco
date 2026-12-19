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
r"""Sim plugin that steps a `mujoco.batch.Batch` with domain randomization.

`BatchSims` runs `nsim` copies of the loaded model with randomized colors, body
masses and inertias, initial poses, and control noise, and attaches the batch to
`self.handle.batch` via `MjBatchSource` so Studio streams and interacts with all
simulations automatically. Because `on_step` returns `True` at default `USER`
priority, it replaces `StepControl` when loaded into the standard viewer.

Run with the Studio viewer::

  python -m mujoco.studio.viewer \
      --model=model/humanoid/humanoid.xml \
      --plugins=python/mujoco/sample/studio/batch_sims.py \
      --hot_reload=all

Then use the Batch panel to pick the active simulation, set the grid spacing (0
draws all simulations at the origin), or make the others transparent. With
`--hot_reload=all`, editing `nsim` or `_reset_sims` rebuilds the batch on save.
"""

import copy
import time

import mujoco
from mujoco import batch as mujoco_batch
from mujoco.studio import batch_source
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import sim
import numpy as np

# Seconds to yield per StepEvent while paused so UI commands stay responsive.
_PAUSED_SLEEP_SECONDS = 1.0 / 60.0


def _reset_sims(
    batch: mujoco_batch.Batch,
    model: mujoco.MjModel,
    rng: np.random.Generator,
    key: int = -1,
) -> None:
  """Resets the simulations to `key` with randomized colors, masses, and pose.

  Demonstrates two kinds of `Batch.expand` model-field randomization:
    * `geom_rgba` is a dynamic visual field read directly on every step.
    * `body_mass` and `body_inertia` are static physics fields scaled together
      (uniform density) whose derived constants—such as subtree masses and
      inverse weights—must be recomputed via `batch.set_const()`.

  Args:
    batch: The batch to reset.
    model: The unrandomized base model for the batch.
    rng: Random generator used to draw per-simulation variations.
    key: The keyframe to reset to, or -1 for the default pose.
  """
  # Randomize dynamic geom colors (a visual field read directly each step).
  if model.ngeom:
    rgba = batch.expand('geom_rgba')
    dynamic = model.geom_bodyid != 0
    rgba[:, dynamic, :3] = rng.uniform(0.3, 1.0, size=(batch.nsim, 1, 3))

  # Scale non-world body masses and inertias uniformly from the base model,
  # then recompute derived constants (subtree masses, inverse weights, etc.).
  if model.nbody > 1:
    mass = batch.expand('body_mass')
    inertia = batch.expand('body_inertia')
    scale = rng.uniform(0.7, 1.3, size=(batch.nsim, 1))
    mass[:, 1:] = model.body_mass[1:] * scale
    inertia[:, 1:] = model.body_inertia[1:] * scale[:, :, None]
    batch.set_const()

  # Reset state without running mj_forward yet, perturb qpos/qvel, then forward.
  if not -1 <= key < model.nkey:
    key = -1
  batch.reset(keyframe=key, stage=int(mujoco.mjtStage.mjSTAGE_NONE))
  if model.nq:
    qpos = batch.bind('qpos')
    qpos[...] += rng.normal(scale=0.02, size=qpos.shape)
  if model.nv:
    qvel = batch.bind('qvel')
    qvel[...] += rng.normal(scale=0.2, size=qvel.shape)
  batch.forward()


class _ControlNoise:
  """Per-simulation low-pass-filtered control noise within the ctrl ranges."""

  def __init__(self, model: mujoco.MjModel, nsim: int) -> None:
    self._rng = np.random.default_rng(2)
    limited = model.actuator_ctrllimited.astype(bool)
    low = model.actuator_ctrlrange[:, 0]
    high = model.actuator_ctrlrange[:, 1]
    self._mid = np.where(limited, 0.5 * (low + high), 0.0)
    amp = np.where(limited, 0.5 * (high - low), 1.0)
    # Each simulation moves with a different vigor.
    scale = self._rng.uniform(0.3, 1.0, size=(nsim, 1))
    self._amp = amp * scale
    self._noise = np.zeros((nsim, model.nu))

  def step(self, batch: mujoco_batch.Batch) -> None:
    self._noise *= 0.9
    self._noise += 0.1 * self._rng.normal(scale=3.0, size=self._noise.shape)
    batch.bind('ctrl')[...] = self._mid + self._amp * np.clip(
        self._noise, -1.0, 1.0
    )


class BatchSims(plugin.SimPlugin):
  """Steps a `mujoco.batch.Batch` and attaches it to `ViewerHandle.batch`."""

  nsim: int = 16

  def __init__(self) -> None:
    self.batch: mujoco_batch.Batch | None = None
    # Unrandomized model snapshot so resets and hot reloads do not compound
    # mass randomization after MjBatchSource overwrites handle.model.
    self._base_model: mujoco.MjModel | None = None
    self._rng = np.random.default_rng(0)
    self._paused = False
    self._single_step = False
    self._speed = 100.0  # Percent of real time.
    self._control_noise: _ControlNoise | None = None

  def _build_batch(self, model: mujoco.MjModel) -> None:
    current = self.handle.batch
    active = (
        current.active_sim
        if current is not None and current.active_sim is not None
        else 0
    )
    self._rng = np.random.default_rng(0)
    self.batch = mujoco_batch.Batch(model, nsim=self.nsim)
    _reset_sims(self.batch, model, self._rng)
    self._control_noise = (
        _ControlNoise(model, self.batch.nsim) if model.nu else None
    )
    self.handle.batch = batch_source.MjBatchSource(
        self.batch, active_sim=min(active, self.batch.nsim - 1)
    )

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self._base_model = copy.copy(event.model)
    self._build_batch(self._base_model)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins and self.handle.model is not None:
      if self._base_model is None:
        self._base_model = copy.copy(self.handle.model)
      self._build_batch(self._base_model)

  @messages.handler
  def on_step_control(self, event: messages.StepControlSnapshot) -> None:
    self._paused = event.pause_state != sim.PauseState.UNPAUSED
    self._speed = event.speed

  @messages.handler
  def on_pause(self, event: messages.RequestPauseEvent) -> None:
    self._paused = event.pause_state != sim.PauseState.UNPAUSED

  @messages.handler
  def on_single_step(self, _: messages.SingleStepEvent) -> None:
    self._single_step = True

  @messages.handler
  def on_reset(self, event: messages.ResetEvent) -> None:
    if self.batch is not None and self._base_model is not None:
      key = -1 if event.key is None else event.key
      _reset_sims(self.batch, self._base_model, self._rng, key)

  @messages.handler
  def on_step(self, event: messages.StepEvent) -> bool:
    if self.batch is None:
      self._base_model = copy.copy(event.model)
      self._build_batch(self._base_model)
    assert self.batch is not None

    tick = time.perf_counter()
    stepped = not self._paused or self._single_step
    if stepped:
      if self._control_noise is not None:
        self._control_noise.step(self.batch)
      # Auto-reset diverged simulations so one unstable rollout does not halt
      # the rest of the batch (reset() runs mj_forward by default).
      try:
        self.batch.step()
      except mujoco_batch.SimulationError as err:
        self.batch.reset(ids=err.ids)
      self._single_step = False

    # Pace to the requested speed (or yield briefly while paused) and consume
    # StepEvent so StepControl does not step or sleep.
    if stepped:
      period = event.model.opt.timestep * 100.0 / max(self._speed, 1.0)
      time.sleep(max(0.001, period - (time.perf_counter() - tick)))
    else:
      time.sleep(_PAUSED_SLEEP_SECONDS)
    return True
