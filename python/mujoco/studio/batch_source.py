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
"""Sim-side protocol and `mujoco.batch.Batch` adapter for Studio."""

import copy
from typing import Protocol, runtime_checkable

import mujoco
from mujoco import batch as mujoco_batch
from mujoco.studio import batch_fields
from mujoco.studio import messages
import numpy as np

# Number of simulations streamed until the viewer selects some, so that nsim =
# 4096 does not stream 4096 state rows per step by default.
DEFAULT_NSIM = 4

_DIVERGE_WARNINGS = (
    int(mujoco.mjtWarning.mjWARN_BADQACC),
    int(mujoco.mjtWarning.mjWARN_BADQVEL),
    int(mujoco.mjtWarning.mjWARN_BADQPOS),
)

# The per-sim fields the viewer draws that a Batch can expand.
_EXPANDABLE_FIELDS = tuple(
    sorted(batch_fields.SUPPORTED_MODEL_FIELDS & mujoco_batch.MODEL_FIELDS)
)
_OPT_MODEL_FIELDS = tuple(
    sorted(f for f in mujoco_batch.MODEL_FIELDS if f.startswith('opt.'))
)
_KEY_MODEL_FIELDS = tuple(
    sorted(f for f in mujoco_batch.MODEL_FIELDS if f.startswith('key_'))
)


@runtime_checkable
class BatchSource(Protocol):
  """Sim-side source of batched simulations attached to `ViewerHandle.batch`.

  Assign an implementation (such as `MjBatchSource(batch)` for a
  `mujoco.batch.Batch`) to `handle.batch` and `ViewerHandle.sync()` handles
  `BatchSelectSnapshot`, `StateEvent`, `PerturbSnapshot`, active-sim mirroring
  into `(model, data)`, `BatchModelFieldsSnapshot`, and attaching `BatchStates`
  to each `StateSnapshot`.

  Subclasses only need to implement `nsim`, `active_sim`, and `states`; the
  remaining hooks have no-op defaults for rollout-only or read-only backends.
  """

  @property
  def nsim(self) -> int:
    """Total number of simulations in the batch."""
    ...

  @property
  def active_sim(self) -> int | None:
    """Global simulation index mirrored into `(model, data)`, or `None`."""
    ...

  @property
  def default_shown_nsim(self) -> int:
    """Number of simulations streamed initially, before viewer selection."""
    return DEFAULT_NSIM

  def states(
      self, model: mujoco.MjModel, ids: np.ndarray
  ) -> tuple[np.ndarray, int]:
    """Returns `(rows, state_sig)` for simulation indices `ids`."""
    ...

  def matches(self, model: mujoco.MjModel) -> bool:
    """Returns whether the simulations have the layout of `model`.

    While this is false (e.g. after a model reload, until the plugin rebuilds
    its batch for the new model), the handle streams nothing and calls nothing
    else on the source.

    Args:
      model: The current simulation model.
    """
    del model
    return True

  def set_active_sim(
      self, sim: int | None, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    """Switches the active simulation and updates `(model, data)`."""
    del sim, model, data

  def model_fields(
      self, model: mujoco.MjModel, ids: np.ndarray
  ) -> dict[str, np.ndarray]:
    """Returns per-sim model fields sliced to `ids`."""
    del model, ids
    return {}

  def status(self, ids: np.ndarray) -> np.ndarray | None:
    """Returns `(len(ids),)` int32 `mjtWarning` codes, or `None`."""
    del ids
    return None

  def sync_active(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Copies the active simulation into `(model, data)` after stepping."""
    del model, data

  def apply_state(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      state: np.ndarray,
      state_sig: int,
      *,
      wake_ctrl: bool = False,
  ) -> None:
    """Writes a viewer edit or perturbation on `data` into `active_sim`."""
    del model, data, state, state_sig, wake_ctrl

  def reset(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      key: int | None = None,
  ) -> None:
    """Resets batched simulations (to `key` if given) and syncs `(model, data)`."""
    del model, data, key

  def apply_opt(self, model: mujoco.MjModel, opt: mujoco.MjOption) -> None:
    """Applies viewer-edited physics options to the batch."""
    del model, opt

  def set_keyframe(
      self, model: mujoco.MjModel, data: mujoco.MjData, key: int
  ) -> None:
    """Copies saved keyframe `key` from `model` into the batch."""
    del model, data, key


class MjBatchSource(BatchSource):
  """Adapts a `mujoco.batch.Batch` to `ViewerHandle.batch`."""

  def __init__(
      self,
      batch: mujoco_batch.Batch,
      *,
      active_sim: int | None = 0,
      default_shown_nsim: int = DEFAULT_NSIM,
  ) -> None:
    """Wraps `batch` as a `BatchSource`.

    Args:
      batch: The `mujoco.batch.Batch` to stream to the viewer.
      active_sim: Global simulation index mirrored into `(model, data)`, or
        `None` when `(model, data)` is a separate primary simulation and `batch`
        holds candidate rollouts around it (e.g. MPC).
      default_shown_nsim: Initial number of simulations to stream before the
        viewer selects a subset (clamped to `batch.nsim`).
    """
    if default_shown_nsim < 1:
      raise ValueError(
          f'default_shown_nsim must be >= 1, got {default_shown_nsim}.'
      )
    self.batch = batch
    # Snapshot before sync_active mutates handle.model, which may alias
    # batch.model when built directly from the handle's model.
    self._base_model = copy.copy(batch.model)
    self._base_sizes = batch.model._sizes.copy()  # pylint: disable=protected-access
    self._active_sim: int | None = (
        None
        if active_sim is None
        else min(max(int(active_sim), 0), max(batch.nsim - 1, 0))
    )
    self._default_shown_nsim = int(default_shown_nsim)
    self._synced_model_key: tuple[int, int] | None = None
    self._models_cache_key: tuple[tuple[int, ...], int | None, bytes] | None = (
        None
    )
    self._models_cache: dict[str, np.ndarray] = {}

  @property
  def nsim(self) -> int:
    return self.batch.nsim

  @property
  def active_sim(self) -> int | None:
    if self._active_sim is None or self.batch.nsim <= 0:
      return None
    return min(max(self._active_sim, 0), self.batch.nsim - 1)

  @property
  def default_shown_nsim(self) -> int:
    return self._default_shown_nsim

  def matches(self, model: mujoco.MjModel) -> bool:
    return (
        self.batch.nstate == mujoco.mj_stateSize(
            model, int(mujoco.mjtState.mjSTATE_INTEGRATION)
        )
        and np.array_equal(model._sizes, self._base_sizes)  # pylint: disable=protected-access
    )

  def set_active_sim(
      self, sim: int | None, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    """Switches the active simulation and updates `(model, data)`."""
    if self.batch.nsim <= 0:
      self._active_sim = None
      return
    new_active = (
        None
        if sim is None or sim < 0
        else min(max(int(sim), 0), self.batch.nsim - 1)
    )
    if (
        self._active_sim is not None
        and new_active != self._active_sim
        and model.nbody
    ):
      self.batch.bind('xfrc_applied')[self._active_sim] = 0
    self._active_sim = new_active
    if new_active is not None:
      self.sync_active(model, data)

  def states(
      self, model: mujoco.MjModel, ids: np.ndarray
  ) -> tuple[np.ndarray, int]:
    """Returns `(rows, state_sig)` for simulation indices `ids`."""
    if model.nq == 0 and model.nmocap == 0:
      sig = int(mujoco.mjtState.mjSTATE_INTEGRATION)
      return np.array(self.batch.state[ids], dtype=np.float64, order='C'), sig
    if model.nmocap == 0:
      qpos = self.batch.bind('qpos')[ids]
      return np.array(qpos, dtype=np.float64, order='C'), (
          messages.BATCH_STATE_SIG
      )
    nshown = len(ids)
    parts = []
    if model.nq:
      parts.append(self.batch.bind('qpos')[ids])
    parts.append(self.batch.bind('mocap_pos')[ids].reshape(nshown, -1))
    parts.append(self.batch.bind('mocap_quat')[ids].reshape(nshown, -1))
    return (
        np.ascontiguousarray(np.concatenate(parts, axis=1), dtype=np.float64),
        messages.BATCH_STATE_SIG,
    )

  def model_fields(
      self, model: mujoco.MjModel, ids: np.ndarray
  ) -> dict[str, np.ndarray]:
    """Returns per-sim model fields sliced to `ids`."""
    del model
    models = self.batch.models
    if isinstance(models, tuple):
      # Cache the 55-field diff until caller models, ids, or active_sim change
      # (active_sim is included so switching sims picks up in-place edits).
      cache_key = (
          tuple(id(m) for m in models),
          self.active_sim,
          ids.tobytes(),
      )
      if cache_key == self._models_cache_key:
        return self._models_cache
      fields: dict[str, np.ndarray] = {}
      for name in _EXPANDABLE_FIELDS:
        base = getattr(self._base_model, name)
        if base.size == 0:
          continue
        rows = [getattr(models[int(sim_id)], name) for sim_id in ids]
        if rows and (
            any(not np.array_equal(row, rows[0]) for row in rows[1:])
            or not np.array_equal(rows[0], base)
        ):
          fields[name] = np.ascontiguousarray(np.stack(rows, axis=0))
      self._models_cache_key = cache_key
      self._models_cache = fields
      return fields

    # Expanded fields stay live for callers updating visuals each step.
    self._models_cache_key = None
    fields: dict[str, np.ndarray] = {}
    for name in _EXPANDABLE_FIELDS:
      values = self.batch.expanded(name)
      if values is not None:
        fields[name] = np.array(values[ids], order='C')
    return fields

  def status(self, ids: np.ndarray) -> np.ndarray | None:
    status = np.array(self.batch.status[ids], dtype=np.int32, order='C')
    warnings = self.batch.warning[ids]
    # Emit the first triggered divergence mjtWarning code when status is zero.
    for warning_code in _DIVERGE_WARNINGS:
      status = np.where(
          (status == 0) & (warnings[:, warning_code, 1] > 0),
          np.int32(warning_code),
          status,
      )
    if np.any(status != 0):
      return np.ascontiguousarray(status, dtype=np.int32)
    return None

  def sync_active(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    active = self.active_sim
    if active is None:
      return

    # Copy the active sim's model only on attach or active-sim switch, so
    # viewer edits to model.opt or keyframes are not reverted on every sync.
    model_key = (id(model), active)
    if model_key != self._synced_model_key:
      self.batch.get_model(active, model)
      self._synced_model_key = model_key

    # Mirror the active simulation's latest state and derived quantities.
    self.batch.get_data(active, data)
    mujoco.mj_forward(model, data)

  def apply_state(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      state: np.ndarray,
      state_sig: int,
      *,
      wake_ctrl: bool = False,
  ) -> None:
    """Writes a viewer edit or perturbation on `data` into `active_sim`."""
    active = self.active_sim
    if active is None or len(state) != mujoco.mj_stateSize(model, state_sig):
      return

    # Load active_sim's current data, apply the viewer edit, and save back.
    self.batch.get_data(active, data)
    messages.apply_state(model, data, state, state_sig, wake_ctrl=wake_ctrl)
    mujoco.mj_forward(model, data)
    mujoco.mj_getState(
        model,
        data,
        self.batch.state[active],
        int(mujoco.mjtState.mjSTATE_INTEGRATION),
    )

  def reset(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      key: int | None = None,
  ) -> None:
    """Resets all simulations in the batch and mirrors the active one."""
    active = self.active_sim
    if active is None:
      return

    # Reset the batch (clamping invalid keys to default) and clear field cache.
    key_idx = -1 if key is None else int(key)
    if not -1 <= key_idx < model.nkey:
      key_idx = -1
    self.batch.reset(keyframe=key_idx)
    self._models_cache_key = None

    # Mirror the reset active simulation into handle.data.
    self.batch.get_data(active, data)
    mujoco.mj_forward(model, data)

  def apply_opt(self, model: mujoco.MjModel, opt: mujoco.MjOption) -> None:
    """Applies viewer-edited physics options to the active simulation."""
    # TODO(matijak): Incomplete: consider adding a way for UI edits (such as
    # Physics Settings or keyframes) to apply to all simulations in the batch
    # instead of only active_sim.
    del model
    active = self.active_sim
    if active is None:
      return

    # Caller models: overwrite the active model's options in O(1).
    models = self.batch.models
    if models is not None:
      target = models if isinstance(models, mujoco.MjModel) else models[active]
      target.opt = opt
      self.batch.set_models(models)
      return

    # Standard batch: expand only changed opt.* fields for active_sim.
    changed = False
    for name in _OPT_MODEL_FIELDS:
      field = name[4:]
      new_value = np.asarray(getattr(opt, field))
      expanded = self.batch.expanded(name)
      current_value = (
          expanded[active]
          if expanded is not None
          else np.asarray(getattr(self._base_model.opt, field))
      )
      if not np.array_equal(new_value, current_value):
        self.batch.expand(name)[active] = new_value
        changed = True
    if changed:
      self.batch.set_const(ids=[active])

  def set_keyframe(
      self, model: mujoco.MjModel, data: mujoco.MjData, key: int
  ) -> None:
    """Copies saved keyframe `key` from `model` into the active simulation."""
    active = self.active_sim
    if active is None or not 0 <= key < model.nkey:
      return

    # Caller models: save directly into the active simulation's model.
    models = self.batch.models
    if models is not None:
      target = models if isinstance(models, mujoco.MjModel) else models[active]
      if key < target.nkey:
        mujoco.mj_setKeyframe(target, data, key)
        self.batch.set_models(models)
      return

    # Standard batch: expand each non-empty keyframe array for active_sim.
    for name in _KEY_MODEL_FIELDS:
      source = getattr(model, name)
      if source.size > 0:
        self.batch.expand(name)[active, key] = source[key]
