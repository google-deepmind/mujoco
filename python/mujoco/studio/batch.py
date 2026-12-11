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
"""Viewer-side state for drawing the simulations of a batch.

A batched simulation steps `nsim` rollouts of one model. The sim side mirrors
one of them, the *active sim*, into the `(model, data)` it syncs to the viewer;
there is no active sim when `(model, data)` is a separate primary simulation and
the batch holds candidate rollouts around it. Every `StateSnapshot` also carries
the poses of the simulations the viewer selected (`StateSnapshot.batch`), and
their per-sim model fields arrive as a `BatchModelFieldsSnapshot` when they
change. The viewer draws all of them in one scene:

* Every simulation, including the active one, is drawn at its translation
  `offsets[w]` chosen by the `BatchLayout`: on an XY grid (one cell per sim,
  `spacing` apart), or all at the origin (`spacing == 0`) to see the spread of
  the rollouts. Switching the active sim leaves the grid and free camera
  stationary.
* The active sim (or primary `(model, data)`) supplies the scene's lights and
  is drawn with full decorations; decorations on the other simulations are
  optional and off by default.

`Batch` holds this state on `viewer.batch`; viewers pass `view()` to
`BatchedModelScene` (native) or serialize it for the browser (web).
"""

import dataclasses
import logging
import math

import mujoco
from mujoco.studio import batch_fields
from mujoco.studio import messages
from mujoco.studio import sim as studio_sim
from mujoco.studio import ux
import numpy as np

OthersVisibility = studio_sim.OthersVisibility


@dataclasses.dataclass
class BatchLayout:
  """How the simulations are laid out in the scene.

  Attributes:
    spacing: Grid cell size in meters when positive; `0` draws all simulations
      at the origin; negative or NaN (the default) picks `2 *
      model.stat.extent`.
    columns: Grid columns; `0` picks `ceil(sqrt(nsim))`.
    others_visibility: Whether non-active simulations are hidden, visible, or
      drawn transparent (`mjVIS_TRANSPARENT`, with the model's `vis.map.alpha`).
    others_decorated: Draw visual decorations (contacts, frames, labels, ...) on
      the other simulations as well as the active one.
  """

  spacing: float = -1.0
  columns: int = 0
  others_visibility: studio_sim.OthersVisibility = (
      studio_sim.OthersVisibility.VISIBLE
  )
  others_decorated: bool = False


@dataclasses.dataclass
class BatchView:
  """One frame's input to `BatchedModelScene`; see its C++ `BatchView`.

  Attributes:
    nsim: Number of simulations in this view; rows and offsets are `0..nsim-1`.
    active_sim: Local row index of the sim held by the viewer's own `(model,
      data)`, or `-1` if `(model, data)` is separate.
    offsets: `(nsim, 3)` float32, row-major contiguous.
    state_sig: mjtState signature of each row of `states`.
    states: `(nsim, mj_stateSize(model, state_sig))` float64, row-major
      contiguous.
    model_fields: Field name to row-major contiguous `(nsim, ...)` array.
    fields_seq: Increments whenever `model_fields` changes.
    others_visibility: See `BatchLayout`.
    others_decorated: See `BatchLayout`.
    status: Optional `(nsim,)` int32 `mjtWarning` per row (0 = ok).
  """

  nsim: int
  active_sim: int
  offsets: np.ndarray
  state_sig: int
  states: np.ndarray
  model_fields: dict[str, np.ndarray]
  fields_seq: int
  others_visibility: studio_sim.OthersVisibility = (
      studio_sim.OthersVisibility.VISIBLE
  )
  others_decorated: bool = False
  status: np.ndarray | None = None


def _parse_shown_ids(text: str, nsim: int = 0) -> np.ndarray | None:
  """Parses a comma-separated list of simulation indices.

  Spaces before/after numbers or commas are allowed. Duplicate indices are
  removed while preserving order, and indices outside `0 .. nsim - 1` (when
  `nsim > 0`) are ignored. Returns `None` if any non-empty token is not an
  integer or no valid indices remain.

  Args:
    text: Comma-separated simulation indices (e.g. `"0, 3, 7"`).
    nsim: Total number of simulations in the batch, or 0 if unbounded.

  Returns:
    A 1-D int64 array of unique valid simulation indices, or `None`.
  """
  seen: set[int] = set()
  ids: list[int] = []
  for raw in text.split(','):
    tok = raw.strip()
    if not tok:
      continue
    try:
      sim_id = int(tok)
    except ValueError:
      return None
    if sim_id < 0 or (nsim > 0 and sim_id >= nsim):
      continue
    if sim_id not in seen:
      seen.add(sim_id)
      ids.append(sim_id)
  return np.array(ids, dtype=np.int64) if ids else None


class Batch:
  """The viewer's mirror of the simulations of a batch, see module doc."""

  def __init__(self) -> None:
    self.layout = BatchLayout()
    # Total number of simulations in the batch on the sim side.
    self.nsim = 0
    # Global simulation index mirrored into `(model, data)`—not an index into
    # `_ids` (unlike `BatchView.active_sim`)—or None if separate from the batch.
    self.active_sim: int | None = 0
    # Global simulation indices (0 .. nsim - 1) for the rows currently stored
    # in `_states`.
    self._ids = np.empty(0, dtype=np.int64)
    self._state_sig = 0
    # `(len(_ids), state_size)` float64 poses, aligned row-for-row with `_ids`.
    self._states: np.ndarray | None = None
    # Optional `(len(_ids),)` int32 warning codes, aligned row-for-row with
    # `_ids`.
    self._status: np.ndarray | None = None
    self._model_fields: dict[str, np.ndarray] = {}
    self._fields_seq = 0
    self._fields_ids = np.empty(0, dtype=np.int64)
    # Viewer's requested shown count and window; may differ from `_ids` for one
    # frame while a selection change is in flight. 0 until the first snapshot.
    self._shown_nsim = 0
    self._window_start = 0
    self._custom_ids: np.ndarray | None = None
    # Monotonic id of the latest viewer-side active-sim selection, the sim
    # selected until the sim side confirms it, and the sim currently held by
    # `(model, data)` so an off-window pending switch stays on the old slot.
    self._select_seq = 0
    self._pending_active: int | None = None
    self._displayed_active: int | None = 0
    # The viewer's model arrays that `_model_fields` write into, resolved once
    # when the fields arrive (see `apply_model_fields`), and copies of their
    # original values saved before the first per-sim override.
    self._field_arrays: dict[str, np.ndarray] = {}
    self._base_fields: dict[str, np.ndarray] = {}

  def reset(self) -> None:
    """Forgets the batched simulations, e.g. when the model changes."""
    layout = self.layout
    next_fields_seq = self._fields_seq + (1 if self._model_fields else 0)
    self.__init__()
    self.layout = layout
    self._fields_seq = next_fields_seq

  @property
  def shown_nsim(self) -> int:
    """How many simulations the viewer asks the sim side to show."""
    return self._shown_nsim

  @shown_nsim.setter
  def shown_nsim(self, value: int) -> None:
    self._shown_nsim = int(value)
    self._custom_ids = None

  @property
  def nstates(self) -> int:
    """Number of simulations the viewer currently has poses for."""
    return 0 if self._states is None else len(self._states)

  @property
  def enabled(self) -> bool:
    """Whether there are batched simulations to draw beyond `(model, data)`."""
    return self.nstates > 0 and (self.active_sim is None or self.nsim > 1)

  def _slot(self, sim: int | None) -> int | None:
    """Returns the local row index in `self._ids` for global `sim`."""
    if sim is None or len(self._ids) == 0:
      return None
    matches = np.nonzero(self._ids == sim)[0]
    return int(matches[0]) if len(matches) else None

  def _active_slot(self) -> int:
    """Local row index of the currently posed active sim, or `-1`."""
    slot = self._slot(self._displayed_active)
    return -1 if slot is None else slot

  def _fields_slot(self, sim: int | None) -> int | None:
    """Returns the row index in `_model_fields` for global `sim`."""
    if sim is None or len(self._fields_ids) == 0:
      return None
    matches = np.nonzero(self._fields_ids == sim)[0]
    return int(matches[0]) if len(matches) else None

  def _restore_fields(self, names: list[str], model: mujoco.MjModel) -> bool:
    """Restores saved base model arrays for `names` and refits bounds."""
    restored = [name for name in names if name in self._base_fields]
    if not restored:
      return False
    for name in restored:
      self._field_arrays[name][...] = self._base_fields.pop(name)
    batch_fields.update_geom_rbound(model, restored)
    return True

  def _apply_fields_for(self, sim: int | None, model: mujoco.MjModel) -> bool:
    """Copies `_model_fields` of `sim` into `model`'s resolved arrays."""
    slot = self._fields_slot(sim)
    if slot is None:
      return False
    applied = False
    for name, value in self._model_fields.items():
      if not 0 <= slot < len(value):
        continue
      self._field_arrays[name][...] = value[slot]
      applied = True
    if applied:
      batch_fields.update_geom_rbound(model, self._model_fields)
    return applied

  def _pose_sim(
      self, sim: int, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    """Poses `data` from `sim`'s row and clears stale forces."""
    slot = self._slot(sim)
    if self._states is None or slot is None:
      return
    self._apply_fields_for(sim, model)
    data.xfrc_applied[:] = 0
    mujoco.mj_setState(model, data, self._states[slot], self._state_sig)
    mujoco.mj_forward(model, data)
    self._displayed_active = sim

  def _update_window_start(self) -> None:
    """Keeps `active_sim` inside the shown `ids` window."""
    if self.nsim <= 0 or self._shown_nsim <= 0:
      self._window_start = 0
      return
    nshown = min(max(self._shown_nsim, 1), self.nsim)
    if self.active_sim is not None:
      if self.active_sim < self._window_start:
        self._window_start = self.active_sim
      elif self.active_sim >= self._window_start + nshown:
        self._window_start = self.active_sim - nshown + 1
    self._window_start = min(
        max(self._window_start, 0), max(self.nsim - nshown, 0)
    )

  def shown_ids(self) -> np.ndarray:
    """Returns the global simulation indices the viewer asks the sim to show.

    May differ from the latest received snapshot for one frame while a selection
    change is in flight.

    Returns:
      A 1-D int64 array of global simulation indices.
    """
    if self.nsim <= 0:
      return np.empty(0, dtype=np.int64)
    if self._custom_ids is not None:
      valid = self._custom_ids[
          (self._custom_ids >= 0) & (self._custom_ids < self.nsim)
      ]
      if len(valid) > 0:
        return valid.copy()
    self._update_window_start()
    nshown = min(max(self._shown_nsim, 1), self.nsim)
    return np.arange(
        self._window_start, self._window_start + nshown, dtype=np.int64
    )

  def shown_ids_csv(self) -> str:
    """Returns `shown_ids()` formatted as a comma-separated string."""
    return ', '.join(str(int(i)) for i in self.shown_ids())

  def set_shown_ids_csv(
      self,
      text: str,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> bool:
    """Sets an explicit (possibly non-contiguous) list of sim IDs to show.

    Parses a comma-separated list of simulation indices, updates `shown_nsim` to
    the parsed length, and activates the first parsed ID if `active_sim` is not
    in the new list.

    Args:
      text: Comma-separated simulation indices (e.g. `"0, 3, 7"`).
      model: Viewer model, used if `active_sim` changes.
      data: Viewer data, posed if `active_sim` changes.

    Returns:
      True if the shown IDs were updated; False if `text` had no valid indices.
    """
    parsed = _parse_shown_ids(text, self.nsim)
    if parsed is None:
      return False
    self._custom_ids = parsed
    self._shown_nsim = len(parsed)
    if self.active_sim is not None and int(self.active_sim) not in parsed:
      self.set_active_sim(int(parsed[0]), model, data)
    return True

  def failed_sims(self) -> list[tuple[int, int]]:
    """Returns `[(sim_id, warning_code), ...]` for sims with status != 0."""
    if self._status is None or len(self._status) != self.nstates:
      return []
    return [
        (int(self._ids[i]), int(self._status[i]))
        for i in range(self.nstates)
        if self._status[i] != 0
    ]

  def apply_snapshot(
      self,
      event: messages.StateSnapshot,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> bool:
    """Applies a `StateSnapshot` carrying a `BatchStates` payload.

    Both the batch rows and `event.state` are applied atomically. While a
    viewer-side `set_active_sim` awaits the sim side's confirmation
    (`event.batch.seq < self._select_seq`), `event.state` still holds the
    previous active sim, so `data` is posed from the newly selected sim's row
    in `event.batch` instead.

    Args:
      event: The incoming `StateSnapshot`.
      model: The viewer's model.
      data: The viewer's data.

    Returns:
      True if `event` carried a valid batch (and `data` was updated); False if
      `event` had no batch or its row size did not match `model`.
    """
    # Clear stale batch state and restore overridden model fields if detached.
    if event.batch is None:
      if self.nstates > 0 or self._model_fields:
        restored = self._restore_fields(list(self._model_fields), model)
        self.reset()
        if restored:
          mujoco.mj_forward(model, data)
      return False
    batch_states = event.batch

    # Validate pose rows and store the received batch state and warning codes.
    states = np.asarray(batch_states.states, dtype=np.float64)
    size = mujoco.mj_stateSize(model, batch_states.state_sig)
    if states.ndim != 2 or states.shape[1] != size or len(states) == 0:
      return False
    ids = np.asarray(batch_states.ids, dtype=np.int64)
    if ids.ndim != 1 or len(ids) != len(states):
      ids = np.arange(len(states), dtype=np.int64)
    self._states = np.ascontiguousarray(states)
    self._ids = np.ascontiguousarray(ids)
    self._state_sig = batch_states.state_sig
    self.nsim = max(int(batch_states.nsim), len(states), int(ids.max()) + 1)
    if batch_states.status is not None:
      status = np.asarray(batch_states.status, dtype=np.int32)
      self._status = (
          np.ascontiguousarray(status)
          if status.shape == (len(states),)
          else None
      )
    else:
      self._status = None

    # Reconcile active_sim with any in-flight selection and set initial layout.
    prev_displayed = self._displayed_active
    was_pending = self._pending_active is not None
    if not was_pending:
      self.active_sim = batch_states.active_sim
    elif batch_states.seq >= self._select_seq:
      self._pending_active = None
      self.active_sim = batch_states.active_sim
    if self.active_sim is not None:
      self.active_sim = min(max(int(self.active_sim), 0), self.nsim - 1)
    if self.shown_nsim == 0:
      self.shown_nsim = len(states)
      if self.active_sim is None and self.layout == BatchLayout():
        self.layout.spacing = 0.0
        self.layout.others_visibility = OthersVisibility.TRANSPARENT
    self._update_window_start()

    # While a viewer switch awaits confirmation, pose from the batch window so
    # `(model, data)` never jumps to offset 0 as a duplicate primary.
    if self._pending_active is not None:
      # Target sim is already in the window: pose it immediately.
      if (
          self.active_sim is not None
          and self._slot(self.active_sim) is not None
      ):
        self._pose_sim(self.active_sim, model, data)
        return True

      # Target sim is off-window: keep animating the previous displayed sim.
      if (
          self._displayed_active is not None
          and self._slot(self._displayed_active) is not None
      ):
        self._pose_sim(self._displayed_active, model, data)
        return True

      # Neither sim is in this window: fall back to the snapshot's primary sim.
      snap_active = batch_states.active_sim
      self._displayed_active = (
          None
          if snap_active is None
          else min(max(int(snap_active), 0), self.nsim - 1)
      )
    else:
      self._displayed_active = self.active_sim

    # Mirror active model fields on switch and apply the primary state.
    fields_applied = False
    if was_pending or self._displayed_active != prev_displayed:
      fields_applied = self._apply_fields_for(self._displayed_active, model)
    if len(event.state) == mujoco.mj_stateSize(model, event.state_sig):
      mujoco.mj_setState(model, data, event.state, event.state_sig)
      mujoco.mj_forward(model, data)
    elif fields_applied:
      mujoco.mj_forward(model, data)
    return True

  def apply_model_fields(
      self,
      event: messages.BatchModelFieldsSnapshot,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Takes the per-sim model fields from a snapshot; no-op if unchanged.

    A field is kept if its name is in `batch_fields.SUPPORTED_MODEL_FIELDS` and
    its rows have the shape of the model's array of that name; others are
    dropped with a warning. The model's arrays are resolved here, once, so
    applying a sim later is a plain copy.

    Args:
      event: The snapshot.
      model: The viewer's model, whose arrays the fields are mirrored into.
      data: The viewer's data, recomputed if the active sim's fields changed.
    """
    # Filter to supported fields, copy/coerce to model dtypes, and check shapes
    # (copied because fields are compared on the next snapshot and senders may
    # reuse their buffers).
    fields = {}
    arrays = {}
    for name, value in event.fields.items():
      if name not in batch_fields.SUPPORTED_MODEL_FIELDS:
        continue
      array = getattr(model, name)
      value = np.array(value, dtype=array.dtype, order='C')
      if value.ndim < 1 or value.shape[1:] != array.shape:
        logging.warning(
            'Ignoring per-sim model field %s of shape %s: the model has %s',
            name,
            value.shape,
            array.shape,
        )
        continue
      fields[name] = value
      arrays[name] = array

    # Skip rebuilding if neither the IDs nor any field arrays changed.
    fields_ids = np.array(event.ids, dtype=np.int64, order='C')
    if (
        np.array_equal(fields_ids, self._fields_ids)
        and fields.keys() == self._model_fields.keys()
        and all(
            np.array_equal(value, self._model_fields[name])
            for name, value in fields.items()
        )
    ):
      return

    # Restore any previously overridden field absent from the new snapshot, and
    # save base copies for newly overridden arrays before writing into them.
    removed = [name for name in self._model_fields if name not in fields]
    restored = self._restore_fields(removed, model)
    for name, array in arrays.items():
      self._base_fields.setdefault(name, array.copy())

    # Commit the fields, bump fields_seq, and mirror into the displayed model.
    self._model_fields = fields
    self._fields_ids = fields_ids
    self._field_arrays = arrays
    self._fields_seq += 1
    batch_fields.clear_sameframe_shortcuts(model, fields)
    applied = self._apply_fields_for(self._displayed_active, model)
    if applied or restored:
      mujoco.mj_forward(model, data)

  def spacing(self, model: mujoco.MjModel) -> float:
    """The grid spacing in use, resolving the automatic default."""
    spacing = float(self.layout.spacing)
    if spacing >= 0.0:  # Not negative and not NaN.
      return spacing
    return 2.0 * float(model.stat.extent)

  def _offsets(self, model: mujoco.MjModel) -> np.ndarray:
    """Returns the `(nstates, 3)` row-major float32 grid offset of each sim."""
    count = max(self.nstates, 1)
    spacing = self.spacing(model)
    columns = self.layout.columns or math.ceil(math.sqrt(max(self.nsim, count)))
    sim_ids = (
        self._ids
        if len(self._ids) == count
        else np.arange(count, dtype=np.int64)
    )
    grid = np.zeros((count, 3), dtype=np.float32)
    grid[:, 0] = (sim_ids % columns) * spacing
    grid[:, 1] = (sim_ids // columns) * spacing
    return grid

  def active_offset(self, model: mujoco.MjModel) -> np.ndarray | None:
    """Returns the active simulation's `(3,)` grid offset, or None."""
    if not self.enabled:
      return None
    slot = self._active_slot()
    if slot < 0:
      return None
    return self._offsets(model)[slot]

  def pick(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      camera: mujoco.MjvCamera,
      x: float,
      y: float,
      aspect_ratio: float,
      vis_options: mujoco.MjvOption,
  ) -> tuple[ux.PickResult, int]:
    """Picks the object under the cursor across the simulations drawn.

    Like `ux.Pick`, which it extends to the other simulations when they are
    drawn: each is picked at its grid offset, with its own model fields and
    pose, and the nearest hit wins. The point is in the hit sim's own
    coordinates, so after `set_active_sim` on that sim it can be used as is.

    Args:
      model: The viewer's model (written to while picking, restored after).
      data: The viewer's data, posed to the active sim.
      camera: The viewer's camera.
      x: Cursor position across the viewport, in [0, 1].
      y: Cursor position down the viewport, in [0, 1].
      aspect_ratio: The viewport's width over height.
      vis_options: The visualization options (geom groups to pick).

    Returns:
      The pick result and the global sim index it is in (the active one on a
      miss, or `-1` when `active_sim is None`).
    """
    view = self.view(model) if self.enabled else None
    picked, slot = ux.PickBatch(
        model, data, camera, x, y, aspect_ratio, vis_options, view
    )
    if 0 <= slot < len(self._ids):
      return picked, int(self._ids[slot])
    return picked, (-1 if self.active_sim is None else self.active_sim)

  def set_active_sim(
      self,
      sim: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Makes `sim` the active one and poses `data` from its last state.

    The sim side is told with the next `BatchSelectSnapshot` (see
    `select_snapshot`); `data` is seeded from the viewer's latest snapshot so
    the switch is visible before the sim side's next sync. Each simulation stays
    at its own grid cell, so the grid and free camera do not move.

    Args:
      sim: The global simulation index to activate, clamped to `0 .. nsim - 1`.
      model: The viewer's model.
      data: The viewer's data, posed to `sim`.
    """
    # Ignore in rollout-only mode or before poses arrive; clamp to the batch.
    if self.nstates == 0 or self.active_sim is None:
      return
    sim = min(max(int(sim), 0), self.nsim - 1)
    if sim == self.active_sim:
      return

    # Keep the new active sim visible in any custom ID list or sliding window.
    old_active = self.active_sim
    self.active_sim = sim
    if self._custom_ids is not None and sim not in self._custom_ids:
      custom = self._custom_ids.copy()
      matches = np.nonzero(custom == old_active)[0]
      if matches.size:
        custom[int(matches[0])] = sim
      else:
        custom[0] = sim
      self._custom_ids = custom
    self._update_window_start()

    # Mark the switch pending until the sim echoes seq, and pose immediately
    # when the target sim is already in the shown window.
    self._select_seq += 1
    self._pending_active = sim
    self._pose_sim(sim, model, data)

  def select_snapshot(self) -> messages.BatchSelectSnapshot | None:
    """The viewer's request to the sim side, or None before a snapshot."""
    if self.nsim == 0:
      return None
    return messages.BatchSelectSnapshot(
        active_sim=self.active_sim,
        ids=self.shown_ids(),
        seq=self._select_seq,
    )

  def view(self, model: mujoco.MjModel) -> BatchView | None:
    """This frame's input to `BatchedModelScene`, or None if not enabled."""
    if not self.enabled:
      return None
    assert self._states is not None
    n = self.nstates
    fields = {}
    if np.array_equal(self._fields_ids[:n], self._ids):
      fields = {
          k: v[:n] for k, v in self._model_fields.items() if len(v) >= n
      }
    return BatchView(
        nsim=n,
        active_sim=self._active_slot(),
        offsets=self._offsets(model),
        state_sig=self._state_sig,
        states=self._states,
        model_fields=fields,
        fields_seq=self._fields_seq,
        others_visibility=self.layout.others_visibility,
        others_decorated=self.layout.others_decorated,
        status=self._status,
    )
