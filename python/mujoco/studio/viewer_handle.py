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
"""Viewer handle and event handlers for the simulation side."""

import contextlib
import copy
import dataclasses
import logging
import os
from typing import Any, Callable, Iterable
import mujoco
from mujoco.studio import batch_source
from mujoco.studio import endpoints
from mujoco.studio import hot_reload
from mujoco.studio import messages
from mujoco.studio import parser
from mujoco.studio import plugin_registry
import numpy as np

logger = logging.getLogger(__name__)

# Launcher-owned liveness check: returns True while the viewer is still alive.
# This enables the handle to notice a viewer died without sending ExitEvent.
IsAliveFn = Callable[[], bool]

# Launcher-owned shutdown function: waits up to the given timeout (seconds) for
# the viewer to finish after close() has sent the ExitEvent. Waiting lets the
# viewer release its resources before the interpreter tears itself down.
ShutdownFn = Callable[[float], None]

# Launcher-owned error forwarder: raises any unhandled exception that
# terminated the viewer thread.
ForwardErrorFn = Callable[[], None]


@dataclasses.dataclass(frozen=True)
class SimInitEvent(messages.Event):
  """Lifecycle event dispatched locally once when ``ViewerHandle`` initializes.

  ``plugin.SimPlugin`` caches ``event.handle`` as ``self.handle`` above
  ``CRITICAL`` priority, so ``self.handle`` is already set when subclass
  handlers run (raising aborts the launch and shuts down the viewer unless the
  plugin is watched for hot reload).
  """

  handle: 'ViewerHandle'


@dataclasses.dataclass
class _BatchStream:
  """What `ViewerHandle` keeps between syncs about streaming `handle.batch`.

  A fresh instance is the reset state for a new model.
  """

  # Global indices of the simulations streamed in `BatchStates`; None until the
  # first sync, which picks the first `batch.default_shown_nsim`.
  ids: np.ndarray | None = None

  # The `BatchSelectSnapshot.seq` last applied, echoed in `BatchStates.seq`.
  seq: int = 0

  # The last `BatchModelFieldsSnapshot` sent, to skip unchanged ones.
  last_fields: messages.BatchModelFieldsSnapshot | None = None


def _clamp_shown_ids(
    ids: np.ndarray | None,
    nsim: int,
    default_nsim: int = batch_source.DEFAULT_NSIM,
) -> np.ndarray:
  """Filters `ids` to `0 .. nsim - 1`, or the first `default_nsim`."""
  if ids is not None:
    valid = ids[(ids >= 0) & (ids < nsim)]
    if len(valid) > 0:
      return valid
  return np.arange(min(max(int(default_nsim), 1), nsim), dtype=np.int64)


# The state kept by reload(keep_state=True): everything mj_getState saves
# except the solver warmstart and the applied forces. Leaving out xfrc_applied,
# which has an entry per body, lets bodies without joints be added or removed
# without a restart.
_KEEP_STATE_SIG = int(
    mujoco.mjtState.mjSTATE_FULLPHYSICS
    | mujoco.mjtState.mjSTATE_CTRL
    | mujoco.mjtState.mjSTATE_EQ_ACTIVE
    | mujoco.mjtState.mjSTATE_MOCAP_POS
    | mujoco.mjtState.mjSTATE_MOCAP_QUAT
    | mujoco.mjtState.mjSTATE_USERDATA
)


def _state_layout(model: mujoco.MjModel) -> tuple[object, ...]:
  """Returns an equality key for what ``_KEEP_STATE_SIG`` refers to."""
  # Two models with equal keys can exchange state. Names and types are included
  # so reordering is noticed even when sizes match; swapping two unnamed
  # elements of the same type is not. Only sensors with history and tendons or
  # flexes with plastic state are included, so edits to ordinary ones do not
  # restart the simulation.
  mocap_names = [''] * model.nmocap
  if model.nmocap:
    for i in np.flatnonzero(model.body_mocapid >= 0).tolist():
      mocap_names[model.body_mocapid[i]] = model.body(i).name

  history = ()
  if model.nhistory:
    hist = np.flatnonzero(model.sensor_historyadr >= 0)
    history = (
        model.actuator_history.tobytes(),
        model.actuator_historyadr.tobytes(),
        tuple(model.sensor(i).name for i in hist.tolist()),
        model.sensor_type[hist].tobytes(),
        model.sensor_dim[hist].tobytes(),
        model.sensor_history[hist].tobytes(),
        model.sensor_historyadr[hist].tobytes(),
    )

  plastic = ()
  if model.nplastic:
    pten = np.flatnonzero(model.tendon_plasticadr >= 0)
    pflex = np.flatnonzero(model.flex_plasticadr >= 0)
    plastic = (
        model.jnt_plasticadr.tobytes(),
        tuple(model.tendon(i).name for i in pten.tolist()),
        model.tendon_plasticadr[pten].tobytes(),
        tuple(
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_FLEX, i) or ''
            for i in pflex.tolist()
        ),
        model.flex_plasticadr[pflex].tobytes(),
        model.flex_plasticmode[pflex].tobytes(),
        model.flex_dim[pflex].tobytes(),
        model.flex_elemnum[pflex].tobytes(),
        model.flex_edgenum[pflex].tobytes(),
        model.flex_interp[pflex].tobytes(),
        model.flex_cellnum[pflex].tobytes(),
    )

  return (
      mujoco.mj_stateSize(model, _KEEP_STATE_SIG),
      tuple(model.joint(i).name for i in range(model.njnt)),
      model.jnt_type.tobytes(),
      tuple(model.actuator(i).name for i in range(model.nactuator)),
      model.actuator_ctrlnum.tobytes(),
      model.actuator_actnum.tobytes(),
      tuple(mocap_names),
      tuple(model.equality(i).name for i in range(model.neq)),
      model.eq_type.tobytes(),
      tuple(
          mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_PLUGIN, i) or ''
          for i in range(model.nplugin)
      ),
      model.plugin.tobytes(),
      model.plugin_statenum.tobytes(),
      model.nhistory,
      history,
      model.nplastic,
      plastic,
      model.nuserdata,
  )


@dataclasses.dataclass(frozen=True)
class _SavedState:
  """The state saved by ``mj_getState`` and the layout it was saved with."""

  layout: tuple[object, ...]
  values: np.ndarray

  @classmethod
  def read(
      cls, model: mujoco.MjModel, data: mujoco.MjData
  ) -> '_SavedState | None':
    """Snapshots ``_KEEP_STATE_SIG`` from ``data``, or None if untouched."""
    values = np.empty(mujoco.mj_stateSize(model, _KEEP_STATE_SIG), np.float64)
    mujoco.mj_getState(model, data, values, _KEEP_STATE_SIG)
    # Skip saving when data is still at the model's initial state, so XML edits
    # to initial poses or eq_active show right away when paused or after Reset.
    if data.time == 0.0:
      fresh = np.empty(len(values), np.float64)
      mujoco.mj_getState(model, mujoco.MjData(model), fresh, _KEEP_STATE_SIG)
      if np.array_equal(values, fresh, equal_nan=True):
        return None
    return cls(layout=_state_layout(model), values=values)

  def write(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Restores the saved state into ``data`` if the model layout matches."""
    # TODO(matijak): Consider matching joints, actuators and mocap bodies by
    # name when the layout has changed, instead of restarting. A user who adds
    # or removes an object while the robot holds a pose would then see the
    # robot stay in that pose, with its controls and mocap targets, and only a
    # new object appear at its initial pose. Unnamed joints, actuators and
    # mocap bodies cannot be matched, so they would still be reset.
    if (
        mujoco.mj_stateSize(model, _KEEP_STATE_SIG) == len(self.values)
        and _state_layout(model) == self.layout
    ):
      mujoco.mj_setState(model, data, self.values, _KEEP_STATE_SIG)


class ViewerHandle:
  """A handle for interacting with a running viewer application from the sim."""

  def __init__(
      self,
      sim_endpoint: endpoints.SimEndpoint,
      *,
      sim_plugins: list[Any] | None = None,
      supports_point_cloud: bool = False,
      is_alive_fn: IsAliveFn | None = None,
      shutdown_fn: ShutdownFn | None = None,
      forward_error_fn: ForwardErrorFn | None = None,
  ) -> None:
    """Initializes the ViewerHandle.

    Args:
      sim_endpoint: The endpoint to use for communication with the viewer.
      sim_plugins: Optional list of plugin instances for sim-side processing,
        are classes with methods decorated with ``@handler``.
      supports_point_cloud: Whether the viewer can display point clouds.
      is_alive_fn: Optional liveness check; without one the viewer is assumed to
        be running until ``close()`` is called.
      shutdown_fn: Optional launcher-owned shutdown hook, called by ``close()``.
      forward_error_fn: Optional hook that raises any unhandled exception from
        the viewer thread.
    """

    self._supports_point_cloud = supports_point_cloud
    self._sim_endpoint = sim_endpoint
    self._is_running = True
    # Set by request_stop(), possibly from another thread.
    self._stop_requested = False
    self._is_alive_fn = is_alive_fn
    self._shutdown_fn = shutdown_fn
    self._forward_error_fn = forward_error_fn
    self.model: mujoco.MjModel | None = None
    self.data: mujoco.MjData | None = None
    self.model_path: str = ''
    # Cached copy of model.opt from the last sync, used to detect in-place
    # model.opt edits across step handlers without deep-copying model.opt on
    # every step when options are unchanged.
    self._last_opt: mujoco.MjOption | None = None
    # Optional source of batched simulations (e.g. MjBatchSource(batch)).
    self.batch: batch_source.BatchSource | None = None
    self._batch_stream = _BatchStream()

    # Model files on disk (from model_path or set_model(watch=...)) to watch for
    # changes; Python plugin .py files are watched by hot_reload.tick() instead.
    self._watched: tuple[str, ...] = ()
    # Polls _watched (plus <include>s and assets) when model hot reload is on.
    self._model_files: hot_reload.FileWatcher | None = None
    # The state to carry over to the next model; set only while
    # reload(keep_state=True) is dispatching.
    self._kept_state: _SavedState | None = None

    # Instantiate handlers from user plugins + framework defaults.
    all_sim_plugins: list[Any] = list(sim_plugins or [])
    all_sim_plugins.append(self)
    self._sim_plugins = plugin_registry.PluginRegistry(all_sim_plugins)

    # Hand the plugins a reference to this handle. Dispatched last, so that a
    # plugin's handler sees a fully constructed handle.
    try:
      hot_reload.register(self._sim_plugins, self)
      self._sim_plugins.dispatch(SimInitEvent(handle=self))
    except BaseException as ex:  # pylint: disable=broad-exception-caught
      # Launchers start the viewer before they construct the handle, so one is
      # already running. Raising out of __init__ means the caller never gets a
      # handle and never enters the ``with`` block, so nothing else will ever
      # call close(): shut the viewer down here or it is left running with no
      # way to stop it.
      self._is_running = False
      self.close(reason=messages.describe_exception(ex))
      raise

  def close(self, reason: str = '') -> None:
    """Signals the viewer to exit and waits for it to shut down.

    Re-raises any unhandled exception that terminated the viewer thread, so a
    viewer-side failure surfaces on the sim side rather than being lost.

    Args:
      reason: Why the viewer is being closed, when this is not a normal exit
        (see ExitEvent.reason). The web viewer shows it in the browser.
    """
    exit_event = messages.ExitEvent(reason=reason)
    try:
      if self._is_running:
        self._is_running = False
        self.dispatch(exit_event)
    finally:  # Finish the teardown even if an ExitEvent handler raised.
      try:
        self.send_to_viewer(exit_event)
      except Exception:  # pylint: disable=broad-exception-caught
        pass  # Ignore exceptions, the viewer may have already closed.
      if self._shutdown_fn is not None:
        self._shutdown_fn(5.0)
        self._shutdown_fn = None
      self._sim_endpoint.close()
      if self._forward_error_fn is not None:
        self._forward_error_fn()

  def __enter__(self) -> 'ViewerHandle':
    return self

  def __exit__(
      self,
      exc_type: type[BaseException] | None,
      exc_val: BaseException | None,
      exc_tb: Any,
  ) -> None:
    # An exception leaving the ``with`` block ends the session: tell the viewer
    # which one, so the browser can show it when the page goes dead.
    self.close(reason=messages.describe_exception(exc_val))

  def request_stop(self) -> None:
    """Asks the sim loop to exit; safe to call from any thread.

    The next ``is_running()`` call closes the handle (on the sim thread, so sim
    plugins still get their ``ExitEvent``) and returns False.
    """
    self._stop_requested = True

  def is_running(self) -> bool:
    """Returns True while the viewer is open.

    Closes the handle once the viewer has gone away or ``request_stop()`` was
    called, so this is also where an unhandled viewer-thread exception is
    re-raised (see ``close()``).
    """
    if (
        not self._is_running
        or self._stop_requested
        or (self._is_alive_fn is not None and not self._is_alive_fn())
    ):
      self.close()
    return self._is_running

  def set_point_cloud(
      self, points: np.ndarray, colors: np.ndarray | None = None,
      point_size: float = 2.0,
  ) -> None:
    """Replaces the native Studio cloud, or clears it with zero rows.

    Points are world-space XYZ rows. Optional RGB rows are in [0, 1].
    Point size is in pixels, subject to the graphics backend's limits.
    """
    if not self._supports_point_cloud:
      raise NotImplementedError('Point clouds require native MuJoCo Studio.')
    xyz = np.asarray(points, dtype=np.float32)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
      raise ValueError('points must be a finite (N, 3) array.')
    if not 0 < point_size <= np.finfo(np.float32).max:
      raise ValueError('point_size must be finite and positive.')
    if colors is not None:
      rgb = np.asarray(colors, dtype=np.float32)
      if rgb.shape != xyz.shape or not ((rgb >= 0) & (rgb <= 1)).all():
        raise ValueError('colors must match points and be in [0, 1].')

    # Interleaved attributes consumed by CreatePointCloud. UV.x carries size.
    vertices = np.zeros(len(xyz), dtype=[
        ('xyz', '3f4'), ('rgba', '4u1'), ('uv', '2f4')
    ])
    vertices['xyz'] = xyz
    vertices['rgba'] = 255
    if colors is not None:
      vertices['rgba'][:, :3] = np.rint(rgb * 255)
    vertices['uv'][:, 0] = point_size
    self.send_to_viewer(messages.PointCloudSnapshot(vertices.tobytes()))

  def send_to_viewer(self, message: messages.Message) -> None:
    """Sends an event or snapshot message to the viewer process.

    Args:
      message: The message to send.
    """
    self._sim_endpoint.send_to_viewer(message)

  def send_if_changes(
      self, *make_messages: messages.MakeMessage
  ) -> contextlib.AbstractContextManager[None]:
    """Sends the messages that change during the ``with`` block to the viewer.

    Calls each ``make_message()`` on entering and on leaving the block and
    sends those that differ. Nothing is sent if the handle is closed or its
    model is replaced during the block.
    """
    model = self.model
    return messages.send_if_changes(
        self.send_to_viewer,
        *make_messages,
        should_send=lambda: self._is_running and self.model is model,
    )

  def dispatch(self, message: messages.Message) -> None:
    """Dispatches a message to sim-side handlers in priority order."""
    self._sim_plugins.dispatch(message)

  def set_model(
      self,
      model: mujoco.MjSpec | mujoco.MjModel,
      path: str = '',
      data: mujoco.MjData | None = None,
      *,
      watch: Iterable[str | os.PathLike[str]] = (),
  ) -> None:
    """Publishes ``model`` to sim plugins and the viewer as the current model.

    Can be called from a ``LoadModelEvent`` handler (which returns ``True`` to
    consume the event; see ``LoadModelEvent``) or from any other sim-side
    handler (e.g. a GUI event handler)::

      @messages.handler
      def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        spec = mujoco.MjSpec()
        ...
        self.handle.set_model(spec)
        return True

    Args:
      model: The new model, or an ``MjSpec`` to compile.
      path: The file that produced ``model``, if any; see ``ModelEvent.path``.
      data: The data for ``model``; a fresh ``MjData`` is created when None.
      watch: Extra files read by a Python scene while building ``model`` (e.g. a
        base XML loaded with ``MjSpec.from_file('robot.xml')`` to make the
        initial spec). A model file loaded via ``path`` is already watched
        automatically; ``watch`` lets a Python scene (where ``path`` is empty)
        also trigger ``reload(keep_state=True)`` when those files or their
        ``<include>``s and assets are saved.
    """
    # Compile the spec if needed and create data when not provided.
    if isinstance(model, mujoco.MjSpec):
      model = model.compile()
    if data is None:
      data = mujoco.MjData(model)
      if self._kept_state is not None:
        self._kept_state.write(model, data)

    # Normalize the model path and the files to watch for model hot reload.
    model_path = os.path.abspath(path) if path else ''
    watched = [os.path.abspath(os.fspath(p)) for p in watch]
    if model_path:
      watched = [model_path, *watched]

    # Install the model and data, update the file watcher, and run mj_forward.
    self.model = model
    self.data = data
    self.model_path = model_path
    self._last_opt = copy.deepcopy(model.opt)
    self._watch_model(watched)
    mujoco.mj_forward(self.model, self.data)

    # Notify sim plugins and the viewer of the new model.
    event = messages.ModelEvent(model=model, path=model_path)
    self.dispatch(event)
    self.send_to_viewer(event)

  def reload(self, keep_state: bool = False) -> None:
    """Reloads the current model, as the Reload button does.

    Dispatches ``LoadModelEvent(path=self.model_path)``: a model file is parsed
    again, or a sim plugin that handles ``LoadModelEvent`` builds the model
    again (e.g. after a GUI event or ``HotReloadEvent``). Call on the sim
    thread.

    Args:
      keep_state: Whether the simulation carries on from where it was instead
        of restarting. The whole state (time, joint positions and velocities,
        controls, actuator activations, mocap poses and so on) is copied to
        the new model with ``mj_getState`` and ``mj_setState``, provided the
        new model has the same joints, actuators, mocap bodies, equality
        constraints, plugins, history buffers, and plastic state in the same
        order; otherwise the simulation starts from the new model's initial
        state. Once the simulation has moved or been edited from its initial
        state, an edit to an initial value, such as the starting position of a
        free body, only shows after a reset; while ``data`` still matches a
        fresh ``MjData`` for the previous model (e.g. paused or right after
        Reset), the restore is skipped so the new initial state takes effect
        right away. This applies to a model published during this call for
        which ``set_model`` creates the data.
    """
    if keep_state and self.model is not None and self.data is not None:
      self._kept_state = _SavedState.read(self.model, self.data)
    try:
      self.dispatch(messages.LoadModelEvent(path=self.model_path))
    finally:
      self._kept_state = None

  def _watch_model(self, files: Iterable[str]) -> None:
    """With model hot reload on, reloads the model when ``files`` are saved."""
    self._watched = tuple(dict.fromkeys(files))
    self._model_files = None
    if self._watched and hot_reload.watches_model():
      paths: list[str] = []
      for f in self._watched:
        paths.extend(parser.dependencies(f))
      self._model_files = hot_reload.watch_files(list(dict.fromkeys(paths)))

  def sync(
      self,
      model: mujoco.MjModel | None = None,
      data: mujoco.MjData | None = None,
  ) -> tuple[mujoco.MjModel | None, mujoco.MjData | None]:
    """Syncs the simulation with the viewer and returns the updated sim state.

    This method processes incoming messages from the viewer, dispatches
    ``PreStepEvent``, ``StepEvent``, and ``PostStepEvent`` so sim-side plugins
    can prepare, advance, and observe the simulation, and sends the resulting
    simulation state to the viewer as a snapshot.

    ``sync`` itself neither advances physics nor sleeps. When using
    ``run_sim_loop``, include a ``StepEvent`` plugin in ``sim_plugins`` (e.g.
    ``step_control.StepControl()`` for real-time-paced CPU stepping, or your
    own plugin to step differently) that also paces each iteration to avoid
    busy-spinning. Alternatively, a user script can write its own loop around
    ``sync`` and step and pace the simulation directly (see
    ``sample/custom_sim_loop.py``).

    Sim-side edits belong in handlers of those three events: ``sync`` checks
    ``model.opt`` for changes across ``PreStepEvent``, ``StepEvent``, and
    ``PostStepEvent`` and sends an ``MjOptionSnapshot`` to the viewer when it
    was modified.

    Args:
      model: Optional model owned by the caller's loop. If None, keeps
        simulating the model already on the handle (from ``set_model`` or
        ``LoadModelEvent``).
      data: The data for ``model``; ignored when ``model`` is None.

    Returns:
      The current model and data; rebind both, they may be new objects (e.g.
      after the viewer sends a ModelEvent).
    """
    # Read the viewer's queues before dispatching anything: a handler may close
    # the handle, and with it the endpoint (see close()).
    events = self._sim_endpoint.get_viewer_events()
    snapshots = self._sim_endpoint.get_viewer_snapshots()

    if model is not None:
      model_changed = model is not self.model
      self.model, self.data = model, data
      if model_changed:
        # Model passed directly to sync() has no file path to reload from.
        assert self.model is not None and self.data is not None
        self.model_path = ''
        self._watched = ()
        self._model_files = None
        self._last_opt = copy.deepcopy(self.model.opt)
        self._batch_stream = _BatchStream()
        self._sim_endpoint.send_to_viewer(messages.ModelEvent(model=self.model))
        self._sim_plugins.dispatch(
            messages.PostModelEvent(model=self.model, data=self.data)
        )

    # Apply edited plugin code between steps (no-op unless enabled). After the
    # caller's model is applied, so a model rebuilt here is returned to them.
    hot_reload.tick(self._sim_plugins, self)
    if not hot_reload.watches_model():
      self._model_files = None
    elif self._model_files is None and self._watched:
      # If hot reload was enabled after set_model() (for example when
      # constructing the handle directly), start watching on the next sync().
      self._watch_model(self._watched)
    if self._model_files is not None and self._model_files.poll():
      # An edit to the model should not restart the simulation.
      self.reload(keep_state=True)

    # Process incoming events from the viewer.
    for event in events:
      self.dispatch(event)

    # Process incoming snapshots from the viewer.
    for snapshot in snapshots:
      self.dispatch(snapshot)

    # Nothing left to step for once a handler has closed the handle.
    if self.model is not None and self._is_running:
      assert self.data is not None
      # Prepare, advance, and observe the simulation: dispatched locally to
      # sim-side plugins. Each phase re-reads self.model and self.data so a
      # set_model() call from a PreStepEvent handler (e.g. a hot-reload that
      # finished compiling in the background) is stepped and snapshotted.
      # Sim-side edits to model.opt happen in these handlers, so compare it
      # against the cached baseline after the three dispatches and send it to
      # the viewer only when modified.
      model_before_step = self.model
      if self._last_opt is None:
        self._last_opt = copy.deepcopy(self.model.opt)
      for event_cls in (
          messages.PreStepEvent,
          messages.StepEvent,
          messages.PostStepEvent,
      ):
        self._sim_plugins.dispatch(event_cls(model=self.model, data=self.data))
        if not self._is_running:  # A step handler closed the handle.
          return self.model, self.data
      batch_states = self._sync_batch()
      if (
          self._is_running
          and self.model is model_before_step
          and self.model.opt != self._last_opt
      ):
        self._last_opt = copy.deepcopy(self.model.opt)
        self.send_to_viewer(
            messages.MjOptionSnapshot(opt=copy.deepcopy(self._last_opt))
        )

      # Send the simulation state to the viewer process as a snapshot, reusing
      # the buffer from an unconsumed StateSnapshot when the viewer has not yet
      # drained the previous step.
      integration_sig = int(mujoco.mjtState.mjSTATE_INTEGRATION)
      integration_size = mujoco.mj_stateSize(self.model, integration_sig)
      unconsumed = self._sim_endpoint.reclaim_to_viewer(messages.StateSnapshot)
      if (
          isinstance(unconsumed, messages.StateSnapshot)
          and len(unconsumed.state) == integration_size
      ):
        integration_state = unconsumed.state
      else:
        integration_state = np.empty(integration_size, np.float64)
      mujoco.mj_getState(
          self.model,
          self.data,
          integration_state,
          integration_sig,
      )
      self._sim_endpoint.send_to_viewer(
          messages.StateSnapshot(
              state=integration_state,
              state_sig=integration_sig,
              batch=batch_states,
          ),
      )

    return self.model, self.data

  def _matching_batch(
      self,
  ) -> tuple[batch_source.BatchSource, mujoco.MjModel, mujoco.MjData] | None:
    """Returns `(batch, model, data)` when a matching batch is attached."""
    if (
        self.batch is None
        or self.model is None
        or self.data is None
        or not self.batch.matches(self.model)
    ):
      return None
    return self.batch, self.model, self.data

  def _shown_ids(self) -> np.ndarray | None:
    """Returns the ids of the simulations to stream for `self.batch`, or None.

    The viewer's selection, filtered to the batch, or the first
    `batch.default_shown_nsim` before it selects; the active simulation is
    always among them.
    """
    stream = self._batch_stream
    # Bail out if no matching non-empty batch is attached; clear the streamed
    # ids and cached fields because the viewer resets its batch state on a
    # `batch=None` snapshot.
    matched = self._matching_batch()
    if matched is None:
      stream.ids = None
      stream.last_fields = None
      return None
    batch, _, _ = matched
    nsim = batch.nsim
    if nsim <= 0:
      stream.ids = None
      stream.last_fields = None
      return None

    # Clamp the viewer's selection and slide the window to include active_sim.
    ids = _clamp_shown_ids(stream.ids, nsim, batch.default_shown_nsim)
    active = batch.active_sim
    if active is not None and active >= 0:
      active = min(max(int(active), 0), nsim - 1)
      if active not in ids:
        k = len(ids)
        start = min(max(active - k + 1, 0), max(nsim - k, 0))
        ids = np.arange(start, start + k, dtype=np.int64)
    stream.ids = ids
    return ids

  def _sync_batch_fields(self, ids: np.ndarray) -> None:
    """Sends `BatchModelFieldsSnapshot` for `ids` when changed."""
    assert self.batch is not None and self.model is not None
    stream = self._batch_stream
    fields = self.batch.model_fields(self.model, ids)
    # Fast path: source returned the same cached dict with unchanged ids.
    last = stream.last_fields
    if (
        last is not None
        and fields is last.fields
        and np.array_equal(ids, last.ids)
    ):
      return
    had_fields = last is not None and bool(last.fields)
    if not fields and not had_fields:
      return
    snap = messages.BatchModelFieldsSnapshot(fields=fields, ids=ids)
    if snap != last:
      stream.last_fields = snap if fields else None
      self._sim_endpoint.send_to_viewer(snap)

  def _init_batch_after_model(self) -> None:
    ids = self._shown_ids()
    if ids is None:
      return
    assert self.batch is not None and self.model is not None
    assert self.data is not None
    self.batch.sync_active(self.model, self.data)
    self._sync_batch_fields(ids)

  def _sync_batch(self) -> messages.BatchStates | None:
    ids = self._shown_ids()
    if ids is None:
      return None
    assert self.batch is not None and self.model is not None
    assert self.data is not None
    stream = self._batch_stream
    self.batch.sync_active(self.model, self.data)
    self._sync_batch_fields(ids)
    rows, state_sig = self.batch.states(self.model, ids)
    status = self.batch.status(ids)
    return messages.BatchStates(
        ids=ids,
        states=rows,
        state_sig=state_sig,
        active_sim=self.batch.active_sim,
        nsim=self.batch.nsim,
        seq=stream.seq,
        status=status,
    )

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_model(self, event: messages.ModelEvent) -> None:
    """Applies a newly loaded model and dispatches `PostModelEvent`."""
    if event.model is not self.model:
      # Only needed when ModelEvent is dispatched without calling set_model().
      self.model = event.model
      self.data = mujoco.MjData(event.model)
      self.model_path = event.path
      self._last_opt = copy.deepcopy(event.model.opt)
      self._watch_model([event.path] if event.path else [])
      mujoco.mj_forward(self.model, self.data)
    assert self.model is not None and self.data is not None
    self._batch_stream = _BatchStream()
    self.dispatch(
        messages.PostModelEvent(
            model=self.model, data=self.data, path=event.path
        )
    )
    self._init_batch_after_model()

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_load_model(self, event: messages.LoadModelEvent) -> None:
    """Loads the requested file, unless a sim plugin consumed the event."""
    path = event.path or self.model_path
    if path:  # Else no plugin provided a model and there is no file.
      # Normalize so relative and absolute paths to a file match.
      self._load_file(os.path.abspath(path))

  def _load_file(self, path: str) -> None:
    """Loads and publishes ``path``, keeping the previous model on error."""
    if self.model is None:
      # Record path before loading so Reload can retry a broken initial file.
      self.model_path = path
    try:
      model = parser.load(path)
    except Exception as e:  # pylint: disable=broad-exception-caught
      if path == self.model_path and self._model_files is None:
        self._watch_model([path])  # So that saving a fix loads it.
      # A broken file must not take down the running viewer.
      logger.exception('Loading %r failed; keeping the previous model.', path)
      self._report_model_status(
          messages.ReloadStatus.FAILED, f'Loading {path!r} failed: {e}'
      )
      return
    self.set_model(model, path=path)
    self._report_model_status(messages.ReloadStatus.OK)

  def _report_model_status(
      self, status: messages.ReloadStatus, details: str = ''
  ) -> None:
    """Tells sim and viewer plugins how loading the model file went."""
    event = messages.ReloadStatusEvent(
        messages.ReloadStatusEvent.MODEL, status, details
    )
    self.dispatch(event)
    if self._is_running:
      self.send_to_viewer(event)

  def _set_state(
      self,
      state: np.ndarray,
      state_sig: int,
      *,
      forward: bool = False,
      wake_ctrl: bool = False,
  ) -> None:
    """Applies a state array to sim data and optionally runs mj_forward."""
    if self.model is not None and self.data is not None:
      state_size = mujoco.mj_stateSize(self.model, state_sig)
      if len(state) == state_size:
        messages.apply_state(
            self.model, self.data, state, state_sig, wake_ctrl=wake_ctrl
        )
        if forward:
          mujoco.mj_forward(self.model, self.data)

  def _apply_batch_state(
      self, state: np.ndarray, state_sig: int, *, wake_ctrl: bool = False
  ) -> None:
    matched = self._matching_batch()
    if matched is not None:
      batch, model, data = matched
      batch.apply_state(model, data, state, state_sig, wake_ctrl=wake_ctrl)

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_state(self, event: messages.StateEvent) -> bool:
    self._set_state(
        event.state, event.state_sig, forward=True, wake_ctrl=event.wake_ctrl
    )
    self._apply_batch_state(
        event.state, event.state_sig, wake_ctrl=event.wake_ctrl
    )
    return True

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_perturb(self, snapshot: messages.PerturbSnapshot) -> bool:
    self._set_state(snapshot.state, snapshot.state_sig, forward=False)
    self._apply_batch_state(snapshot.state, snapshot.state_sig)
    return True

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_batch_select(self, event: messages.BatchSelectSnapshot) -> None:
    """Applies the viewer's active-simulation and shown-simulation selection."""
    # Always record seq so stale snapshots are ignored even before batch ready.
    self._batch_stream.seq = event.seq
    matched = self._matching_batch()
    if matched is None:
      return
    batch, model, data = matched

    # Clamp the requested IDs to the batch.
    nsim = batch.nsim
    self._batch_stream.ids = (
        _clamp_shown_ids(
            np.asarray(event.ids, dtype=np.int64),
            nsim,
            batch.default_shown_nsim,
        )
        if nsim > 0
        else np.empty(0, dtype=np.int64)
    )

    # Switch the active simulation and forward any resulting model.opt change.
    active_sim = (
        None
        if event.active_sim is None or event.active_sim < 0
        else event.active_sim
    )
    with self.send_if_changes(
        lambda: messages.MjOptionSnapshot(opt=copy.deepcopy(model.opt))
    ):
      batch.set_active_sim(active_sim, model, data)
    self._last_opt = copy.deepcopy(model.opt)

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_reset(self, event: messages.ResetEvent) -> None:
    """Resets sim data before plugin handlers run, without consuming the event.

    Runs at ``Priority.CRITICAL`` so that plugin ``ResetEvent`` handlers see the
    reset data and any state they set is not overwritten.
    """
    if self.model is not None:
      assert self.data is not None
      if event.key is not None:
        mujoco.mj_resetDataKeyframe(self.model, self.data, event.key)
      else:
        mujoco.mj_resetData(self.model, self.data)
      mujoco.mj_forward(self.model, self.data)
      matched = self._matching_batch()
      if matched is not None:
        batch, model, data = matched
        batch.reset(model, data, event.key)

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_exit(self, _: messages.ExitEvent) -> None:
    self._is_running = False  # pylint: disable=protected-access

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_mjoption(self, event: messages.MjOptionSnapshot) -> bool:
    if self.model is not None:
      self.model.opt = event.opt
      self._last_opt = copy.deepcopy(event.opt)
      matched = self._matching_batch()
      if matched is not None:
        batch, model, _ = matched
        batch.apply_opt(model, event.opt)
    return True

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_keyframe(self, event: messages.KeyframeEvent) -> bool:
    if self.model is None or not 0 <= event.key < self.model.nkey:
      return True
    # Drop events built for a different model, e.g. sent before a reload.
    sig = messages.KEYFRAME_STATE_SIG
    if len(event.state) != mujoco.mj_stateSize(self.model, sig):
      return True

    data = mujoco.MjData(self.model)
    mujoco.mj_setState(self.model, data, event.state, sig)
    mujoco.mj_setKeyframe(self.model, data, event.key)
    matched = self._matching_batch()
    if matched is not None:
      batch, model, _ = matched
      batch.set_keyframe(model, data, event.key)
    return True

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_threadpool(self, event: messages.ThreadPoolEvent) -> bool:
    if self.data is not None:
      mujoco.mju_threadpool(self.data, event.nthread)
    return True


def run_sim_loop(handle: ViewerHandle) -> None:
  """Runs the standard simulation sync loop until the viewer closes.

  Publish a model before calling this (``handle.set_model`` or a
  ``LoadModelEvent``), or include a sim plugin that does; until one arrives the
  viewer shows an empty scene.

  With this loop, all sim-side behavior—stepping, pacing, and edits to
  ``model``, ``data``, or plugin state—belongs in ``sim_plugins`` handling
  ``PreStepEvent``, ``StepEvent``, and ``PostStepEvent``, which ``sync``
  dispatches inside its ``model.opt`` change detection. For an example of a
  script that owns its loop, stepping and pacing itself, see
  ``sample/custom_sim_loop.py``.
  """
  try:
    while handle.is_running():
      handle.sync()
  except KeyboardInterrupt:
    # Ctrl+C is the documented way to quit; exit cleanly, no traceback.
    print('\nShutting down.', flush=True)
