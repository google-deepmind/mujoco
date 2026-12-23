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
"""Base class and configuration for any viewer."""

import abc
import contextlib
import copy
import dataclasses
import enum
import logging
import traceback
from typing import Any

import mujoco
from mujoco import mjrf
from mujoco.studio import batch
from mujoco.studio import endpoints
from mujoco.studio import hot_reload
from mujoco.studio import messages
from mujoco.studio import plugin_registry
from mujoco.studio import ux
from mujoco.studio.web import client_camera
import numpy as np

from mujoco.studio.dear_imgui import dear_imgui as imgui

logger = logging.getLogger(__name__)


@dataclasses.dataclass(frozen=True)
class _HostedGuiSubmission:
  """One plugin's queued hosted-GUI submission for the current frame."""

  gui: messages.HostedGui
  build_gui: messages.BuildGuiFn
  owner: Any


GFX_MODES = (
    'opengl',
    'opengl_headless',
    'opengl_software',
    'vulkan',
    'vulkan_software',
    'web',
    'webgl',
)


# -----------------------------------------------------------------------------
# Viewer configuration.
# -----------------------------------------------------------------------------


@dataclasses.dataclass
class ViewerConfig:
  """Common configuration for creating a viewer window."""

  title: str = ''
  width: int = 1200
  height: int = 800
  gfx: str = ''  # Graphics mode ('web' launches Web Viewer).
  http_port: int = 0  # Web Viewer port (0 picks first free port >= 8080).
  # Whether the Web Viewer accepts connections only from this machine.
  private: bool = False
  open_browser: bool = False  # Open Web Viewer URL in a browser tab on launch.
  # Maximum number of Web Viewer spectators in addition to the controller
  # (0 to 32; 0 disables spectators).
  max_spectators: int = 32
  # What is reloaded when modified. Options are '', 'plugins', 'model', 'all',
  # 'Plugin1,Plugin2,...'. Default is '', meaning nothing.
  hot_reload: str = ''


# -----------------------------------------------------------------------------
# Viewer lifecycle events.
# -----------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class ViewerInitEvent(messages.Event):
  """Lifecycle event dispatched locally once when a ``Viewer`` initializes.

  ``plugin.ViewerPlugin`` caches ``event.viewer`` as ``self.viewer`` above
  ``CRITICAL`` priority, so ``self.viewer`` is already set when subclass
  handlers run.
  """

  viewer: 'Viewer'


@dataclasses.dataclass(frozen=True)
class ThemeEvent(messages.Event):
  """Dispatched on the viewer when the host changes the UI theme."""

  theme: ux.GuiTheme


# Maximum pending (queued or completed-but-undelivered) screenshot requests
# accepted per viewer.
MAX_PENDING_SCREENSHOTS = 16
# Deadline in seconds before WebViewer fails an unanswered screenshot request.
WEB_SCREENSHOT_TIMEOUT_SEC = 10.0


class ScreenshotErrorCode(enum.StrEnum):
  """Reason a ``Viewer.request_screenshot`` call was not accepted.

  Members are non-empty (truthy) strings; check results with ``isinstance``
  rather than truthiness.
  """

  UNSUPPORTED = 'unsupported'
  CLOSED = 'closed'
  NO_CONTROLLER = 'no_controller'
  CONTROLLER_CHANGED = 'controller_changed'
  QUEUE_FULL = 'queue_full'


@dataclasses.dataclass(frozen=True, eq=False)
class Screenshot:
  """Read-only ``(H, W, 3)`` uint8 RGB pixels, ordered top to bottom."""

  pixels: np.ndarray
  sim_time: float
  include_ui: bool


@dataclasses.dataclass(frozen=True)
class ScreenshotEvent(messages.Event):
  """Dispatched on the viewer when a ``request_screenshot`` call finishes.

  Exactly one of ``screenshot`` and ``error`` is set.
  """

  request_id: int
  screenshot: Screenshot | None = None
  error: str = ''

  def __post_init__(self) -> None:
    if self.request_id <= 0:
      raise ValueError('Expected a positive screenshot request ID.')
    if (self.screenshot is not None) == bool(self.error):
      raise ValueError('Expected either a screenshot or an error.')


# -----------------------------------------------------------------------------
# Base class for any viewer.
# -----------------------------------------------------------------------------


class Viewer(abc.ABC):
  """Base class for any viewer.

  Owns the communication endpoint, plugin registry and core visualization
  objects. The application is rendered by calling ``sync()``.
  """

  def __init__(
      self,
      config: ViewerConfig,
      endpoint: endpoints.ViewerEndpoint,
      *,
      model: mujoco.MjModel | None = None,
      plugins: list[Any] | None = None,
      camera: mujoco.MjvCamera | None = None,
      vis_options: mujoco.MjvOption | None = None,
      perturb: mujoco.MjvPerturb | None = None,
      extra_geoms: list[mujoco.MjvGeom] | None = None,
  ) -> None:
    """Initializes the Viewer.

    Args:
      config: Viewer window configuration.
      endpoint: The viewer endpoint for communication with the sim side.
      model: Optional initial MjModel. If None, an empty model is created from
        an empty MjSpec. The Viewer deep-copies this model and creates its own
        MjData.
      plugins: Optional list of plugin instances for viewer-side processing.
      camera: Camera parameters. Internal object is created if None.
      vis_options: Visualization options. Internal object is created if None.
      perturb: Perturbation parameters. Internal object is created if None.
      extra_geoms: List of extra geoms. Internal list is created if None.
    """
    self.draw_mode = mjrf.DrawMode.DRAW_MODE_DEFAULT
    self.render_opts = mjrf.RenderOpts()
    self.config = config
    self._endpoint = endpoint
    self._is_running = True
    self.exit_reason = ''

    # Viewer-owned model and data.
    if model is None:
      model = mujoco.MjSpec().compile()
    self.model: mujoco.MjModel
    self.data: mujoco.MjData
    self.model_path: str = ''
    self.load_model(model)

    # Visual state.
    self.show_status_bar = True
    self.camera = camera or mujoco.MjvCamera()
    self.cam_speed = ux.MIN_FLY_SPEED
    self.client_camera: client_camera.ClientCameraSync | None = None
    # The app's camera mode (a ux camera index, e.g. ux.FREE_CAMERA_IDX), for
    # viewers whose client moves the camera.
    self.camera_index = ux.TUMBLE_CAMERA_IDX
    self.perturb = perturb or mujoco.MjvPerturb()
    self.vis_options = vis_options or mujoco.MjvOption()
    self.extra_geoms = extra_geoms or []
    # The simulations of a batched simulation, if the sim side streams them.
    self.batch = batch.Batch()

    # Plugin infrastructure.
    all_plugins = [self] + list(plugins or [])
    self.plugins = plugin_registry.PluginRegistry(all_plugins)
    self._gui_host: Any = None
    # Keeps one HostedGui per ID ever submitted so `open` survives frames in
    # which no plugin submits that ID.
    self._hosted_gui_states: dict[str, messages.HostedGui] = {}
    self._hosted_guis: dict[str, messages.HostedGui] = {}
    self._hosted_gui_owners: dict[int, Any] = {}
    self._hosted_gui_pending: dict[str, _HostedGuiSubmission] = {}
    self._hosted_gui_accepting: bool = False
    self._hosted_gui_active_event: messages.HostGuiEvent | None = None
    self._hosted_gui_warned_duplicates: set[str] = set()
    if config.hot_reload:
      # Process-wide; also covers viewers constructed outside the launchers.
      hot_reload.enable(config.hot_reload)
    hot_reload.register(self.plugins, self)

  def close(self) -> None:
    """Closes the viewer, sends an exit event and shuts down the endpoint."""
    # Only attach exit_reason when the exit originated on the viewer side; if
    # _on_exit already handled an ExitEvent from the sim, do not echo the sim's
    # reason back to it.
    reason = self.exit_reason if self._is_running else ''
    exit_event = messages.ExitEvent(reason=reason)
    try:
      if self._is_running:
        self._is_running = False
        self.dispatch(exit_event)
    finally:  # Finish the teardown even if an ExitEvent handler raised.
      try:
        self.send_to_sim(exit_event)
      except Exception:  # pylint: disable=broad-exception-caught
        pass  # Ignore exceptions, the sim may have already closed.
      self._endpoint.close()

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_exit(self, event: messages.ExitEvent) -> None:
    """Stops the viewer loop when the sim side requests an exit."""
    self._is_running = False
    if event.reason:
      self.exit_reason = event.reason

  def is_running(self) -> bool:
    """Returns True while the viewer has not been closed."""
    return self._is_running

  def send_to_sim(self, message: messages.Message) -> None:
    """Sends a message to the simulation process."""
    self._endpoint.send_to_sim(message)

  def send_if_changes(
      self, *make_messages: messages.MakeMessage
  ) -> contextlib.AbstractContextManager[None]:
    """Sends the messages that change during the ``with`` block to the sim.

    Calls each ``make_message()`` on entering and on leaving the block and
    sends those that differ. Nothing is sent if the viewer stops running or
    its model is replaced during the block.
    """
    model = self.model
    return messages.send_if_changes(
        self.send_to_sim,
        *make_messages,
        should_send=lambda: self._is_running and self.model is model,
    )

  def get_sim_events(self) -> list[messages.Event]:
    """Returns all pending events from the simulation."""
    return self._endpoint.get_sim_events()

  def get_sim_snapshots(self) -> list[messages.Snapshot]:
    """Returns all pending latest snapshots from the simulation, one per type."""
    return list(self._endpoint.get_sim_snapshots())

  def dispatch(self, message: messages.Message) -> None:
    """Dispatches a message to registered handlers in priority order."""
    self.plugins.dispatch(message)

  @property
  def gui_host(self) -> Any:
    """The designated top-level host plugin for this viewer, or None."""
    return self._gui_host

  @gui_host.setter
  def gui_host(self, host: Any) -> None:
    """Registers the single designated host plugin for this viewer.

    Only a top-level application plugin that owns global chrome (theme,
    dockspace, menu bar) and catch-all `HostGuiEvent` hosting should set
    `self.viewer.gui_host = self` during `ViewerInitEvent` at
    `Priority.CRITICAL`. Cooperating plugins that only host their own sibling
    panels must not claim `gui_host`.

    Args:
      host: The designated host plugin instance, or `None` to clear it. Setting
        the same instance again is a no-op.

    Raises:
      RuntimeError: If a different plugin is already registered as `gui_host`.
    """
    if host is None:
      self._gui_host = None
      return
    if host is self._gui_host:
      return
    if self._gui_host is not None:
      existing_name = type(self._gui_host).__qualname__
      new_name = type(host).__qualname__
      raise RuntimeError(
          f'Viewer already has a designated gui_host ({existing_name});'
          f' {new_name} cannot also register as gui_host. Load only one'
          ' top-level application plugin, or let cooperating plugins claim'
          ' their sibling hosted GUIs at normal priority without setting'
          ' viewer.gui_host.'
      )
    self._gui_host = host

  @property
  def hosted_guis(self) -> tuple[messages.HostedGui, ...]:
    """Hosted GUIs submitted on the latest frame, in submission order."""
    return tuple(self._hosted_guis.values())

  def hosted_gui(self, name_or_id: str) -> messages.HostedGui | None:
    """Finds an active `HostedGui` by exact name or `###id`."""
    return self._hosted_guis.get(name_or_id.split('###', 1)[-1])

  def hosted_gui_owner(self, gui: messages.HostedGui) -> Any | None:
    """Returns the registered `ViewerPlugin` that owns `gui`, or None."""
    return self._hosted_gui_owners.get(id(gui))

  def build_hosted_gui(self, gui: messages.HostedGui) -> None:
    """Builds a submitted hosted GUI during the active `HostGuiEvent`.

    Cooperating plugins whose own hosted GUI callback renders claimed child
    panels can call `self.viewer.build_hosted_gui(child)` without storing the
    `HostGuiEvent` instance across frames.

    Args:
      gui: A `HostedGui` entry submitted on the current frame.

    Raises:
      RuntimeError: If called outside `HostGuiEvent`.
    """
    if self._hosted_gui_active_event is None:
      raise RuntimeError(
          'build_hosted_gui() can only be called during HostGuiEvent.'
      )
    self._hosted_gui_active_event.build(gui)

  def submit_hosted_gui(
      self,
      name: str,
      build_gui: messages.BuildGuiFn,
      *,
      default_open: bool = True,
      description: str = '',
      shape_hint: messages.GuiShapeHint | None = None,
      owner: Any = None,
  ) -> messages.HostedGui:
    """Queues an app-hosted GUI to be built during this frame's `HostGuiEvent`.

    Creates a `HostedGui` the first time a given ID (the suffix after `###`, or
    `name` itself) is submitted, reuses that entry (preserving `open`) if the ID
    is submitted again after missing a frame, refreshes `name`, `description`,
    and `shape_hint` on subsequent frames, and queues `build_gui` to be invoked
    by a cooperating plugin or the designated application host during
    `HostGuiEvent` (or by the viewer's fallback floating window if unclaimed).

    Args:
      name: Dear ImGui label/ID string.
      build_gui: Zero-argument callable that submits the hosted GUI's interior
        widgets.
      default_open: Initial `HostedGui.open` value the first time this ID is
        submitted.
      description: Optional short description shown by hosts in tooltips,
        headers, or menus.
      shape_hint: Optional advisory shape hint (`GuiShapeHint.TALL`, `WIDE`, or
        `SQUARE`), or `None` to use the host's default placement.
      owner: Optional plugin instance recorded as the owner for this frame.

    Returns:
      The live `HostedGui` entry for this ID, so the caller can read or set
      `open` on the same frame. A duplicate submission returns the entry of
      the first one.

    Raises:
      RuntimeError: If called outside `BuildGuiEvent` (including recursively
        from inside a hosted GUI callback).
      ValueError: If `name` is empty, contains a NUL byte, or has an empty ID
        after `###`.
    """
    # Only accept submissions while BuildGuiEvent is being dispatched.
    if not self._hosted_gui_accepting:
      raise RuntimeError(
          'submit_hosted_gui() can only be called directly inside a'
          ' BuildGuiEvent handler (not inside a hosted GUI callback or outside'
          ' Viewer.dispatch_gui()).'
      )

    # Reject empty, NUL-containing, or empty-ID names before ImGui::Begin.
    gid = name.split('###', 1)[-1]
    if not name or '\x00' in name or not gid:
      raise ValueError(
          f'Hosted GUI name {name!r} must be non-empty, contain no NUL bytes,'
          ' and have a non-empty ID after "###".'
      )

    # Ignore duplicate IDs within the same frame and log a warning once.
    existing = self._hosted_gui_pending.get(gid)
    if existing is not None:
      if gid not in self._hosted_gui_warned_duplicates:
        self._hosted_gui_warned_duplicates.add(gid)
        first_name = (
            type(existing.owner).__qualname__
            if existing.owner is not None
            else 'unknown'
        )
        second_name = (
            type(owner).__qualname__ if owner is not None else 'unknown'
        )
        logger.warning(
            'Duplicate hosted GUI ID %r submitted in the same frame by %s and'
            ' %s; use a distinct name or ###id suffix.',
            gid,
            first_name,
            second_name,
        )
      return existing.gui

    # Reuse saved state so `open` survives unsubmitted frames; refresh metadata.
    gui = self._hosted_gui_states.get(gid)
    if gui is None:
      gui = messages.HostedGui(
          name=name,
          open=default_open,
          description=description,
          shape_hint=shape_hint,
      )
      self._hosted_gui_states[gid] = gui
    else:
      gui.name = name
      gui.description = description
      gui.shape_hint = shape_hint

    # Queue the callback to run when a host builds this GUI in HostGuiEvent.
    self._hosted_gui_pending[gid] = _HostedGuiSubmission(
        gui=gui, build_gui=build_gui, owner=owner
    )
    return gui

  def dispatch_gui(self) -> None:
    """Runs one GUI frame: collect submissions, host them, draw fallbacks."""
    # Phase 1: collect hosted-GUI submissions during BuildGuiEvent.
    self._hosted_gui_pending.clear()
    self._hosted_gui_accepting = True
    try:
      self.dispatch(messages.BuildGuiEvent())
    finally:
      self._hosted_gui_accepting = False

    # Publish this frame's active hosted GUIs and owners.
    submissions = tuple(self._hosted_gui_pending.values())
    self._hosted_gui_pending.clear()
    self._hosted_guis = {sub.gui.id: sub.gui for sub in submissions}
    self._hosted_gui_owners = {
        id(sub.gui): sub.owner for sub in submissions if sub.owner is not None
    }
    by_id = {id(sub.gui): sub for sub in submissions}

    # A panel follows its own hot-reload setting, not its host's.
    def build_one(gui: messages.HostedGui) -> None:
      if self._hosted_gui_active_event is not host_event:
        raise RuntimeError(
            'HostGuiEvent.build() can only be called during the active'
            ' HostGuiEvent.'
        )
      sub = by_id.get(id(gui))
      if sub is None:
        return
      raw_name = getattr(sub.build_gui, '__name__', None)
      fn_name = (
          f'{raw_name}[{gui.id}]'
          if raw_name and raw_name != '<lambda>'
          else gui.id
      )
      fn = self.plugins.wrap_callback(sub.owner, sub.build_gui, fn_name)
      fn()

    # Phase 2: let cooperating plugins and the designated host claim and build
    # submitted GUIs. Isolate HandledPluginError per handler so that a failing
    # hot-reloaded callback inside a higher-priority cooperating plugin unwinds
    # its ImGui state without skipping lower-priority hosts (such as the
    # designated host at Priority.LOWEST), avoiding a one-frame menu drop or
    # panel detachment into floating fallback windows.
    guis = tuple(sub.gui for sub in submissions)
    host_event = messages.HostGuiEvent(guis=guis, _build_fn=build_one)
    self._hosted_gui_active_event = host_event
    try:
      self.plugins.dispatch(
          host_event, on_handled_error=hot_reload.unwind_imgui_frame
      )

      # Fallback: draw any unclaimed open GUIs in plain floating windows.
      for item in guis:
        if not host_event.claim(item) or not item.open:
          continue
        try:
          expanded, item.open = imgui.Begin(item.name, item.open)
          if expanded:
            host_event.build(item)
          imgui.End()
        except plugin_registry.HandledPluginError:
          hot_reload.unwind_imgui_frame()
    finally:
      self._hosted_gui_active_event = None

  @property
  def status_bar_window(self) -> tuple[float, float, float, float] | None:
    """Browser-provided ``(x, y, w, h)`` rect for StatusBar, or None natively."""
    return None

  def load_model(self, model: mujoco.MjModel, model_path: str = '') -> None:
    """Deep-copies a model and creates fresh data for the viewer."""
    self.model_path = model_path
    self.model = copy.deepcopy(model)
    self.data = mujoco.MjData(self.model)
    assert id(self.model) != id(model)
    mujoco.mj_forward(self.model, self.data)
    mjrf.model_render_opts(self.render_opts, self.model)

  @messages.handler(priority=messages.Priority.INTERNAL)
  def _on_model(self, event: messages.ModelEvent) -> None:
    """Deep-copies the incoming model so the Viewer owns its data."""
    self.load_model(event.model, event.path)
    self.extra_geoms.clear()
    self.batch.reset()
    self.dispatch(
        messages.PostModelEvent(
            model=self.model, data=self.data, path=event.path
        )
    )

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_mjoption(self, event: messages.MjOptionSnapshot) -> None:
    """Applies incoming simulation physics options to the viewer's model."""
    self.model.opt = event.opt

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_state(self, event: messages.StateSnapshot) -> None:
    """Applies incoming simulation state to the viewer's model/data."""
    if self.batch.apply_snapshot(event, self.model, self.data):
      return
    state_size = mujoco.mj_stateSize(self.model, event.state_sig)
    if len(event.state) == state_size:
      mujoco.mj_setState(self.model, self.data, event.state, event.state_sig)
      mujoco.mj_forward(self.model, self.data)

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_batch_model_fields(
      self, event: messages.BatchModelFieldsSnapshot
  ) -> None:
    """Takes the per-simulation model fields of the batched simulation."""
    self.batch.apply_model_fields(event, self.model, self.data)

  @abc.abstractmethod
  def prepare_next_frame(self) -> bool:
    """Advances to the next frame; returns whether one is ready to render."""
    ...

  @abc.abstractmethod
  def sync(self) -> None:
    """Renders the scene using the viewer's current model and data."""
    ...

  def sync_idle(self) -> None:
    """Updates viewer state when prepare_next_frame() returned False."""

  @abc.abstractmethod
  def get_drop_file(self) -> str:
    ...

  @abc.abstractmethod
  def upload_image(
      self, tex_id: int, img: str | bytes, width: int, height: int, bpp: int
  ) -> int:
    """Uploads an image for GUI rendering and returns its texture ID.

    A ``tex_id`` of 0 allocates a new texture. Passing an empty ``img`` frees
    ``tex_id`` if it exists and returns 0.
    """
    ...

  def request_screenshot(
      self, *, include_ui: bool = False
  ) -> int | ScreenshotErrorCode:
    """Queues a screenshot on the viewer thread.

    The renderer handles requests in order, one per frame. It captures the
    next available frame, not necessarily the one visible when the request
    was made. Pause first to capture an exact moment in time.

    ``viewer.extra_geoms`` are part of the 3D scene, so they appear whether
    ``include_ui`` is ``True`` or ``False``. Unlike the native viewer, the web
    viewer caps the longest edge at 1920 px and excludes the bottom role bar
    when ``include_ui`` is ``False``.

    Unlike ``mujoco.mjrf`` render requests, which are low-level, in-process
    draw commands for caller-chosen scenes, cameras, targets, and formats, this
    method only captures what the live viewer is displaying (including in the
    web viewer, where rendering runs in the browser with no local Filament
    context). Use ``mujoco.mjrf`` for headless, batch, or custom-camera
    rendering.

    Each accepted request produces one ``ScreenshotEvent`` on a later viewer
    update or idle tick, unless the viewer exits first (handle ``ExitEvent`` to
    unblock any waiters). As with other events, an earlier handler can consume
    it.

    Args:
      include_ui: Whether to include the Studio UI overlay in the capture.

    Returns:
      A positive viewer-local request ID echoed on the resulting
      ``ScreenshotEvent``, or a ``ScreenshotErrorCode`` explaining why the
      request was not accepted (unsupported, closed, no active controller,
      controller changed during the frame, or ``MAX_PENDING_SCREENSHOTS``
      already pending). Because error codes are non-empty (truthy) strings,
      check the return value with ``isinstance`` rather than truthiness.
    """
    del include_ui
    return ScreenshotErrorCode.UNSUPPORTED


# -----------------------------------------------------------------------------
# Standalone viewer loop.
# -----------------------------------------------------------------------------


def run_viewer_loop(viewer: Viewer) -> None:
  """Minimal viewer loop: process sim messages, dispatch lifecycle events, sync.

  Runs until the viewer window is closed or an exit event is received.
  On exit, closes the viewer (which sends an ExitEvent to the sim side). The
  viewer is closed even if a plugin handler raises, so its resources are
  released on this thread and the sim side is told to exit before the
  exception propagates.

  An unhandled exception is also logged here, on the viewer thread, as soon as
  it happens: the sim side only re-raises it the next time it touches the
  handle, which may be much later or never (e.g. a notebook cell that has
  already returned).

  Args:
    viewer: A Viewer that owns the endpoint and plugin registry.
  """
  try:
    while True:
      # Apply edited plugin code between frames (no-op unless enabled).
      hot_reload.tick(viewer.plugins, viewer)

      # Get the next frame; this also gets the frame's mouse/keyboard events.
      frame = viewer.prepare_next_frame()

      # Process incoming simulation events.
      for event in viewer.get_sim_events():
        viewer.dispatch(event)

      # Stop the loop if the viewer is not running (endpoint will be closed).
      if not viewer.is_running():
        break

      # Process incoming simulation snapshots.
      for snapshot in viewer.get_sim_snapshots():
        viewer.dispatch(snapshot)

      # Skip UI and scene rendering when prepare_next_frame returned no active
      # frame (e.g., no controller browser is connected to the web viewer).
      if frame:
        # Dispatch lifecycle events.
        viewer.dispatch(messages.UpdateEvent())
        viewer.dispatch_gui()

        # Render the scene.
        viewer.sync()
      else:
        viewer.sync_idle()
  except Exception as ex:
    viewer.exit_reason = messages.describe_exception(ex)
    logger.exception(
        'Unhandled exception on the viewer thread; the viewer is closing.'
    )
    # The traceback keeps the renderer and its context alive; release them now
    # so that the context is destroyed on this thread rather than on whichever
    # thread later releases the exception.
    traceback.clear_frames(ex.__traceback__)
    raise
  finally:
    viewer.close()
