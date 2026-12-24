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
"""Simulation-agnostic native viewer for MuJoCo models.

See the documentation for app/plugins.py for more details on the architecture
separating the viewer and simulation.
"""

import collections
import dataclasses
import math
from typing import Any

import mujoco
from mujoco import mjrf
from mujoco.rendering.filament import renderer
from mujoco.studio import endpoints
from mujoco.studio import messages
from mujoco.studio import native_viewer_cc as _viewer
from mujoco.studio import ux
from mujoco.studio import viewer_protocol
from mujoco.studio import window
import numpy as np

from mujoco.studio.dear_imgui import dear_imgui as imgui
from mujoco.studio.implot import implot


@dataclasses.dataclass(frozen=True)
class _ScreenshotRequest:
  """One queued screenshot capture waiting for the next rendered frame."""

  request_id: int
  include_ui: bool


class NativeViewer(viewer_protocol.Viewer):
  """Simulation-agnostic native viewer for MuJoCo models."""

  def __init__(
      self,
      config: viewer_protocol.ViewerConfig,
      endpoint: endpoints.ViewerEndpoint,
      *,
      model: mujoco.MjModel | None = None,
      plugins: list[Any] | None = None,
      camera: mujoco.MjvCamera | None = None,
      vis_options: mujoco.MjvOption | None = None,
      perturb: mujoco.MjvPerturb | None = None,
      extra_geoms: list[mujoco.MjvGeom] | None = None,
  ) -> None:
    """Initializes the NativeViewer.

    Args:
      config: Viewer window configuration.
      endpoint: The viewer endpoint for communication with the sim side.
      model: Optional initial MjModel. Forwarded to the base Viewer.
      plugins: Optional list of plugin instances.
      camera: Camera parameters. Internal object is created if None.
      vis_options: Visualization options. Internal object is created if None.
      perturb: Perturbation parameters. Internal object is created if None.
      extra_geoms: List of extra geoms. Internal list is created if None.
    """
    super().__init__(
        config,
        endpoint,
        model=model,
        plugins=plugins,
        camera=camera,
        vis_options=vis_options,
        perturb=perturb,
        extra_geoms=extra_geoms,
    )

    gfx_mode = config.gfx or ''

    self._window = window.Window(
        config.title,
        config.width,
        config.height,
        gfx_mode,
    )

    mjrf_ctx = mjrf.Context(
        mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL)
    )
    self._renderer = renderer.Renderer(mjrf_ctx)
    self._cloud: mjrf.Renderable | None = None
    self._cloud_mesh: mjrf.Mesh | None = None
    self._model_scene: _viewer.BatchedModelScene | None = None
    self._imgui_bridge = _viewer.ImguiBridge(
        mjrf_ctx, self._renderer.scene('ux')
    )

    # Track the python object id of the model currently loaded in the renderer
    # so we can detect when the model changes and re-initialize.
    self._renderer_model_id = id(None)
    self._next_screenshot_id = 1
    self._screenshot_requests: collections.deque[_ScreenshotRequest] = (
        collections.deque()
    )
    # A capture completes during sync and is delivered on the next update.
    self._screenshot_events: collections.deque[
        viewer_protocol.ScreenshotEvent
    ] = collections.deque()

    ctx = window.GetImGuiContext()
    imgui.SetCurrentContext(ctx)
    ux.set_imgui_context(ctx)
    ux.set_implot_context(window.GetImPlotContext())
    implot.set_imgui_context(ctx)
    implot.set_implot_context(window.GetImPlotContext())

    # Dispatch lifecycle event so handlers can cache the viewer reference.
    try:
      self.dispatch(viewer_protocol.ViewerInitEvent(viewer=self))
    except BaseException:
      self.close()  # Release the C++ viewer on this thread, see close().
      raise

  def _sync_renderer(self, model: mujoco.MjModel) -> None:
    """Re-initializes the renderer if the model object has changed."""
    if id(model) != self._renderer_model_id:
      self._model_scene = None
      self._model_scene = _viewer.BatchedModelScene(
          self._renderer.context,
          self._renderer.scene('scn'),
          model,
          draw_labels=True,
      )
      self._renderer_model_id = id(model)

  def prepare_next_frame(self) -> bool:
    """Advances to the next frame; returns False when the window is closed."""
    if not self._window.NewFrame():
      self.dispatch(messages.ExitEvent())
      return False
    return True

  def sync(self) -> None:
    """Render the scene and present it to the window."""
    render_to_pixels = _viewer.render_to_pixels(self._window.GetGraphicsMode())
    if render_to_pixels:
      width = self._window.GetWidth()
      height = self._window.GetHeight()
    else:
      width = self._window.GetDrawableWidth()
      height = self._window.GetDrawableHeight()

    if width <= 0 or height <= 0:
      if self._screenshot_requests:
        req = self._screenshot_requests.popleft()
        self._screenshot_events.append(
            viewer_protocol.ScreenshotEvent(
                request_id=req.request_id,
                error='Cannot capture a zero-sized window.',
            )
        )
      # Still call Present(None) so Window::EndFrame() balances NewFrame().
      self._window.Present(None)
      return

    pixels = None
    if render_to_pixels:
      pixels = np.empty((height, width, 3), dtype=np.uint8)
      self._renderer.target('out', pixels)

    self._sync_renderer(self.model)
    if self._model_scene:
      self._model_scene.sync(
          width,
          height,
          self.model,
          self.data,
          self.perturb,
          self.camera,
          self.vis_options,
          self.extra_geoms,
          self.batch.view(self.model),
      )
    self._imgui_bridge.update()

    aspect_ratio = width / height if height > 0 else 1.0
    gl_camera = ux.view_camera(self.model, self.data, self.camera, aspect_ratio)
    if self.camera.type != int(mujoco.mjtCamera.mjCAMERA_FREE):
      active_offset = self.batch.active_offset(self.model)
      if active_offset is not None:
        gl_camera.pos[:] += active_offset

    scene_view = renderer.View(
        scene='scn',
        target='out' if pixels is not None else '',
        camera=gl_camera,
        draw_mode=self.draw_mode,
        render_opts=self.render_opts,
    )

    ux_camera = mjrf.Camera(
        orthographic=True,
        pos=[0.0, 0.0, 1.0],
        forward=[0.0, 0.0, -1.0],
        up=[0.0, 1.0, 0.0],
        frustum_top=0.0,
        frustum_near=0.0,
        frustum_far=1.0,
        frustum_center=width / 2.0,
        frustum_width=width / 2.0,
        frustum_bottom=height,
    )
    ux_view = renderer.View(
        scene='ux',
        target='out' if pixels is not None else '',
        camera=ux_camera,
        render_opts=mjrf.RenderOpts(
            post_processing=False,
            shadow=mjrf.ShadowOpts(type=mjrf.ShadowType.SHADOW_TYPE_NONE),
        ),
    )

    capture: _ScreenshotRequest | None = None
    if self._screenshot_requests:
      capture = self._screenshot_requests.popleft()
    shot_pixels: np.ndarray | None = None
    sim_time = float(self.data.time)
    if capture is not None and not math.isfinite(sim_time):
      self._screenshot_events.append(
          viewer_protocol.ScreenshotEvent(
              request_id=capture.request_id,
              error='Cannot capture with a non-finite simulation time.',
          )
      )
      capture = None

    # Reuse 'out' for scene-only captures in pixel mode so the renderer does
    # not keep a second full-screen target and the last screenshot alive.
    if capture is not None and pixels is not None and not capture.include_ui:
      self._renderer.render([scene_view])
      shot_pixels = pixels.copy()

    # ensure output buffer is of right size (in case of window resize)
    self._renderer.render([scene_view, ux_view])
    if capture is not None:
      if shot_pixels is None:
        if pixels is not None and capture.include_ui:
          shot_pixels = pixels.copy()
        else:
          # GPU mode renders directly to the swapchain with no readback API, so
          # re-render into a named offscreen target.
          shot_pixels = np.empty((height, width, 3), dtype=np.uint8)
          self._renderer.target('screenshot', shot_pixels)
          shot_views = [dataclasses.replace(scene_view, target='screenshot')]
          if capture.include_ui:
            shot_views.append(dataclasses.replace(ux_view, target='screenshot'))
          try:
            self._renderer.render(shot_views)
          finally:
            # Renderer has no remove_target; rebind to 1x1 so it drops the
            # reference to shot_pixels (before freezing it) and shrinks the
            # offscreen target.
            self._renderer.target(
                'screenshot', np.empty((1, 1, 3), dtype=np.uint8)
            )
      shot_pixels.setflags(write=False)
      self._screenshot_events.append(
          viewer_protocol.ScreenshotEvent(
              request_id=capture.request_id,
              screenshot=viewer_protocol.Screenshot(
                  pixels=shot_pixels,
                  sim_time=sim_time,
                  include_ui=capture.include_ui,
              ),
          )
      )
    self._window.Present(pixels)

  def close(self) -> None:
    """Close the viewer and explicitly destroy the renderer.

    The C++ Viewer (and its FilamentRenderer) must be destroyed on the same
    thread that created it, because Filament's FEngine::destroy() asserts
    thread affinity.  Without this override the pybind11 prevent object would
    be garbage-collected on the main thread, triggering a SIGABRT.
    """
    # An ExitEvent from the simulation may have already stopped the loop.
    self._screenshot_requests.clear()
    self._screenshot_events.clear()
    try:
      if self._is_running:
        self._is_running = False
        self.dispatch(messages.ExitEvent())
    finally:
      # Destroy the C++ viewer *before* closing the endpoint so that the
      # FilamentRenderer destructor runs on the daemon/viewer thread, even if
      # an ExitEvent handler raised.
      self._clear_point_cloud()
      del self._model_scene
      del self._imgui_bridge
      del self._renderer
      del self._window
      super().close()

  def get_drop_file(self) -> str:
    """Returns the path of the file dropped into the window, or empty string."""
    return self._window.GetDropFile()

  def _clear_point_cloud(self) -> None:
    if self._cloud is not None:
      self._renderer.scene('scn').remove_renderable(self._cloud)
      self._cloud = None
      self._cloud_mesh = None

  @messages.handler
  def _on_point_cloud(self, snapshot: messages.PointCloudSnapshot) -> None:
    if not snapshot.vertices:
      self._clear_point_cloud()
      return
    ctx = self._renderer.context
    mesh = _viewer.create_point_cloud(ctx, snapshot.vertices)
    if self._cloud is None:
      cloud = ctx.create_renderable(
          mjrf.RenderableParams(cast_shadow=False, receive_shadow=False)
      )
      cloud.set_mesh(mesh, 0, 0)
      cloud.set_material(mjrf.Material(decor=True))
      self._renderer.scene('scn').add_renderable(cloud)
      self._cloud = cloud
    else:
      self._cloud.set_mesh(mesh, 0, 0)
    # The renderable borrows the mesh until it is replaced or removed.
    self._cloud_mesh = mesh

  def upload_image(
      self, tex_id: int, img: str | bytes, width: int, height: int, bpp: int
  ) -> int:
    """Uploads an image to the backend for GUI rendering.

    The ID can be used in subsequent calls to update the texture data. An empty
    `img` argument will free the texture if it exists. A `tex_id` of 0 will
    create a new texture.

    Args:
      tex_id: The texture ID.
      img: The image data as string or bytes.
      width: Width of the image.
      height: Height of the image.
      bpp: Bytes per pixel.

    Returns:
      The texture ID.
    """
    return self._imgui_bridge.upload_image(tex_id, img, width, height, bpp)

  @messages.handler(priority=messages.Priority.CRITICAL)
  def _on_update(self, _: messages.UpdateEvent) -> None:
    """Dispatches completed screenshot events before plugin update handlers."""
    while self._is_running and self._screenshot_events:
      self.dispatch(self._screenshot_events.popleft())

  def request_screenshot(
      self, *, include_ui: bool = False
  ) -> int | viewer_protocol.ScreenshotErrorCode:
    """Queues a screenshot capture, or returns a refusal when closed or full."""
    if not self._is_running:
      return viewer_protocol.ScreenshotErrorCode.CLOSED
    pending = len(self._screenshot_requests) + len(self._screenshot_events)
    if pending >= viewer_protocol.MAX_PENDING_SCREENSHOTS:
      return viewer_protocol.ScreenshotErrorCode.QUEUE_FULL
    req_id = self._next_screenshot_id
    self._next_screenshot_id += 1
    self._screenshot_requests.append(
        _ScreenshotRequest(request_id=req_id, include_ui=include_ui)
    )
    return req_id
