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
"""Temporary input (e.g., keyboard, mouse) handling functions for Studio app."""

# TODO(matijak): These free functions implement the keyboard and mouse event
# handling for Studio. They are separated from the main App class to
# clarify the long-term API and avoid cluttering it with a large amount of
# temporary code. When studio/platform has a proper API for registering key
# bindings and mouse behaviour, the event handling functions will delegate to
# code shared with the C++ studio application.

from collections.abc import Callable
import copy
from typing import Any

import mujoco
from mujoco import mjrf
from mujoco.studio import sim
from mujoco.studio import ux
import numpy as np

from mujoco.studio.dear_imgui import dear_imgui as imgui

PickFn = Callable[
    [
        mujoco.MjModel,
        mujoco.MjData,
        mujoco.MjvCamera,
        float,
        float,
        float,
        mujoco.MjvOption,
        float,
    ],
    ux.PickResult,
]


def pick_view(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera,
    x: float,
    y: float,
    aspect_ratio: float,
    vis_options: mujoco.MjvOption,
    tolerance: float = 0.0,
) -> ux.PickResult:
  """Picks the object under the cursor through the Studio view of `camera`."""
  view_camera = ux.view_camera(model, data, camera, aspect_ratio)
  return ux.Pick(
      model, data, view_camera, x, y, aspect_ratio, vis_options, tolerance
  )


def handle_vis_options_keyboard_events(
    vis_options: mujoco.MjvOption,
    is_freecam_wasd: bool,
) -> bool:
  """Toggles visualization flags based on keyboard shortcuts.

  Args:
    vis_options: The visualization options to modify.
    is_freecam_wasd: If True, keys Q/E/A/D are reserved for camera movement and
      will not toggle visualization flags.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  pressed = imgui.IsKeyChordPressed

  # Frame and label cycling.
  if pressed(imgui.Key.F6):
    vis_options.frame = (vis_options.frame + 1) % mujoco.mjtFrame.mjNFRAME.value
  elif pressed(imgui.Key.F7):
    vis_options.label = (vis_options.label + 1) % mujoco.mjtLabel.mjNLABEL.value

  # Visualization flag toggles (single-key shortcuts).
  elif pressed(imgui.Key.H):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] ^= 1
  elif pressed(imgui.Key.X):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_TEXTURE] ^= 1
  elif pressed(imgui.Key.J):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_JOINT] ^= 1
  elif not is_freecam_wasd and pressed(imgui.Key.Q):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CAMERA] ^= 1
  elif pressed(imgui.Key.U):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_ACTUATOR] ^= 1
  elif pressed(imgui.Key.Comma):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_ACTIVATION] ^= 1
  elif pressed(imgui.Key.Z):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_LIGHT] ^= 1
  elif pressed(imgui.Key.V):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_TENDON] ^= 1
  elif pressed(imgui.Key.Y):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] ^= 1
  elif not is_freecam_wasd and pressed(imgui.Key.E):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CONSTRAINT] ^= 1
  elif pressed(imgui.Key.I):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_INERTIA] ^= 1
  elif pressed(imgui.Key.Apostrophe):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_SCLINERTIA] ^= 1
  elif pressed(imgui.Key.B):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] ^= 1
  elif pressed(imgui.Key.O):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] ^= 1
  elif pressed(imgui.Key.C):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] ^= 1
  elif pressed(imgui.Key.F):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] ^= 1
  elif pressed(imgui.Key.P):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_CONTACTSPLIT] ^= 1
  elif pressed(imgui.Key.T):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] ^= 1
  elif not is_freecam_wasd and pressed(imgui.Key.A):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_AUTOCONNECT] ^= 1
  elif pressed(imgui.Key.M):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_COM] ^= 1
  elif not is_freecam_wasd and pressed(imgui.Key.D):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_STATIC] ^= 1
  elif pressed(imgui.Key.Semicolon):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_SKIN] ^= 1
  elif pressed(imgui.Key.GraveAccent):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_BODYBVH] ^= 1
  elif pressed(imgui.Key.Backslash):
    vis_options.flags[mujoco.mjtVisFlag.mjVIS_MESHBVH] ^= 1

  # Site group toggles (Shift + 0-5).
  elif pressed(int(imgui.Key.N0) | int(imgui.Key.Shift)):
    vis_options.sitegroup[0] ^= 1
  elif pressed(int(imgui.Key.N1) | int(imgui.Key.Shift)):
    vis_options.sitegroup[1] ^= 1
  elif pressed(int(imgui.Key.N2) | int(imgui.Key.Shift)):
    vis_options.sitegroup[2] ^= 1
  elif pressed(int(imgui.Key.N3) | int(imgui.Key.Shift)):
    vis_options.sitegroup[3] ^= 1
  elif pressed(int(imgui.Key.N4) | int(imgui.Key.Shift)):
    vis_options.sitegroup[4] ^= 1
  elif pressed(int(imgui.Key.N5) | int(imgui.Key.Shift)):
    vis_options.sitegroup[5] ^= 1

  # Geom group toggles (0-5).
  elif pressed(imgui.Key.N0):
    vis_options.geomgroup[0] ^= 1
  elif pressed(imgui.Key.N1):
    vis_options.geomgroup[1] ^= 1
  elif pressed(imgui.Key.N2):
    vis_options.geomgroup[2] ^= 1
  elif pressed(imgui.Key.N3):
    vis_options.geomgroup[3] ^= 1
  elif pressed(imgui.Key.N4):
    vis_options.geomgroup[4] ^= 1
  elif pressed(imgui.Key.N5):
    vis_options.geomgroup[5] ^= 1

  else:
    return False

  return True


def handle_draw_mode_keyboard_events(
    viewer: Any,
    is_freecam_wasd: bool,
) -> bool:
  """Toggles draw mode (islands, wireframe) based on keyboard shortcuts.

  Args:
    viewer: The viewer instance whose `draw_mode` and `vis_options` are updated.
    is_freecam_wasd: If True, W is reserved for camera movement and will not
      toggle wireframe mode.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  pressed = imgui.IsKeyChordPressed
  if pressed(imgui.Key.N):
    viewer.draw_mode = (
        mjrf.DrawMode.DRAW_MODE_DEFAULT
        if viewer.draw_mode == mjrf.DrawMode.DRAW_MODE_ISLANDS
        else mjrf.DrawMode.DRAW_MODE_ISLANDS
    )
  elif not is_freecam_wasd and pressed(imgui.Key.W):
    viewer.draw_mode = (
        mjrf.DrawMode.DRAW_MODE_DEFAULT
        if viewer.draw_mode == mjrf.DrawMode.DRAW_MODE_WIREFRAME
        else mjrf.DrawMode.DRAW_MODE_WIREFRAME
    )
  else:
    return False

  viewer.vis_options.flags[mujoco.mjtVisFlag.mjVIS_ISLAND] = (
      1 if viewer.draw_mode == mjrf.DrawMode.DRAW_MODE_ISLANDS else 0
  )
  return True


def handle_step_control_keyboard_events(
    step_control: sim.StepControl,
    ux_state: ux.UxState,
) -> bool:
  """Handles keyboard shortcuts for simulation stepping control.

  Args:
    step_control: The simulation step control object.
    ux_state: The UX state object.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  pressed = imgui.IsKeyChordPressed

  if pressed(imgui.Key.Space):
    if step_control.get_pause_state() == sim.PauseState.UNPAUSED:
      step_control.set_pause_state(sim.PauseState.NORMAL_PAUSED)
    else:
      step_control.set_pause_state(sim.PauseState.UNPAUSED)
    return True
  elif pressed(imgui.Key.Minus):
    ux_state.speed_index = ux.set_speed_index(
        step_control, ux_state.speed_index, ux_state.speed_index + 1
    )
    return True
  elif pressed(imgui.Key.Equal):
    ux_state.speed_index = ux.set_speed_index(
        step_control, ux_state.speed_index, ux_state.speed_index - 1
    )
    return True

  return False


def handle_sim_history_keyboard_events(
    step_control: sim.StepControl,
    ux_state: ux.UxState,
) -> bool:
  """Handles keyboard shortcuts for scrubbing the simulation history.

  Left/Right load the previous/next recorded frame while paused; Right at the
  head of the history requests a single step instead. Matches the C++ Studio
  app.

  Args:
    step_control: The simulation step control object.
    ux_state: The UX state holding the timeline history size and index.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard or ux_state.history_size <= 0:
    return False

  # Scrubbing only makes sense while paused: a running sim would immediately
  # step away from the loaded frame.
  if step_control.get_pause_state() != sim.PauseState.NORMAL_PAUSED:
    return False

  pressed = imgui.IsKeyChordPressed

  if pressed(imgui.Key.LeftArrow):
    ux_state.history_index -= 1
    return True
  elif pressed(imgui.Key.RightArrow):
    if ux_state.history_index == 0:
      step_control.request_single_step()
    else:
      ux_state.history_index += 1
    return True

  return False


def handle_reset_keyboard_events(
    model: mujoco.MjModel, data: mujoco.MjData
) -> bool:
  """Handles keyboard shortcuts for simulation reset."""
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  if imgui.IsKeyChordPressed(imgui.Key.Backspace):
    if model is not None and data is not None:
      mujoco.mj_resetData(model, data)
      mujoco.mj_forward(model, data)
      return True

  return False


def handle_camera_select_keyboard_events(
    model: mujoco.MjModel,
    camera: mujoco.MjvCamera,
    ux_state: ux.UxState,
    align_fn: Callable[[], None] | None = None,
) -> bool:
  """Handles keyboard shortcuts for camera selection and alignment.

  Args:
    model: The MuJoCo model.
    camera: The MuJoCo camera object.
    ux_state: The UX state object.
    align_fn: Optional callback invoked on Ctrl+A (Cmd+A on macOS) to align the
      camera.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  pressed = imgui.IsKeyChordPressed

  # Respect shortcut ownership so a focused widget (e.g. Console Ctrl+A) wins.
  if align_fn is not None and ux.is_chord_just_pressed(
      int(imgui.Key.A) | int(imgui.Key.Ctrl)
  ):
    align_fn()
    return True
  elif pressed(imgui.Key.Escape):
    ux_state.camera_index = ux.set_camera(model, camera, ux.TUMBLE_CAMERA_IDX)
    return True
  elif pressed(imgui.Key.LeftBracket):
    ux_state.camera_index = ux.set_camera(
        model, camera, ux_state.camera_index - 1
    )
    return True
  elif pressed(imgui.Key.RightBracket):
    ux_state.camera_index = ux.set_camera(
        model, camera, ux_state.camera_index + 1
    )
    return True

  return False


def handle_miscellaneous_keyboard_events(app: Any) -> bool:
  """Handles miscellaneous keyboard shortcuts for toggling panels and windows.

  Tab/Shift+Tab toggle Options and Inspector panels.
  F2/F3 the Info and Profiler windows.

  Args:
    app: The viewer application instance, whose config holds the UI state flags.

  Returns:
    True if a key was handled, False otherwise.
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False

  # Shift+Tab has to be tested before Tab, else the plain chord consumes it.
  if imgui.IsKeyChordPressed(int(imgui.Key.Tab) | int(imgui.Key.Shift)):
    app.config.show_inspector = not app.config.show_inspector
    return True
  elif imgui.IsKeyChordPressed(imgui.Key.Tab):
    app.config.show_options = not app.config.show_options
    return True
  elif imgui.IsKeyChordPressed(imgui.Key.F2):
    app.config.show_info = not app.config.show_info
    return True
  elif imgui.IsKeyChordPressed(imgui.Key.F3):
    app.config.show_profiler = not app.config.show_profiler
    return True

  return False


def handle_freecam_wasd_keyboard_events(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera,
    cam_speed: float,
) -> tuple[bool, float]:
  """Handles keyboard shortcuts for free camera movement.

  Flies the camera with W/S, A/D and Q/E using the camera controls shared with
  the C++ Studio app and the web viewer (ux.move_camera_with_keys).

  Args:
    model: The MuJoCo model.
    data: The MuJoCo data.
    camera: The MuJoCo camera object.
    cam_speed: The current camera speed.

  Returns:
    A tuple of (handled, updated_cam_speed).
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False, cam_speed

  del data  # Unused.
  return ux.move_camera_with_keys(model, camera, cam_speed)


def handle_keyboard_events(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera,
    vis_options: mujoco.MjvOption,
    step_control: sim.StepControl,
    ux_state: ux.UxState,
    cam_speed: float,
) -> tuple[bool, float]:
  """Handle keyboard events according to Studio's bindings.

  Args:
    model: The MuJoCo model.
    data: The MuJoCo data.
    camera: The MuJoCo camera object.
    vis_options: The MuJoCo visualization options.
    step_control: The simulation step control object.
    ux_state: The UX state object.
    cam_speed: The current camera speed.

  Returns:
    A tuple of (handled, updated_cam_speed).
  """
  if imgui.GetIO().WantCaptureKeyboard:
    return False, cam_speed

  is_freecam_wasd = ux_state.camera_index == ux.FREE_CAMERA_IDX
  if handle_step_control_keyboard_events(step_control, ux_state):
    return True, cam_speed

  if handle_reset_keyboard_events(model, data):
    return True, cam_speed

  if handle_camera_select_keyboard_events(model, camera, ux_state):
    return True, cam_speed

  if handle_vis_options_keyboard_events(vis_options, is_freecam_wasd):
    return True, cam_speed

  if is_freecam_wasd:
    handled, cam_speed = handle_freecam_wasd_keyboard_events(
        model, data, camera, cam_speed
    )
    if handled:
      return True, cam_speed

  return False, cam_speed


def _camera_in_sim_frame(
    camera: mujoco.MjvCamera, active_offset: np.ndarray | None
) -> mujoco.MjvCamera:
  """Returns `camera` shifted into the active simulation's local frame."""
  if (
      active_offset is None
      or camera.type != int(mujoco.mjtCamera.mjCAMERA_FREE)
  ):
    return camera
  local_cam = copy.copy(camera)
  local_cam.lookat[:] = (
      np.asarray(camera.lookat, dtype=np.float64) - active_offset
  )
  return local_cam


def handle_camera_tracking_mouse_events(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera,
    vis_options: mujoco.MjvOption,
    ux_state: ux.UxState,
    pick_fn: PickFn = pick_view,
    active_offset_fn: Callable[[], np.ndarray | None] | None = None,
    bottom_inset: float = 0.0,
) -> None:
  """Handles mouse events for camera tracking."""
  io = imgui.GetIO()
  if io.WantCaptureMouse:
    return

  scene_w = io.DisplaySize.x
  scene_h = io.DisplaySize.y - max(0.0, bottom_inset)
  if scene_w <= 0 or scene_h <= 0 or io.MousePos.y >= scene_h:
    return

  mouse_x = io.MousePos.x / scene_w
  mouse_y = io.MousePos.y / scene_h
  aspect_ratio = scene_w / scene_h
  tol = ux.TOUCH_PICK_TOLERANCE_PX / scene_h if ux.is_touch_screen() else 0.0

  # Right double click.
  if imgui.IsMouseDoubleClicked(imgui.MouseButton.Right):
    picked = pick_fn(
        model,
        data,
        camera,
        mouse_x,
        mouse_y,
        aspect_ratio,
        vis_options,
        tol,
    )
    lookat = np.array(picked.point, dtype=np.float64)
    active_offset = active_offset_fn() if active_offset_fn is not None else None
    if active_offset is not None:
      lookat = lookat + active_offset
    camera.lookat[:] = lookat
    if picked.body > 0 and io.KeyCtrl:
      # Switch camera to tracking mode and track the selected body.
      camera.type = int(mujoco.mjtCamera.mjCAMERA_TRACKING)
      camera.trackbodyid = picked.body
      camera.fixedcamid = -1
      ux_state.camera_index = ux.TRACKING_CAMERA_IDX


def handle_mouse_events(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera,
    vis_options: mujoco.MjvOption,
    perturb: mujoco.MjvPerturb,
    ux_state: ux.UxState,
    move_camera: bool = True,
    pick_fn: PickFn = pick_view,
    active_offset_fn: Callable[[], np.ndarray | None] | None = None,
    bottom_inset: float = 0.0,
) -> None:
  """Handles mouse events.

  Args:
    model: The MuJoCo model.
    data: The MuJoCo data.
    camera: The MuJoCo camera object.
    vis_options: The MuJoCo visualization options.
    perturb: The MuJoCo perturbation object.
    ux_state: The UX state object.
    move_camera: Whether drags and scrolls move the camera. False when the
      viewer's client moves it itself (Viewer.client_camera); picking and
      perturbation are handled either way.
    pick_fn: Callback used to pick an object under the mouse cursor.
    active_offset_fn: Optional callback returning the active simulation's `(3,)`
      scene offset so perturbations and camera lookat use the right frame.
    bottom_inset: Bottom viewport pixels occupied by an external bar outside the
      3D scene viewport (0 when the scene fills the full display).
  """
  io = imgui.GetIO()
  if io.WantCaptureMouse:
    return

  scene_w = io.DisplaySize.x
  scene_h = io.DisplaySize.y - max(0.0, bottom_inset)
  if scene_w <= 0 or scene_h <= 0:
    perturb.active = 0
    return

  mouse_x = io.MousePos.x / scene_w
  mouse_y = io.MousePos.y / scene_h
  mouse_dx = io.MouseDelta.x / scene_w
  mouse_dy = io.MouseDelta.y / scene_h
  aspect_ratio = scene_w / scene_h

  is_mouse_moving = mouse_dx != 0.0 or mouse_dy != 0.0
  is_any_mouse_down = (
      imgui.IsMouseDown(imgui.MouseButton.Left)
      or imgui.IsMouseDown(imgui.MouseButton.Right)
      or imgui.IsMouseDown(imgui.MouseButton.Middle)
  )
  is_mouse_dragging = is_mouse_moving and is_any_mouse_down

  # If no mouse buttons are down, end any active perturbations.
  if not is_any_mouse_down:
    perturb.active = 0

  # Handle perturbation mouse actions.
  if (
      is_mouse_dragging
      and io.KeyCtrl
      and (perturb.active != 0 or io.MousePos.y < scene_h)
  ):
    if perturb.select > 0:
      action = int(mujoco.mjtMouse.mjMOUSE_NONE)
      if imgui.IsMouseDown(imgui.MouseButton.Left):
        if io.KeyAlt:
          action = int(
              mujoco.mjtMouse.mjMOUSE_MOVE_H
              if io.KeyShift
              else mujoco.mjtMouse.mjMOUSE_MOVE_V
          )
        else:
          action = int(
              mujoco.mjtMouse.mjMOUSE_ROTATE_H
              if io.KeyShift
              else mujoco.mjtMouse.mjMOUSE_ROTATE_V
          )
      elif imgui.IsMouseDown(imgui.MouseButton.Right):
        action = int(
            mujoco.mjtMouse.mjMOUSE_MOVE_H
            if io.KeyShift
            else mujoco.mjtMouse.mjMOUSE_MOVE_V
        )
      elif imgui.IsMouseDown(imgui.MouseButton.Middle):
        action = int(mujoco.mjtMouse.mjMOUSE_ZOOM)

      move_actions = (
          int(mujoco.mjtMouse.mjMOUSE_MOVE_V),
          int(mujoco.mjtMouse.mjMOUSE_MOVE_H),
      )
      active = int(
          mujoco.mjtPertBit.mjPERT_TRANSLATE
          if action in move_actions
          else mujoco.mjtPertBit.mjPERT_ROTATE
      )
      active_offset = (
          active_offset_fn() if active_offset_fn is not None else None
      )
      perturb_cam = _camera_in_sim_frame(camera, active_offset)
      if active != perturb.active:
        ux.InitPerturb(model, data, perturb_cam, perturb, active)
      ux.MovePerturb(
          model,
          data,
          perturb_cam,
          perturb,
          action,
          mouse_dx,
          mouse_dy,
          aspect_ratio,
      )

  # Camera drags and wheel, with the camera controls shared with the C++ Studio
  # app and the web viewer (which leave Ctrl drags to the perturbation above).
  if move_camera:
    ux.move_camera_with_mouse(
        model,
        camera,
        fly_camera=ux_state.camera_index == ux.FREE_CAMERA_IDX,
    )

  # Left double click.
  if io.MousePos.y < scene_h and imgui.IsMouseDoubleClicked(
      imgui.MouseButton.Left
  ):
    tol = ux.TOUCH_PICK_TOLERANCE_PX / scene_h if ux.is_touch_screen() else 0.0
    picked = pick_fn(
        model,
        data,
        camera,
        mouse_x,
        mouse_y,
        aspect_ratio,
        vis_options,
        tol,
    )
    if picked.body >= 0:
      perturb.select = picked.body
      perturb.flexselect = picked.flex
      perturb.skinselect = picked.skin

      # Compute the local position of the selected object in the world.
      tmp = np.array(picked.point, dtype=np.float64) - data.xpos[picked.body]
      xmat = np.array(data.xmat[picked.body], dtype=np.float64).reshape(3, 3)
      perturb.localpos = xmat.T @ tmp
    else:
      perturb.select = 0
      perturb.flexselect = -1
      perturb.skinselect = -1

  handle_camera_tracking_mouse_events(
      model,
      data,
      camera,
      vis_options,
      ux_state,
      pick_fn=pick_fn,
      active_offset_fn=active_offset_fn,
      bottom_inset=bottom_inset,
  )
