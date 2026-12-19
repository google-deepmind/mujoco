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
"""Renders a MuJoCo model with multiple render options."""

from collections.abc import Sequence
import sys

import mujoco
from mujoco import mjrf
from mujoco.rendering.filament import renderer
from mujoco.studio import window
import numpy as np


def _update_target(
    r: renderer.Renderer, win: window.Window, buf: np.ndarray
) -> np.ndarray:
  w, h = win.GetWidth(), win.GetHeight()
  if buf.shape != (h, w, 3):
    buf = np.empty((h, w, 3), dtype=np.uint8)
    r.target("out", buf)
  return buf


def main(argv: Sequence[str]) -> None:
  if len(argv) < 2:
    raise SystemExit("Usage: filament_multiopts.py <path to model XML file>")

  # create an mjModel and mjData from a path to an xml file
  model = mujoco.MjModel.from_xml_path(argv[1])
  data = mujoco.MjData(model)

  # create a window
  win = window.Window(
      "Filament Multiopts", 1024, 1024, "opengl_headless"
  )

  # create the filament render context
  ctx = mjrf.Context(
      mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL)
  )

  # create a renderer
  r = renderer.Renderer(ctx)

  # create GPU objects (textures, meshes, etc.) from the model
  model_resources = mjrf.ModelResources(ctx, model)

  # add model lights and renderables to a scene
  model_lights = mjrf.ModelLights(r.scene("scn"), model_resources)
  model_renderables = mjrf.ModelRenderables(r.scene("scn"), model_resources)

  # create a camera
  vcam = mujoco.MjvCamera()
  vcam.type = int(mujoco.mjtCamera.mjCAMERA_FREE)
  mujoco.mjv_defaultFreeCamera(model, vcam)
  cam = mujoco.mjv_camera2GLCamera(model, data, vcam)

  # define multiple views
  views = []
  for i in range(4):
    opts = mjrf.RenderOpts()
    mjrf.model_render_opts(opts, model)
    views.append(
        renderer.View(
            scene="scn",
            target="out",
            camera=cam,
            draw_mode=mjrf.DrawMode.DRAW_MODE_DEFAULT,
            render_opts=opts,
        )
    )

  views[0].viewport = (0.0, 0.0, 0.5, 0.5)
  views[1].viewport = (0.5, 0.0, 0.5, 0.5)
  views[2].viewport = (0.0, 0.5, 0.5, 0.5)
  views[3].viewport = (0.5, 0.5, 0.5, 0.5)

  views[0].render_opts.color_grading.out_red   = (0.255, 0.858, 0.087)
  views[0].render_opts.color_grading.out_green = (0.213, 0.715, 0.072)
  views[0].render_opts.color_grading.out_blue  = (0.170, 0.572, 0.058)

  views[1].render_opts.color_grading.out_red   = (0.0,  0.0,  0.0)
  views[1].render_opts.color_grading.out_green = (0.25, 0.85, 0.1)
  views[1].render_opts.color_grading.out_blue  = (0.0,  0.0,  0.0)

  views[2].render_opts.color_grading.out_red   = (0.2126, 0.7152, 0.0722)
  views[2].render_opts.color_grading.out_green = (0.2126, 0.7152, 0.0722)
  views[2].render_opts.color_grading.out_blue  = (0.2126, 0.7152, 0.0722)

  # views[3].render_opts.color_grading.shadows =      (0.80, 0.95, 1.15, 0.0)
  # views[3].render_opts.color_grading.midtones =     (1.08, 1.00, 0.90, 0.0)
  # views[3].render_opts.color_grading.highlights =   (1.10, 1.05, 0.92, 0.0)
  # views[3].render_opts.color_grading.tonal_ranges = (0.0,  0.33, 0.55, 1.0)
  # views[3].render_opts.color_grading.contrast = 1.15
  # views[3].render_opts.color_grading.vibrance = 1.2

  buf = np.empty((0, 0, 3), dtype=np.uint8)
  while win.NewFrame():
    # simulate one step
    mujoco.mj_step(model, data)

    # update the lights and renderables
    model_lights.update(data)
    model_renderables.update(data)

    # ensure our output buffer is of the right size
    buf = _update_target(r, win, buf)

    # render the scene
    r.render(views)

    # present the output image to the window
    win.Present(buf)


if __name__ == "__main__":
  main(sys.argv)
