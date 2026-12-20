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
"""Opt-in material conversions for the classic renderer."""

import mujoco


def use_solid_textures(
    spec: mujoco.MjSpec,
    *,
    colorspace: mujoco.mjtColorSpace = mujoco.mjtColorSpace.mjCOLORSPACE_LINEAR,
) -> None:
  """Moves untextured material RGB into shared 1x1 textures in place.

  In the classic renderer, texture modulation happens after lighting. Use
  this before compilation to light solid colors like flat textures. Choose
  the same color space as the reference textures. Input RGB is interpreted
  in that space and quantized to eight bits per channel. Alpha stays on the
  material. Geom colors and materials with existing texture maps are untouched.
  """
  textures = {}
  index = 0
  for material in spec.materials:
    if any(material.textures):
      continue
    rgb = tuple(material.rgba[:3])
    if rgb not in textures:
      while spec.texture(f'solid_{index}') is not None:
        index += 1
      texture = spec.add_texture(
          name=f'solid_{index}',
          type=mujoco.mjtTexture.mjTEXTURE_2D,
          builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
          width=1,
          height=1,
          rgb1=rgb,
          colorspace=colorspace,
      )
      textures[rgb] = texture.name
      index += 1
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = textures[rgb]
    material.rgba[:3] = 1
