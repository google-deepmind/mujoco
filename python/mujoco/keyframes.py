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
"""Opt-in keyframe handling for model composition."""

import numpy as np

import mujoco


def attach_and_merge(
    parent: mujoco.MjSpec,
    child: mujoco.MjSpec,
    *,
    prefix: str,
    frame: str | None = None,
    site: str | None = None,
) -> mujoco.MjSpec:
  """Returns a copy of parent with child attached and matching keys merged.

  Pass a nonempty child prefix and the name of a frame or site on the parent.
  Named keys shared before prefixing are combined under their original name.
  Other keys follow MjSpec.attach. Both models must compile independently.
  Conflicting times or non-default state values raise ValueError.
  """
  if (frame is None) == (site is None) or not isinstance(frame or site, str):
    raise ValueError('Specify exactly one frame or site by name.')
  if not prefix:
    raise ValueError('A nonempty child prefix is required.')
  result = parent.copy()
  source = child.copy()
  common = [k.name for k in source.keys if k.name and result.key(k.name)]
  for name in common:
    if source.key(name).time != result.key(name).time:
      raise ValueError(f'Conflicting times for keyframe {name!r}.')

  # Let attachment remap all state addresses, including multi-DOF joints and
  # actuator activations. Compile first so the native code knows both layouts.
  result.compile()
  source.compile()
  result.attach(source, prefix=prefix, frame=frame, site=site)
  model = result.compile()
  defaults = mujoco.MjData(model)
  for name in common:
    left, right = model.key(name), model.key(prefix + name)
    key = result.key(name)
    for field, default in (
        ('qpos', defaults.qpos),
        ('qvel', defaults.qvel),
        ('act', defaults.act),
        ('ctrl', defaults.ctrl),
        ('mpos', defaults.mocap_pos.ravel()),
        ('mquat', defaults.mocap_quat.ravel()),
    ):
      a, b = getattr(left, field), getattr(right, field)
      if np.any((a != default) & (b != default) & (a != b)):
        raise ValueError(f'Conflicting {field} for keyframe {name!r}.')
      setattr(key, field, np.where(b != default, b, a))
    result.delete(result.key(prefix + name))
  return result
