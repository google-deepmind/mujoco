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
"""Batched pure-CUDA and Metal RGB-D renderer backed by optional SpatialRT."""

from collections.abc import Sequence
import importlib
import pathlib
import tempfile
from typing import Any


def _load_spatialrt() -> Any:
  """Lazily imports the optional spatialrt package."""
  try:
    return importlib.import_module('spatialrt')
  except ModuleNotFoundError as exc:
    raise ModuleNotFoundError(
        'SpatialRTRenderer requires the optional spatialrt package. '
        'Install it via: pip install git+https://github.com/xkqin/SpatialRT.git'
    ) from exc


def _resolve_device(device: str) -> str:
  """Resolves 'auto' to an active PyTorch accelerator device string."""
  if device != 'auto':
    return device
  try:
    torch_mod = importlib.import_module('torch')
    if torch_mod.cuda.is_available():
      return 'cuda:0'
  except ModuleNotFoundError:
    pass
  return 'cpu'


class SpatialRTRenderer:
  """Batched offscreen RGB-D renderer for MuJoCo without OpenGL or EGL contexts.

  Couples batched ``MjData`` kinematic states to SpatialRT's ``SplitSpace``
  pure-CUDA (Linux/Windows) and Metal (macOS arm64) light-field + dynamic-geom
  operator, returning GPU tensors directly for high-concurrency visual RL.
  """

  def __init__(
      self,
      model: Any,
      height: int = 128,
      width: int = 128,
      num_envs: int = 1,
      capsule_path: str | pathlib.Path | None = None,
      mount_body_name: str | None = None,
      offset_pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
      device: str = 'auto',
      spatialrt_module: Any | None = None,
  ) -> None:
    if width <= 0 or height <= 0:
      raise ValueError(
          f'Invalid resolution ({width}, {height}); dimensions must be > 0.'
      )
    if num_envs <= 0:
      raise ValueError(f'num_envs must be positive, got {num_envs}.')

    resolved_device = _resolve_device(device)
    self._model = model
    self._height = height
    self._width = width
    self._num_envs = num_envs
    self._device = resolved_device
    self._srt = (
        spatialrt_module if spatialrt_module is not None else _load_spatialrt()
    )
    self._tmp_dir: tempfile.TemporaryDirectory[str] | None = None
    self._latest_datas: Sequence[Any] | None = None

    if capsule_path is None:
      self._tmp_dir = tempfile.TemporaryDirectory()
      resolved_capsule = pathlib.Path(self._tmp_dir.name) / 'arena_capsule.npz'
      self._srt.build_demo_arena_capsule(
          resolved_capsule, device=resolved_device, face_res=160
      )
    else:
      resolved_capsule = pathlib.Path(capsule_path)

    attach_kwargs: dict[str, Any] = {
        'capsule_path': resolved_capsule,
        'num_envs': num_envs,
        'width': width,
        'height': height,
        'offset_pos': offset_pos,
        'device': resolved_device,
    }
    if mount_body_name is not None:
      attach_kwargs['mount_body_name'] = mount_body_name
    self._bridge = self._srt.attach_spatialrt_to_mujoco(model, **attach_kwargs)

  @property
  def height(self) -> int:
    return self._height

  @property
  def width(self) -> int:
    return self._width

  @property
  def num_envs(self) -> int:
    return self._num_envs

  def update_scene_batch(self, datas: Sequence[Any]) -> None:
    """Binds a batch of ``MjData`` instances for the next ``render()`` call."""
    if len(datas) != self._num_envs:
      raise ValueError(
          f'Expected {self._num_envs} MjData instances, got {len(datas)}.'
      )
    self._latest_datas = datas

  def render(self, rgbd: bool = False) -> Any:
    """Renders the bound MjData batch as RGB or RGB-D frames."""
    if self._latest_datas is None:
      raise RuntimeError(
          'Call update_scene_batch(datas) before calling render().'
      )
    frames = self._bridge.render_mjdata_batch(self._latest_datas)
    return frames if rgbd else frames[..., :3]

  def close(self) -> None:
    """Releases temporary capsule storage if auto-generated."""
    if self._tmp_dir is not None:
      self._tmp_dir.cleanup()
      self._tmp_dir = None

  def __enter__(self) -> 'SpatialRTRenderer':
    return self

  def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
    del exc_type, exc_value, traceback
    self.close()
