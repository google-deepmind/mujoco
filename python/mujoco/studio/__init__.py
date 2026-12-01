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
"""MuJoCo Studio package."""

import importlib as _importlib
import importlib.machinery as _machinery
import sys as _sys

import os as _os
from mujoco._version import __version__ as _core_version

__version__ = '4.1.1'
if _core_version != __version__:
  raise ImportError(
      f"Version mismatch between 'mujoco-studio' ({__version__}) and "
      f"'mujoco-core' ({_core_version}). Please upgrade both packages "
      'together:\n'
      f"  pip install --upgrade 'mujoco-studio=={__version__}' "
      f"'mujoco-core=={__version__}'"
  )
del _core_version

# Register parent mujoco/ directory on Windows so mujoco/studio/_studio.pyd
# can locate mujoco_filament.dll if mujoco.__path__ did not include it.
_DLL_DIRS = []
if _sys.platform == 'win32' and hasattr(_os, 'add_dll_directory'):
  _parent_dir = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
  if _os.path.isdir(_parent_dir):
    try:
      _DLL_DIRS.append(_os.add_dll_directory(_parent_dir))
    except OSError:
      pass
  del _parent_dir
del _os

try:
  _studio_ext = _importlib.import_module('mujoco.studio._studio')
except ImportError:
  pass
else:
  _rf = getattr(_studio_ext, '_render_filament', None)
  if _rf is not None:
    _rf.__spec__ = _machinery.ModuleSpec('mujoco._render_filament', None)
    _sys.modules.setdefault('mujoco._render_filament', _rf)
    if 'mujoco' in _sys.modules and not hasattr(
        _sys.modules['mujoco'], '_render_filament'
    ):
      setattr(_sys.modules['mujoco'], '_render_filament', _rf)
  for _name in ('native_viewer_cc', 'sim', 'ux', 'window'):
    _submod = getattr(_studio_ext, _name, None)
    if _submod is not None:
      _submod.__spec__ = _machinery.ModuleSpec(f'{__name__}.{_name}', None)
      globals()[_name] = _submod
      _sys.modules[f'{__name__}.{_name}'] = _submod
  del _name, _rf, _submod, _studio_ext
del _importlib, _machinery, _sys
