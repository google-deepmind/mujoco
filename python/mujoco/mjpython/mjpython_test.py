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
"""Tests for the macOS mjpython trampoline script."""

import ctypes
import importlib.util
import os
import platform
import subprocess
import sys
import tempfile
import types
from unittest import mock

from absl.testing import absltest


_MJPYTHON_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), 'mjpython.py'
)

_NSGET_EXECUTABLE_PATH_TYPE = ctypes.CFUNCTYPE(
    ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(ctypes.c_int32)
)


def _make_nsget_executable_path(path_str):
  encoded = path_str.encode() + b'\0'

  def _impl(buf, bufsize):
    required = len(encoded)
    if not buf or bufsize[0] < required:
      bufsize[0] = required
      return -1
    ctypes.memmove(buf, encoded, required)
    return 0

  return _NSGET_EXECUTABLE_PATH_TYPE(_impl)


def _load_mjpython(executable_path='/fake/python'):
  fake_cdll = types.SimpleNamespace(
      _NSGetExecutablePath=_make_nsget_executable_path(executable_path)
  )
  spec = importlib.util.spec_from_file_location(
      'mjpython_under_test', _MJPYTHON_PATH
  )
  module = importlib.util.module_from_spec(spec)
  with (
      mock.patch.object(platform, 'system', return_value='Darwin'),
      mock.patch.object(ctypes, 'CDLL', return_value=fake_cdll),
  ):
    spec.loader.exec_module(module)
  return module


def _run_main(
    executable_path,
    sys_executable,
    otool_stdout,
    argv=None,
    extra_env=None,
    module_origin='/fake/site-packages/mujoco/__init__.py',
):
  mjpython = _load_mjpython(executable_path)
  if argv is None:
    argv = ['/fake/venv/bin/mjpython', 'script.py', '--flag']

  env = {}
  if extra_env is not None:
    env.update(extra_env)

  captured = {}

  def _fake_execve(path, exec_argv, exec_env):
    captured['bin'] = path
    captured['argv'] = list(exec_argv)
    captured['env'] = dict(exec_env)

  fake_spec = types.SimpleNamespace(origin=module_origin)
  fake_run_result = types.SimpleNamespace(stdout=otool_stdout.encode())

  with (
      mock.patch.object(os, 'environ', env),
      mock.patch.object(sys, 'executable', sys_executable),
      mock.patch.object(importlib.util, 'find_spec', return_value=fake_spec),
      mock.patch.object(
          subprocess, 'run', return_value=fake_run_result
      ) as mock_run,
      mock.patch.object(os, 'execve', side_effect=_fake_execve),
  ):
    mjpython.main(list(argv))

  return captured, mock_run


class MjpythonTest(absltest.TestCase):

  def test_non_darwin_raises(self):
    spec = importlib.util.spec_from_file_location(
        'mjpython_non_darwin', _MJPYTHON_PATH
    )
    module = importlib.util.module_from_spec(spec)
    with mock.patch.object(platform, 'system', return_value='Linux'):
      with self.assertRaisesRegex(RuntimeError, 'only works on macOS'):
        spec.loader.exec_module(module)

  def test_get_executable_path(self):
    mjpython = _load_mjpython('/some/venv/bin/python3')
    self.assertEqual(mjpython.get_executable_path(), '/some/venv/bin/python3')

  def test_symlinked_venv_load_dylib(self):
    with tempfile.TemporaryDirectory() as tmpdir:
      base_dir = os.path.join(tmpdir, 'uv_python', 'cpython-3.13')
      base_bin = os.path.join(base_dir, 'bin')
      base_lib = os.path.join(base_dir, 'lib')
      venv_bin = os.path.join(tmpdir, 'project', '.venv', 'bin')
      os.makedirs(base_bin)
      os.makedirs(base_lib)
      os.makedirs(venv_bin)

      real_python = os.path.join(base_bin, 'python3.13')
      with open(real_python, 'wb'):
        pass
      venv_python3 = os.path.join(venv_bin, 'python3')
      venv_python = os.path.join(venv_bin, 'python')
      os.symlink(real_python, venv_python3)
      os.symlink('python3', venv_python)

      otool_stdout = (
          'Load command 12\n'
          '          cmd LC_LOAD_DYLIB\n'
          '      cmdsize 72\n'
          '         name @executable_path/../lib/libpython3.13.dylib'
          ' (offset 24)\n'
      )
      captured, mock_run = _run_main(
          executable_path=venv_python,
          sys_executable=venv_python,
          otool_stdout=otool_stdout,
      )

      real_python_canon = os.path.realpath(real_python)
      real_base_lib = os.path.realpath(base_lib)
      mock_run.assert_called_once_with(
          ['otool', '-l', real_python_canon],
          capture_output=True,
          check=True,
      )
      self.assertEqual(captured['env']['MJPYTHON_LIBPYTHON'], real_python_canon)
      self.assertEqual(
          captured['env']['DYLD_FALLBACK_LIBRARY_PATH'],
          f'{real_base_lib}:/usr/local/lib:/usr/lib',
      )
      self.assertEqual(
          captured['argv'], [venv_python, 'script.py', '--flag']
      )
      self.assertEqual(
          captured['bin'],
          '/fake/site-packages/mujoco/MuJoCo_(mjpython).app/'
          'Contents/MacOS/mjpython',
      )

  def test_symlinked_venv_rpath(self):
    with tempfile.TemporaryDirectory() as tmpdir:
      base_dir = os.path.join(tmpdir, 'uv_python', 'cpython-3.13')
      base_bin = os.path.join(base_dir, 'bin')
      base_lib = os.path.join(base_dir, 'lib')
      base_extra = os.path.join(base_dir, 'extra')
      venv_bin = os.path.join(tmpdir, 'project', '.venv', 'bin')
      os.makedirs(base_bin)
      os.makedirs(base_lib)
      os.makedirs(base_extra)
      os.makedirs(venv_bin)

      real_python = os.path.join(base_bin, 'python3.13')
      with open(real_python, 'wb'):
        pass
      venv_python = os.path.join(venv_bin, 'python')
      os.symlink(real_python, venv_python)

      otool_stdout = (
          'Load command 12\n'
          '          cmd LC_LOAD_DYLIB\n'
          '      cmdsize 56\n'
          '         name @rpath/libpython3.13.dylib (offset 24)\n'
          'Load command 18\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path/../lib (offset 12)\n'
          'Load command 19\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path/../lib/ (offset 12)\n'
          'Load command 20\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path (offset 12)\n'
          'Load command 21\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path/. (offset 12)\n'
          'Load command 22\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path//../extra (offset 12)\n'
      )
      captured, _ = _run_main(
          executable_path=venv_python,
          sys_executable=venv_python,
          otool_stdout=otool_stdout,
      )

      real_base_bin = os.path.realpath(base_bin)
      real_base_lib = os.path.realpath(base_lib)
      real_base_extra = os.path.realpath(base_extra)
      self.assertEqual(
          captured['env']['DYLD_FALLBACK_LIBRARY_PATH'],
          f'{real_base_lib}:{real_base_bin}:{real_base_extra}:'
          '/usr/local/lib:/usr/lib',
      )
      self.assertEqual(captured['argv'][0], venv_python)

  def test_command_line_tools_framework(self):
    python_bin = (
        '/nonexistent/CommandLineTools/Library/Frameworks/'
        'Python3.framework/Versions/3.9/Resources/Python.app/Contents/MacOS/'
        'Python'
    )
    otool_stdout = (
        'Load command 12\n'
        '          cmd LC_LOAD_DYLIB\n'
        '      cmdsize 64\n'
        '         name @executable_path/../../../../Python3 (offset 24)\n'
    )
    captured, _ = _run_main(
        executable_path=python_bin,
        sys_executable=python_bin,
        otool_stdout=otool_stdout,
    )
    self.assertEqual(
        captured['env']['DYLD_FALLBACK_LIBRARY_PATH'],
        '/nonexistent/CommandLineTools/Library/Frameworks/'
        'Python3.framework/Versions/3.9:/usr/local/lib:/usr/lib',
    )

  def test_no_executable_path_entries_leaves_env_unset(self):
    with tempfile.TemporaryDirectory() as tmpdir:
      conda_bin = os.path.join(tmpdir, 'conda', 'bin')
      os.makedirs(conda_bin)
      real_python = os.path.join(conda_bin, 'python3.13')
      with open(real_python, 'wb'):
        pass
      conda_python = os.path.join(conda_bin, 'python')
      os.symlink('python3.13', conda_python)

      otool_stdout = (
          'Load command 12\n'
          '          cmd LC_LOAD_DYLIB\n'
          '      cmdsize 56\n'
          '         name /usr/lib/libSystem.B.dylib (offset 24)\n'
          'Load command 13\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @loader_path/../lib (offset 12)\n'
          'Load command 14\n'
          '          cmd LC_RPATH\n'
          '      cmdsize 40\n'
          '         path @executable_path_other/lib (offset 12)\n'
      )
      captured, _ = _run_main(
          executable_path=conda_python,
          sys_executable=conda_python,
          otool_stdout=otool_stdout,
      )
      self.assertEqual(
          captured['env']['MJPYTHON_LIBPYTHON'], os.path.realpath(real_python)
      )
      self.assertEqual(captured['argv'][0], conda_python)
      self.assertNotIn('DYLD_FALLBACK_LIBRARY_PATH', captured['env'])

  def test_existing_dyld_fallback_library_path_preserved(self):
    otool_stdout = (
        '         name @executable_path/../lib/libpython3.13.dylib'
        ' (offset 24)\n'
        '         path @executable_path/../lib (offset 12)\n'
    )
    captured, _ = _run_main(
        executable_path='/nonexistent/py/bin/python3.13',
        sys_executable='/nonexistent/py/bin/python3.13',
        otool_stdout=otool_stdout,
        extra_env={'DYLD_FALLBACK_LIBRARY_PATH': '/custom/lib:/other/lib'},
    )
    self.assertEqual(
        captured['env']['DYLD_FALLBACK_LIBRARY_PATH'],
        '/nonexistent/py/lib:/custom/lib:/other/lib',
    )

  def test_empty_existing_dyld_fallback_library_path(self):
    otool_stdout = (
        '         name @executable_path/../lib/libpython3.13.dylib'
        ' (offset 24)\n'
    )
    captured, _ = _run_main(
        executable_path='/nonexistent/py/bin/python3.13',
        sys_executable='/nonexistent/py/bin/python3.13',
        otool_stdout=otool_stdout,
        extra_env={'DYLD_FALLBACK_LIBRARY_PATH': ''},
    )
    self.assertEqual(
        captured['env']['DYLD_FALLBACK_LIBRARY_PATH'], '/nonexistent/py/lib'
    )


if __name__ == '__main__':
  absltest.main()
