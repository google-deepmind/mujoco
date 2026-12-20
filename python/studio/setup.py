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
"""Install script for MuJoCo Studio and Filament bindings."""

import fnmatch
import os
import platform
import random
import re
import shutil
import string
import subprocess
import sys
import sysconfig

import setuptools
from setuptools.command import build_ext

MUJOCO_CMAKE = 'MUJOCO_CMAKE'
MUJOCO_CMAKE_ARGS = 'MUJOCO_CMAKE_ARGS'
MUJOCO_PATH = 'MUJOCO_PATH'

EXT_PREFIX = 'mujoco.'


def get_long_description():
  """Creates a long description for the package from bundled markdown files."""
  current_dir = os.path.abspath(os.path.dirname(__file__))
  with open(os.path.join(current_dir, 'README.md'), encoding='utf-8') as f:
    description = f.read()
  try:
    with open(
        os.path.join(current_dir, 'LICENSES_THIRD_PARTY.md'), encoding='utf-8'
    ) as f:
      description = f'{description}\n{f.read()}'
  except FileNotFoundError:
    pass
  return description


def get_mujoco_lib_pattern():
  if platform.system() == 'Windows':
    return 'mujoco.lib'
  elif platform.system() == 'Darwin':
    return 'libmujoco.*.dylib'
  else:
    return 'libmujoco.so.*'


def get_filament_lib_patterns():
  if platform.system() == 'Windows':
    return ('mujoco_filament.dll',)
  elif platform.system() == 'Darwin':
    return ('libmujoco_filament*.dylib',)
  else:
    return ('libmujoco_filament.so*',)


def start_and_end(iterable):
  it = iter(iterable)
  while True:
    try:
      first = next(it)
      second = next(it)
      yield first, second
    except StopIteration:
      return


def tokenize_quoted_substr(input_string, quote_char, placeholders=None):
  """Replace quoted substrings with random text placeholders with no spaces."""
  pattern = re.compile(r'(?<!\\)' + quote_char)
  quote_positions = [m.start() for m in pattern.finditer(input_string)]
  if len(quote_positions) % 2:
    raise ValueError(f'unbalanced quotes {quote_char}...{quote_char}')

  output_string = ''
  placeholders = placeholders if placeholders is not None else dict()
  prev_end = -1
  for start, end in start_and_end(quote_positions):
    output_string += input_string[prev_end + 1 : start]
    while True:
      placeholder = ''.join(random.choices(string.ascii_lowercase, k=5))
      if placeholder not in input_string and placeholder not in output_string:
        break
    output_string += placeholder
    placeholders[placeholder] = input_string[start + 1 : end]
    prev_end = end
  output_string += input_string[prev_end + 1 :]

  return output_string, placeholders


def parse_cmake_args_from_environ(env_var_name=MUJOCO_CMAKE_ARGS):
  """Parses CMake arguments from an environment variable."""
  raw_args = os.environ.get(env_var_name, '').strip()
  unquoted, placeholders = tokenize_quoted_substr(raw_args, '"')
  unquoted, placeholders = tokenize_quoted_substr(unquoted, "'", placeholders)
  parts = re.split(r'\s+', unquoted.strip())
  out = []
  for part in parts:
    for k, v in placeholders.items():
      part = part.replace(k, v)
    part = part.replace('\\"', '"').replace("\\'", "'")
    if part:
      out.append(part)
  return out


class CMakeExtension(setuptools.Extension):
  """A Python extension that has been prebuilt by CMake."""

  def __init__(self, name):
    super().__init__(name, sources=[])


class BuildCMakeExtension(build_ext.build_ext):
  """Uses CMake to build Studio and Filament extensions."""

  def run(self):
    self._is_apple = platform.system() == 'Darwin'
    (
        self._mujoco_library_path,
        self._mujoco_include_path,
        self._mujoco_framework_path,
    ) = self._find_mujoco()
    self._configure_cmake()
    for ext in self.extensions:
      assert ext.name.startswith(EXT_PREFIX)
      self.build_extension(ext)
    self._copy_filament_library()
    self._copy_studio_assets()

  def _find_mujoco(self):
    if MUJOCO_PATH not in os.environ:
      raise RuntimeError(f'{MUJOCO_PATH} environment variable is not set')
    library_path = None
    include_path = None
    for directory, subdirs, filenames in os.walk(os.environ[MUJOCO_PATH]):
      if self._is_apple and 'mujoco.framework' in subdirs:
        return (
            os.path.join(directory, 'mujoco.framework/Versions/A'),
            os.path.join(directory, 'mujoco.framework/Headers'),
            directory,
        )
      if fnmatch.filter(filenames, get_mujoco_lib_pattern()):
        library_path = directory
      if os.path.exists(os.path.join(directory, 'mujoco/mujoco.h')):
        include_path = directory
      if library_path and include_path:
        return library_path, include_path, None
    raise RuntimeError('Cannot find MuJoCo library and/or include paths')

  def _copy_filament_library(self):
    dst_dir = os.path.join(self.build_lib, 'mujoco')
    os.makedirs(dst_dir, exist_ok=True)
    copied = []
    seen_realpaths = set()
    cfg_subdirs = ('Debug', 'Release') if self.debug else ('Release',)
    bin_dir = os.path.join(os.environ[MUJOCO_PATH], 'bin')
    search_dirs = [self._mujoco_library_path]
    if self._mujoco_library_path:
      search_dirs.extend(
          os.path.join(self._mujoco_library_path, cfg) for cfg in cfg_subdirs
      )
    search_dirs.append(bin_dir)
    search_dirs.extend(os.path.join(bin_dir, cfg) for cfg in cfg_subdirs)

    def _copy_matches(directory, filenames):
      for pattern in get_filament_lib_patterns():
        matches = sorted(
            fnmatch.filter(filenames, pattern),
            key=lambda f: os.path.islink(os.path.join(directory, f)),
        )
        for filename in matches:
          src_path = os.path.join(directory, filename)
          if os.path.islink(src_path) and self._is_apple:
            continue
          real_src = os.path.realpath(src_path)
          if real_src in seen_realpaths:
            continue
          seen_realpaths.add(real_src)
          dst_path = os.path.join(dst_dir, filename)
          shutil.copyfile(src_path, dst_path)
          copied.append(dst_path)

    for directory in search_dirs:
      if not directory or not os.path.isdir(directory):
        continue
      _copy_matches(directory, os.listdir(directory))
      if copied:
        break

    if not copied:
      for directory, subdirs, filenames in os.walk(os.environ[MUJOCO_PATH]):
        subdirs[:] = [d for d in subdirs if not d.endswith('.app')]
        _copy_matches(directory, filenames)
        if copied:
          break

    if not copied:
      raise RuntimeError(
          'Cannot find mujoco_filament shared library in MUJOCO_PATH'
      )

    if self._is_apple and os.path.isdir(self._mujoco_library_path):
      mujoco_dylibs = fnmatch.filter(
          os.listdir(self._mujoco_library_path), 'libmujoco.*.dylib'
      )
      for dylib_path in copied:
        if not dylib_path.endswith('.dylib'):
          continue
        dylib_name = os.path.basename(dylib_path)
        subprocess.check_call(
            ['install_name_tool', '-id', f'@rpath/{dylib_name}', dylib_path]
        )
        for mj_dylib in mujoco_dylibs:
          subprocess.check_call([
              'install_name_tool',
              '-change',
              f'@rpath/mujoco.framework/Versions/A/{mj_dylib}',
              f'@rpath/{mj_dylib}',
              dylib_path,
          ])
        otool_out = subprocess.check_output(
            ['otool', '-l', dylib_path], text=True
        )
        for rpath in dict.fromkeys(
            re.findall(
                r'cmd LC_RPATH\s+cmdsize \d+\s+path ([^\n]+?) \(offset \d+\)',
                otool_out,
            )
        ):
          if not rpath.startswith('@'):
            subprocess.check_call(
                ['install_name_tool', '-delete_rpath', rpath, dylib_path]
            )
        subprocess.check_call(
            ['codesign', '--force', '--sign', '-', dylib_path]
        )

  def _copy_studio_assets(self):
    studio_assets_src = None
    for directory, subdirs, _ in os.walk(os.environ[MUJOCO_PATH]):
      if 'assets' in subdirs:
        candidate = os.path.join(directory, 'assets')
        if os.path.exists(os.path.join(candidate, 'fontawesome-webfont.ttf')):
          studio_assets_src = candidate
          break

    filament_assets_src = None
    filament_candidates = []
    if self._mujoco_library_path:
      filament_candidates.extend([
          os.path.join(self._mujoco_library_path, 'Resources', 'assets'),
          os.path.join(self._mujoco_library_path, 'assets'),
      ])
    if studio_assets_src:
      filament_candidates.append(studio_assets_src)
    for candidate in filament_candidates:
      if os.path.exists(os.path.join(candidate, 'pbr.filamat')):
        filament_assets_src = candidate
        break
    if not filament_assets_src:
      for directory, subdirs, _ in os.walk(os.environ[MUJOCO_PATH]):
        if 'assets' in subdirs:
          candidate = os.path.join(directory, 'assets')
          if os.path.exists(os.path.join(candidate, 'pbr.filamat')):
            filament_assets_src = candidate
            break

    studio_dst = os.path.join(self.build_lib, 'mujoco', 'studio', 'assets')
    filament_dst = os.path.join(self.build_lib, 'mujoco', 'assets')
    for dst in (studio_dst, filament_dst):
      if os.path.exists(dst):
        shutil.rmtree(dst)

    if studio_assets_src:
      os.makedirs(studio_dst, exist_ok=True)
      for entry in os.scandir(studio_assets_src):
        if entry.is_file() and not entry.name.endswith(('.filamat', '.ktx')):
          shutil.copy2(entry.path, os.path.join(studio_dst, entry.name))
    else:
      print('Warning: Studio assets not found in MUJOCO_PATH. Skipping.')

    if not filament_assets_src:
      raise RuntimeError('Cannot find Filament assets in MUJOCO_PATH')
    os.makedirs(filament_dst, exist_ok=True)
    for entry in os.scandir(filament_assets_src):
      if entry.is_file() and entry.name.endswith(('.filamat', '.ktx')):
        shutil.copy2(entry.path, os.path.join(filament_dst, entry.name))

  def _configure_cmake(self):
    """Check for CMake."""
    cmake = os.environ.get(MUJOCO_CMAKE, 'cmake')
    build_cfg = 'Debug' if self.debug else 'Release'
    cmake_module_path = os.path.join(
        os.path.dirname(__file__), 'mujoco', 'cmake'
    )
    cmake_args = [
        f'-DPython3_ROOT_DIR:PATH={sys.prefix}',
        f'-DPython3_EXECUTABLE:STRING={sys.executable}',
        f'-DCMAKE_MODULE_PATH:PATH={cmake_module_path}',
        f'-DCMAKE_BUILD_TYPE:STRING={build_cfg}',
        f'-DCMAKE_LIBRARY_OUTPUT_DIRECTORY:PATH={self.build_temp}',
        (
            f'-DCMAKE_INTERPROCEDURAL_OPTIMIZATION:BOOL={"OFF" if self.debug else "ON"}'
        ),
        '-DCMAKE_Fortran_COMPILER:STRING=',
        '-DBUILD_TESTING:BOOL=OFF',
        '-DMUJOCO_PYTHON_BUILD_CORE:BOOL=OFF',
        '-DMUJOCO_PYTHON_BUILD_STUDIO:BOOL=ON',
    ]

    cmake_args.append(
        f'-DMUJOCO_BIN_DIR:PATH={os.path.join(os.environ[MUJOCO_PATH], "bin")}'
    )
    if self._mujoco_framework_path is not None:
      cmake_args.extend([
          f'-DMUJOCO_FRAMEWORK_DIR:PATH={self._mujoco_framework_path}',
      ])
    else:
      cmake_args.extend([
          f'-DMUJOCO_LIBRARY_DIR:PATH={self._mujoco_library_path}',
          f'-DMUJOCO_INCLUDE_DIR:PATH={self._mujoco_include_path}',
      ])

    if platform.system() != 'Windows':
      cmake_args.extend([
          f'-DPython3_LIBRARY={sysconfig.get_paths()["stdlib"]}',
          f'-DPython3_INCLUDE_DIR={sysconfig.get_paths()["include"]}',
      ])
    if platform.system() == 'Darwin' and os.environ.get('ARCHFLAGS'):
      osx_archs = []
      if '-arch x86_64' in os.environ['ARCHFLAGS']:
        osx_archs.append('x86_64')
      if '-arch arm64' in os.environ['ARCHFLAGS']:
        osx_archs.append('arm64')
      cmake_args.append(f'-DCMAKE_OSX_ARCHITECTURES={";".join(osx_archs)}')

    cmake_args.extend(parse_cmake_args_from_environ())
    os.makedirs(self.build_temp, exist_ok=True)

    if platform.system() == 'Windows':
      cmake_args = [arg.replace('\\', '/') for arg in cmake_args]

    print('Configuring CMake with the following arguments:')
    for arg in cmake_args:
      print(f'    {arg}')
    subprocess.check_call(
        [cmake]
        + cmake_args
        + [os.path.join(os.path.dirname(__file__), 'mujoco')],
        cwd=self.build_temp,
    )

    print('Building Studio extensions with CMake')
    subprocess.check_call(
        [cmake, '--build', '.', f'-j{os.cpu_count()}', '--config', build_cfg],
        cwd=self.build_temp,
    )

  def build_extension(self, ext):
    dest_path = self.get_ext_fullpath(ext.name)
    os.makedirs(os.path.dirname(dest_path), exist_ok=True)

    rel_ext_name = ext.name[len(EXT_PREFIX) :]
    rel_path = rel_ext_name.replace('.', '/')
    filename = os.path.basename(dest_path)
    rel_dir = os.path.dirname(rel_path)
    build_cfg = 'Debug' if self.debug else 'Release'

    for candidate in (
        os.path.join(self.build_temp, rel_dir, filename),
        os.path.join(self.build_temp, rel_dir, build_cfg, filename),
        os.path.join(self.build_temp, build_cfg, rel_dir, filename),
    ):
      if os.path.exists(candidate):
        shutil.copyfile(candidate, dest_path)
        return
    raise RuntimeError(f'Extension {ext.name} was not built by CMake.')


setuptools.setup(
    long_description=get_long_description(),
    long_description_content_type='text/markdown',
    cmdclass=dict(
        build_ext=BuildCMakeExtension,
    ),
    ext_modules=[
        CMakeExtension('mujoco._render_filament'),
        CMakeExtension('mujoco.studio._studio'),
        CMakeExtension('mujoco.studio.dear_imgui.dear_imgui'),
        CMakeExtension('mujoco.studio.implot.implot'),
    ],
)
