# Copyright 2018 The dm_control Authors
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
"""Extends OpenGL.EGL with definitions necessary for headless rendering."""

import ctypes
from OpenGL.platform import ctypesloader  # pylint: disable=g-bad-import-order
try:
  # Nvidia driver seems to need libOpenGL.so (as opposed to libGL.so)
  # for multithreading to work properly. We load this in before everything else.
  ctypesloader.loadLibrary(ctypes.cdll, 'OpenGL', mode=ctypes.RTLD_GLOBAL)
except OSError:
  pass

# pylint: disable=g-import-not-at-top
from OpenGL import EGL
from OpenGL import error

# Expose everything from upstream so that this can be used as a drop-in
# replacement for OpenGL.EGL. Extension wrappers below use eglGetProcAddress
# because PyOpenGL may not expose these entry points directly.
# pylint: disable=wildcard-import,g-bad-import-order
from OpenGL.EGL import *

# PyOpenGL 4's EGL type stub (OpenGL/EGL/__init__.pyi) exposes these types and
# sentinels only via __getattr__, so type checkers don't see them through the
# wildcard import above. At runtime, OpenGL.EGL still defines them via
# _define().
EGLConfig = EGL.EGLConfig
EGL_NO_CONTEXT = EGL.EGL_NO_CONTEXT
EGL_NO_DISPLAY = EGL.EGL_NO_DISPLAY
EGL_NO_SURFACE = EGL.EGL_NO_SURFACE


def _get_ext_proc(name, proc_type):
  """Returns a ctypes wrapper for an EGL extension entry point."""
  address = EGL.eglGetProcAddress(name)
  if address is None:
    raise TypeError(f'{name} is not available.')
  return proc_type(address)


# From the EGL_NV_device_cuda extension.
EGL_CUDA_DEVICE_NV = 0x323A

# From the EGL_EXT_device_enumeration extension.
PFNEGLQUERYDEVICESEXTPROC = ctypes.CFUNCTYPE(
    EGL.EGLBoolean,
    EGL.EGLint,
    ctypes.POINTER(EGL.EGLDeviceEXT),
    ctypes.POINTER(EGL.EGLint),
)
try:
  _eglQueryDevicesEXT = _get_ext_proc(  # pylint: disable=invalid-name
      'eglQueryDevicesEXT', PFNEGLQUERYDEVICESEXTPROC
  )
except TypeError as e:
  raise ImportError('eglQueryDevicesEXT is not available.') from e


# From the EGL_EXT_platform_device extension.
EGL_PLATFORM_DEVICE_EXT = 0x313F
PFNEGLGETPLATFORMDISPLAYEXTPROC = ctypes.CFUNCTYPE(
    EGL.EGLDisplay, EGL.EGLenum, ctypes.c_void_p, ctypes.POINTER(EGL.EGLint))
try:
  eglGetPlatformDisplayEXT = _get_ext_proc(  # pylint: disable=invalid-name
      'eglGetPlatformDisplayEXT', PFNEGLGETPLATFORMDISPLAYEXTPROC
  )
except TypeError as e:
  raise ImportError('eglGetPlatformDisplayEXT is not available.') from e


# From the EGL_EXT_device_query extension.
PFNEGLQUERYDEVICEATTRIBEXTPROC = ctypes.CFUNCTYPE(
    EGL.EGLBoolean,
    EGL.EGLDeviceEXT,
    EGL.EGLint,
    ctypes.POINTER(ctypes.c_ssize_t),
)
try:
  _eglQueryDeviceAttribEXT = _get_ext_proc(  # pylint: disable=invalid-name
      'eglQueryDeviceAttribEXT', PFNEGLQUERYDEVICEATTRIBEXTPROC
  )
except TypeError:
  _eglQueryDeviceAttribEXT = None  # pylint: disable=invalid-name


# Wrap raw _eglQueryDevicesEXT function into something more Pythonic.
def eglQueryDevicesEXT(max_devices=10):  # pylint: disable=invalid-name
  devices = (EGL.EGLDeviceEXT * max_devices)()
  num_devices = EGL.EGLint()
  success = _eglQueryDevicesEXT(max_devices, devices, num_devices)
  if success == EGL.EGL_TRUE:
    return [devices[i] for i in range(num_devices.value)]
  else:
    raise error.GLError(err=EGL.eglGetError(),
                        baseOperation=eglQueryDevicesEXT,
                        result=success)


def eglQueryDeviceAttribEXT(device, attribute):  # pylint: disable=invalid-name
  if _eglQueryDeviceAttribEXT is None:
    raise ImportError('eglQueryDeviceAttribEXT is not available.')

  value = ctypes.c_ssize_t()
  success = _eglQueryDeviceAttribEXT(device, attribute, ctypes.byref(value))
  if success == EGL.EGL_TRUE:
    return value.value
  else:
    raise error.GLError(err=EGL.eglGetError(),
                        baseOperation=eglQueryDeviceAttribEXT,
                        result=success)
