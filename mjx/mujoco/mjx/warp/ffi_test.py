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
"""Tests for MJX-Warp FFI helpers."""

import os
from unittest import mock

from absl.testing import absltest
import jax
from mujoco.mjx._src import io
import mujoco.mjx.warp as mjxw
import numpy as np


try:
  from mujoco.mjx.warp import ffi  # pylint: disable=g-import-not-at-top
except ImportError:
  ffi = None

_FORCE_TEST = os.environ.get('MJX_WARP_FORCE_TEST', '0') == '1'


class FfiTest(absltest.TestCase):

  def test_jax_callable_variadic_tuple_cache(self):
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')
      if not io.has_cuda_gpu_device():
        self.skipTest('No CUDA GPU device available.')

    def func_a(values: tuple[int, ...], output: int):
      del values, output

    def func_b(values: tuple[int, ...], output: int):
      del values, output

    # Count callback registrations without creating real JAX FFI targets.
    def create_callable(*args, **kwargs):
      del args, kwargs
      return mock.Mock()

    with mock.patch.object(ffi, '_JAX_CALLABLE_VARIADIC_TUPLE_REGISTRY', {}):
      with mock.patch.object(
          ffi.wp, 'jax_callable', side_effect=create_callable
      ) as jax_callable:
        wrapper_a = ffi.jax_callable_variadic_tuple(func_a)
        wrapper_a_again = ffi.jax_callable_variadic_tuple(func_a)
        wrapper_b = ffi.jax_callable_variadic_tuple(func_b)

        # Equivalent traces of the same callable reuse one callback.
        wrapper_a((1, 2))
        wrapper_a_again((3, 4))
        self.assertEqual(jax_callable.call_count, 1)

        # Distinct shim functions with the same signature do not share a target.
        wrapper_b((5, 6))
        self.assertEqual(jax_callable.call_count, 2)

        # A different tuple arity changes the signature and PyTree cache key.
        wrapper_b((1, 2, 3))
        self.assertEqual(jax_callable.call_count, 3)

  def test_wide_static_ints_reach_callback(self):
    if not _FORCE_TEST:
      if not mjxw.WARP_INSTALLED:
        self.skipTest('Warp not installed.')

    def func(mask: int, output: int):
      del mask, output

    calls = []

    # JAX types Python int operands as int32 unless x64 is enabled. Record
    # what the Warp callable is invoked with instead of tracing a real target.
    def create_callable(*args, **kwargs):
      del args, kwargs
      return lambda *flat_args: calls.append(flat_args)

    with mock.patch.object(ffi, '_JAX_CALLABLE_VARIADIC_TUPLE_REGISTRY', {}):
      with mock.patch.object(
          ffi.wp, 'jax_callable', side_effect=create_callable
      ):
        wrapper = ffi.jax_callable_variadic_tuple(func)
        for value in (5, -7, True, 1 << 31, 1 << 42, (1 << 64) - 1):
          wrapper(value)

    mask_args = [flat_args[0] for flat_args in calls]
    # Values that fit in int32 are forwarded unchanged.
    self.assertIs(mask_args[0], 5)
    self.assertIs(mask_args[1], -7)
    self.assertIs(mask_args[2], True)
    # Wider values become NumPy scalars that keep every bit.
    for arg, expected in zip(mask_args[3:], (1 << 31, 1 << 42, (1 << 64) - 1)):
      self.assertIsInstance(arg, np.integer)
      self.assertEqual(int(arg), expected)
      with jax.enable_x64(False):
        jax.typeof(arg)  # Must not raise OverflowError.


if __name__ == '__main__':
  absltest.main()
