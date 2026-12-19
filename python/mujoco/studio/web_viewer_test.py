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
"""Tests for the Studio web viewer."""

import os
from pathlib import Path
import tempfile
from unittest import mock

from absl.testing import absltest

import mujoco
from mujoco.studio import web_viewer


class WebViewerTest(absltest.TestCase):

  def test_find_assets_dir_with_separate_wheel_roots(self):
    with tempfile.TemporaryDirectory() as tmp:
      core = Path(tmp) / 'core' / 'mujoco'
      studio = Path(tmp) / 'studio' / 'mujoco' / 'studio'
      studio_assets = studio / 'assets'
      core_assets = core / 'studio' / 'assets'
      with (
          mock.patch.object(mujoco, '__file__', str(core / '__init__.py')),
          mock.patch.object(
              web_viewer, '__file__', str(studio / 'web_viewer.py')
          ),
          mock.patch.dict(os.environ, MUJOCO_STUDIO_ASSETS_DIR=''),
      ):
        self.assertEqual(web_viewer._find_assets_dir(), '')

        core_assets.mkdir(parents=True)
        self.assertEqual(web_viewer._find_assets_dir(), str(core_assets))

        core_assets.rmdir()
        studio_assets.mkdir(parents=True)
        self.assertEqual(web_viewer._find_assets_dir(), str(studio_assets))

        os.environ['MUJOCO_STUDIO_ASSETS_DIR'] = tmp
        self.assertEqual(web_viewer._find_assets_dir(), tmp)


if __name__ == '__main__':
  absltest.main()
