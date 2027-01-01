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
r"""Custom designated-host showcase for MuJoCo Studio hosted GUIs.

Runs the shared concept demo plugins from `plugins.py` inside `ShowcaseApp`,
which switches live between desktop and mobile layouts:

  python -m mujoco.sample.studio.layout.main_layout_app --hot_reload=all
"""

import argparse

from mujoco.sample.studio.layout import layout_app
from mujoco.sample.studio.layout import plugins as layout_plugins
from mujoco.studio import launch_passive
from mujoco.studio import step_control
from mujoco.studio import viewer_protocol


def main() -> None:
  parser = argparse.ArgumentParser(
      description='MuJoCo Studio custom hosted-GUI layout showcase.'
  )
  parser.add_argument(
      '--gfx',
      choices=viewer_protocol.GFX_MODES,
      default='web',
      help='Graphics backend ("web" opens the web viewer).',
  )
  parser.add_argument(
      '--private',
      action='store_true',
      help='Accept Web Viewer connections only from this machine (localhost).',
  )
  parser.add_argument(
      '--hot_reload',
      type=str,
      default='',
      help="Live reload mode ('' or 'all').",
  )
  args = parser.parse_args()

  config = viewer_protocol.ViewerConfig(
      title='MuJoCo Studio Layout Showcase',
      gfx=args.gfx,
      private=args.private,
      hot_reload=args.hot_reload,
  )
  launch_passive.run(
      config,
      plugins=[
          layout_app.ShowcaseApp(),
          step_control.StepControl(),
          *layout_plugins.default_demo_plugins(),
      ],
  )


if __name__ == '__main__':
  main()
