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
r"""Default MuJoCo Studio app hosting the concept-named layout demo plugins.

Runs the exact same plugins as `main_layout_app.py` inside `studio_app.App`.
Shape hints dock `Tall Panel` / `Square Panel A`/`B` / `Simple Panel` /
`Cooperating Suite` (and spawned square dynamic panels) on the right pane, and
`Wide Panel` on the bottom console pane:

  python -m mujoco.sample.studio.layout.main_studio_app --hot_reload=all
"""

import argparse
import os

from mujoco.sample.studio.layout import plugins as layout_plugins
from mujoco.studio import app as studio_app
from mujoco.studio import launch_passive
from mujoco.studio import viewer_protocol


def _resolve(path: str) -> str:
  """Resolves a relative path against the directory the command was run from."""
  # Build tools such as Bazel run binaries from their output tree and export
  # the invoking directory as BUILD_WORKING_DIRECTORY; elsewhere it is unset.
  if path and path != '~' and not path.startswith(('~/', '~\\')):
    path = os.path.join(os.environ.get('BUILD_WORKING_DIRECTORY', ''), path)
  return path


def main() -> None:
  parser = argparse.ArgumentParser(
      description='MuJoCo Studio default app hosting concept demo plugins.'
  )
  parser.add_argument(
      '--gfx',
      choices=viewer_protocol.GFX_MODES,
      default='web',
      help='Graphics backend ("web" opens the web viewer).',
  )
  parser.add_argument(
      '--model',
      type=str,
      default='',
      help='Optional path to a MuJoCo XML model to display.',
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

  app = studio_app.App()
  app.status = 'Layout: studio (shape-hint docking + cooperating suite)'

  config = viewer_protocol.ViewerConfig(
      title='MuJoCo Studio Layout Demo (Studio App)',
      gfx=args.gfx,
      private=args.private,
      hot_reload=args.hot_reload,
  )
  launch_passive.run(
      config,
      model_path=_resolve(args.model) or None,
      plugins=[
          app,
          *studio_app.SIM_PLUGINS,
          *layout_plugins.default_demo_plugins(),
      ],
  )


if __name__ == '__main__':
  main()
