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
"""Click-to-load YouTube facade for ``sphinxcontrib.youtube`` embeds.

Replaces eager YouTube ``<iframe>`` embeds with a lightweight static thumbnail
and play button using the exact same outer ``.video_wrapper`` geometry (zero
layout shift). Clicking the facade swaps in the YouTube ``<iframe>`` with
``autoplay=1``.
"""

from __future__ import annotations

import html
import importlib
import re
from typing import Any, Mapping

# Matches sphinxcontrib.youtube.utils.CONTROL_HEIGHT.
CONTROL_HEIGHT = 30

_VIDEO_ID_RE = re.compile(r'^[A-Za-z0-9_-]+$')
_AUTOPLAY_RE = re.compile(r'(?:^|[?&])autoplay=')
_ALLOWED_UNITS = frozenset({'px', '%'})
_ALLOWED_ALIGNS = frozenset({'left', 'center', 'right'})

_PLAY_SVG = (
    '<svg class="mujoco-yt-play" viewBox="0 0 68 48" aria-hidden="true">'
    '<path class="mujoco-yt-play-bg" d="M66.52,7.74c-0.78-2.93-2.49-5.41'
    '-5.42-6.19C55.79,.13,34,0,34,0S12.21,.13,6.9,1.55C3.97,2.33,2.27,4.81,'
    '1.48,7.74C0.06,13.05,0,24,0,24s0.06,10.95,1.48,16.26c0.78,2.93,2.49,'
    '5.41,5.42,6.19C12.21,47.87,34,48,34,48s21.79-0.13,27.1-1.55c2.93-0.78,'
    '4.64-3.26,5.42-6.19C67.94,34.95,68,24,68,24S67.94,13.05,66.52,7.74z"/>'
    '<path d="M45,24L27,14v20" fill="#fff"/>'
    '</svg>'
)


def format_css(styles: Mapping[str, str]) -> str:
  """Serializes a CSS property map deterministically."""
  return '; '.join(f'{k}: {v}' for k, v in sorted(styles.items()))


def validate_video_id(raw_id: Any) -> str:
  """Validates a YouTube video ID against an alphanumeric/dash/underscore set."""
  video_id = str(raw_id)
  if not _VIDEO_ID_RE.fullmatch(video_id):
    raise ValueError(f'Invalid YouTube video ID: {video_id!r}')
  return video_id


def build_embed_url(node: Mapping[str, Any]) -> str:
  """Builds the YouTube embed URL with ``autoplay=1`` for click activation."""
  base = (
      'https://www.youtube.com/embed/'
      if node.get('privacy_mode') is None
      else 'https://www.youtube-nocookie.com/embed/'
  )
  video_id = validate_video_id(node['id'])
  url_params = str(node.get('url_parameters', '') or '')
  if not url_params:
    query = '?autoplay=1'
  else:
    normalized = (
        url_params if url_params.startswith('?') else f'?{url_params.lstrip("&")}'
    )
    if _AUTOPLAY_RE.search(normalized):
      query = normalized
    else:
      query = f'{normalized}&autoplay=1'
  return f'{base}{video_id}{query}'


def compute_wrapper_styles(
    node: Mapping[str, Any],
) -> tuple[str, dict[str, str], dict[str, str]]:
  """Computes ``(div_classes, div_style, inner_style)`` matching sphinxcontrib."""
  aspect = node.get('aspect') or (16, 9)
  width = node.get('width')
  height = node.get('height')
  align = node.get('align')

  if width is not None and width[1] not in _ALLOWED_UNITS:
    raise ValueError(f'Unsupported width unit: {width[1]!r}')
  if height is not None and height[1] not in _ALLOWED_UNITS:
    raise ValueError(f'Unsupported height unit: {height[1]!r}')

  div_style: dict[str, str] = {}
  if (height is None) and (width is not None) and (width[1] == '%'):
    div_style = {
        'padding-top': f'{CONTROL_HEIGHT}px',
        'padding-bottom': f'{width[0] * aspect[1] / aspect[0]:f}%',
        'width': f'{width[0]}{width[1]}',
        'position': 'relative',
    }
    inner_style = {
        'position': 'absolute',
        'top': '0',
        'left': '0',
        'width': '100%',
        'height': '100%',
    }
  else:
    if width is None:
      if height is None:
        width = (560, 'px')
      else:
        width = (height[0] * aspect[0] / aspect[1], 'px')
    if height is None:
      height = (width[0] * aspect[1] / aspect[0], 'px')
    inner_style = {
        'width': f'{int(width[0])}{width[1]}',
        'height': f'{int(height[0] + CONTROL_HEIGHT)}{height[1]}',
    }

  div_classes = 'video_wrapper'
  if align is not None:
    if align not in _ALLOWED_ALIGNS:
      raise ValueError(f'Unsupported align value: {align!r}')
    div_style['text-align'] = str(align)
    div_classes += f' align-{align}'

  return div_classes, div_style, inner_style


def render_facade_button(
    node: Mapping[str, Any], inner_style: Mapping[str, str]
) -> str:
  """Renders the click-to-load ``<button>`` element for a YouTube node."""
  video_id = validate_video_id(node['id'])
  embed_url = html.escape(build_embed_url(node), quote=True)
  thumb_url = html.escape(
      f'https://i.ytimg.com/vi/{video_id}/hqdefault.jpg', quote=True
  )
  style_attr = html.escape(format_css(inner_style), quote=True)
  return (
      f'<button type="button" class="mujoco-yt-facade" '
      f'style="{style_attr}" '
      f'data-embed-src="{embed_url}" '
      f'aria-label="Play YouTube video">'
      f'<img src="{thumb_url}" alt="" loading="lazy"/>'
      f'{_PLAY_SVG}'
      f'</button>'
  )


def visit_youtube_facade_html(translator: Any, node: Any) -> None:
  """Sphinx HTML node visitor that emits a click-to-load YouTube facade."""
  div_classes, div_style, inner_style = compute_wrapper_styles(node)
  translator.body.append(
      translator.starttag(
          node, 'div', CLASS=div_classes, style=format_css(div_style)
      )
  )
  translator.body.append(render_facade_button(node, inner_style))
  translator.body.append('</div>')


def setup(app: Any) -> dict[str, Any]:
  """Registers the HTML visitor override after ``sphinxcontrib.youtube``."""
  app.setup_extension('sphinxcontrib.youtube')
  yt_utils = importlib.import_module('sphinxcontrib.youtube.utils')
  yt_mod = importlib.import_module('sphinxcontrib.youtube.youtube')
  app.add_node(
      yt_mod.youtube,
      override=True,
      html=(visit_youtube_facade_html, yt_utils.depart_video_node),
  )
  app.add_js_file('youtube_facade.js')
  return {'parallel_read_safe': True, 'parallel_write_safe': True}
