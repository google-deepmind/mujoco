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
"""Tests for the click-to-load YouTube Sphinx extension."""

import importlib
import os
import sys
import types
from unittest import mock

from absl.testing import absltest
from absl.testing import parameterized

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
mujoco_youtube = importlib.import_module('mujoco_youtube')


class _FakeTranslator:

  def __init__(self):
    self.body: list[str] = []

  def starttag(self, node, tagname, **attributes):
    del node
    attrs = ' '.join(
        f'{k.lower()}="{v}"' for k, v in sorted(attributes.items()) if v
    )
    return f'<{tagname} {attrs}>' if attrs else f'<{tagname}>'


class MujocoYoutubeTest(parameterized.TestCase):

  @parameterized.named_parameters(
      (
          'default',
          {'id': 'bOz-b5bSbcM'},
          'https://www.youtube.com/embed/bOz-b5bSbcM?autoplay=1',
      ),
      (
          'privacy_mode',
          {'id': 'bOz-b5bSbcM', 'privacy_mode': ''},
          'https://www.youtube-nocookie.com/embed/bOz-b5bSbcM?autoplay=1',
      ),
      (
          'query_with_question_mark',
          {'id': 'abc123', 'url_parameters': '?start=15'},
          'https://www.youtube.com/embed/abc123?start=15&autoplay=1',
      ),
      (
          'query_without_question_mark',
          {'id': 'abc123', 'url_parameters': 'start=15&rel=0'},
          'https://www.youtube.com/embed/abc123?start=15&rel=0&autoplay=1',
      ),
      (
          'preserves_explicit_autoplay',
          {'id': 'abc123', 'url_parameters': '?autoplay=0&start=5'},
          'https://www.youtube.com/embed/abc123?autoplay=0&start=5',
      ),
  )
  def test_build_embed_url(self, node, expected):
    self.assertEqual(mujoco_youtube.build_embed_url(node), expected)

  @parameterized.named_parameters(
      ('empty', ''),
      ('dot', '.'),
      ('dot_dot', '..'),
      ('path_traversal', '../watch'),
      ('quotes_and_slash', 'bad"id/..'),
      ('whitespace', 'abc 123'),
  )
  def test_invalid_video_id_rejected(self, bad_id):
    with self.assertRaisesRegex(ValueError, 'Invalid YouTube video ID'):
      mujoco_youtube.build_embed_url({'id': bad_id})
    with self.assertRaisesRegex(ValueError, 'Invalid YouTube video ID'):
      mujoco_youtube.render_facade_button({'id': bad_id}, {'width': '100%'})

  def test_percentage_width_geometry(self):
    node = {
        'id': 'PdSdrqhSiZA',
        'aspect': (16, 7),
        'width': (35, '%'),
        'height': None,
        'align': 'right',
    }
    div_classes, div_style, inner_style = (
        mujoco_youtube.compute_wrapper_styles(node)
    )
    self.assertEqual(div_classes, 'video_wrapper align-right')
    self.assertEqual(div_style['width'], '35%')
    self.assertEqual(div_style['padding-top'], '30px')
    self.assertEqual(div_style['padding-bottom'], f'{35 * 7 / 16:f}%')
    self.assertEqual(div_style['position'], 'relative')
    self.assertEqual(div_style['text-align'], 'right')
    self.assertEqual(
        inner_style,
        {
            'position': 'absolute',
            'top': '0',
            'left': '0',
            'width': '100%',
            'height': '100%',
        },
    )

  def test_pixel_width_geometry(self):
    node = {
        'id': 'LbANnKMDOHg',
        'aspect': (16, 7),
        'width': (240, 'px'),
        'height': None,
        'align': 'right',
    }
    div_classes, div_style, inner_style = (
        mujoco_youtube.compute_wrapper_styles(node)
    )
    self.assertEqual(div_classes, 'video_wrapper align-right')
    self.assertEqual(div_style, {'text-align': 'right'})
    self.assertEqual(inner_style, {'width': '240px', 'height': '135px'})

  def test_pixel_height_only_geometry(self):
    node = {
        'id': '25kQP671fJE',
        'aspect': None,
        'width': None,
        'height': (140, 'px'),
        'align': 'center',
    }
    div_classes, div_style, inner_style = (
        mujoco_youtube.compute_wrapper_styles(node)
    )
    self.assertEqual(div_classes, 'video_wrapper align-center')
    self.assertEqual(div_style, {'text-align': 'center'})
    self.assertEqual(inner_style, {'width': '248px', 'height': '170px'})

  def test_default_dimensions_and_unaligned(self):
    node = {
        'id': 'bOz-b5bSbcM',
        'aspect': None,
        'width': None,
        'height': None,
        'align': None,
    }
    div_classes, div_style, inner_style = (
        mujoco_youtube.compute_wrapper_styles(node)
    )
    self.assertEqual(div_classes, 'video_wrapper')
    self.assertEqual(div_style, {})
    self.assertEqual(inner_style, {'width': '560px', 'height': '345px'})

  @parameterized.named_parameters(
      ('bad_width_unit', {'id': 'abc', 'width': (100, 'px;color:red')}),
      ('bad_height_unit', {'id': 'abc', 'height': (100, 'em')}),
      ('bad_align', {'id': 'abc', 'align': 'right;evil'}),
  )
  def test_invalid_style_inputs_rejected(self, node):
    with self.assertRaises(ValueError):
      mujoco_youtube.compute_wrapper_styles(node)

  def test_visit_youtube_facade_html(self):
    node = {
        'id': 'bOz-b5bSbcM',
        'aspect': None,
        'width': (40, '%'),
        'height': None,
        'align': 'right',
        'url_parameters': '?start=10',
        'privacy_mode': None,
    }
    translator = _FakeTranslator()
    mujoco_youtube.visit_youtube_facade_html(translator, node)
    rendered = ''.join(translator.body)

    self.assertNotIn('<iframe', rendered)
    self.assertIn('class="video_wrapper align-right"', rendered)
    self.assertIn('class="mujoco-yt-facade"', rendered)
    self.assertIn(
        'data-embed-src="https://www.youtube.com/embed/bOz-b5bSbcM?start=10&amp;autoplay=1"',
        rendered,
    )
    self.assertIn(
        'src="https://i.ytimg.com/vi/bOz-b5bSbcM/hqdefault.jpg"', rendered
    )
    self.assertIn('alt=""', rendered)
    self.assertIn('loading="lazy"', rendered)
    self.assertIn('class="mujoco-yt-play"', rendered)

  def test_setup_registers_override_and_js(self):
    fake_node = object()
    fake_depart = object()
    fake_utils = types.SimpleNamespace(depart_video_node=fake_depart)
    fake_yt = types.SimpleNamespace(youtube=fake_node)

    def fake_import(name):
      if name == 'sphinxcontrib.youtube.utils':
        return fake_utils
      if name == 'sphinxcontrib.youtube.youtube':
        return fake_yt
      raise ImportError(name)

    app = mock.MagicMock()
    with mock.patch.object(importlib, 'import_module', side_effect=fake_import):
      meta = mujoco_youtube.setup(app)

    app.setup_extension.assert_called_once_with('sphinxcontrib.youtube')
    app.add_node.assert_called_once_with(
        fake_node,
        override=True,
        html=(mujoco_youtube.visit_youtube_facade_html, fake_depart),
    )
    app.add_js_file.assert_called_once_with('youtube_facade.js')
    self.assertEqual(
        meta, {'parallel_read_safe': True, 'parallel_write_safe': True}
    )


if __name__ == '__main__':
  absltest.main()
