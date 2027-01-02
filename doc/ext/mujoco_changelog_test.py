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
"""Tests for the MuJoCo changelog archive Sphinx extension."""

import importlib
import json
import os
import pathlib
import re
import sys
import tempfile
import types
from unittest import mock

from absl.testing import absltest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
mujoco_changelog = importlib.import_module('mujoco_changelog')


class MujocoChangelogTest(absltest.TestCase):

  def _populate_changelog_dir(self, srcdir: pathlib.Path, versions: list[str]):
    cl_dir = srcdir / 'changelog'
    cl_dir.mkdir(parents=True, exist_ok=True)
    for ver in versions:
      (cl_dir / f'{ver}.rst').write_text(
          f'Version {ver} (Date)\n--------------------\n\nBody {ver}.\n',
          encoding='utf-8',
      )
    (cl_dir / 'v3.rst').write_text('MuJoCo 3.x\n==========\n', encoding='utf-8')
    (cl_dir / 'v2.rst').write_text('MuJoCo 2.x\n==========\n', encoding='utf-8')
    (cl_dir / 'notes.rst').write_text('Ignored.\n', encoding='utf-8')
    return cl_dir

  def test_discover_and_split_semver_order(self):
    with tempfile.TemporaryDirectory() as tmp:
      cl_dir = self._populate_changelog_dir(
          pathlib.Path(tmp),
          ['4.0.0', '4.0.1', '4.1.0', '4.2.0', '4.10.0', '4.3.0', '4.4.0'],
      )
      recent, archived, series = mujoco_changelog.split_recent_and_archived(
          cl_dir, recent_count=5
      )
      self.assertEqual(
          [p.stem for _, p in recent],
          ['4.10.0', '4.4.0', '4.3.0', '4.2.0', '4.1.0'],
      )
      self.assertEqual([p.stem for _, p in archived], ['4.0.1', '4.0.0'])
      self.assertEqual([p.stem for _, p in series], ['v3', 'v2'])

  def test_source_read_expands_markers_and_records_dependencies(self):
    with tempfile.TemporaryDirectory() as tmp:
      srcdir = pathlib.Path(tmp)
      cl_dir = self._populate_changelog_dir(srcdir, ['4.0.0', '4.1.0', '4.2.0'])
      (cl_dir / '4.2.0.rst').write_text(
          'Version 4.2.0 (Date)\n--------------------\n\n'
          '.. _new_feature:\n\n'
          'Body 4.2.0.\n',
          encoding='utf-8',
      )
      env = mock.MagicMock()
      config = types.SimpleNamespace(changelog_recent_releases=2)
      app = types.SimpleNamespace(srcdir=str(srcdir), env=env, config=config)

      source = [
          'Changelog\n=========\n\n'
          '.. mujoco-recent-releases::\n\n'
          'Older Releases\n--------------\n\n'
          '.. mujoco-archived-releases::\n'
      ]
      mujoco_changelog._on_source_read(app, 'changelog', source)
      rendered = source[0]

      self.assertNotIn('.. toctree::', rendered)
      self.assertIn('Body 4.2.0.', rendered)
      self.assertNotIn('.. _new_feature:', rendered)
      self.assertIn('Body 4.1.0.', rendered)
      self.assertNotIn('Body 4.0.0.', rendered)
      self.assertIn(
          '- :doc:`/changelog/4.0.0`\n'
          '- :doc:`/changelog/v3`\n'
          '- :doc:`/changelog/v2`',
          rendered,
      )
      env.note_reread.assert_called_once_with()
      env.note_dependency.assert_has_calls([
          mock.call(str(cl_dir / '4.2.0.rst')),
          mock.call(str(cl_dir / '4.1.0.rst')),
      ])

  def test_source_read_marks_standalone_release_pages_orphan_and_nosearch(self):
    with tempfile.TemporaryDirectory() as tmp:
      srcdir = pathlib.Path(tmp)
      self._populate_changelog_dir(srcdir, ['4.0.0', '4.1.0', '4.2.0'])
      env = mock.MagicMock()
      config = types.SimpleNamespace(changelog_recent_releases=2)
      app = types.SimpleNamespace(srcdir=str(srcdir), env=env, config=config)

      # Recent inlined 4.x pages get both :orphan: and :nosearch:.
      recent_src = ['Title\n-----\n']
      mujoco_changelog._on_source_read(app, 'changelog/4.2.0', recent_src)
      self.assertEqual(recent_src[0], ':orphan:\n:nosearch:\n\nTitle\n-----\n')
      env.note_reread.assert_called_once_with()

      # Archived 4.x and series pages get :orphan: only so search still indexes
      # them once they fall out of changelog.html.
      for docname in ('changelog/4.0.0', 'changelog/v3'):
        source = ['Title\n-----\n']
        mujoco_changelog._on_source_read(app, docname, source)
        self.assertEqual(source[0], ':orphan:\n\nTitle\n-----\n')

      # Non-release files under changelog/ are not modified.
      other = ['Notes\n-----\n']
      mujoco_changelog._on_source_read(app, 'changelog/notes', other)
      self.assertEqual(other[0], 'Notes\n-----\n')

  def test_source_read_ignores_other_documents(self):
    app = mock.MagicMock()
    source = ['.. mujoco-recent-releases::']
    mujoco_changelog._on_source_read(app, 'overview', source)
    self.assertEqual(source, ['.. mujoco-recent-releases::'])

  def test_html_page_context_embeds_archive_allowlist_json(self):
    with tempfile.TemporaryDirectory() as tmp:
      srcdir = pathlib.Path(tmp)
      cl_dir = self._populate_changelog_dir(srcdir, ['4.0.0', '4.1.0', '4.2.0'])
      (cl_dir / '4.2.0.rst').write_text(
          'Version 4.2.0 (Date)\n--------------------\n\n'
          '.. _recent_ref:\n\n'
          '.. _4.2_leading.dots:\n',
          encoding='utf-8',
      )
      config = types.SimpleNamespace(changelog_recent_releases=2)
      app = types.SimpleNamespace(srcdir=str(srcdir), config=config)
      context: dict[str, str] = {'metatags': ''}

      mujoco_changelog._on_html_page_context(
          app, 'changelog', 'page.html', context, None
      )

      m = re.search(
          r'<script id="mujoco-changelog-archives" type="application/json">'
          r'(.*?)</script>',
          context['metatags'],
      )
      self.assertIsNotNone(m)
      assert m is not None
      payload = json.loads(m.group(1))
      self.assertEqual(
          payload,
          {
              'anchors': {
                  'earlier-versions': 'changelog/v2.html',
                  'leading-dots': 'changelog/4.2.0.html',
                  'midphase': 'changelog/v2.html',
                  'recent-ref': 'changelog/4.2.0.html',
              },
              'series': {'2': 'changelog/v2.html', '3': 'changelog/v3.html'},
              'versions': {'4.0.0': 'changelog/4.0.0.html'},
          },
      )
      self.assertIn(
          '<script defer src="_static/changelog_redirect.js"></script>',
          context['metatags'],
      )

      other_context: dict[str, str] = {'metatags': ''}
      mujoco_changelog._on_html_page_context(
          app, 'overview', 'page.html', other_context, None
      )
      self.assertEqual(other_context['metatags'], '')

  def test_html_page_context_adds_popout_links_to_recent_headings(self):
    with tempfile.TemporaryDirectory() as tmp:
      srcdir = pathlib.Path(tmp)
      self._populate_changelog_dir(srcdir, ['4.0.0', '4.1.0', '4.2.0'])
      config = types.SimpleNamespace(changelog_recent_releases=2)
      app = types.SimpleNamespace(srcdir=str(srcdir), config=config)
      body = (
          '<section id="upcoming-version-not-yet-released">\n'
          '<h2>Upcoming Version (not yet released)'
          '<a class="headerlink" href="#upcoming-version-not-yet-released">#</a></h2>\n'
          '</section>\n'
          '<section id="version-4-2-0-december-16-2026">\n'
          '<h2>Version 4.2.0 (December 16, 2026)'
          '<a class="headerlink" href="#version-4-2-0-december-16-2026">#</a></h2>\n'
          '</section>\n'
          '<section id="version-4-1-0-december-1-2026">\n'
          '<h2>Version 4.1.0 (December 1, 2026)</h2>\n'
          '</section>\n'
      )
      context: dict[str, object] = {'metatags': '', 'body': body}

      mujoco_changelog._on_html_page_context(
          app, 'changelog', 'page.html', context, None
      )
      rendered = str(context['body'])
      self.assertNotIn('upcoming-version-not-yet-released"><svg', rendered)
      self.assertIn(
          '<h2>Version 4.2.0 (December 16, 2026)'
          '<a class="changelog-standalone-link" href="changelog/4.2.0.html"'
          ' target="_blank" rel="noopener noreferrer"'
          ' title="Open standalone page for Version 4.2.0"'
          ' aria-label="Open standalone page for Version 4.2.0">',
          rendered,
      )
      self.assertIn(
          '</svg></a><a class="headerlink" href="#version-4-2-0-december-16-2026">#</a></h2>',
          rendered,
      )
      self.assertIn(
          '<h2>Version 4.1.0 (December 1, 2026)'
          '<a class="changelog-standalone-link" href="changelog/4.1.0.html"',
          rendered,
      )
      self.assertNotIn('changelog/4.0.0.html', rendered)

  def test_html_page_context_escapes_html_and_xhtml_chars(self):
    with tempfile.TemporaryDirectory() as tmp:
      srcdir = pathlib.Path(tmp)
      self._populate_changelog_dir(srcdir, ['4.0.0'])
      config = types.SimpleNamespace(changelog_recent_releases=0)
      app = types.SimpleNamespace(srcdir=str(srcdir), config=config)
      context: dict[str, str] = {'metatags': ''}

      with mock.patch.dict(
          mujoco_changelog.LEGACY_ANCHOR_MAP,
          {'a<b&c>d': 'changelog/v2.html'},
          clear=False,
      ):
        mujoco_changelog._on_html_page_context(
            app, 'changelog', 'page.html', context, None
        )

      m = re.search(
          r'<script id="mujoco-changelog-archives" type="application/json">'
          r'(.*?)</script>',
          context['metatags'],
      )
      self.assertIsNotNone(m)
      assert m is not None
      raw_json = m.group(1)
      self.assertNotIn('<', raw_json)
      self.assertNotIn('>', raw_json)
      self.assertNotIn('&', raw_json)
      self.assertIn(r'\u003c', raw_json)
      self.assertIn(r'\u003e', raw_json)
      self.assertIn(r'\u0026', raw_json)
      self.assertEqual(json.loads(raw_json)['anchors']['a<b&c>d'], 'changelog/v2.html')

      attr_context: dict[str, object] = {
          'metatags': '',
          'pathto': lambda p, _r: f'{p}?a="b"&c=<d>',
      }
      mujoco_changelog._on_html_page_context(
          app, 'changelog', 'page.html', attr_context, None
      )
      self.assertIn(
          '<script defer src="_static/changelog_redirect.js?a=&quot;b&quot;&amp;c=&lt;d&gt;"></script>',
          attr_context['metatags'],
      )

  def test_legacy_anchor_map_matches_repo_archives(self):
    doc_dir = pathlib.Path(__file__).parent.parent
    if not (doc_dir / 'changelog').is_dir():
      doc_dir = pathlib.Path(__file__).resolve().parent.parent
    cl_dir = doc_dir / 'changelog'
    self.assertTrue(cl_dir.is_dir(), f'Missing changelog directory: {cl_dir}')

    # Every explicit .. _<anchor>: in split changelog files must be mapped
    # to the exact HTML page where it is defined via its Docutils HTML id.
    payload = mujoco_changelog.build_archive_redirect_payload(
        cl_dir, recent_count=6
    )
    for rst_path in sorted(cl_dir.glob('*.rst')):
      text = rst_path.read_text(encoding='utf-8')
      for m in re.finditer(
          r'^\.\.\s+_([A-Za-z0-9_.-]+):\s*$', text, re.MULTILINE
      ):
        html_id = mujoco_changelog._make_html_id(m.group(1))
        expected_html = f'changelog/{rst_path.stem}.html'
        self.assertEqual(
            payload['anchors'].get(html_id),
            expected_html,
            f'Explicit anchor {html_id!r} should map to {expected_html!r}',
        )

    # Every entry in LEGACY_ANCHOR_MAP must resolve to an existing anchor or
    # section heading in its target .rst file.
    for anchor, html_target in mujoco_changelog.LEGACY_ANCHOR_MAP.items():
      self.assertTrue(html_target.startswith('changelog/') and html_target.endswith('.html'))
      rst_path = doc_dir / html_target.replace('.html', '.rst')
      self.assertTrue(rst_path.exists(), f'Missing archive file for {anchor!r}: {rst_path}')
      lines = rst_path.read_text(encoding='utf-8').splitlines()
      explicit_anchors = {
          mujoco_changelog._make_html_id(m.group(1))
          for line in lines
          for m in [re.search(r'^\.\.\s+_([A-Za-z0-9_.-]+):\s*$', line)]
          if m
      }
      heading_slugs = {
          mujoco_changelog._make_html_id(lines[i].strip())
          for i in range(len(lines) - 1)
          if lines[i].strip() and re.fullmatch(r'[-=~^]{3,}', lines[i + 1].rstrip())
      }
      self.assertIn(
          anchor.lower(),
          explicit_anchors | heading_slugs,
          f'Anchor {anchor!r} not found in {rst_path}',
      )

  def test_setup_registers_config_and_hooks(self):
    app = mock.MagicMock()
    meta = mujoco_changelog.setup(app)
    app.add_config_value.assert_called_once_with(
        'changelog_recent_releases', 6, 'env'
    )
    app.connect.assert_has_calls([
        mock.call('source-read', mujoco_changelog._on_source_read),
        mock.call('html-page-context', mujoco_changelog._on_html_page_context),
    ])
    app.add_js_file.assert_not_called()
    self.assertEqual(
        meta, {'parallel_read_safe': True, 'parallel_write_safe': True}
    )


if __name__ == '__main__':
  absltest.main()
