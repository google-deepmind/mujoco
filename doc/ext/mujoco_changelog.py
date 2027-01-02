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
"""Sphinx extension for rolling-window and archived MuJoCo changelogs.

Expands two markers in ``doc/changelog.rst`` during Sphinx's ``source-read``
phase so docutils natively builds headings, anchors, cross-references, and the
"On this page" TOC:

- ``.. mujoco-recent-releases::``: inlines the most recent ``N`` per-version
  release files (configured via ``changelog_recent_releases``, default 6) from
  ``doc/changelog/<X.Y.Z>.rst``.
- ``.. mujoco-archived-releases::``: emits a bullet list of ``:doc:`` links for
  older per-version files outside the rolling window plus series archives
  (``v3.rst``, ``v2.rst``, ...).

Every per-version and series file under ``doc/changelog/`` is built as a
canonical standalone HTML page (``changelog/<X.Y.Z>.html``, ``changelog/v3.html``,
etc.) and marked ``:orphan:`` at read time so individual releases do not clutter
the global navigation sidebar. Standalone pages whose release is currently
inlined on ``changelog.html`` are also marked ``:nosearch:`` so Sphinx does not
index duplicate hits in ``searchindex.js`` (they become searchable automatically
once they age out of the rolling window). Explicit ``.. _target:`` labels are
stripped from the inlined copies on ``changelog.html`` so ``:ref:`` targets
resolve canonically to the standalone pages without duplicate-label warnings,
and a build-time allowlist map is embedded on ``changelog.html`` so
``changelog_redirect.js`` can forward legacy ``#version-...`` and explicit
anchor links to their canonical pages.
"""

from __future__ import annotations

import html
import json
import pathlib
import re
from typing import Any

_SEMVER_FILE_RE = re.compile(r'^(\d+)\.(\d+)\.(\d+)\.rst$')
_SERIES_FILE_RE = re.compile(r'^v(\d+)\.rst$')
_EXPLICIT_TARGET_RE = re.compile(
    r'^\.\.\s+_([A-Za-z0-9_.-]+):\s*$', re.MULTILINE
)
_RECENT_MARKER = '.. mujoco-recent-releases::'
_ARCHIVED_MARKER = '.. mujoco-archived-releases::'
_POPOUT_SVG = (
    '<svg viewBox="0 0 16 16" aria-hidden="true">'
    '<path fill="none" stroke="currentColor" stroke-width="1.75"'
    ' stroke-linecap="round" stroke-linejoin="round"'
    ' d="M7 2.5H2.5v11h11V9M10 1.5h4.5V6M14.5 1.5L7.5 8.5"/>'
    '</svg>'
)

# Non-version heading anchors that moved into series archive pages, for JS
# redirects. Explicit ``.. _label:`` targets in changelog/*.rst are also
# discovered automatically by build_archive_redirect_payload().
LEGACY_ANCHOR_MAP: dict[str, str] = {
    'earlier-versions': 'changelog/v2.html',
    'midphase': 'changelog/v2.html',
}


def discover_releases(
    changelog_dir: pathlib.Path,
) -> tuple[
    list[tuple[tuple[int, int, int], pathlib.Path]],
    list[tuple[int, pathlib.Path]],
]:
  """Finds per-version ``X.Y.Z.rst`` and series ``vN.rst`` files (newest first)."""
  versions: list[tuple[tuple[int, int, int], pathlib.Path]] = []
  series: list[tuple[int, pathlib.Path]] = []
  if not changelog_dir.exists():
    return versions, series

  for p in changelog_dir.glob('*.rst'):
    m_ver = _SEMVER_FILE_RE.match(p.name)
    if m_ver:
      ver_tuple = (
          int(m_ver.group(1)),
          int(m_ver.group(2)),
          int(m_ver.group(3)),
      )
      versions.append((ver_tuple, p))
      continue
    m_ser = _SERIES_FILE_RE.match(p.name)
    if m_ser:
      series.append((int(m_ser.group(1)), p))

  versions.sort(key=lambda item: item[0], reverse=True)
  series.sort(key=lambda item: item[0], reverse=True)
  return versions, series


def split_recent_and_archived(
    changelog_dir: pathlib.Path,
    recent_count: int,
) -> tuple[
    list[tuple[tuple[int, int, int], pathlib.Path]],
    list[tuple[tuple[int, int, int], pathlib.Path]],
    list[tuple[int, pathlib.Path]],
]:
  """Splits discovered releases into ``(recent, archived_versions, series)``."""
  count = max(0, recent_count)
  versions, series = discover_releases(changelog_dir)
  return versions[:count], versions[count:], series


def _make_html_id(name: str) -> str:
  """Normalizes an RST target name to its Docutils HTML ``id``."""
  return re.sub(r'^[-0-9]+|-+$', '', re.sub(r'[^a-z0-9]+', '-', name.lower()))


def build_archive_redirect_payload(
    changelog_dir: pathlib.Path,
    recent_count: int,
) -> dict[str, dict[str, str]]:
  """Builds the allowlist map consumed by ``changelog_redirect.js``."""
  recent, archived, series = split_recent_and_archived(
      changelog_dir, recent_count
  )
  anchors = dict(LEGACY_ANCHOR_MAP)
  for _, path in (*recent, *archived, *series):
    text = path.read_text(encoding='utf-8')
    for m in _EXPLICIT_TARGET_RE.finditer(text):
      html_id = _make_html_id(m.group(1))
      if html_id:
        anchors[html_id] = f'changelog/{path.stem}.html'
  return {
      'versions': {
          path.stem: f'changelog/{path.stem}.html' for _, path in archived
      },
      'series': {
          str(major): f'changelog/{path.stem}.html' for major, path in series
      },
      'anchors': anchors,
  }


def _strip_explicit_targets(rst_text: str) -> str:
  """Removes explicit ``.. _label:`` target lines from inlined release copies."""
  return re.sub(r'^\.\.\s+_[A-Za-z0-9_.-]+:\s*\n?', '', rst_text, flags=re.MULTILINE)


def _on_source_read(app: Any, docname: str, source: list[str]) -> None:
  """Expands changelog markers and adds ``:orphan:``/``:nosearch:`` metadata."""
  if docname.startswith('changelog/'):
    filename = docname.split('/', 1)[1] + '.rst'
    is_semver = bool(_SEMVER_FILE_RE.match(filename))
    if is_semver or _SERIES_FILE_RE.match(filename):
      is_recent = False
      if is_semver:
        app.env.note_reread()
        changelog_dir = pathlib.Path(app.srcdir) / 'changelog'
        recent, _, _ = split_recent_and_archived(
            changelog_dir, app.config.changelog_recent_releases
        )
        is_recent = any(path.name == filename for _, path in recent)
      stripped = source[0].lstrip()
      top_lines = {
          line.strip()
          for line in stripped.split('\n\n', 1)[0].splitlines()
          if line.strip().startswith(':')
      }
      meta_lines: list[str] = []
      if ':orphan:' not in top_lines:
        meta_lines.append(':orphan:')
      if is_recent and ':nosearch:' not in top_lines:
        meta_lines.append(':nosearch:')
      if meta_lines:
        sep = '\n' if stripped.startswith(':') else '\n\n'
        source[0] = '\n'.join(meta_lines) + sep + stripped
    return

  if docname != 'changelog':
    return
  app.env.note_reread()

  changelog_dir = pathlib.Path(app.srcdir) / 'changelog'
  recent, archived, series = split_recent_and_archived(
      changelog_dir, app.config.changelog_recent_releases
  )
  text = source[0]

  if _RECENT_MARKER in text:
    chunks: list[str] = []
    for _, path in recent:
      app.env.note_dependency(str(path))
      chunks.append(
          _strip_explicit_targets(path.read_text(encoding='utf-8')).rstrip()
      )
    text = text.replace(_RECENT_MARKER, '\n\n'.join(chunks))

  if _ARCHIVED_MARKER in text:
    archive_links = [
        *(f'- :doc:`/changelog/{path.stem}`' for _, path in archived),
        *(f'- :doc:`/changelog/{path.stem}`' for _, path in series),
    ]
    text = text.replace(_ARCHIVED_MARKER, '\n'.join(archive_links))

  source[0] = text


def _add_standalone_heading_links(
    body: str,
    recent_stems: list[str],
    pathto: Any = None,
) -> str:
  """Adds a standalone-page popout link to each inlined release heading."""
  for stem in recent_stems:
    slug_prefix = 'version-' + stem.replace('.', '-')
    raw_href = (
        pathto(f'changelog/{stem}.html', 1)
        if callable(pathto)
        else f'changelog/{stem}.html'
    )
    href = html.escape(raw_href, quote=True)
    label = html.escape(f'Open standalone page for Version {stem}', quote=True)
    link_html = (
        f'<a class="changelog-standalone-link" href="{href}"'
        ' target="_blank" rel="noopener noreferrer"'
        f' title="{label}" aria-label="{label}">{_POPOUT_SVG}</a>'
    )
    pattern = re.compile(
        rf'(<section\b[^>]*\bid="{re.escape(slug_prefix)}(?:-[^"]*)?"[^>]*>'
        rf'\s*<h2\b[^>]*>(?:(?!</h2|<a\b[^>]*\bclass="headerlink").)*?)'
        rf'(<a\b[^>]*\bclass="headerlink"|</h2>)',
        re.DOTALL,
    )
    body = pattern.sub(
        lambda m, lh=link_html: m.group(1) + lh + m.group(2), body, count=1
    )
  return body


def _on_html_page_context(
    app: Any,
    pagename: str,
    templatename: str,
    context: dict[str, Any],
    doctree: Any,
) -> None:
  """Embeds archive redirect data and standalone popout links on ``changelog``."""
  del templatename, doctree
  if pagename != 'changelog':
    return
  changelog_dir = pathlib.Path(app.srcdir) / 'changelog'
  recent, _, _ = split_recent_and_archived(
      changelog_dir, app.config.changelog_recent_releases
  )
  pathto = context.get('pathto')
  if isinstance(context.get('body'), str) and recent:
    context['body'] = _add_standalone_heading_links(
        context['body'], [path.stem for _, path in recent], pathto=pathto
    )
  payload = build_archive_redirect_payload(
      changelog_dir,
      app.config.changelog_recent_releases,
  )
  # Escape HTML/XHTML-sensitive characters so embedded JSON stays safe inside
  # <script> across HTML5 and XML-based builders.
  serialized = (
      json.dumps(payload, sort_keys=True)
      .replace('<', '\\u003c')
      .replace('>', '\\u003e')
      .replace('&', '\\u0026')
  )
  script_src = (
      pathto('_static/changelog_redirect.js', 1)
      if callable(pathto)
      else '_static/changelog_redirect.js'
  )
  tags = (
      '<script id="mujoco-changelog-archives" type="application/json">'
      f'{serialized}</script>\n'
      f'<script defer src="{html.escape(script_src, quote=True)}"></script>'
  )
  context['metatags'] = context.get('metatags', '') + '\n' + tags


def setup(app: Any) -> dict[str, Any]:
  """Registers the changelog rolling-window and archive Sphinx hooks."""
  app.add_config_value('changelog_recent_releases', 6, 'env')
  app.connect('source-read', _on_source_read)
  app.connect('html-page-context', _on_html_page_context)
  return {'parallel_read_safe': True, 'parallel_write_safe': True}
