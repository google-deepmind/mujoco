// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Redirects legacy changelog.html#version-... fragments to archived pages via
// the build-time allowlist embedded by doc/ext/mujoco_changelog.py.
(() => {
  const isSafeTarget = (path) =>
    typeof path === 'string' &&
    /^changelog\/[A-Za-z0-9_.-]+\.html$/.test(path) &&
    !path.includes('..');

  const redirectIfMissing = () => {
    const rawHash = window.location.hash.slice(1);
    if (!rawHash) return;
    if (document.getElementById(rawHash)) return;

    const dataEl = document.getElementById('mujoco-changelog-archives');
    if (!dataEl || !dataEl.textContent) return;

    let archives;
    try {
      archives = JSON.parse(dataEl.textContent);
    } catch {
      return;
    }

    const hashKey = rawHash.toLowerCase();
    let targetPath = null;
    if (
      archives.anchors &&
      Object.prototype.hasOwnProperty.call(archives.anchors, hashKey)
    ) {
      targetPath = archives.anchors[hashKey];
    } else {
      const match = hashKey.match(/^version-(\d+)-(\d+)-(\d+)(?:-|$)/);
      if (match) {
        const major = match[1];
        const ver = `${match[1]}.${match[2]}.${match[3]}`;
        if (
          archives.versions &&
          Object.prototype.hasOwnProperty.call(archives.versions, ver)
        ) {
          targetPath = archives.versions[ver];
        } else if (
          archives.series &&
          Object.prototype.hasOwnProperty.call(archives.series, major)
        ) {
          targetPath = archives.series[major];
        }
      }
    }

    if (isSafeTarget(targetPath)) {
      window.location.replace(`${targetPath}#${hashKey}`);
    }
  };

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', redirectIfMissing);
  } else {
    redirectIfMissing();
  }
  window.addEventListener('hashchange', redirectIfMissing);
})();
