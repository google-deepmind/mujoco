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

// Replaces click-to-load YouTube facades with the real embedded iframe on click.
document.addEventListener('click', (event) => {
  if (!(event.target instanceof Element)) return;
  const button = event.target.closest('button.mujoco-yt-facade');
  if (!button) return;
  let url;
  try {
    url = new URL(button.getAttribute('data-embed-src') || '');
  } catch {
    return;
  }
  const allowedOrigin =
    url.origin === 'https://www.youtube.com' ||
    url.origin === 'https://www.youtube-nocookie.com';
  if (
    !allowedOrigin ||
    url.username ||
    url.password ||
    !/^\/embed\/[A-Za-z0-9_-]+$/.test(url.pathname)
  ) {
    return;
  }
  const iframe = document.createElement('iframe');
  iframe.src = url.href;
  iframe.title = 'YouTube video player';
  iframe.style.cssText = button.style.cssText;
  iframe.style.border = '0';
  iframe.setAttribute(
    'allow',
    'autoplay; encrypted-media; picture-in-picture; fullscreen',
  );
  iframe.setAttribute('allowfullscreen', 'true');
  iframe.setAttribute('referrerpolicy', 'strict-origin-when-cross-origin');
  button.replaceWith(iframe);
  iframe.focus();
});
