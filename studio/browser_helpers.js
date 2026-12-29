// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Shared browser helpers bundled into Emscripten Studio builds via --pre-js
// (attached to Module.studioBrowser) and importable in Node for unit tests.
(function (factory) {
  const api = factory();
  if (typeof Module !== "undefined") {
    Module.studioBrowser = api;
  } else if (typeof module !== "undefined" && module.exports) {
    module.exports = api;
  }
})(function () {
  "use strict";

  // Writes `text` to the browser clipboard, preferring the async Clipboard API
  // and falling back to an off-screen textarea with execCommand("copy").
  // Returns a Promise<boolean> indicating whether the copy succeeded.
  function writeBrowserClipboard(text, deps = {}) {
    const nav =
      "navigator" in deps
        ? deps.navigator
        : typeof navigator !== "undefined"
          ? navigator
          : null;
    const doc =
      "document" in deps
        ? deps.document
        : typeof document !== "undefined"
          ? document
          : null;
    const log = deps.log || console;

    // Selects the text in an off-screen textarea and copies the selection,
    // restoring keyboard focus to whatever had it (normally the canvas).
    const copyWithExecCommand = () => {
      if (!doc || !doc.body) {
        return false;
      }
      const focused = doc.activeElement;
      const textarea = doc.createElement("textarea");
      textarea.value = text;
      textarea.setAttribute("readonly", "");
      textarea.style.position = "fixed";
      textarea.style.left = "-9999px";
      doc.body.appendChild(textarea);
      textarea.focus();
      textarea.select();
      let copied = false;
      try {
        copied = Boolean(doc.execCommand("copy"));
      } catch (error) {
        copied = false;
      }
      doc.body.removeChild(textarea);
      if (focused && focused.focus) {
        focused.focus();
      }
      return copied;
    };

    // Prefer the async Clipboard API (secure contexts + recent user gesture).
    // Invoke writeText synchronously so it stays in the active gesture turn,
    // while still catching synchronous throws and promise rejections.
    if (nav && nav.clipboard && nav.clipboard.writeText) {
      let writePromise;
      try {
        writePromise = Promise.resolve(nav.clipboard.writeText(text));
      } catch (error) {
        writePromise = Promise.reject(error);
      }
      return writePromise.then(
        () => true,
        (error) => {
          if (copyWithExecCommand()) {
            return true;
          }
          log.warn("Copy to clipboard failed:", error);
          return false;
        },
      );
    }

    // Fall back when the Clipboard API is absent (e.g. plain HTTP).
    if (copyWithExecCommand()) {
      return Promise.resolve(true);
    }
    log.warn(
      "Copy to clipboard failed: the Clipboard API needs https or " +
        "localhost, and execCommand('copy') was refused.",
    );
    return Promise.resolve(false);
  }

  // Extracts the filename parameter from a Content-Disposition header, or "".
  function parseContentDispositionFilename(header) {
    if (!header) return "";
    const parts = String(header).split(";");
    for (let i = 0; i < parts.length; ++i) {
      const part = parts[i].trim();
      if (part.toLowerCase().startsWith("filename=")) {
        let fn = part.substring(9).trim();
        if (fn.length >= 2 && fn.startsWith('"') && fn.endsWith('"')) {
          fn = fn.substring(1, fn.length - 1);
        }
        return fn;
      }
    }
    return "";
  }

  // Fetches `url` and toggles the optional MuJoCo Live loading banner elements.
  // Returns `{ bytes: Uint8Array, filename: string }`, or `null` on failure.
  async function fetchUrlResource(url, deps = {}) {
    const fetchFn = deps.fetch || ((...args) => fetch(...args));
    const doc =
      "document" in deps
        ? deps.document
        : typeof document !== "undefined"
          ? document
          : null;
    const log = deps.log || console;

    const dlEl = doc ? doc.getElementById("loadingDownload") : null;
    const dlFileEl = doc ? doc.getElementById("loadingDownloadFile") : null;
    if (dlEl) {
      dlEl.style.display = "block";
    }
    try {
      const response = await fetchFn(url);
      if (!response.ok) {
        log.error("Fetch failed: " + response.status + " " + url);
        return null;
      }
      const cd =
        (response.headers && response.headers.get("content-disposition")) || "";
      const filename = parseContentDispositionFilename(cd);
      if (dlFileEl) {
        dlFileEl.textContent =
          (filename || url.split("/").pop() || url) + "\u2026";
      }
      const buffer = await response.arrayBuffer();
      const bytes = new Uint8Array(buffer);
      return { bytes, filename };
    } catch (error) {
      log.error("Fetch error:", error);
      return null;
    } finally {
      if (dlEl) {
        dlEl.style.display = "none";
      }
      if (dlFileEl) {
        dlFileEl.textContent = "";
      }
    }
  }

  return {
    writeBrowserClipboard,
    parseContentDispositionFilename,
    fetchUrlResource,
  };
});
