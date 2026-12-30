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

"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { describe, test } = require("node:test");
const vm = require("node:vm");

const helpers = require("./browser_helpers.js");

/**
 * Creates a fake console recording warnings and errors.
 * @return {!Object}
 */
function makeLog() {
  const warns = [];
  const errors = [];
  return {
    warns,
    errors,
    warn: (...args) => warns.push(args),
    error: (...args) => errors.push(args),
  };
}

/**
 * Creates a minimal fake document supporting the textarea copy fallback.
 * @param {{execResult: (boolean|undefined), execThrows: (boolean|undefined)}=}
 *     options
 * @return {!Object}
 */
function makeFakeDocument({ execResult = true, execThrows = false } = {}) {
  const events = [];
  const children = [];
  let refocused = 0;
  let lastTextarea = null;
  const doc = {
    events,
    children,
    get refocused() {
      return refocused;
    },
    get lastTextarea() {
      return lastTextarea;
    },
    activeElement: {
      focus() {
        refocused++;
        events.push("restoreFocus");
      },
    },
    createElement(tag) {
      lastTextarea = {
        tag,
        value: "",
        attrs: {},
        style: {},
        setAttribute(k, v) {
          this.attrs[k] = v;
        },
        focus() {
          events.push("focus");
        },
        select() {
          events.push("select");
        },
      };
      return lastTextarea;
    },
    body: {
      appendChild(el) {
        children.push(el);
        events.push("append");
      },
      removeChild(el) {
        const idx = children.indexOf(el);
        if (idx >= 0) children.splice(idx, 1);
        events.push("remove");
      },
    },
    execCommand(cmd) {
      events.push(`exec:${cmd}`);
      if (execThrows) throw new Error("denied");
      return execResult;
    },
  };
  return doc;
}

describe("writeBrowserClipboard", () => {
  test("uses navigator.clipboard.writeText when available", async () => {
    const written = [];
    const doc = makeFakeDocument();
    const log = makeLog();
    const promise = helpers.writeBrowserClipboard("hello", {
      navigator: {
        clipboard: {
          writeText: async (s) => {
            written.push(s);
          },
        },
      },
      document: doc,
      log,
    });
    // Must be called synchronously so it stays in the active user gesture turn.
    assert.deepEqual(written, ["hello"]);
    assert.equal(await promise, true);
    assert.equal(doc.events.length, 0);
    assert.equal(log.warns.length, 0);
  });

  test("falls back to execCommand when writeText throws synchronously", async () => {
    const doc = makeFakeDocument({ execResult: true });
    const log = makeLog();
    const ok = await helpers.writeBrowserClipboard("sync-throw", {
      navigator: {
        clipboard: {
          writeText: () => {
            throw new Error("blocked");
          },
        },
      },
      document: doc,
      log,
    });
    assert.equal(ok, true);
    assert.equal(doc.lastTextarea.value, "sync-throw");
    assert.equal(log.warns.length, 0);
  });

  test("falls back to execCommand and restores focus on writeText rejection", async () => {
    const doc = makeFakeDocument({ execResult: true });
    const log = makeLog();
    const ok = await helpers.writeBrowserClipboard("fallback", {
      navigator: {
        clipboard: {
          writeText: () => Promise.reject(new Error("not focused")),
        },
      },
      document: doc,
      log,
    });
    assert.equal(ok, true);
    assert.equal(doc.lastTextarea.value, "fallback");
    assert.equal(doc.lastTextarea.attrs.readonly, "");
    assert.equal(doc.children.length, 0);
    assert.equal(doc.refocused, 1);
    assert.deepEqual(doc.events, [
      "append",
      "focus",
      "select",
      "exec:copy",
      "remove",
      "restoreFocus",
    ]);
    assert.equal(log.warns.length, 0);
  });

  test("warns and returns false when both Clipboard API and execCommand fail", async () => {
    const doc = makeFakeDocument({ execThrows: true });
    const log = makeLog();
    const ok = await helpers.writeBrowserClipboard("nope", {
      navigator: null,
      document: doc,
      log,
    });
    assert.equal(ok, false);
    assert.equal(doc.children.length, 0);
    assert.equal(doc.refocused, 1);
    assert.equal(log.warns.length, 1);

    const noDocLog = makeLog();
    assert.equal(
      await helpers.writeBrowserClipboard("nope", {
        navigator: null,
        document: null,
        log: noDocLog,
      }),
      false,
    );
    assert.equal(noDocLog.warns.length, 1);

    const rejectedDoc = makeFakeDocument({ execResult: false });
    const rejectedLog = makeLog();
    const err = new Error("not allowed");
    assert.equal(
      await helpers.writeBrowserClipboard("nope", {
        navigator: {
          clipboard: {
            writeText: () => Promise.reject(err),
          },
        },
        document: rejectedDoc,
        log: rejectedLog,
      }),
      false,
    );
    assert.equal(rejectedDoc.children.length, 0);
    assert.equal(rejectedDoc.refocused, 1);
    assert.equal(rejectedLog.warns.length, 1);
    assert.equal(rejectedLog.warns[0][1], err);
  });
});

describe("parseContentDispositionFilename", () => {
  test("parses quoted, unquoted, case-insensitive, and missing filenames", () => {
    const parse = helpers.parseContentDispositionFilename;
    assert.equal(parse(""), "");
    assert.equal(parse(null), "");
    assert.equal(parse("inline"), "");
    assert.equal(parse('attachment; filename="robot.xml"'), "robot.xml");
    assert.equal(parse("attachment; FILENAME=scene.mjb ; size=10"), "scene.mjb");
    assert.equal(parse('attachment; filename="a.xml"; size=5'), "a.xml");
    assert.equal(parse("attachment; filename="), "");
    assert.equal(parse('attachment; filename="'), '"');
  });
});

describe("fetchUrlResource", () => {
  function makeBannerDoc() {
    const dl = { style: { display: "none" } };
    const seenTexts = [];
    let text = "";
    const dlFile = {
      get textContent() {
        return text;
      },
      set textContent(v) {
        text = v;
        seenTexts.push(v);
      },
    };
    return {
      dl,
      dlFile,
      seenTexts,
      getElementById(id) {
        if (id === "loadingDownload") return dl;
        if (id === "loadingDownloadFile") return dlFile;
        return null;
      },
    };
  }

  test("returns bytes and filename while toggling loading banner", async () => {
    const doc = makeBannerDoc();
    const log = makeLog();
    let displayDuringFetch = "";
    let filenameDuringBody = "";
    const result = await helpers.fetchUrlResource(
      "https://example.com/models/download",
      {
        document: doc,
        log,
        fetch: async () => {
          displayDuringFetch = doc.dl.style.display;
          return {
            ok: true,
            status: 200,
            headers: {
              get: (k) =>
                k === "content-disposition"
                  ? 'attachment; filename="arm.xml"'
                  : null,
            },
            arrayBuffer: async () => {
              filenameDuringBody = doc.dlFile.textContent;
              return new Uint8Array([1, 2, 3]).buffer;
            },
          };
        },
      },
    );
    assert.equal(displayDuringFetch, "block");
    assert.equal(filenameDuringBody, "arm.xml\u2026");
    assert.deepEqual(Array.from(result.bytes), [1, 2, 3]);
    assert.equal(result.filename, "arm.xml");
    assert.deepEqual(doc.seenTexts, ["arm.xml\u2026", ""]);
    assert.equal(doc.dl.style.display, "none");
    assert.equal(log.errors.length, 0);
  });

  test("returns null, logs, and hides banner on HTTP or network error", async () => {
    const doc = makeBannerDoc();
    const log = makeLog();
    const notFound = await helpers.fetchUrlResource("https://example.com/a.xml", {
      document: doc,
      log,
      fetch: async () => ({ ok: false, status: 404 }),
    });
    assert.equal(notFound, null);
    assert.equal(doc.dl.style.display, "none");
    assert.equal(log.errors.length, 1);

    const failed = await helpers.fetchUrlResource("https://example.com/b.xml", {
      document: doc,
      log,
      fetch: async () => {
        throw new Error("offline");
      },
    });
    assert.equal(failed, null);
    assert.equal(doc.dl.style.display, "none");
    assert.equal(log.errors.length, 2);

    const bodyFailDoc = makeBannerDoc();
    const bodyFail = await helpers.fetchUrlResource(
      "https://example.com/c.xml",
      {
        document: bodyFailDoc,
        log,
        fetch: async () => ({
          ok: true,
          status: 200,
          headers: undefined,
          arrayBuffer: async () => {
            assert.equal(bodyFailDoc.dlFile.textContent, "c.xml\u2026");
            throw new Error("truncated");
          },
        }),
      },
    );
    assert.equal(bodyFail, null);
    assert.equal(bodyFailDoc.dl.style.display, "none");
    assert.equal(bodyFailDoc.dlFile.textContent, "");
    assert.equal(log.errors.length, 3);
  });

  test("falls back to URL basename when Content-Disposition is absent", async () => {
    const doc = makeBannerDoc();
    const log = makeLog();
    let filenameDuringBody = "";
    const result = await helpers.fetchUrlResource(
      "https://example.com/models/robot.xml",
      {
        document: doc,
        log,
        fetch: async () => ({
          ok: true,
          status: 200,
          headers: { get: () => null },
          arrayBuffer: async () => {
            filenameDuringBody = doc.dlFile.textContent;
            return new Uint8Array([9]).buffer;
          },
        }),
      },
    );
    assert.equal(filenameDuringBody, "robot.xml\u2026");
    assert.equal(result.filename, "");
    assert.deepEqual(Array.from(result.bytes), [9]);
    assert.equal(doc.dl.style.display, "none");
    assert.equal(doc.dlFile.textContent, "");
    assert.equal(log.errors.length, 0);
  });
});

describe("Emscripten --pre-js export", () => {
  test("attaches API to Module.studioBrowser when Module is defined", () => {
    const source = fs.readFileSync(
      path.join(__dirname, "browser_helpers.js"),
      "utf8",
    );
    const mod = {};
    const cjsModule = { exports: {} };
    vm.runInNewContext(source, { Module: mod, module: cjsModule });
    assert.equal(typeof mod.studioBrowser.writeBrowserClipboard, "function");
    assert.equal(
      typeof mod.studioBrowser.parseContentDispositionFilename,
      "function",
    );
    assert.equal(typeof mod.studioBrowser.fetchUrlResource, "function");
    assert.deepEqual(cjsModule.exports, {});
  });
});
