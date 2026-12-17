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
const { describe, test } = require("node:test");

const page = require("./web_client_page.js");

const MIB = 1024 * 1024;
const SILENT_LOG = { log() {}, warn() {}, error() {} };

function makePatternBytes(length, seed) {
  const bytes = new Uint8Array(length);
  for (let i = 0; i < length; i++) {
    bytes[i] = (i * 31 + seed) & 0xff;
  }
  return bytes;
}

function createDeferred() {
  let resolve;
  let reject;
  const promise = new Promise((res, rej) => {
    resolve = res;
    reject = rej;
  });
  return { promise, resolve, reject };
}

function makeResponse(status, body, headersObj = {}) {
  const normalized = new Map();
  for (const [k, v] of Object.entries(headersObj)) {
    normalized.set(k.toLowerCase(), String(v));
  }
  const ok = status >= 200 && status < 300;
  return {
    status,
    ok,
    headers: {
      get(name) {
        const val = normalized.get(String(name).toLowerCase());
        return val === undefined ? null : val;
      },
    },
    async json() {
      return typeof body === "string" ? JSON.parse(body) : body;
    },
    async arrayBuffer() {
      const view = body instanceof Uint8Array ? body : new Uint8Array(body);
      return view.buffer.slice(view.byteOffset, view.byteOffset + view.byteLength);
    },
  };
}

// High-fidelity in-memory fake of web_server.py's /model endpoint.
class FakeModelServer {
  constructor() {
    this.models = new Map(); // crc -> Uint8Array
    this.currentCrc = 0;
    this.requests = []; // { url, params, priority }
    this.activeChunkRequests = 0;
    this.maxConcurrentChunks = 0;
    this._gates = []; // { match, entered, release }
    this._faults = []; // { match, respond }
  }

  setCurrentModel(crc, bytes) {
    this.models.set(crc, bytes);
    this.currentCrc = crc;
  }

  addCachedModel(crc, bytes) {
    this.models.set(crc, bytes);
  }

  // Pauses the next matching request until `release()` is called. Returns
  // `{ entered, release }`.
  pauseNext(match) {
    const entered = createDeferred();
    const release = createDeferred();
    this._gates.push({ match, entered, release });
    return { entered: entered.promise, release: release.resolve };
  }

  // Overrides the response for the next matching request.
  injectNext(match, respond) {
    this._faults.push({ match, respond });
  }

  async fetch(url, init = {}) {
    const parsed = new URL(url, "http://localhost");
    const params = parsed.searchParams;
    const isChunk = params.has("offset_bytes") || params.has("size_bytes");
    const record = {
      url,
      params,
      priority: init.priority,
    };
    this.requests.push(record);

    if (isChunk) {
      this.activeChunkRequests++;
      if (this.activeChunkRequests > this.maxConcurrentChunks) {
        this.maxConcurrentChunks = this.activeChunkRequests;
      }
    }

    try {
      // Yield once so concurrent workers actually overlap like real I/O.
      await Promise.resolve();

      const gateIndex = this._gates.findIndex((g) => g.match(record));
      if (gateIndex !== -1) {
        const gate = this._gates.splice(gateIndex, 1)[0];
        gate.entered.resolve(record);
        await gate.release.promise;
      }

      const faultIndex = this._faults.findIndex((f) => f.match(record));
      if (faultIndex !== -1) {
        const fault = this._faults.splice(faultIndex, 1)[0];
        return await fault.respond(record);
      }

      let bytes;
      if (params.has("crc32")) {
        bytes = this.models.get(Number(params.get("crc32")));
      } else {
        bytes = this.models.get(this.currentCrc);
      }
      if (!bytes) return makeResponse(404, "no model\n");

      if (params.has("total_bytes")) {
        return makeResponse(200, { total_bytes: bytes.length });
      }
      if (isChunk) {
        const offset = Number(params.get("offset_bytes") || 0);
        const size = Number(params.get("size_bytes") || 0);
        if (size <= 0 || offset < 0 || offset >= bytes.length) {
          return makeResponse(400, "bad range\n");
        }
        return makeResponse(
          200,
          bytes.subarray(offset, Math.min(offset + size, bytes.length)),
        );
      }
      return makeResponse(200, bytes);
    } finally {
      if (isChunk) {
        this.activeChunkRequests--;
      }
    }
  }
}

// High-fidelity in-memory fake of the Emscripten WASM Module + linear heap.
class FakeWasmModule {
  constructor({ sessionId = "sid-42", heapBytes = 1024 * 1024 } = {}) {
    this.session_id = sessionId;
    this.heap = new Uint8Array(heapBytes);
    this.nextPtr = 64; // Non-zero base pointer.
    this.liveAllocations = new Set();
    this.parsedBundles = []; // { bytes, crc }
    this.progressEvents = []; // { downloaded, total, retries }
    this.downloadFailures = 0;
    this.crcByFirstByte = new Map();
    this.throwOnParse = false;
  }

  registerExpectedCrc(bytes, crc) {
    this.crcByFirstByte.set(bytes[0], crc);
  }

  allocModelBuffer(size) {
    const ptr = this.nextPtr;
    this.nextPtr += size + 16;
    this.liveAllocations.add(ptr);
    return ptr;
  }

  freeModelBuffer(ptr) {
    assert.ok(
      this.liveAllocations.has(ptr),
      `freeModelBuffer called with unallocated ptr ${ptr}`,
    );
    this.liveAllocations.delete(ptr);
  }

  parseModelBuffer(ptr, size) {
    if (this.throwOnParse) {
      throw new Error("simulated parse failure");
    }
    const copy = this.heap.slice(ptr, ptr + size);
    const crc = this.crcByFirstByte.get(copy[0]) || 0;
    this.parsedBundles.push({ bytes: copy, crc });
    // Return as signed int32 just like C++ embind / EM_ASM bridges can.
    return crc | 0;
  }

  updateModelDownloadProgress(downloaded, total, retries) {
    this.progressEvents.push({ downloaded, total, retries });
  }

  onModelDownloadFailed() {
    this.downloadFailures++;
  }
}

// High-fidelity in-memory fake of Emscripten's MEMFS (`FS`).
class FakeMemFs {
  constructor(files = {}, { unreadableFiles = [], unreadableDirs = [] } = {}) {
    this._root = { type: "dir", children: new Map() };
    this._unreadableFiles = new Set(unreadableFiles);
    this._unreadableDirs = new Set(unreadableDirs);
    for (const [fullPath, data] of Object.entries(files)) {
      const parts = fullPath.split("/").filter(Boolean);
      let node = this._root;
      for (let i = 0; i < parts.length - 1; i++) {
        if (!node.children.has(parts[i])) {
          node.children.set(parts[i], { type: "dir", children: new Map() });
        }
        node = node.children.get(parts[i]);
      }
      node.children.set(parts[parts.length - 1], {
        type: "file",
        data: data instanceof Uint8Array ? data : new Uint8Array(data),
      });
    }
  }

  _resolve(p) {
    const parts = p.split("/").filter(Boolean);
    let node = this._root;
    for (const part of parts) {
      if (node.type !== "dir" || !node.children.has(part)) {
        throw new Error(`ENOENT: ${p}`);
      }
      node = node.children.get(part);
    }
    return node;
  }

  readdir(dir) {
    if (this._unreadableDirs.has(dir)) {
      throw new Error(`EACCES: ${dir}`);
    }
    const node = this._resolve(dir);
    if (node.type !== "dir") throw new Error(`ENOTDIR: ${dir}`);
    return [".", "..", ...node.children.keys()];
  }

  stat(p) {
    const node = this._resolve(p);
    return { mode: node.type === "dir" ? 0o040755 : 0o100644 };
  }

  isDir(mode) {
    return (mode & 0o170000) === 0o040000;
  }

  isFile(mode) {
    return (mode & 0o170000) === 0o100000;
  }

  readFile(p) {
    if (this._unreadableFiles.has(p)) {
      throw new Error(`EIO: ${p}`);
    }
    const node = this._resolve(p);
    if (node.type !== "file") throw new Error(`EISDIR: ${p}`);
    return node.data;
  }
}

function createInstantSleep() {
  const sleeps = [];
  const fn = (ms) => {
    sleeps.push(ms);
    return Promise.resolve();
  };
  return { sleep: fn, sleeps };
}

function createTestLoader(server, wasm, overrides = {}) {
  const { sleep, sleeps } = createInstantSleep();
  let tick = 1000;
  const loader = page.createModelLoader({
    fetch: (url, init) => server.fetch(url, init),
    sleep,
    now: () => (tick += 10),
    module: wasm,
    getHeapU8: () => wasm.heap,
    // Small chunk size keeps in-memory test payloads fast.
    chunkSize: 3000,
    modelCacheBytes: 64 * 1024,
    paintDelayMs: 60,
    prefetchPollMs: 250,
    log: SILENT_LOG,
    ...overrides,
  });
  return { loader, sleeps };
}

describe("computeModelChunks", () => {
  test("splits bundles into fixed 64 MiB chunks", () => {
    const small = page.computeModelChunks(40 * MIB);
    const twoChunks = page.computeModelChunks(124 * MIB);
    const threeChunks = page.computeModelChunks(150 * MIB);

    assert.deepEqual(small, [{ offset: 0, size: 40 * MIB }]);
    assert.deepEqual(twoChunks, [
      { offset: 0, size: 64 * MIB },
      { offset: 64 * MIB, size: 60 * MIB },
    ]);
    assert.deepEqual(threeChunks, [
      { offset: 0, size: 64 * MIB },
      { offset: 64 * MIB, size: 64 * MIB },
      { offset: 128 * MIB, size: 22 * MIB },
    ]);
  });

  test("returns empty list for zero, negative, or invalid chunk sizes", () => {
    assert.deepEqual(page.computeModelChunks(0), []);
    assert.deepEqual(page.computeModelChunks(-10), []);
    assert.deepEqual(page.computeModelChunks(1024, 0), []);
    assert.deepEqual(page.computeModelChunks(1024, -64), []);
    assert.deepEqual(page.computeModelChunks(1024, Number.NaN), []);
    assert.deepEqual(page.computeModelChunks(1024, Number.POSITIVE_INFINITY), []);
  });
});

describe("createModelLoader parallel download and generation guards", () => {
  test("downloads chunks in parallel and reassembles exact bytes", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(20003, 7);
    const crc = 230240956;
    server.setCurrentModel(crc, bundle);
    wasm.registerExpectedCrc(bundle, crc);
    const { loader } = createTestLoader(server, wasm);

    await loader.reloadModel(crc);

    assert.equal(server.maxConcurrentChunks, 6);
    assert.equal(wasm.parsedBundles.length, 1);
    assert.equal(wasm.parsedBundles[0].crc, crc);
    assert.deepEqual(wasm.parsedBundles[0].bytes, bundle);
    assert.equal(wasm.liveAllocations.size, 0);
  });

  test("caps concurrent chunk fetches at 2 in memory-constrained mode", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(12000, 11);
    const crc = 555001;
    server.setCurrentModel(crc, bundle);
    wasm.registerExpectedCrc(bundle, crc);
    const { loader } = createTestLoader(server, wasm, {
      isMemoryConstrained: true,
    });

    await loader.reloadModel(crc);

    const chunkReqs = server.requests.filter((r) =>
      r.params.has("offset_bytes"),
    );
    assert.equal(chunkReqs.length, 4);
    assert.equal(server.maxConcurrentChunks, 2);
    assert.deepEqual(wasm.parsedBundles[0].bytes, bundle);
  });

  test("coerces signed negative int32 CRC from WASM to unsigned uint32", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(12000, 77);
    // 0xF0000000 = 4026531840 unsigned, -268435456 as signed int32.
    const unsignedCrc = 4026531840;
    const signedCrc = -268435456;
    server.setCurrentModel(unsignedCrc, bundle);
    wasm.registerExpectedCrc(bundle, unsignedCrc);
    const { loader } = createTestLoader(server, wasm);

    await loader.reloadModel(signedCrc);

    assert.equal(
      server.requests[0].params.get("crc32"),
      String(unsignedCrc),
    );
    assert.deepEqual(loader.cachedModel(unsignedCrc), bundle);
  });

  test("drops stale downloaded bundle if superseded during post-download paint delay", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundleA = makePatternBytes(12000, 61);
    const bundleB = makePatternBytes(12000, 62);
    const crcA = 6161;
    const crcB = 6262;
    server.setCurrentModel(crcA, bundleA);
    server.addCachedModel(crcB, bundleB);
    wasm.registerExpectedCrc(bundleA, crcA);
    wasm.registerExpectedCrc(bundleB, crcB);

    const paintEntered = createDeferred();
    const paintGate = createDeferred();
    let pausedOnce = false;
    const { loader } = createTestLoader(server, wasm, {
      sleep: (ms) => {
        if (ms === 60 && !pausedOnce) {
          pausedOnce = true;
          paintEntered.resolve();
          return paintGate.promise;
        }
        return Promise.resolve();
      },
    });
    loader.cacheModel(crcB, bundleB);

    const loadA = loader.reloadModel(crcA);
    await paintEntered.promise;

    // Switch to cached B while A is still waiting on the paint delay.
    await loader.reloadModel(crcB);
    paintGate.resolve();
    await loadA;

    assert.equal(wasm.parsedBundles.length, 1);
    assert.equal(wasm.parsedBundles[0].crc, crcB);
  });
});

describe("createModelLoader retries and failure handling", () => {
  test("retries transient HTTP 500 on a chunk and reports retry count", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(12000, 5);
    const crc = 505;
    server.setCurrentModel(crc, bundle);
    wasm.registerExpectedCrc(bundle, crc);
    server.injectNext(
      (r) => r.params.get("offset_bytes") === "3000",
      () => makeResponse(500, "transient error"),
    );
    const { loader } = createTestLoader(server, wasm);

    await loader.reloadModel(crc);

    assert.equal(wasm.parsedBundles.length, 1);
    assert.deepEqual(wasm.parsedBundles[0].bytes, bundle);
    assert.equal(
      wasm.progressEvents.some((p) => p.retries === 1),
      true,
    );
  });

  test("stops immediately without retries on 503 session full or 404 for explicit CRC", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const { loader } = createTestLoader(server, wasm);

    // Explicit CRC 404 on total_bytes -> 1 request, no retries or fallback.
    await loader.reloadModel(999999);
    assert.equal(server.requests.length, 1);
    assert.equal(wasm.downloadFailures, 1);

    // 503 session full on total_bytes -> 1 request, no retries or fallback.
    server.requests.length = 0;
    server.injectNext(
      (r) => r.params.has("total_bytes"),
      () => makeResponse(503, "session full"),
    );
    await loader.reloadModel(0);
    assert.equal(server.requests.length, 1);
    assert.equal(wasm.downloadFailures, 2);
  });

  test("falls back to single fetch after all chunked attempts fail", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(4096, 88);
    const crc = 8888;
    server.setCurrentModel(crc, bundle);
    wasm.registerExpectedCrc(bundle, crc);
    const { loader } = createTestLoader(server, wasm, {
      maxChunkRetries: 0,
      maxDownloadAttempts: 2,
      fetch: async (url, init) => {
        const parsed = new URL(url, "http://localhost");
        if (parsed.searchParams.has("offset_bytes")) {
          return makeResponse(502, "proxy reset");
        }
        return server.fetch(url, init);
      },
    });

    await loader.reloadModel(crc);

    const singleReqs = server.requests.filter(
      (r) => !r.params.has("total_bytes") && !r.params.has("offset_bytes"),
    );
    assert.equal(singleReqs.length, 1);
    assert.equal(wasm.parsedBundles.length, 1);
    assert.deepEqual(wasm.parsedBundles[0].bytes, bundle);
  });

  test("frees WASM buffer even when parseModelBuffer throws", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundle = makePatternBytes(4096, 21);
    const crc = 2121;
    server.setCurrentModel(crc, bundle);
    wasm.throwOnParse = true;
    const { loader } = createTestLoader(server, wasm);

    await assert.rejects(() => loader.reloadModel(crc), /simulated parse failure/);
    assert.equal(wasm.liveAllocations.size, 0);
  });
});

describe("createModelLoader LRU cache and background prefetch", () => {
  test("evicts least recently used model while pinning active current model", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const a = makePatternBytes(4000, 1);
    const b = makePatternBytes(4000, 2);
    const c = makePatternBytes(4000, 3);
    const d = makePatternBytes(4000, 4);
    server.setCurrentModel(1, a);
    wasm.registerExpectedCrc(a, 1);
    // Cap = 12,000 B fits 3 models; adding a 4th must evict oldest non-current.
    const { loader } = createTestLoader(server, wasm, {
      modelCacheBytes: 12000,
    });

    await loader.reloadModel(1); // Sets currentModelCrc = 1 and caches A.
    loader.cacheModel(2, b);
    loader.cacheModel(3, c);
    // Touch B so C becomes least recently used (other than pinned current A).
    assert.deepEqual(loader.cachedModel(2), b);

    loader.cacheModel(4, d);

    assert.deepEqual(loader.cachedModel(1), a); // Current model is pinned.
    assert.deepEqual(loader.cachedModel(2), b); // Recently accessed.
    assert.equal(loader.cachedModel(3), null); // Evicted as LRU.
    assert.deepEqual(loader.cachedModel(4), d); // Newly inserted.
  });

  test("does not cache or prefetch bundles larger than modelCacheBytes", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const small = makePatternBytes(2000, 1);
    const huge = makePatternBytes(20000, 2);
    server.setCurrentModel(1, small);
    server.addCachedModel(2, huge);
    wasm.registerExpectedCrc(small, 1);
    const { loader } = createTestLoader(server, wasm, {
      modelCacheBytes: 10000,
    });

    await loader.reloadModel(1);
    loader.cacheModel(2, huge);
    await loader.onPrefetchHint(`prefetch=2:${huge.length}`);

    assert.equal(loader.cachedModel(2), null);
    assert.equal(
      server.requests.some((r) => r.params.get("crc32") === "2"),
      false,
    );
  });

  test("pauses prefetch when next bundle would evict a sooner model and clears on bare hint", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const current = makePatternBytes(4000, 1);
    const next1 = makePatternBytes(4000, 2);
    const next2 = makePatternBytes(4000, 3);
    server.setCurrentModel(1, current);
    server.addCachedModel(2, next1);
    server.addCachedModel(3, next2);
    wasm.registerExpectedCrc(current, 1);
    // Cap = 10,000 B fits current (4k) + next1 (4k) = 8k, not + next2 (12k).
    const { loader } = createTestLoader(server, wasm, {
      modelCacheBytes: 10000,
    });

    await loader.reloadModel(1);
    await loader.onPrefetchHint(`prefetch=2:${next1.length},3:${next2.length}`);

    assert.deepEqual(loader.cachedModel(2), next1);
    assert.equal(loader.cachedModel(3), null);

    // Bare "prefetch=" clears the remaining queue.
    await loader.onPrefetchHint("prefetch=");
    assert.equal(loader.cachedModel(3), null);
  });

  test("foreground reload promotes an in-flight prefetch to high priority and replays progress", async () => {
    const server = new FakeModelServer();
    const wasm = new FakeWasmModule();
    const bundleA = makePatternBytes(4000, 1);
    // 4 chunks of 3000 B with parallel=2 so chunk 4 issues AFTER promotion to
    // verify priority upgrades from "low" to "high".
    const bundleB = makePatternBytes(12000, 2);
    server.setCurrentModel(1, bundleA);
    server.addCachedModel(2, bundleB);
    wasm.registerExpectedCrc(bundleA, 1);
    wasm.registerExpectedCrc(bundleB, 2);
    const { loader } = createTestLoader(server, wasm, {
      parallel: 2,
      chunkSize: 3000,
    });

    await loader.reloadModel(1);
    const wave1Chunk1 = server.pauseNext(
      (r) =>
        r.params.get("crc32") === "2" && r.params.get("offset_bytes") === "0",
    );
    const wave1Chunk2 = server.pauseNext(
      (r) =>
        r.params.get("crc32") === "2" &&
        r.params.get("offset_bytes") === "3000",
    );
    const wave2Chunk3 = server.pauseNext(
      (r) =>
        r.params.get("crc32") === "2" &&
        r.params.get("offset_bytes") === "6000",
    );

    const prefetchPromise = loader.onPrefetchHint(`prefetch=2:${bundleB.length}`);
    const req1 = await wave1Chunk1.entered;
    const req2 = await wave1Chunk2.entered;
    assert.equal(req1.priority, "low");
    assert.equal(req2.priority, "low");

    // Let chunk 1 complete and pause worker 1 on chunk 3 so chunk 4 is not
    // issued yet and chunk 1's 3000 bytes are already accounted for.
    wasm.progressEvents.length = 0;
    wave1Chunk1.release();
    const req3 = await wave2Chunk3.entered;
    assert.equal(req3.priority, "low");
    assert.equal(wasm.progressEvents.length, 0);

    // Foreground reload joins B: immediately replays 3000 bytes downloaded
    // and issues chunk 4 at high priority with no duplicate downloads.
    const fgPromise = loader.reloadModel(2);
    wave1Chunk2.release();
    wave2Chunk3.release();
    await Promise.all([prefetchPromise, fgPromise]);

    const bChunks = server.requests.filter(
      (r) => r.params.get("crc32") === "2" && r.params.has("offset_bytes"),
    );
    assert.equal(bChunks.length, 4);
    assert.equal(bChunks[3].priority, "high");
    assert.equal(wasm.progressEvents[0].downloaded, 3000);
    assert.equal(wasm.progressEvents[0].total, 12000);
    assert.deepEqual(wasm.parsedBundles.at(-1).bytes, bundleB);
  });
});

describe("preloaded MEMFS asset discovery and registration", () => {
  test("findPreloadedFiles locates nested files, skips system dirs, and handles depth/errors", () => {
    const deepPath =
      "/" + Array.from({ length: 18 }, (_, i) => `d${i}`).join("/") + "/too_deep.filamat";
    const fs = new FakeMemFs(
      {
        "/third_party/mujoco/assets/pbr.filamat": [1, 2, 3],
        "/dev/pbr.filamat": [9],
        "/proc/ibl.ktx": [9],
        "/tmp/haze.filamat": [9],
        "/home/decor.filamat": [9],
        "/fonts/AtkinsonHyperlegibleMono-Regular.ttf": [4, 5],
        "/unreadable_dir/hidden.filamat": [6],
        [deepPath]: [7],
      },
      { unreadableDirs: ["/unreadable_dir"] },
    );

    const found = page.findPreloadedFiles(
      [
        "pbr.filamat",
        "ibl.ktx",
        "haze.filamat",
        "decor.filamat",
        "AtkinsonHyperlegibleMono-Regular.ttf",
        "hidden.filamat",
        "too_deep.filamat",
        "absent.filamat",
      ],
      fs,
    );

    assert.equal(found.get("pbr.filamat"), "/third_party/mujoco/assets/pbr.filamat");
    assert.equal(
      found.get("AtkinsonHyperlegibleMono-Regular.ttf"),
      "/fonts/AtkinsonHyperlegibleMono-Regular.ttf",
    );
    assert.equal(found.has("ibl.ktx"), false); // Inside /proc.
    assert.equal(found.has("haze.filamat"), false); // Inside /tmp.
    assert.equal(found.has("decor.filamat"), false); // Inside /home.
    assert.equal(found.has("hidden.filamat"), false); // Unreadable dir.
    assert.equal(found.has("too_deep.filamat"), false); // Beyond depth 16.
    assert.equal(found.has("absent.filamat"), false);
    assert.equal(page.findPreloadedFiles(["pbr.filamat"], undefined).size, 0);
  });

  test("loadRequiredAssets registers preloaded MEMFS assets with zero HTTP fetches", async () => {
    const pbrBytes = new Uint8Array([10, 20, 30]);
    const iblBytes = new Uint8Array([40, 50]);
    const fs = new FakeMemFs({
      "/assets/pbr.filamat": pbrBytes,
      "/assets/ibl.ktx": iblBytes,
    });
    const registered = new Map();
    let fetchCalls = 0;

    const result = await page.loadRequiredAssets({
      assetNames: ["pbr.filamat", "ibl.ktx"],
      fs,
      fetch: async () => {
        fetchCalls++;
        throw new Error("should not fetch preloaded assets");
      },
      sleep: () => Promise.resolve(),
      registerAsset: (name, bytes) => registered.set(name, bytes),
      log: SILENT_LOG,
    });

    assert.deepEqual(result.failedAssets, []);
    assert.equal(fetchCalls, 0);
    assert.deepEqual(registered.get("pbr.filamat"), pbrBytes);
    assert.deepEqual(registered.get("ibl.ktx"), iblBytes);
  });

  test("loadRequiredAssets falls back to retried HTTP fetch for missing or unreadable assets", async () => {
    const preloadedBytes = new Uint8Array([1, 2]);
    const fallbackBytes = new Uint8Array([3, 4]);
    const retriedBytes = new Uint8Array([5, 6]);
    const fs = new FakeMemFs(
      {
        "/assets/preloaded.filamat": preloadedBytes,
        "/assets/corrupt.filamat": new Uint8Array([0]),
      },
      { unreadableFiles: ["/assets/corrupt.filamat"] },
    );

    const registered = new Map();
    const fetchCounts = new Map();
    const result = await page.loadRequiredAssets({
      assetNames: [
        "preloaded.filamat",
        "corrupt.filamat",
        "flaky.filamat",
        "missing.filamat",
      ],
      fs,
      fetch: async (url) => {
        const count = (fetchCounts.get(url) || 0) + 1;
        fetchCounts.set(url, count);
        if (url === "assets/corrupt.filamat") {
          return makeResponse(200, fallbackBytes);
        }
        if (url === "assets/flaky.filamat") {
          return count === 1
            ? makeResponse(503, "retry me")
            : makeResponse(200, retriedBytes);
        }
        return makeResponse(404, "not found");
      },
      sleep: () => Promise.resolve(),
      registerAsset: (name, bytes) => registered.set(name, bytes),
      log: SILENT_LOG,
    });

    assert.deepEqual(registered.get("preloaded.filamat"), preloadedBytes);
    assert.deepEqual(registered.get("corrupt.filamat"), fallbackBytes);
    assert.deepEqual(registered.get("flaky.filamat"), retriedBytes);
    assert.equal(fetchCounts.get("assets/preloaded.filamat"), undefined);
    assert.equal(fetchCounts.get("assets/flaky.filamat"), 2);
    assert.equal(fetchCounts.get("assets/missing.filamat"), 3);
    assert.deepEqual(result.failedAssets, ["missing.filamat"]);
  });
});

describe("device detection and WASM memory pre-allocation", () => {
  function fakeEnv({
    mobileData = false,
    ua = "Mozilla/5.0 (X11; Linux x86_64) Chrome/130.0.0.0",
    platform = "Linux x86_64",
    maxTouchPoints = 0,
    hoverNone = false,
    pointerCoarse = false,
    screenWidth = 1920,
    screenHeight = 1080,
  } = {}) {
    return {
      navigator: {
        userAgentData: { mobile: mobileData },
        userAgent: ua,
        platform,
        maxTouchPoints,
      },
      window: {
        matchMedia: (q) => ({
          matches:
            (q === "(hover: none)" && hoverNone) ||
            (q === "(pointer: coarse)" && pointerCoarse),
        }),
        screen: { width: screenWidth, height: screenHeight },
        innerWidth: screenWidth,
        innerHeight: screenHeight,
      },
    };
  }

  test("isMemoryConstrainedDevice evaluates each signal independently", () => {
    assert.equal(page.isMemoryConstrainedDevice(fakeEnv()), false);
    assert.equal(
      page.isMemoryConstrainedDevice(fakeEnv({ mobileData: true })),
      true,
    );
    assert.equal(
      page.isMemoryConstrainedDevice(
        fakeEnv({ ua: "Mozilla/5.0 (iPhone; CPU iPhone OS 18_0)" }),
      ),
      true,
    );
    assert.equal(
      page.isMemoryConstrainedDevice(
        fakeEnv({ platform: "MacIntel", maxTouchPoints: 5 }),
      ),
      true,
    );
    assert.equal(
      page.isMemoryConstrainedDevice(
        fakeEnv({ hoverNone: true, screenWidth: 640, screenHeight: 480 }),
      ),
      true,
    );
    // Desktop screen (>= 768) with no-hover (e.g. headless browser) stays desktop.
    assert.equal(
      page.isMemoryConstrainedDevice(
        fakeEnv({ hoverNone: true, screenWidth: 1280, screenHeight: 800 }),
      ),
      false,
    );
  });

  test("createWasmMemory falls back down desktop and constrained candidate tiers", () => {
    const desktopSpecs = [];
    const desktopMem = page.createWasmMemory(
      false,
      function FakeMemory(spec) {
        desktopSpecs.push(spec);
        if (spec.initial > 1024 * 16) throw new RangeError("OOM");
        this.spec = spec;
      },
      SILENT_LOG,
    );
    assert.equal(desktopSpecs.length, 2);
    assert.equal(desktopSpecs[0].initial, 3072 * 16);
    assert.equal(desktopMem.spec.initial, 1024 * 16);
    assert.equal(desktopMem.spec.maximum, 65536);

    const mobileSpecs = [];
    const mobileMem = page.createWasmMemory(
      true,
      function FakeMemory(spec) {
        mobileSpecs.push(spec);
        if (spec.initial > 128 * 16) throw new RangeError("Jetsam");
        this.spec = spec;
      },
      SILENT_LOG,
    );
    assert.equal(mobileSpecs.length, 3);
    assert.equal(mobileSpecs[0].initial, 256 * 16);
    assert.equal(mobileMem.spec.initial, 128 * 16);
    assert.equal(mobileMem.spec.maximum, 256 * 16);

    const failed = page.createWasmMemory(
      true,
      function AlwaysFail() {
        throw new RangeError("OOM");
      },
      SILENT_LOG,
    );
    assert.equal(failed, undefined);
  });
});

describe("browser UX helpers", () => {
  test("encodeDropFrame packs little-endian UTF-8 path length, path, and file bytes", () => {
    const payload = new Uint8Array([0xde, 0xad, 0xbe, 0xef]);
    const path = "dir/café.xml"; // UTF-8 byte length is 13 (é = 2 bytes).
    const frame = page.encodeDropFrame(path, payload);

    assert.equal(frame.length, 4 + 13 + 4);
    assert.equal(new DataView(frame.buffer).getUint32(0, true), 13);
    assert.equal(new TextDecoder().decode(frame.subarray(4, 17)), path);
    assert.deepEqual(frame.subarray(17), payload);
  });

  test("findOversizedDropFile flags files exceeding the size limit", () => {
    const limit = page.MAX_DROP_FILE_BYTES; // 64 MiB
    const withinLimit = { path: "scene/model.xml", file: { size: limit } };
    const oversized = { path: "scene/huge.xml", file: { size: limit + 1 } };

    assert.equal(page.findOversizedDropFile([withinLimit], limit), null);
    assert.equal(
      page.findOversizedDropFile([withinLimit, oversized], limit),
      oversized,
    );
  });

  test("createTouchCanceler synthesizes touchcancel only for lingering active touches", () => {
    const dispatched = [];
    const canvas = { dispatchEvent: (ev) => dispatched.push(ev) };
    class FakeEvent {
      constructor(type, init) {
        this.type = type;
        this.bubbles = init.bubbles;
        this.cancelable = init.cancelable;
      }
    }
    const { syncActiveTouches, cancelActiveTouches } =
      page.createTouchCanceler({
        canvas,
        TouchEventCtor: undefined,
        EventCtor: FakeEvent,
      });

    // No active touches -> no event dispatched.
    cancelActiveTouches();
    assert.equal(dispatched.length, 0);

    // Start two touches, release touch 1, then blur -> cancels only touch 2.
    syncActiveTouches({ touches: [{ identifier: 1 }, { identifier: 2 }] });
    syncActiveTouches({ touches: [{ identifier: 2 }] });
    cancelActiveTouches();

    assert.equal(dispatched.length, 1);
    assert.equal(dispatched[0].type, "touchcancel");
    assert.deepEqual(dispatched[0].changedTouches, [{ identifier: 2 }]);
    // Second cancel after clearing is a no-op.
    cancelActiveTouches();
    assert.equal(dispatched.length, 1);
  });

  test("createTouchCanceler is a no-op when TouchEvent and Event constructors are absent", () => {
    const dispatched = [];
    const canvas = { dispatchEvent: (ev) => dispatched.push(ev) };
    const { syncActiveTouches, cancelActiveTouches } =
      page.createTouchCanceler({
        canvas,
        TouchEventCtor: null,
        EventCtor: null,
      });

    syncActiveTouches({ touches: [{ identifier: 1 }] });
    cancelActiveTouches();

    assert.equal(dispatched.length, 0);
  });

  test("createCanvasFitter floors fractional sizes and synthesizes resize for visualViewport", () => {
    const canvas = { style: { width: "", height: "", transform: "" } };
    const scrolled = [];
    const dispatched = [];
    const win = {
      innerWidth: 1000,
      innerHeight: 800,
      visualViewport: {
        width: 1279.8,
        height: 799.6,
        offsetLeft: 2.4,
        offsetTop: 5.7,
      },
      scrollTo: (x, y) => scrolled.push([x, y]),
      dispatchEvent: (ev) => dispatched.push(ev.type),
    };
    class FakeEvent {
      constructor(type) {
        this.type = type;
      }
    }
    const fitCanvas = page.createCanvasFitter({
      canvas,
      win,
      EventCtor: FakeEvent,
    });

    // Initial fit from visualViewport event synthesizes resize.
    fitCanvas({ target: win.visualViewport });
    assert.equal(canvas.style.width, "1279px");
    assert.equal(canvas.style.height, "799px");
    assert.equal(canvas.style.transform, "translate(2px, 6px)");
    assert.deepEqual(scrolled, [[0, 0]]);
    assert.deepEqual(dispatched, ["resize"]);

    // Repeated call with identical size does not re-dispatch resize.
    fitCanvas({ target: win.visualViewport });
    assert.deepEqual(dispatched, ["resize"]);

    // Window-targeted resize updates size without re-dispatching window resize.
    win.visualViewport = null;
    fitCanvas({ target: win });
    assert.equal(canvas.style.width, "1000px");
    assert.equal(canvas.style.height, "800px");
    assert.equal(canvas.style.transform, "");
    assert.deepEqual(dispatched, ["resize"]);
  });

  test("clipboard paste helpers intercept Ctrl/Cmd+V and ignore spectators", () => {
    assert.equal(
      page.shouldStopKeydownForPaste({ ctrlKey: true, code: "KeyV" }),
      true,
    );
    assert.equal(
      page.shouldStopKeydownForPaste({ metaKey: true, key: "v" }),
      true,
    );
    assert.equal(
      page.shouldStopKeydownForPaste({
        ctrlKey: true,
        altKey: true,
        code: "KeyV",
      }),
      false,
    );
    assert.equal(
      page.shouldStopKeydownForPaste({ ctrlKey: true, code: "KeyC" }),
      false,
    );

    const pasted = [];
    let prevented = false;
    const pasteEv = {
      clipboardData: { getData: () => "hello world" },
      preventDefault: () => {
        prevented = true;
      },
    };
    // Spectator paste is ignored.
    assert.equal(
      page.handlePasteEvent(pasteEv, {
        isSpectator: true,
        onBrowserPaste: (t) => pasted.push(t),
      }),
      false,
    );
    assert.equal(prevented, false);
    assert.deepEqual(pasted, []);

    // Controller paste forwards text and calls preventDefault.
    assert.equal(
      page.handlePasteEvent(pasteEv, {
        isSpectator: false,
        onBrowserPaste: (t) => pasted.push(t),
      }),
      true,
    );
    assert.equal(prevented, true);
    assert.deepEqual(pasted, ["hello world"]);
  });

  test("locateWasmFile and buildModelUrl format expected paths and query params", () => {
    assert.equal(
      page.locateWasmFile("foo/bar.data", "/static/"),
      "web_client.data",
    );
    assert.equal(
      page.locateWasmFile("deep/assets/pbr.filamat", "/static/"),
      "assets/pbr.filamat",
    );
    assert.equal(
      page.locateWasmFile("web_client.wasm", "wasm/"),
      "wasm/web_client.wasm",
    );

    assert.equal(page.buildModelUrl(0, "", ""), "/model");
    assert.equal(
      page.buildModelUrl(1234, "a b", "total_bytes"),
      "/model?crc32=1234&sid=a%20b&total_bytes",
    );
  });

  test("require() in Node exports the API without polluting globalThis", () => {
    assert.equal("MuJoCoWebPage" in globalThis, false);
    assert.equal(typeof page.createModelLoader, "function");
  });
});
