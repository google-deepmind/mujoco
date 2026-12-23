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

(function (root, factory) {
  const api = factory();
  if (typeof module !== "undefined" && module.exports) {
    module.exports = api;
  } else if (root) {
    root.MuJoCoWebPage = api;
  }
})(typeof globalThis !== "undefined" ? globalThis : this, function () {
  "use strict";

  // Standard WebSocket close codes.
  const WS_CLOSE_POLICY_VIOLATION = 1008;
  const WS_CLOSE_MESSAGE_TOO_BIG = 1009;

  // Our custom WebSocket close codes in range 4xxx.
  const WS_CLOSE_CONTROLLER_TAKEN = 4001;
  const WS_CLOSE_SESSION_FULL = 4002;
  const WS_CLOSE_INACTIVE = 4003;
  const WS_CLOSE_NOT_CONTROLLER = 4004;

  const MODEL_CHUNK_MIN_BYTES = 4 * 1024 * 1024; // 4 MiB floor
  const MODEL_CHUNK_MAX_BYTES = 32 * 1024 * 1024; // 32 MiB cap
  const MAX_DROP_FILE_BYTES = 64 * 1024 * 1024; // Server WebSocket max_size

  // Keep in sync with assets staged in web/CMakeLists.txt.
  const FILAMENT_ASSETS = [
    "AtkinsonHyperlegibleNext[wght].ttf",
    "AtkinsonHyperlegibleMono-Regular.ttf",
    "fontawesome-webfont.ttf",
    "ibl.ktx",
    "pbr.filamat",
    "pbr_cube.filamat",
    "pbr_cube_reflect.filamat",
    "pbr_cube_transparent.filamat",
    "pbr_reflect.filamat",
    "pbr_packed_reflect.filamat",
    "pbr_transparent.filamat",
    "pbr_packed.filamat",
    "pbr_packed_transparent.filamat",
    "phong_2d.filamat",
    "phong_2d_fade.filamat",
    "phong_2d_uv.filamat",
    "phong_2d_uv_fade.filamat",
    "phong_2d_uv_reflect.filamat",
    "phong_color.filamat",
    "phong_color_fade.filamat",
    "phong_color_reflect.filamat",
    "phong_cube.filamat",
    "phong_cube_fade.filamat",
    "phong_cube_reflect.filamat",
    "outline_composite.filamat",
    "outline_flatten.filamat",
    "outline_jumpflood.filamat",
    "decor.filamat",
    "decor_fade.filamat",
    "point_cloud.filamat",
    "haze.filamat",
    "unlit_depth.filamat",
    "unlit_segmentation.filamat",
    "unlit_ui.filamat",
  ];

  function isMemoryConstrainedDevice(env) {
    const nav =
      env && "navigator" in env
        ? env.navigator
        : typeof navigator !== "undefined"
          ? navigator
          : null;
    const win =
      env && "window" in env
        ? env.window
        : typeof window !== "undefined"
          ? window
          : null;
    if (
      nav &&
      nav.userAgentData &&
      typeof nav.userAgentData.mobile === "boolean" &&
      nav.userAgentData.mobile
    ) {
      return true;
    }
    const ua = (nav && nav.userAgent) || "";
    if (
      /iPad|iPhone|iPod|Android|Mobile|Windows Phone|IEMobile|Opera Mini/i.test(
        ua,
      )
    ) {
      return true;
    }
    if (nav && nav.platform === "MacIntel" && nav.maxTouchPoints > 1) {
      return true;
    }
    const coarseOrNoHover = Boolean(
      win &&
        win.matchMedia &&
        (win.matchMedia("(hover: none)").matches ||
          win.matchMedia("(pointer: coarse)").matches),
    );
    const minDim = win
      ? Math.min(
          (win.screen && win.screen.width) || win.innerWidth || 0,
          (win.screen && win.screen.height) || win.innerHeight || 0,
        )
      : 0;
    return coarseOrNoHover && minDim > 0 && minDim < 768;
  }

  // Pre-allocate WebAssembly linear memory (paired with -sIMPORTED_MEMORY=1
  // -sINITIAL_MEMORY=128mb) so desktop browsers reserve a 3 GiB contiguous
  // block upfront while mobile browsers stay safely below their per-tab
  // address-space ceilings. Every candidate >= 128 MiB avoids LinkError.
  function createWasmMemory(
    isConstrained,
    MemoryCtor = typeof WebAssembly !== "undefined"
      ? WebAssembly.Memory
      : undefined,
    log = console,
  ) {
    if (!MemoryCtor) return undefined;
    const MB_PAGES = 16; // 1 MiB = 16 * 64 KiB WebAssembly pages
    const candidates = isConstrained
      ? [
          { initial: 256 * MB_PAGES, maximum: 768 * MB_PAGES },
          { initial: 192 * MB_PAGES, maximum: 512 * MB_PAGES },
          { initial: 128 * MB_PAGES, maximum: 256 * MB_PAGES },
        ]
      : [
          { initial: 3072 * MB_PAGES, maximum: 65536 },
          { initial: 1024 * MB_PAGES, maximum: 65536 },
          { initial: 256 * MB_PAGES, maximum: 65536 },
          { initial: 128 * MB_PAGES, maximum: 65536 },
        ];
    for (const spec of candidates) {
      try {
        return new MemoryCtor(spec);
      } catch (e) {
        log.warn("[wasm] WebAssembly.Memory fallback:", spec, e);
      }
    }
    return undefined;
  }

  // /model serves the current bundle; /model?crc32=N serves a cached one.
  // Include sid when available so the server can admit active /state
  // sessions even when the viewer is at its spectator limit.
  function buildModelUrl(crc, sessionId, query) {
    const params = [];
    if (crc) params.push("crc32=" + crc);
    if (sessionId) params.push("sid=" + encodeURIComponent(sessionId));
    if (query) params.push(query);
    return "/model" + (params.length ? "?" + params.join("&") : "");
  }

  // Splits a bundle across up to `parallel` concurrent requests (at least
  // `minChunk` per request, capped at `maxChunk`, and balanced into full
  // `parallel`-sized waves so medium-sized models still saturate all workers
  // without straggler waves or large retry/memory spikes).
  function computeModelChunks(
    totalSize,
    parallel,
    minChunk = MODEL_CHUNK_MIN_BYTES,
    maxChunk = MODEL_CHUNK_MAX_BYTES,
  ) {
    if (
      !Number.isFinite(totalSize) ||
      totalSize <= 0 ||
      !Number.isFinite(parallel) ||
      parallel <= 0 ||
      !Number.isFinite(minChunk) ||
      minChunk <= 0 ||
      !Number.isFinite(maxChunk) ||
      maxChunk <= 0
    ) {
      return [];
    }
    const waves = Math.max(1, Math.ceil(totalSize / (parallel * maxChunk)));
    const numChunks = Math.max(
      Math.ceil(totalSize / maxChunk),
      Math.min(Math.floor(totalSize / minChunk), parallel * waves),
    );
    const chunkSize = Math.ceil(totalSize / numChunks);
    const chunks = [];
    for (let offset = 0; offset < totalSize; offset += chunkSize) {
      chunks.push({
        offset: offset,
        size: Math.min(chunkSize, totalSize - offset),
      });
    }
    return chunks;
  }

  function defaultSleep(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  // Model bundles: download, cache, and prefetch.
  //
  // Every bundle is identified by the crc32 the Python side stamps into each
  // state payload. Bundles this page has loaded stay in modelCache (least
  // recently used first out once modelCacheBytes is exceeded), so switching
  // back to a model needs no download. The server lists the bundles it holds
  // in "prefetch=" lines on /state (forwarded by the WASM client as
  // Module.onPrefetchHint), upcoming models first; the page downloads them
  // one at a time in the background once the current model is on screen, so a
  // later switch to one of them is instant.
  //
  // The page keeps the bytes itself rather than relying on the browser's HTTP
  // cache alone: Chromium caps individual disk-cache entries at 1/8 of its
  // cache size and the rest of the user's browsing can evict entries at any
  // time.
  function createModelLoader(options = {}) {
    const isMemoryConstrained = Boolean(options.isMemoryConstrained);
    const modelCacheBytesLimit =
      options.modelCacheBytes != null
        ? options.modelCacheBytes
        : (isMemoryConstrained ? 64 : 256) * 1024 * 1024;
    const parallel =
      options.parallel != null ? options.parallel : isMemoryConstrained ? 2 : 6;
    const minChunk =
      options.minChunk != null ? options.minChunk : MODEL_CHUNK_MIN_BYTES;
    const maxChunk =
      options.maxChunk != null ? options.maxChunk : MODEL_CHUNK_MAX_BYTES;
    const maxChunkRetries =
      options.maxChunkRetries != null ? options.maxChunkRetries : 3;
    const chunkRetryDelayMs =
      options.chunkRetryDelayMs != null ? options.chunkRetryDelayMs : 500;
    const maxDownloadAttempts =
      options.maxDownloadAttempts != null ? options.maxDownloadAttempts : 3;
    const downloadRetryDelayMs =
      options.downloadRetryDelayMs != null
        ? options.downloadRetryDelayMs
        : 1000;
    const paintDelayMs =
      options.paintDelayMs != null ? options.paintDelayMs : 60;
    const prefetchPollMs =
      options.prefetchPollMs != null ? options.prefetchPollMs : 250;
    const fetchFn = options.fetch || ((...args) => fetch(...args));
    const sleep = options.sleep || defaultSleep;
    const now = options.now || (() => performance.now());
    const log = options.log || console;
    const getModule =
      options.getModule ||
      (() =>
        options.module || (typeof window !== "undefined" ? window.Module : null));
    const getHeapU8 =
      options.getHeapU8 ||
      (() =>
        typeof HEAPU8 !== "undefined"
          ? HEAPU8
          : (getModule() && getModule().HEAPU8) || null);

    const modelCache = new Map(); // crc32 -> Uint8Array; insertion order = LRU order
    let modelCacheBytes = 0;
    let currentModelCrc = 0;
    // The server's latest hint as {crc, size}, in the order to download,
    // and the part of it not cached yet.
    let prefetchHint = [];
    const prefetchQueue = [];
    let prefetching = false;
    let foregroundLoads = 0;
    const inflightDownloads = new Map(); // crc32 -> download job
    let activeForegroundJob = null;
    let loadGeneration = 0;

    function cacheModel(crc, bytes) {
      if (!crc || bytes.length > modelCacheBytesLimit) return;
      if (modelCache.has(crc)) {
        modelCacheBytes -= modelCache.get(crc).length;
        modelCache.delete(crc);
      }
      modelCache.set(crc, bytes);
      modelCacheBytes += bytes.length;
      for (const [oldCrc, old] of modelCache) {
        if (modelCacheBytes <= modelCacheBytesLimit) break;
        if (oldCrc === crc || oldCrc === currentModelCrc) continue;
        modelCache.delete(oldCrc);
        modelCacheBytes -= old.length;
      }
    }

    // Returns the cached bundle, marking it most recently used.
    function cachedModel(crc) {
      const bytes = modelCache.get(crc);
      if (bytes) {
        modelCache.delete(crc);
        modelCache.set(crc, bytes);
      }
      return bytes || null;
    }

    function modelUrl(crc, query) {
      const mod = getModule();
      return buildModelUrl(crc, mod && mod.session_id, query);
    }

    // A download in progress. A background prefetch and a foreground load
    // of the same bundle share one job (see downloadModel): `report` says
    // whether its progress drives the DOWNLOADING bar, `priority` is the
    // fetch priority for the requests still to be issued, `controller`
    // aborts superseded foreground downloads, and the counters let a
    // foreground load that joins late pick up the progress so far.
    function newDownloadJob(crc, report) {
      return {
        crc: crc,
        report: report,
        priority: report ? "high" : "low",
        controller: new AbortController(),
        bytesDownloaded: 0,
        totalBytes: 0,
        retries: 0,
        promise: null,
      };
    }

    function reportProgress(job) {
      const mod = getModule();
      if (job.report && mod && mod.updateModelDownloadProgress) {
        mod.updateModelDownloadProgress(
          job.bytesDownloaded,
          job.totalBytes,
          job.retries,
        );
      }
    }

    function setActiveForegroundJob(job) {
      if (activeForegroundJob && activeForegroundJob !== job) {
        if (
          inflightDownloads.get(activeForegroundJob.crc) === activeForegroundJob
        ) {
          inflightDownloads.delete(activeForegroundJob.crc);
        }
        activeForegroundJob.controller.abort();
      }
      activeForegroundJob = job;
    }

    // Parallel chunked model download.
    //
    // Returns the bytes on success, null on failure, and undefined when
    // aborted or when the server no longer has the bundle or refuses it
    // because the session is full.
    async function fetchModelChunked(crc, job) {
      const signal = job.controller.signal;
      try {
        const totalSizeResp = await fetchFn(modelUrl(crc, "total_bytes"), {
          priority: job.priority,
          signal: signal,
        });
        if (
          totalSizeResp.status === 503 ||
          (totalSizeResp.status === 404 && crc)
        ) {
          return undefined;
        }
        if (!totalSizeResp.ok) return null;
        const totalSizeData = await totalSizeResp.json();
        if (signal.aborted) return undefined;
        const totalSize = totalSizeData.total_bytes;
        if (!Number.isInteger(totalSize) || totalSize <= 0) return null;

        const chunks = computeModelChunks(
          totalSize,
          parallel,
          minChunk,
          maxChunk,
        );
        if (chunks.length === 0) return null;
        const bytes = new Uint8Array(totalSize);

        job.bytesDownloaded = 0;
        job.totalBytes = totalSize;
        job.retries = 0;
        reportProgress(job);
        // Bounded-parallelism worker pool with per-chunk retries.
        let nextIndex = 0;
        let errors = 0;
        let gone = false;
        const stopped = () => signal.aborted || gone;
        async function worker() {
          while (nextIndex < chunks.length && !stopped()) {
            const index = nextIndex++;
            const chunk = chunks[index];
            const url = modelUrl(
              crc,
              "offset_bytes=" + chunk.offset + "&size_bytes=" + chunk.size,
            );
            let ok = false;
            for (
              let attempt = 0;
              attempt <= maxChunkRetries && !stopped();
              attempt++
            ) {
              try {
                if (attempt > 0) {
                  if (attempt > job.retries) job.retries = attempt;
                  reportProgress(job);
                  log.log("[model] chunk", index, "retry", attempt);
                  await sleep(chunkRetryDelayMs * attempt);
                  if (stopped()) return;
                }
                const fetchInit = {
                  priority: job.priority,
                  signal: signal,
                };
                // Bypass the browser HTTP cache on retries so a cached
                // truncated immutable response is re-fetched from the server.
                if (attempt > 0) fetchInit.cache = "reload";
                const resp = await fetchFn(url, fetchInit);
                if (resp.status === 503 || (resp.status === 404 && crc)) {
                  gone = true;
                  return;
                }
                if (!resp.ok) continue;
                const buffer = await resp.arrayBuffer();
                if (stopped()) return;
                if (buffer.byteLength !== chunk.size) {
                  log.warn(
                    "[model] chunk",
                    index,
                    "size mismatch: expected",
                    chunk.size,
                    "got",
                    buffer.byteLength,
                  );
                  continue;
                }
                bytes.set(new Uint8Array(buffer), chunk.offset);
                job.bytesDownloaded += chunk.size;
                reportProgress(job);
                ok = true;
                break;
              } catch (e) {
                if (stopped()) return;
                log.warn("[model] chunk", index, "attempt", attempt, e);
              }
            }
            if (!ok && !stopped()) {
              log.error(
                "[model] chunk",
                index,
                "failed after",
                maxChunkRetries,
                "retries",
              );
              errors++;
            }
          }
        }
        const workers = [];
        for (let i = 0; i < Math.min(parallel, chunks.length); i++) {
          workers.push(worker());
        }
        await Promise.all(workers);
        if (stopped()) return undefined;
        if (errors > 0) return null;
        return bytes;
      } catch (e) {
        if (signal.aborted) return undefined;
        log.error("[model] chunked fetch failed:", e);
        return null;
      }
    }

    // Single-fetch fallback if chunked download using fetchModelChunked() fails.
    async function fetchModelSingle(crc, job) {
      const signal = job.controller.signal;
      try {
        const resp = await fetchFn(modelUrl(crc, ""), {
          priority: job.priority,
          signal: signal,
        });
        if (!resp.ok) return null;
        const buffer = await resp.arrayBuffer();
        if (signal.aborted) return null;
        job.bytesDownloaded = job.totalBytes = buffer.byteLength;
        reportProgress(job);
        return new Uint8Array(buffer);
      } catch (e) {
        if (signal.aborted) return null;
        log.error("[model] single fetch failed:", e);
        return null;
      }
    }

    // Downloads a bundle: the chunked download, retried up to 3 times with
    // increasing delay (falling back to a single fetch for large models hits
    // the same proxy errors, so retrying chunks is the only viable path),
    // then the single fetch. Returns the bytes, or null. A bundle already
    // being downloaded (say, a prefetch the user just switched to) is shared
    // rather than fetched twice, and a foreground load joining a background
    // one promotes it: the progress bar starts from the bytes already
    // downloaded, and the remaining chunks and retries fetch at high
    // priority (requests already issued keep the priority they were sent
    // with). Starting a foreground download for a different bundle aborts
    // any superseded foreground job.
    function downloadModel(crc, report) {
      let job = crc ? inflightDownloads.get(crc) : undefined;
      if (job && !job.controller.signal.aborted) {
        if (report) {
          if (!job.report) {
            job.report = true;
            job.priority = "high";
            reportProgress(job);
          }
          setActiveForegroundJob(job);
        }
        return job.promise;
      }
      job = newDownloadJob(crc, report);
      if (report) setActiveForegroundJob(job);
      if (crc) inflightDownloads.set(crc, job);
      job.promise = downloadModelOnce(crc, job);
      job.promise.finally(() => {
        if (activeForegroundJob === job) activeForegroundJob = null;
        if (crc && inflightDownloads.get(crc) === job) {
          inflightDownloads.delete(crc);
        }
      });
      return job.promise;
    }

    async function downloadModelOnce(crc, job) {
      const signal = job.controller.signal;
      for (let attempt = 0; attempt < maxDownloadAttempts; attempt++) {
        if (signal.aborted) return null;
        if (attempt > 0) {
          log.log("[model] retrying chunked download, attempt", attempt + 1);
          await sleep(downloadRetryDelayMs * attempt);
          if (signal.aborted) return null;
        }
        const bytes = await fetchModelChunked(crc, job);
        if (bytes === undefined) return null; // Aborted, gone, or session full.
        if (bytes) return bytes;
      }
      if (signal.aborted) return null;
      log.error(
        "[model] all chunked download attempts failed; trying single-fetch",
      );
      return (await fetchModelSingle(crc, job)) || null;
    }

    // Hands a bundle to the WASM client: copies it into the heap, parses it
    // (which rebuilds the scene), and returns its crc32, or 0 on failure.
    function loadModelBytes(bytes) {
      const mod = getModule();
      const ptr = mod.allocModelBuffer(bytes.length);
      if (!ptr) {
        log.error(
          "[model] failed to allocate WASM buffer of size:",
          bytes.length,
        );
        return 0;
      }
      try {
        getHeapU8().set(bytes, ptr);
        return mod.parseModelBuffer(ptr, bytes.length) >>> 0;
      } finally {
        mod.freeModelBuffer(ptr);
      }
    }

    // Called from C++ (via EM_ASM) on the first state payload and whenever
    // the Python side swaps the model, with the bundle's crc32. A cached
    // bundle loads synchronously, so the state payload that announced the
    // switch already applies to the new model; anything else downloads first.
    // Only the latest request loads: a download the model changed away from
    // mid-flight is aborted and dropped. The server never evicts the current
    // model, so a crc32 it does not have means the model changed again, and
    // the request that follows takes over.
    async function reloadModel(crc) {
      crc = (crc || 0) >>> 0; // C++ passes the uint32 as a signed int.
      const generation = ++loadGeneration;
      const startMs = now();
      let bytes = crc ? cachedModel(crc) : null;
      const cached = bytes !== null;
      if (cached) {
        setActiveForegroundJob(null);
      } else {
        foregroundLoads++;
        try {
          bytes = await downloadModel(crc, true);
        } finally {
          foregroundLoads--;
        }
        if (!bytes) {
          if (generation !== loadGeneration) return;
          log.error("[model] could not download model", crc);
          const mod = getModule();
          if (mod && mod.onModelDownloadFailed) {
            mod.onModelDownloadFailed();
          }
          return;
        }
        if (generation !== loadGeneration) return;
        // Allow ~4 frames (60ms) to elapse so the 100% progress bar paints
        // before C++ synchronous parsing blocks the thread.
        await sleep(paintDelayMs);
        if (generation !== loadGeneration) return;
      }
      const downloadedMs = now();
      const loadedCrc = loadModelBytes(bytes);
      if (loadedCrc) {
        currentModelCrc = loadedCrc;
        cacheModel(loadedCrc, bytes);
      }
      log.log(
        "[model] " +
          (cached ? "cache hit" : "downloaded") +
          " " +
          loadedCrc +
          " (" +
          (bytes.length / (1024 * 1024)).toFixed(1) +
          " MiB): download " +
          (downloadedMs - startMs).toFixed(0) +
          " ms, parse+scene " +
          (now() - downloadedMs).toFixed(0) +
          " ms",
      );
      prefetchModels();
    }

    // "prefetch=<crc32>:<bytes>,..." from the server: the bundles it holds,
    // upcoming ones first, in the order to download them. A bare line means
    // there is nothing left to prefetch.
    function onPrefetchHint(line) {
      prefetchHint = [];
      prefetchQueue.length = 0;
      for (const item of line.slice("prefetch=".length).split(",")) {
        const [crcText, sizeText] = item.split(":");
        const crc = Number(crcText) >>> 0;
        const size = Number(sizeText) || 0;
        if (!crc || size > modelCacheBytesLimit) continue;
        prefetchHint.push({ crc: crc, size: size });
        if (!modelCache.has(crc)) prefetchQueue.push({ crc: crc, size: size });
      }
      return prefetchModels();
    }

    // The bytes the cache must keep alongside a prefetch of `crc`: the
    // current model and the hinted bundles ahead of it that are cached
    // already. Once those plus the bundle itself exceed the cap, downloading
    // it would evict a sooner one, so prefetching stops there.
    function reservedBytesBefore(crc) {
      const current = modelCache.get(currentModelCrc);
      let reserved = current ? current.length : 0;
      for (const item of prefetchHint) {
        if (item.crc === crc) break;
        if (item.crc !== currentModelCrc && modelCache.has(item.crc)) {
          reserved += item.size;
        }
      }
      return reserved;
    }

    // Drains the prefetch queue one download at a time, never while a
    // foreground load is in flight or before the first model is on screen,
    // and stops at the first bundle that would not fit (see
    // reservedBytesBefore); that bundle stays queued, since the next model
    // switch frees room or brings a new hint.
    async function prefetchModels() {
      if (prefetching) return;
      prefetching = true;
      try {
        while (prefetchQueue.length) {
          if (foregroundLoads > 0 || !currentModelCrc) {
            await sleep(prefetchPollMs);
            continue;
          }
          const { crc, size } = prefetchQueue[0];
          if (modelCache.has(crc)) {
            prefetchQueue.shift();
            continue;
          }
          if (reservedBytesBefore(crc) + size > modelCacheBytesLimit) {
            log.log(
              "[model] prefetch paused: " +
                crc +
                " (" +
                (size / (1024 * 1024)).toFixed(1) +
                " MiB) would evict a sooner model",
            );
            break;
          }
          prefetchQueue.shift();
          const bytes = await downloadModel(crc, false);
          if (bytes) {
            cacheModel(crc, bytes);
            log.log(
              "[model] prefetched " +
                crc +
                " (" +
                (bytes.length / (1024 * 1024)).toFixed(1) +
                " MiB), " +
                modelCache.size +
                " cached",
            );
          }
        }
      } finally {
        prefetching = false;
      }
    }

    return {
      cacheModel,
      cachedModel,
      modelUrl,
      downloadModel,
      reloadModel,
      onPrefetchHint,
      prefetchModels,
    };
  }

  // Maps each of `names` to the path of a regular file with that base name in
  // the Emscripten in-memory filesystem, for the files the file packager
  // preloaded. Names without a preloaded copy are left out, as is everything
  // when the build has no filesystem.
  function findPreloadedFiles(
    names,
    fs = typeof FS !== "undefined" ? FS : undefined,
  ) {
    const found = new Map();
    if (!fs || !fs.readdir || !fs.stat) return found;
    const wanted = new Set(names);
    const skipDirs = new Set(["/dev", "/proc", "/tmp", "/home"]);
    function walk(dir, depth) {
      if (depth > 16 || found.size === wanted.size) return;
      let entries;
      try {
        entries = fs.readdir(dir);
      } catch (e) {
        return;
      }
      for (const name of entries) {
        if (name === "." || name === "..") continue;
        const path = (dir === "/" ? "" : dir) + "/" + name;
        if (skipDirs.has(path)) continue;
        let stat;
        try {
          stat = fs.stat(path);
        } catch (e) {
          continue;
        }
        if (fs.isDir(stat.mode)) {
          walk(path, depth + 1);
        } else if (fs.isFile(stat.mode) && wanted.has(name) && !found.has(name)) {
          found.set(name, path);
        }
      }
    }
    walk("/", 0);
    return found;
  }

  // Registers preloaded copies from the in-memory filesystem directly rather
  // than downloading every file again, and fetches only missing or unreadable
  // assets over HTTP with bounded parallelism and retries.
  async function loadRequiredAssets({
    assetNames = FILAMENT_ASSETS,
    fs = typeof FS !== "undefined" ? FS : undefined,
    fetch: fetchFn = (...args) => fetch(...args),
    sleep = defaultSleep,
    registerAsset,
    parallel = 4,
    maxAttempts = 3,
    retryDelayMs = 500,
    log = console,
  }) {
    const preloaded = findPreloadedFiles(assetNames, fs);
    const failedAssets = [];
    let nextIndex = 0;

    async function prefetchWorker() {
      while (nextIndex < assetNames.length) {
        const filename = assetNames[nextIndex++];
        let loaded = false;
        const preloadedPath = preloaded.get(filename);
        if (preloadedPath) {
          try {
            registerAsset(filename, fs.readFile(preloadedPath));
            continue;
          } catch (error) {
            log.warn(`Preloaded ${filename} unreadable, fetching:`, error);
          }
        }
        for (let attempt = 0; attempt < maxAttempts; attempt++) {
          try {
            if (attempt > 0) {
              await sleep(retryDelayMs * attempt);
            }
            const response = await fetchFn("assets/" + filename);
            if (!response.ok) continue;
            const buffer = await response.arrayBuffer();
            registerAsset(filename, new Uint8Array(buffer));
            loaded = true;
            break;
          } catch (error) {
            log.warn(`Attempt ${attempt + 1} failed for ${filename}:`, error);
          }
        }
        if (!loaded) {
          log.error(
            `Error prefetching asset ${filename} after ${maxAttempts} attempts`,
          );
          failedAssets.push(filename);
        }
      }
    }

    const workers = [];
    for (let i = 0; i < Math.min(parallel, assetNames.length); i++) {
      workers.push(prefetchWorker());
    }
    await Promise.all(workers);
    return { failedAssets };
  }

  function locateWasmFile(path, prefix) {
    if (path.endsWith(".data")) {
      return "web_client.data";
    }
    if (path.includes("assets/")) {
      const filename = path.substring(path.lastIndexOf("/") + 1);
      return "assets/" + filename;
    }
    return prefix + path;
  }

  // WebSocket base URL matching the page origin, falling back to localhost when
  // the page has no host (e.g. file://).
  function getWsBaseUrl(
    loc = typeof window !== "undefined" ? window.location : null,
  ) {
    if (!loc || !loc.host) {
      return "ws://localhost:8080";
    }
    return (loc.protocol === "https:" ? "wss://" : "ws://") + loc.host;
  }

  // Returns a reload-stable per-tab session ID stored in sessionStorage.
  function getOrCreateSessionId(
    mod = typeof Module !== "undefined" ? Module : null,
    deps = {},
  ) {
    const now = deps.now || (() => Date.now());
    const random = deps.random || (() => Math.random());
    let storage = null;
    if ("storage" in deps) {
      storage = deps.storage;
    } else {
      try {
        storage = typeof sessionStorage !== "undefined" ? sessionStorage : null;
      } catch (e) {
        storage = null;
      }
    }
    let sid = (mod && mod.session_id) || "";
    if (!sid && storage) {
      try {
        sid = storage.getItem("mjwv_sid") || "";
      } catch (e) {
        sid = "";
      }
    }
    if (!sid) {
      sid = now().toString(36) + random().toString(36).slice(2);
    }
    if (mod) {
      mod.session_id = sid;
    }
    if (storage) {
      try {
        storage.setItem("mjwv_sid", sid);
      } catch (e) {}
    }
    return sid;
  }

  // Reads a string from localStorage, returning "" when missing or blocked.
  function readStorage(key, storage) {
    try {
      const target = storage !== undefined ? storage : localStorage;
      return (target && target.getItem(key)) || "";
    } catch (e) {
      return "";
    }
  }

  // Writes a string to localStorage, returning false if storage is unavailable.
  function writeStorage(key, value, storage) {
    try {
      const target = storage !== undefined ? storage : localStorage;
      if (!target) return false;
      target.setItem(key, String(value));
      return true;
    } catch (e) {
      return false;
    }
  }

  // Reads a query parameter from the page URL, returning "" when absent.
  function getUrlParam(name, search) {
    try {
      const query = search !== undefined ? search : window.location.search;
      return new URLSearchParams(query).get(name) || "";
    } catch (e) {
      return "";
    }
  }

  // Set only the CSS size; SDL owns canvas.width/height. Use whole pixels: a
  // fractional size (100vw/100vh under display scaling) makes the streamed UI
  // relayout -- and visibly flicker -- every frame. Prefer visualViewport so
  // mobile URL/tab toolbars never clip the bottom role bar, and synthesize a
  // window "resize" event when visualViewport changes so SDL2's
  // Emscripten_HandleResize updates WebGL and ImGui.
  function createCanvasFitter({
    canvas,
    win,
    EventCtor = typeof Event !== "undefined" ? Event : undefined,
  }) {
    let lastCanvasW = 0;
    let lastCanvasH = 0;
    return function fitCanvas(e) {
      const vv = win.visualViewport;
      const w = Math.max(1, Math.floor(vv ? vv.width : win.innerWidth));
      const h = Math.max(1, Math.floor(vv ? vv.height : win.innerHeight));
      if (vv && (vv.offsetLeft !== 0 || vv.offsetTop !== 0)) {
        win.scrollTo(0, 0);
      }
      canvas.style.transform =
        vv && (vv.offsetLeft || vv.offsetTop)
          ? `translate(${Math.round(vv.offsetLeft)}px, ${Math.round(vv.offsetTop)}px)`
          : "";
      if (w !== lastCanvasW || h !== lastCanvasH) {
        lastCanvasW = w;
        lastCanvasH = h;
        canvas.style.width = w + "px";
        canvas.style.height = h + "px";
        if (e && e.target !== win && EventCtor) {
          win.dispatchEvent(new EventCtor("resize"));
        }
      }
    };
  }

  // SDL2's SDL_touch.c locks single-finger mouse synthesis onto the first
  // touch's identifier until SDL_SendTouch(..., SDL_FALSE) runs. Mobile
  // Safari/Chrome may hide or blur a tab mid-touch without firing
  // touchcancel, which would permanently break single-finger taps because iOS
  // monotonically increments Touch.identifier. Synthesize touchcancel for any
  // active touches whenever the page blurs or hides.
  function createTouchCanceler({
    canvas,
    TouchEventCtor = typeof TouchEvent === "function" ? TouchEvent : undefined,
    EventCtor = typeof Event !== "undefined" ? Event : undefined,
  }) {
    const activeTouches = new Map();
    function syncActiveTouches(e) {
      const remaining = new Set();
      for (const t of e.touches) {
        remaining.add(t.identifier);
        activeTouches.set(t.identifier, t);
      }
      for (const id of activeTouches.keys()) {
        if (!remaining.has(id)) {
          activeTouches.delete(id);
        }
      }
    }
    function cancelActiveTouches() {
      if (activeTouches.size === 0) return;
      const list = [...activeTouches.values()];
      activeTouches.clear();
      let ev = null;
      if (typeof TouchEventCtor === "function") {
        try {
          const candidate = new TouchEventCtor("touchcancel", {
            bubbles: true,
            cancelable: false,
            touches: [],
            targetTouches: [],
            changedTouches: list,
          });
          if (
            candidate.changedTouches &&
            candidate.changedTouches.length === list.length
          ) {
            ev = candidate;
          }
        } catch (_) {}
      }
      if (!ev) {
        if (!EventCtor) return;
        ev = new EventCtor("touchcancel", { bubbles: true, cancelable: false });
        ev.touches = [];
        ev.targetTouches = [];
        ev.changedTouches = list;
      }
      canvas.dispatchEvent(ev);
    }
    return { syncActiveTouches, cancelActiveTouches };
  }

  // Clipboard paste: stop Ctrl+V / Cmd+V before SDL2 so the browser fires
  // "paste" with e.clipboardData; see netui::Clipboard in ui_codec.h for the
  // full browser <-> server paste flow.
  function shouldStopKeydownForPaste(e) {
    return Boolean(
      (e.ctrlKey || e.metaKey) &&
        !e.altKey &&
        (e.code === "KeyV" || e.key === "v" || e.key === "V"),
    );
  }

  // Hand the plain text from the browser's "paste" event to the WASM client,
  // which pastes it into the focused text field. Spectators do not control
  // the UI, so their pastes are ignored.
  function handlePasteEvent(e, mod) {
    if (mod && mod.isSpectator) return false;
    const text = e.clipboardData && e.clipboardData.getData("text/plain");
    if (text && mod && mod.onBrowserPaste) {
      e.preventDefault();
      mod.onBrowserPaste(text);
      return true;
    }
    return false;
  }

  // Encodes one file for the /drop WebSocket:
  //   [u32 path length, little-endian][relative path utf-8][file bytes]
  function encodeDropFrame(path, bytes) {
    const name = new TextEncoder().encode(path);
    const frame = new Uint8Array(4 + name.length + bytes.length);
    new DataView(frame.buffer).setUint32(0, name.length, true);
    frame.set(name, 4);
    frame.set(bytes, 4 + name.length);
    return frame;
  }

  // Checks whether every dropped file fits inside the server's per-message
  // WebSocket frame limit (including the 4-byte length prefix and UTF-8 path).
  // Returns the first oversized file entry, or null if all fit.
  function findOversizedDropFile(files, maxBytes = MAX_DROP_FILE_BYTES) {
    const encoder = new TextEncoder();
    for (const entry of files) {
      const framedSize =
        4 + encoder.encode(entry.path).length + entry.file.size;
      if (framedSize > maxBytes) {
        return entry;
      }
    }
    return null;
  }

  // Initializes the browser page: sets window.Module and window.reloadModel
  // before web_client.js loads and attaches viewport, touch, clipboard, and
  // drag-and-drop handlers.
  function initWebViewerPage() {
    const isMemoryConstrained = isMemoryConstrainedDevice();

    // Clear the one-shot fast-retry flag set by the session-full page so a
    // future reload by an active tab gets the fast retry again.
    try {
      sessionStorage.removeItem("mjwv_busy_retried");
    } catch (e) {}

    const loader = createModelLoader({
      isMemoryConstrained: isMemoryConstrained,
    });
    window.reloadModel = loader.reloadModel;

    const canvas = document.getElementById("canvas");
    // Suppress iOS Safari's proprietary GestureEvent page zoom and pinch
    // browser zoom even when CSS touch-action is bypassed.
    const preventBrowserZoom = (e) => e.preventDefault();
    canvas.addEventListener("gesturestart", preventBrowserZoom, {
      passive: false,
    });
    canvas.addEventListener("gesturechange", preventBrowserZoom, {
      passive: false,
    });
    canvas.addEventListener("gestureend", preventBrowserZoom, {
      passive: false,
    });
    canvas.addEventListener(
      "touchmove",
      (e) => {
        if (e.touches.length > 1) e.preventDefault();
      },
      { passive: false },
    );

    const mod = {
      wasmMemory: createWasmMemory(isMemoryConstrained),
      canvas: canvas,
      locateFile: locateWasmFile,
      onPrefetchHint: loader.onPrefetchHint,
      onRuntimeInitialized: async () => {
        const { failedAssets } = await loadRequiredAssets({
          assetNames: FILAMENT_ASSETS,
          registerAsset: (name, bytes) =>
            window.Module.registerAsset(name, bytes),
        });
        if (failedAssets.length > 0) {
          const msg = `Failed to load required assets (${failedAssets.join(", ")}). Please check server runfiles or connection and reload.`;
          console.error(msg);
          const errDiv = document.createElement("div");
          errDiv.style.cssText =
            "position:absolute;top:20px;left:20px;right:20px;padding:16px;background:#7a1a1a;color:#fff;font-family:sans-serif;font-size:14px;border-radius:8px;z-index:9999;box-shadow:0 4px 12px rgba(0,0,0,0.5);";
          errDiv.textContent = msg;
          document.body.appendChild(errDiv);
          return;
        }
        window.Module.startApp();
      },
    };
    window.Module = mod;

    const fitCanvas = createCanvasFitter({ canvas: canvas, win: window });
    window.fitCanvas = fitCanvas;
    const invokeFitCanvas = (e) => window.fitCanvas(e);
    window.fitCanvas();
    window.addEventListener("resize", invokeFitCanvas);
    window.visualViewport?.addEventListener("resize", invokeFitCanvas);
    window.visualViewport?.addEventListener("scroll", invokeFitCanvas);

    const { syncActiveTouches, cancelActiveTouches } = createTouchCanceler({
      canvas: canvas,
    });
    for (const type of [
      "touchstart",
      "touchmove",
      "touchend",
      "touchcancel",
    ]) {
      canvas.addEventListener(type, syncActiveTouches, {
        capture: true,
        passive: true,
      });
    }
    window.addEventListener("blur", cancelActiveTouches);
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) cancelActiveTouches();
    });

    // Release the WebGL context on pagehide so Chrome's GPU process
    // immediately frees VRAM across page reloads instead of retaining
    // detached contexts until V8 garbage-collects the old document.
    window.addEventListener("pagehide", () => {
      cancelActiveTouches();
      const gl = canvas.getContext("webgl2") || canvas.getContext("webgl");
      gl?.getExtension("WEBGL_lose_context")?.loseContext();
    });

    window.addEventListener(
      "keydown",
      (e) => {
        if (shouldStopKeydownForPaste(e)) {
          e.stopImmediatePropagation();
        }
      },
      true,
    );

    window.addEventListener("paste", (e) => {
      handlePasteEvent(e, window.Module);
    });

    // Drag & drop: upload dropped model files to the viewer over the /drop
    // WebSocket. Folders are walked recursively so models with separate asset
    // files work; the viewer picks the root model file (see
    // web_viewer._pick_drop_root). Loading a model changes the session for
    // everyone, so only the controller may drop; the server rejects drops from
    // other pages and the spectator check below just skips the pointless upload.
    window.addEventListener("dragover", (e) => e.preventDefault());
    window.addEventListener("drop", async (e) => {
      e.preventDefault();
      if (window.Module && window.Module.isSpectator) {
        console.warn(
          "Model drop ignored: only the controlling page can load models.",
        );
        return;
      }
      // Capture entries synchronously: DataTransferItems are invalidated
      // as soon as this handler awaits.
      const items = e.dataTransfer ? [...e.dataTransfer.items] : [];
      const entries = items
        .map((i) => i.webkitGetAsEntry && i.webkitGetAsEntry())
        .filter(Boolean);
      const files = []; // {path, file}
      async function walk(entry, prefix) {
        if (entry.isFile) {
          const file = await new Promise((ok, err) => entry.file(ok, err));
          files.push({ path: prefix + entry.name, file });
        } else if (entry.isDirectory) {
          const reader = entry.createReader();
          for (;;) {
            // readEntries returns batches (<=100); loop until empty.
            const batch = await new Promise((ok, err) =>
              reader.readEntries(ok, err),
            );
            if (!batch.length) break;
            for (const child of batch) {
              await walk(child, prefix + entry.name + "/");
            }
          }
        }
      }
      for (const entry of entries) await walk(entry, "");
      if (!files.length) return;
      // The server limits each WebSocket message size. If any file exceeds the
      // limit, the server closes the connection with WS_CLOSE_MESSAGE_TOO_BIG
      // mid-upload and the entire drop is discarded. Check client-side first
      // to give a clear message, not a silent failure.
      const tooBig = findOversizedDropFile(files, MAX_DROP_FILE_BYTES);
      if (tooBig) {
        console.warn(
          `Model drop rejected: "${tooBig.path}" exceeds the ` +
            `${MAX_DROP_FILE_BYTES / (1024 * 1024)} MiB upload limit.`,
        );
        return;
      }
      const frames = [];
      for (const { path, file } of files) {
        const bytes = new Uint8Array(await file.arrayBuffer());
        frames.push(encodeDropFrame(path, bytes));
      }
      const proto = location.protocol === "https:" ? "wss://" : "ws://";
      // The session id tells the server which page is dropping; it only
      // accepts drops from the controller.
      const sid = (window.Module && window.Module.session_id) || "";
      const dropUrl =
        proto + location.host + "/drop?sid=" + encodeURIComponent(sid);
      const ws = new WebSocket(dropUrl);
      ws.binaryType = "arraybuffer";
      ws.onopen = () => {
        for (const frame of frames) ws.send(frame);
        ws.send(new Uint8Array(0)); // End marker; the server closes.
      };
      ws.onclose = (ev) => {
        if (ev.code === WS_CLOSE_NOT_CONTROLLER) {
          console.warn(
            "Model drop rejected: only the controlling page can load models.",
          );
        } else if (ev.code === WS_CLOSE_MESSAGE_TOO_BIG) {
          console.warn(
            "Model drop rejected: a file exceeded the server's size limit.",
          );
        }
      };
    });
  }

  // Copies a rectangle of the WebGL canvas synchronously (while the current
  // frame's drawing buffer is still intact), strips alpha, compresses with zlib
  // when supported, and invokes `mod.onScreenshotCaptured` once. The server
  // reorders completed images by request ID, so no client-side queue is needed.
  // Returns a Promise that settles after delivery so callers/tests can await it.
  function captureCanvasScreenshot(
    mod,
    sx,
    sy,
    sw,
    sh,
    maxDim,
    generation,
    requestId,
    includeUi,
    simTime,
    deps = {},
  ) {
    const {
      createCanvas = () => document.createElement("canvas"),
      CompressionStreamCtor =
        typeof CompressionStream !== "undefined" ? CompressionStream : undefined,
      BlobCtor = typeof Blob !== "undefined" ? Blob : undefined,
      ResponseCtor = typeof Response !== "undefined" ? Response : undefined,
      TextEncoderCtor =
        typeof TextEncoder !== "undefined" ? TextEncoder : undefined,
      log = console,
    } = deps;
    let delivered = false;
    const deliver = (w, h, compressed, bytes) => {
      if (delivered) return;
      delivered = true;
      if (mod && mod.onScreenshotCaptured) {
        mod.onScreenshotCaptured(
          generation >>> 0,
          requestId >>> 0,
          w >>> 0,
          h >>> 0,
          Boolean(includeUi),
          Boolean(compressed),
          simTime,
          bytes,
        );
      }
    };
    const deliverError = (message) => {
      const bytes = TextEncoderCtor
        ? new TextEncoderCtor().encode(message)
        : new Uint8Array(0);
      deliver(0, 0, false, bytes);
    };
    try {
      const src = mod && mod.canvas;
      if (!src || sw <= 0 || sh <= 0) {
        deliverError("Browser canvas is unavailable or empty.");
        return Promise.resolve();
      }
      const scale = Math.min(1, maxDim / Math.max(sw, sh));
      const dstW = Math.max(1, Math.round(sw * scale));
      const dstH = Math.max(1, Math.round(sh * scale));
      let off = mod._screenshotCanvas;
      if (!off) {
        off = createCanvas();
        mod._screenshotCanvas = off;
      }
      if (off.width !== dstW || off.height !== dstH) {
        off.width = dstW;
        off.height = dstH;
      }
      const ctx = off.getContext("2d", { willReadFrequently: true });
      if (!ctx) {
        deliverError("Browser could not create a 2D canvas context.");
        return Promise.resolve();
      }
      ctx.fillStyle = "#000";
      ctx.fillRect(0, 0, dstW, dstH);
      ctx.drawImage(src, sx, sy, sw, sh, 0, 0, dstW, dstH);
      const rgba = ctx.getImageData(0, 0, dstW, dstH).data;
      const pixelCount = dstW * dstH;
      const rgb = new Uint8Array(pixelCount * 3);
      for (let i = 0, j = 0; i < pixelCount; i++, j += 3) {
        const k = i * 4;
        rgb[j] = rgba[k];
        rgb[j + 1] = rgba[k + 1];
        rgb[j + 2] = rgba[k + 2];
      }
      if (CompressionStreamCtor && BlobCtor && ResponseCtor) {
        try {
          return new ResponseCtor(
            new BlobCtor([rgb])
              .stream()
              .pipeThrough(new CompressionStreamCtor("deflate")),
          )
            .arrayBuffer()
            .then(
              (buf) => deliver(dstW, dstH, true, new Uint8Array(buf)),
              () => deliver(dstW, dstH, false, rgb),
            )
            .catch((e) => {
              log.warn("[screenshot] delivery failed:", e);
              deliverError("Browser failed to deliver screenshot.");
            });
        } catch (e) {
          // Fall through to uncompressed RGB.
        }
      }
      deliver(dstW, dstH, false, rgb);
    } catch (e) {
      log.warn("[screenshot] capture failed:", e);
      deliverError("Browser failed to capture canvas.");
    }
    return Promise.resolve();
  }

  return {
    WS_CLOSE_POLICY_VIOLATION,
    WS_CLOSE_MESSAGE_TOO_BIG,
    WS_CLOSE_CONTROLLER_TAKEN,
    WS_CLOSE_SESSION_FULL,
    WS_CLOSE_INACTIVE,
    WS_CLOSE_NOT_CONTROLLER,
    MODEL_CHUNK_MIN_BYTES,
    MODEL_CHUNK_MAX_BYTES,
    MAX_DROP_FILE_BYTES,
    FILAMENT_ASSETS,
    isMemoryConstrainedDevice,
    createWasmMemory,
    buildModelUrl,
    computeModelChunks,
    createModelLoader,
    findPreloadedFiles,
    loadRequiredAssets,
    locateWasmFile,
    getWsBaseUrl,
    getOrCreateSessionId,
    readStorage,
    writeStorage,
    getUrlParam,
    createCanvasFitter,
    createTouchCanceler,
    shouldStopKeydownForPaste,
    handlePasteEvent,
    encodeDropFrame,
    findOversizedDropFile,
    captureCanvasScreenshot,
    initWebViewerPage,
  };
});
