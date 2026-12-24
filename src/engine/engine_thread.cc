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

#include "engine/engine_thread.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include "engine/engine_memory.h"

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#include <immintrin.h>
static inline void CpuPause() { _mm_pause(); }
#elif defined(_MSC_VER) && (defined(_M_ARM) || defined(_M_ARM64))
#include <intrin.h>
static inline void CpuPause() { __yield(); }
#elif defined(__aarch64__) || defined(__arm__)
static inline void CpuPause() { __asm__ __volatile__("yield" ::: "memory"); }
#else
static inline void CpuPause() {}
#endif

// context for thread pool stored on mjData
class ThreadPoolContext {
 public:
  explicit ThreadPoolContext(int nthread)
      : slots_(nthread + 1), stacks_(nthread + 1), threads_(nthread) {
    for (int i = 0; i < nthread; i++) {
      threads_[i] = std::thread(&ThreadPoolContext::Worker, this, i + 1);
    }
  }

  // non-copyable, non-movable
  ThreadPoolContext(const ThreadPoolContext&) = delete;
  ThreadPoolContext& operator=(const ThreadPoolContext&) = delete;

  ~ThreadPoolContext() {
    epoch_.store(kStopEpoch, std::memory_order_seq_cst);
    WakeWorkers(static_cast<int>(slots_.size()));
    for (auto& thread : threads_) {
      if (thread.joinable()) {
        thread.join();
      }
    }
  }

  // dispatch tasks to min(ntask, nworker) threads including the main thread
  void Dispatch(const mjModel* model, mjData* data, mjTaskFunc func, void* arg,
                int ntask, bool thread_stacks) {
    if (ntask <= 0) {
      return;
    }

    int nworker = static_cast<int>(slots_.size());
    int nactive = std::min(ntask, nworker);

    func_ = func;
    model_ = model;
    data_ = data;
    arg_ = arg;
    thread_stacks_ = thread_stacks;
    if (thread_stacks) {
      for (mjThreadStack& stack : stacks_) {
        stack = {data, 0, 0, 0, 0, 0};
      }
    }

    // partition [0, ntask) into contiguous slices for active participants only
    int base = ntask / nactive;
    int rem = ntask % nactive;
    int start = 0;
    for (int k = 0; k < nactive; k++) {
      int end = start + base + (k < rem ? 1 : 0);
      slots_[k].cursor.store(start, std::memory_order_relaxed);
      slots_[k].end.store(end, std::memory_order_relaxed);
      start = end;
    }

    // seq_cst pairs with Worker's sleeping.store(1) + epoch_.load() to prevent lost wakeups
    epoch_.store(NextEpoch(nactive), std::memory_order_seq_cst);

    // wake only participating workers that are parked; leave workers >= nactive asleep
    WakeWorkers(nactive);

    // process tasks on main thread and steal any unclaimed work across the active ring
    RunTasks(0, nactive);

    // all tasks are claimed; close the batch so delayed or preempted workers skip
    // without stalling Dispatch return
    epoch_.store(NextEpoch(0), std::memory_order_seq_cst);

    // wait only for workers that actually entered this batch (busy != 0)
    for (int t = 1; t < nactive; t++) {
      WorkerSlot& slot = slots_[t];
      if (slot.busy.load(std::memory_order_seq_cst) == 0) {
        continue;
      }
      while (slot.busy.load(std::memory_order_acquire) != 0) {
        // hint to avoid branch misprediction overhead and yield hyperthread resources
        CpuPause();
      }
    }
  }

  int ThreadCount() const { return static_cast<int>(threads_.size()); }

 private:
  // pack batch generation (upper 40 bits) and participant count (lower 24 bits)
  static constexpr int kPartBits = 24;
  static constexpr uint64_t kStopEpoch = ~uint64_t{0};

  // per-worker task slice and parking state, realigned to one cache line to avoid false sharing
  struct alignas(64) WorkerSlot {
    std::atomic<int> cursor{0};
    std::atomic<int> end{0};
    std::atomic<int> busy{0};
    std::atomic<int> sleeping{0};
    std::atomic<uint32_t> wake{0};
  };
  static_assert(sizeof(WorkerSlot) == 64, "WorkerSlot must be one cache line");

  // wake parked workers in [1, nactive) using each slot's futex
  void WakeWorkers(int nactive) {
    for (int t = 1; t < nactive; t++) {
      if (slots_[t].sleeping.load(std::memory_order_seq_cst)) {
        slots_[t].wake.fetch_add(1, std::memory_order_release);
        slots_[t].wake.notify_one();
      }
    }
  }

  // advance batch generation, skipping 0 (initial epoch) and kGenMask (kStopEpoch)
  uint64_t NextEpoch(int nactive) {
    static constexpr uint64_t kGenMask = (uint64_t{1} << (64 - kPartBits)) - 1;
    gen_ = (gen_ + 1) & kGenMask;
    if (gen_ == 0 || gen_ == kGenMask) {
      gen_ = 1;
    }
    return (gen_ << kPartBits) | static_cast<uint64_t>(nactive);
  }

  // extract participant count from packed epoch
  static int ActiveCount(uint64_t epoch) {
    static constexpr uint64_t kPartMask = (uint64_t{1} << kPartBits) - 1;
    return static_cast<int>(epoch & kPartMask);
  }

  // claim own home slice first, then steal around the active participant ring
  void RunTasks(int threadId, int nactive) {
    mjThreadStack* prev_stack = nullptr;
    if (thread_stacks_) {
      prev_stack = mj_bindThreadStack(&stacks_[threadId]);
    }
    for (int d = 0; d < nactive; d++) {
      WorkerSlot& slot = slots_[(threadId + d) % nactive];
      int end = slot.end.load(std::memory_order_relaxed);
      while (slot.cursor.load(std::memory_order_relaxed) < end) {
        int taskId = slot.cursor.fetch_add(1, std::memory_order_relaxed);
        if (taskId >= end) {
          break;
        }
        func_(model_, data_, arg_, threadId, taskId);
      }
    }
    if (thread_stacks_) {
      mj_bindThreadStack(prev_stack);
    }
  }

  // worker loop for each worker thread
  void Worker(int threadId) {
    WorkerSlot& slot = slots_[threadId];
    uint64_t seen = 0;

    while (true) {
      uint64_t e = epoch_.load(std::memory_order_acquire);
      if (e == kStopEpoch) {
        return;
      }

      if (e != seen) {
        seen = e;
        int nactive = ActiveCount(e);
        if (threadId < nactive) {
          // seq_cst store-load ordering with Dispatch's close + busy.load() prevents
          // running a closed batch
          slot.busy.store(1, std::memory_order_seq_cst);
          if (epoch_.load(std::memory_order_seq_cst) == e) {
            RunTasks(threadId, nactive);
          }
          slot.busy.store(0, std::memory_order_release);
        }
        continue;
      }

      // park on this worker's futex until Dispatch activates it or the pool halts
      uint32_t w = slot.wake.load(std::memory_order_acquire);
      slot.sleeping.store(1, std::memory_order_seq_cst);
      e = epoch_.load(std::memory_order_seq_cst);
      if (e == kStopEpoch) {
        slot.sleeping.store(0, std::memory_order_relaxed);
        return;
      }
      if (e != seen) {
        int nactive = ActiveCount(e);
        if (threadId < nactive) {
          slot.sleeping.store(0, std::memory_order_relaxed);
          continue;
        }
        seen = e;
      }
      slot.wake.wait(w, std::memory_order_acquire);
      slot.sleeping.store(0, std::memory_order_relaxed);
    }
  }

  // arguments for the current batch set by Dispatch
  const mjModel* model_ = nullptr;
  mjData* data_ = nullptr;
  mjTaskFunc func_ = nullptr;
  void* arg_ = nullptr;
  bool thread_stacks_ = false;

  // calling-thread batch generation counter
  uint64_t gen_ = 0;

  // per-worker task slices and parking state
  std::vector<WorkerSlot> slots_;

  // per-thread stacks, reused by the tasks each thread runs
  std::vector<mjThreadStack> stacks_;

  // packed (gen << kPartBits) | nactive; nactive == 0 is closed/idle, kStopEpoch halts workers
  alignas(64) std::atomic<uint64_t> epoch_{0};

  std::vector<std::thread> threads_;
};


// create a thread pool with nthread threads
void mju_threadpool(mjData* d, int nthread) {
  if (d->threadpool) {
    ThreadPoolContext* ctx =
        reinterpret_cast<ThreadPoolContext*>(d->threadpool);
    // same size, nothing to do
    if (nthread == ctx->ThreadCount()) {
        return;
    }
    delete ctx;
    d->threadpool = 0;  // null out in case nthread == 0
  }

  if (nthread >= 1) {
    d->threadpool = reinterpret_cast<uintptr_t>(new ThreadPoolContext(nthread));
  }
}


// internal helper for mju_dispatch: dispatch ntask tasks to an active thread pool
void mju_dispatchPool(const mjModel* m, mjData* d, mjTaskFunc func, void* arg,
                      int ntask) {
  ThreadPoolContext& ctx = *reinterpret_cast<ThreadPoolContext*>(d->threadpool);

  // lock mjData and mark stack frame, memory will be freed after thread completion;
  // each thread allocates in chunks of this frame that its later tasks reuse
  bool acquired_lock = !d->threadlock;
  if (acquired_lock) {
    mj_markStack(d);
    d->threadlock = true;
  }

  ctx.Dispatch(m, d, func, arg, ntask, acquired_lock);

  if (acquired_lock) {
    // update max usage statistics
    d->maxuse_stack = mjMAX(d->maxuse_stack, d->pstack);
    d->maxuse_arena = mjMAX(d->maxuse_arena, d->pstack + d->parena);

    // unlock mjData and free stack used during worker execution
    d->threadlock = false;
    mj_freeStack(d);
  }
}


// internal helper for mju_numThread: return total threads in an active thread pool
int mju_numThreadPool(uintptr_t threadpool) {
  ThreadPoolContext& ctx = *reinterpret_cast<ThreadPoolContext*>(threadpool);
  return ctx.ThreadCount() + 1;
}
