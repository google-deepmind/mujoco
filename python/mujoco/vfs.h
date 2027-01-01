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

#ifndef MUJOCO_PYTHON_VFS_H_
#define MUJOCO_PYTHON_VFS_H_

#include <atomic>
#include <memory>
#include <mutex>
#include <utility>

#include <mujoco/mujoco.h>

namespace mujoco::python {

// Node retired from a VFS unmount callback so callers can run teardown (such as
// Py_DECREF) outside VFS::mutex_ and after re-attaching a Python thread state.
struct RetiredVfsNode {
  RetiredVfsNode* next = nullptr;
  void (*destroy)(RetiredVfsNode*, bool acquire_gil) = nullptr;
};

// Lock-free MPSC/MPMC stack drained only as a whole (no individual pop, so no
// ABA on Push). Push never acquires locks or touches Python state.
class RetiredVfsQueue {
 public:
  ~RetiredVfsQueue() { Drain(/*acquire_gil=*/true); }

  void Push(RetiredVfsNode* node) noexcept {
    RetiredVfsNode* head = head_.load(std::memory_order_relaxed);
    do {
      node->next = head;
    } while (!head_.compare_exchange_weak(
        head, node, std::memory_order_release, std::memory_order_relaxed));
  }

  void Drain(bool acquire_gil = false) noexcept {
    RetiredVfsNode* node = head_.exchange(nullptr, std::memory_order_acq_rel);
    while (node != nullptr) {
      RetiredVfsNode* next = node->next;
      node->destroy(node, acquire_gil);
      node = next;
    }
  }

 private:
  std::atomic<RetiredVfsNode*> head_{nullptr};
};

class MjVfs {
 public:
  MjVfs()
      : retired_(std::make_shared<RetiredVfsQueue>()),
        vfs_(new mjVFS{}, VfsDeleter{}) {
    mj_defaultVFS(vfs_.get());
  }

  void Close() {
    std::shared_ptr<mjVFS> doomed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      doomed = std::move(vfs_);
    }
    // Destroy outside `mutex_` so VFS::mutex_ is never taken under `mutex_`.
  }

  // Keeps an open mjVFS alive for an attached (GIL-held) binding call and
  // drains nodes retired while it ran (for example from a deferred unmount or
  // from dropping the last handle after a concurrent close) on destruction.
  class Lease {
   public:
    Lease() = default;
    Lease(std::shared_ptr<RetiredVfsQueue> retired, std::shared_ptr<mjVFS> vfs)
        : retired_(std::move(retired)), vfs_(std::move(vfs)) {}
    Lease(const Lease&) = delete;
    Lease& operator=(const Lease&) = delete;
    Lease(Lease&& other) noexcept
        : retired_(std::move(other.retired_)), vfs_(std::move(other.vfs_)) {}
    Lease& operator=(Lease&& other) noexcept {
      if (this != &other) {
        Reset();
        retired_ = std::move(other.retired_);
        vfs_ = std::move(other.vfs_);
      }
      return *this;
    }
    ~Lease() { Reset(); }

    void Reset() noexcept {
      vfs_.reset();
      if (retired_) {
        retired_->Drain(/*acquire_gil=*/false);
        retired_.reset();
      }
    }

    // Releases the mjVFS handle without draining `retired_`; safe to call
    // detached (drain still runs on Reset() or ~Lease() once re-attached).
    void ReleaseVfs() noexcept { vfs_.reset(); }

    mjVFS* get() const noexcept { return vfs_.get(); }
    explicit operator bool() const noexcept { return vfs_ != nullptr; }

   private:
    std::shared_ptr<RetiredVfsQueue> retired_;
    std::shared_ptr<mjVFS> vfs_;
  };

  Lease AcquireLease() const {
    std::shared_ptr<mjVFS> handle = Acquire();
    if (!handle) {
      return {};
    }
    return Lease(retired_, std::move(handle));
  }

  void DrainRetired() noexcept {
    if (retired_) {
      retired_->Drain(/*acquire_gil=*/false);
    }
  }

  const std::shared_ptr<RetiredVfsQueue>& retired() const { return retired_; }

  bool is_open() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return vfs_ != nullptr;
  }

 private:
  std::shared_ptr<mjVFS> Acquire() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return vfs_;
  }

  struct VfsDeleter {
    void operator()(mjVFS* vfs) const {
      mj_deleteVFS(vfs);
      delete vfs;
    }
  };
  // Declared before `vfs_` so ~MjVfs() unmounts and pushes retired nodes before
  // draining them outside VFS::mutex_.
  std::shared_ptr<RetiredVfsQueue> retired_;
  mutable std::mutex mutex_;
  std::shared_ptr<mjVFS> vfs_;
};

}  // namespace mujoco::python

#endif  // MUJOCO_PYTHON_VFS_H_
