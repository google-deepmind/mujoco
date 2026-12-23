// Copyright 2024 DeepMind Technologies Limited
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

#include <deque>
#include <optional>

#include "private.h"
#include "raw.h"
#include "structs.h"
#include <pybind11/cast.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

namespace py = ::pybind11;

namespace mujoco::python {

template <typename T>
class MjsElementRef {
 public:
  MjsElementRef() : ptr_(nullptr), element_(nullptr) {}
  explicit MjsElementRef(T* ptr) : ptr_(ptr), element_(GetElement(ptr)) {
    if (element_) {
      _mjPRIVATE_addRefElement(element_);
    }
  }
  MjsElementRef(const MjsElementRef& other)
      : ptr_(other.ptr_), element_(other.element_) {
    if (element_) {
      _mjPRIVATE_addRefElement(element_);
    }
  }
  MjsElementRef(MjsElementRef&& other) noexcept
      : ptr_(other.ptr_), element_(other.element_) {
    other.ptr_ = nullptr;
    other.element_ = nullptr;
  }
  MjsElementRef& operator=(const MjsElementRef& other) {
    if (this != &other) {
      if (other.element_) {
        _mjPRIVATE_addRefElement(other.element_);
      }
      if (element_) {
        _mjPRIVATE_releaseElement(element_);
      }
      ptr_ = other.ptr_;
      element_ = other.element_;
    }
    return *this;
  }
  MjsElementRef& operator=(MjsElementRef&& other) noexcept {
    if (this != &other) {
      if (element_) {
        _mjPRIVATE_releaseElement(element_);
      }
      ptr_ = other.ptr_;
      element_ = other.element_;
      other.ptr_ = nullptr;
      other.element_ = nullptr;
    }
    return *this;
  }
  ~MjsElementRef() {
    if (element_) {
      _mjPRIVATE_releaseElement(element_);
    }
  }
  T* get() const { return ptr_; }

 private:
  static raw::MjsElement* GetElement(raw::MjsElement* ptr) { return ptr; }
  template <typename U>
  static raw::MjsElement* GetElement(U* ptr) {
    return ptr ? ptr->element : nullptr;
  }

  T* ptr_;
  raw::MjsElement* element_;
};

// Owns a temporary mjVFS together with the pinned Python buffers mounted in it.
struct ScopedAssetsVfs {
  ScopedAssetsVfs() = default;
  ScopedAssetsVfs(const ScopedAssetsVfs&) = delete;
  ScopedAssetsVfs& operator=(const ScopedAssetsVfs&) = delete;
  ScopedAssetsVfs(ScopedAssetsVfs&&) = delete;
  ScopedAssetsVfs& operator=(ScopedAssetsVfs&&) = delete;
  ~ScopedAssetsVfs() { Reset(); }

  void Reset() noexcept {
    if (vfs.has_value()) {
      mj_deleteVFS(&*vfs);
      vfs.reset();
    }
    buffers.clear();
  }

  // `buffers` must outlive `vfs` (deleted first in Reset()).
  std::deque<_impl::ScopedBuffer> buffers;
  std::optional<mjVFS> vfs;
};

struct MjSpec {
  MjSpec();
  MjSpec(raw::MjSpec* ptr, const py::dict& assets_ = {});

  // copy constructor and assignment
  MjSpec(const MjSpec& other);
  MjSpec& operator=(const MjSpec& other);

  // move constructor and move assignment
  MjSpec(MjSpec&& other);
  MjSpec& operator=(MjSpec&& other);
  ~MjSpec();

  raw::MjModel* Compile(mjVFS* vfs = nullptr);

  // Makes the inertial which compilation infers for a body part of the spec.
  void AdoptInertial(raw::MjsBody* body, mjVFS* vfs = nullptr);

  // Fuses the static bodies of the spec with their parents, returns the number
  // fused.
  int FuseStatic(mjVFS* vfs = nullptr);

  // Discards the visual elements of the spec, returns the number discarded.
  int DiscardVisual(mjVFS* vfs = nullptr);

  // Merges the duplicate textures and meshes of the spec, returns the number
  // merged.
  int DedupAssets();

  // Returns the VFS which the assets of the spec are read from: the one given,
  // or local_vfs filled with `assets`, which must outlive the VFS usage.
  mjVFS* AssetsVfs(mjVFS* vfs, ScopedAssetsVfs& local_vfs);

  raw::MjSpec* ptr;
  py::dict assets;
  bool override_assets = true;
  MjSpec* parent = nullptr;
};
}  // namespace mujoco::python

PYBIND11_DECLARE_HOLDER_TYPE(T, mujoco::python::MjsElementRef<T>, true);
