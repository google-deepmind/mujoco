// Copyright 2022 DeepMind Technologies Limited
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

#ifndef MUJOCO_PYTHON_INDEXERS_H_
#define MUJOCO_PYTHON_INDEXERS_H_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <mujoco/mjxmacro.h>
#include "indexer_xmacro.h"
#include "raw.h"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

namespace mujoco::python {
class NameToID {
 public:
  using value_type = std::pair<std::string, int>;
  using const_iterator = std::vector<value_type>::const_iterator;

  NameToID() = default;
  explicit NameToID(std::vector<value_type> entries)
      : entries_(std::move(entries)) {
    // Preserve first-entry semantics if duplicate names ever appear.
    std::stable_sort(entries_.begin(), entries_.end(),
                     [](const value_type& a, const value_type& b) {
                       return a.first < b.first;
                     });
    entries_.erase(std::unique(entries_.begin(), entries_.end(),
                               [](const value_type& a, const value_type& b) {
                                 return a.first == b.first;
                               }),
                   entries_.end());
  }

  const_iterator find(std::string_view key) const {
    auto it = std::lower_bound(
        entries_.begin(), entries_.end(), key,
        [](const value_type& entry, std::string_view k) {
          return std::string_view(entry.first) < k;
        });
    if (it != entries_.end() && std::string_view(it->first) == key) {
      return it;
    }
    return entries_.end();
  }

  const_iterator begin() const { return entries_.begin(); }
  const_iterator end() const { return entries_.end(); }
  std::size_t size() const { return entries_.size(); }
  bool empty() const { return entries_.empty(); }

 private:
  std::vector<value_type> entries_;
};
using IDToName = std::vector<std::string>;

// Write-once owning PyObject* cache with wait-free reads and lock-free CAS
// initialization (never holds a mutex across Python allocations or decrefs).
struct CachedPyObject {
 public:
  CachedPyObject() = default;
  ~CachedPyObject() {
    PyObject* p = ptr_.load(std::memory_order_relaxed);
    Py_XDECREF(p);
  }
  CachedPyObject(const CachedPyObject&) = delete;
  CachedPyObject& operator=(const CachedPyObject&) = delete;

  PyObject* load_acquire() const noexcept {
    return ptr_.load(std::memory_order_acquire);
  }

  template <typename MakeFn>
  pybind11::object GetOrCreate(MakeFn&& make) {
    PyObject* p = ptr_.load(std::memory_order_acquire);
    if (p != nullptr) {
      return pybind11::reinterpret_borrow<pybind11::object>(p);
    }
    pybind11::object created = make();
    PyObject* desired = created.ptr();
    if (desired == nullptr) {
      if (PyErr_Occurred()) {
        throw pybind11::error_already_set();
      }
      throw pybind11::cast_error("CachedPyObject factory returned null.");
    }
    Py_INCREF(desired);
    PyObject* expected = nullptr;
    if (ptr_.compare_exchange_strong(expected, desired,
                                     std::memory_order_release,
                                     std::memory_order_acquire)) {
      return created;
    }
    // Lost the race: drop the slot's extra ref outside any lock and return the
    // winning object so Python identity (`is`) holds across racing threads.
    Py_DECREF(desired);
    return pybind11::reinterpret_borrow<pybind11::object>(expected);
  }

  // Only valid on an uncontended slot; takes ownership of `owned`.
  void StoreOwnedUncontended(pybind11::object owned) noexcept {
    Py_XDECREF(ptr_.exchange(owned.release().ptr(), std::memory_order_relaxed));
  }

 private:
  std::atomic<PyObject*> ptr_{nullptr};
};

// Returns a cached py::object while preserving T's pybind11 stub/docstring type
// and bypassing instance-map lookup and keep_alive bookkeeping.
template <typename T>
struct TypedPyObject {
  pybind11::object obj;
};

struct NameToIDMappings {
  explicit NameToIDMappings(const raw::MjModel& m);

  NameToID body;
  NameToID jnt;
  NameToID geom;
  NameToID site;
  NameToID cam;
  NameToID light;
  NameToID mesh;
  NameToID skin;
  NameToID hfield;
  NameToID tex;
  NameToID mat;
  NameToID pair;
  NameToID exclude;
  NameToID eq;
  NameToID tendon;
  NameToID actuator;
  NameToID sensor;
  NameToID numeric;
  NameToID text;
  NameToID tuple;
  NameToID key;
};

struct IDToNameMappings {
  explicit IDToNameMappings(const raw::MjModel& m);

  IDToName body;
  IDToName jnt;
  IDToName geom;
  IDToName site;
  IDToName cam;
  IDToName light;
  IDToName mesh;
  IDToName skin;
  IDToName hfield;
  IDToName tex;
  IDToName mat;
  IDToName pair;
  IDToName exclude;
  IDToName eq;
  IDToName tendon;
  IDToName actuator;
  IDToName sensor;
  IDToName numeric;
  IDToName text;
  IDToName tuple;
  IDToName key;
};


// Base class for a collection of NumPy views into mjModel fields associated
// with the same "entity" (for example, fields corresponding to a particular
// geom, or a particular joint).
class MjModelGroupedViewsBase {
 public:
  MjModelGroupedViewsBase(int index, std::string_view name, raw::MjModel* m,
                          pybind11::handle owner)
      : index_(index),
        name_(name),
        m_(m),
        owner_(pybind11::reinterpret_borrow<pybind11::object>(owner)) {}

  int index() const { return index_; }
  const std::string& name() const { return name_; }
  raw::MjModel* ptr() { return m_; }

 protected:
  int index_;
  std::string name_;
  raw::MjModel* m_;
  pybind11::object owner_;
};

#define XGROUP(MjModelGroupedViews, field, nfield, FIELD_XMACROS) \
  class MjModelGroupedViews : public MjModelGroupedViewsBase {    \
   public:                                                        \
    using MjModelGroupedViewsBase::MjModelGroupedViewsBase;       \
    FIELD_XMACROS                                                 \
  };

// Lazily instantiate a NumPy array view object when accessed from Python, but
// cache it once made so that we can return the same one if requested again.
#define X(type, prefix, var, dim0, dim1) \
  pybind11::array_t<type> var();         \
  CachedPyObject var##_;

MJMODEL_VIEW_GROUPS

#undef XGROUP
#undef X

// A class for accessing fields corresponding to a single mjModel "entity"
// (e.g. a particular geom or joint) either by name or by ID.
class MjModelIndexer {
 public:
  MjModelIndexer(raw::MjModel* m, pybind11::handle owner);

#define XGROUP(MjModelGroupedViews, field, nfield, FIELD_XMACROS)   \
  TypedPyObject<MjModelGroupedViews> field(int i);                  \
  TypedPyObject<MjModelGroupedViews> field##_by_name(               \
      std::string_view name);

  MJMODEL_VIEW_GROUPS
#undef XGROUP

 private:
  raw::MjModel* m_;
  pybind11::handle owner_;
  NameToIDMappings name_to_id_;
  IDToNameMappings id_to_name_;

  // Lazily instantiate a grouped views object when accessed from Python, but
  // cache it once made so that we can return the same one if requested again.
#define XGROUP(MjModelGroupedViews, field, nfield, FIELD_XMACROS) \
  std::vector<CachedPyObject> field##_;

  MJMODEL_VIEW_GROUPS
#undef XGROUP
};

// Base class for a collection of NumPy views into mjData fields associated
// with the same "entity" (for example, fields corresponding to a particular
// geom, or a particular joint).
class MjDataGroupedViewsBase {
 public:
  MjDataGroupedViewsBase(int index, std::string_view name, raw::MjData* d,
                         const raw::MjModel* m, pybind11::handle owner,
                         pybind11::handle model_owner)
      : index_(index),
        name_(name),
        d_(d),
        m_(m),
        owner_(pybind11::reinterpret_borrow<pybind11::object>(owner)),
        model_owner_(
            pybind11::reinterpret_borrow<pybind11::object>(model_owner)) {}

  int index() const { return index_; }
  const std::string& name() const { return name_; }
  raw::MjData* ptr() { return d_; }
  const raw::MjModel* model() const { return m_; }

 protected:
  int index_;
  std::string name_;
  raw::MjData* d_;
  const raw::MjModel* m_;
  pybind11::object owner_;
  pybind11::object model_owner_;
};

#define XGROUP(MjDataGroupedViews, field, nfield, FIELD_XMACROS) \
  class MjDataGroupedViews : public MjDataGroupedViewsBase {     \
   public:                                                       \
    using MjDataGroupedViewsBase::MjDataGroupedViewsBase;        \
    FIELD_XMACROS                                                \
  };

// Lazily instantiate a NumPy array view object when accessed from Python, but
// cache it once made so that we can return the same one if requested again.
#define X(type, prefix, var, dim0, dim1) \
  pybind11::array_t<type> var();         \
  CachedPyObject var##_;

MJDATA_VIEW_GROUPS

#undef XGROUP
#undef X

// A class for accessing fields corresponding to a single mjModel "entity"
// (e.g. a particular geom or joint) either by name or by ID.
class MjDataIndexer {
 public:
  MjDataIndexer(raw::MjData* d, const raw::MjModel* m, pybind11::handle owner,
                pybind11::handle model_owner);

#define XGROUP(MjDataGroupedViews, field, nfield, FIELD_XMACROS) \
  TypedPyObject<MjDataGroupedViews> field(int i);                \
  TypedPyObject<MjDataGroupedViews> field##_by_name(std::string_view name);

  MJDATA_VIEW_GROUPS
#undef XGROUP

 private:
  raw::MjData* d_;
  const raw::MjModel* m_;
  pybind11::handle owner_;
  pybind11::handle model_owner_;
  NameToIDMappings name_to_id_;
  IDToNameMappings id_to_name_;

  // Lazily instantiate a grouped views object when accessed from Python, but
  // cache it once made so that we can return the same one if requested again.
#define XGROUP(MjDataGroupedViews, field, nfield, FIELD_XMACROS) \
  std::vector<CachedPyObject> field##_;

  MJDATA_VIEW_GROUPS
#undef XGROUP
};

// Returns an error message when a nonexistent name is requested from an
// indexer, which includes all valid names.
std::string KeyErrorMessage(const NameToID& map, std::string_view name);
// Returns an error message when an invalid numeric index is provided.
std::string IndexErrorMessage(int index, int size);
}  // namespace mujoco::python

namespace pybind11::detail {
template <typename T>
struct type_caster<mujoco::python::TypedPyObject<T>> {
 public:
  static constexpr auto name = make_caster<T>::name;
  static handle cast(const mujoco::python::TypedPyObject<T>& src,
                     return_value_policy, handle) {
    return src.obj.inc_ref();
  }
  static handle cast(mujoco::python::TypedPyObject<T>&& src,
                     return_value_policy, handle) {
    return src.obj.release();
  }
  bool load(handle, bool) { return false; }
};
}  // namespace pybind11::detail

#endif  // MUJOCO_PYTHON_INDEXERS_H_
