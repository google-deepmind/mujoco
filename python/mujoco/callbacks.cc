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

#include <array>
#include <atomic>
#include <chrono>  // NOLINT(build/c++11)
#include <cstddef>
#include <cstdint>
#include <exception>
#include <sstream>
#include <type_traits>
#include <utility>

#include <mujoco/mujoco.h>
#include "errors.h"
#include "gil.h"
#include "raw.h"
#include "resource_provider.h"
#include "structs.h"
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>

namespace mujoco::python {
namespace {

namespace py = ::pybind11;

[[noreturn]] static void EscapeWithPythonException() {
  mju_error("Python exception raised");
  std::terminate();  // not actually reachable, mju_error doesn't return
}

#ifdef Py_GIL_DISABLED
// Cache-line-striped reader-writer lock using PyMutex so concurrent callback
// invocations touch only their own stripe (zero cross-core write contention)
// and detach while waiting during stop-the-world GC.
class StripedCallbackLock {
 public:
  void LockShared() noexcept { PyMutex_Lock(&stripes_[ThreadStripe()].mtx); }
  void UnlockShared() noexcept {
    PyMutex_Unlock(&stripes_[ThreadStripe()].mtx);
  }
  void LockExclusive() noexcept {
    for (Stripe& s : stripes_) {
      PyMutex_Lock(&s.mtx);
    }
  }
  void UnlockExclusive() noexcept {
    for (std::size_t i = kStripes; i-- > 0;) {
      PyMutex_Unlock(&stripes_[i].mtx);
    }
  }

 private:
  static constexpr std::size_t kStripes = 32;
  struct alignas(64) Stripe {
    PyMutex mtx{};
  };
  Stripe stripes_[kStripes]{};

  static std::size_t ThreadStripe() noexcept {
    static std::atomic<std::size_t> next_id{0};
    static thread_local const std::size_t id =
        next_id.fetch_add(1, std::memory_order_relaxed) & (kStripes - 1);
    return id;
  }
};

static StripedCallbackLock& GetStripedCallbackLock() noexcept {
  static auto* lock = new StripedCallbackLock();
  return *lock;
}

class ScopedCallbackReadLock {
 public:
  explicit ScopedCallbackReadLock(StripedCallbackLock& l) noexcept : lock_(l) {
    lock_.LockShared();
  }
  ~ScopedCallbackReadLock() { lock_.UnlockShared(); }
  ScopedCallbackReadLock(const ScopedCallbackReadLock&) = delete;
  ScopedCallbackReadLock& operator=(const ScopedCallbackReadLock&) = delete;

 private:
  StripedCallbackLock& lock_;
};

class ScopedCallbackWriteLock {
 public:
  explicit ScopedCallbackWriteLock(StripedCallbackLock& l) noexcept : lock_(l) {
    lock_.LockExclusive();
  }
  ~ScopedCallbackWriteLock() { lock_.UnlockExclusive(); }
  ScopedCallbackWriteLock(const ScopedCallbackWriteLock&) = delete;
  ScopedCallbackWriteLock& operator=(const ScopedCallbackWriteLock&) = delete;

 private:
  StripedCallbackLock& lock_;
};
#else
struct StripedCallbackLock {};
static StripedCallbackLock& GetStripedCallbackLock() noexcept {
  static StripedCallbackLock lock;
  return lock;
}
struct ScopedCallbackReadLock {
  explicit ScopedCallbackReadLock(StripedCallbackLock&) noexcept {}
};
struct ScopedCallbackWriteLock {
  explicit ScopedCallbackWriteLock(StripedCallbackLock&) noexcept {}
};
#endif

static PyObject* AcquireCallbackLocked(PyObject** slot) noexcept {
  ScopedCallbackReadLock lock(GetStripedCallbackLock());
  PyObject* cb = *slot;
  Py_XINCREF(cb);
  return cb;
}

static ActiveCallbackContext** GetActiveCallbackContextSlot() noexcept {
  static thread_local ActiveCallbackContext* current = nullptr;
  return &current;
}

struct LookupRef {
  PyObject* obj = nullptr;
  bool owned = false;
  void Release() noexcept {
    if (owned) {
      Py_XDECREF(obj);
      obj = nullptr;
      owned = false;
    }
  }
};

// MuJoCo passes raw mjModel* and mjData* as arguments to callbacks, but Python
// callables expect the corresponding MjWrapper objects. To avoid creating new
// wrappers each time we enter callbacks, we instead check the per-thread active
// call stack first, falling back to the global lookup table that associates raw
// MuJoCo struct pointers back to the pointers to their corresponding wrappers.
// Caller must hold an attached Python thread state (GIL). Returns obj == nullptr
// with PyErr set on failure without invoking longjmp.
template <typename Raw>
static LookupRef LookupWrapperLocked(Raw* ptr) {
  for (ActiveCallbackContext* ctx = *GetActiveCallbackContextSlot();
       ctx != nullptr; ctx = ctx->prev) {
    if constexpr (std::is_same_v<Raw, raw::MjModel>) {
      if (ctx->model == ptr) {
        return {static_cast<PyObject*>(ctx->py_model), /*owned=*/false};
      }
    } else if constexpr (std::is_same_v<Raw, raw::MjData>) {
      if (ctx->data == ptr) {
        return {static_cast<PyObject*>(ctx->py_data), /*owned=*/false};
      }
    }
  }

  using LookupFnType = MjWrapper<Raw>* (Raw*) noexcept;
  static std::atomic<LookupFnType*> lookup_cache{nullptr};
  LookupFnType* lookup = lookup_cache.load(std::memory_order_acquire);
  if (!lookup) {
    try {
      py::module_::import("mujoco._structs");
    } catch (py::error_already_set& e) {
      e.restore();
      return {};
    }
    if (void* fn_ptr =
            LookupInterpreterCapsule(MjWrapper<Raw>::kFromRawPointer)) {
      lookup = reinterpret_cast<LookupFnType*>(fn_ptr);
      lookup_cache.store(lookup, std::memory_order_release);
    }
  }

  if (!lookup) {
    PyErr_SetString(
        UnexpectedError::GetPyExc(),
        "_structs module did not register its raw pointer lookup functions");
    return {};
  }

  MjWrapper<Raw>* wrapper = lookup(ptr);
  if (!wrapper) {
    PyErr_SetString(
        UnexpectedError::GetPyExc(),
        "cannot find the corresponding wrapper for the raw mjStruct");
    return {};
  }

  // Now we find the existing Python instance of our wrapper.
  // TODO(stunya): Figure out a way to do this without invoking py::detail.
  static std::atomic<const py::detail::type_info*> type_cache{nullptr};
  const py::detail::type_info* type =
      type_cache.load(std::memory_order_acquire);
  if (!type) {
    type = py::detail::get_type_info(typeid(MjWrapper<Raw>));
    if (type) {
      type_cache.store(type, std::memory_order_release);
    }
  }
  if (!type) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(
          UnexpectedError::GetPyExc(),
          "MjWrapper type isn't registered with pybind11");
    }
    return {};
  }

  PyObject* instance =
      py::detail::find_registered_python_instance(wrapper, type).ptr();
  if (!instance) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(
          UnexpectedError::GetPyExc(),
          "cannot find the Python instance of the MjWrapper");
    }
    return {};
  }
  return {instance, /*owned=*/true};
}

// Invokes `py_callback` while the caller holds an attached Python thread state.
// Never calls longjmp; sets `ok = false` with PyErr set on failure so the
// caller can release all owned PyObject* references and unwind C++ state first.
template <typename Return>
static Return CallPyCallbackLocked(const char* name, PyObject* py_callback,
                                   PyObject* const* argv, std::size_t nargs,
                                   bool& ok) {
  ok = false;
  if (!py_callback) {
    std::ostringstream msg;
    msg << "py_" << name << " is null";
    PyErr_SetString(UnexpectedError::GetPyExc(), msg.str().c_str());
    if constexpr (!std::is_void_v<Return>) {
      return Return{};
    } else {
      return;
    }
  }
  PyObject* raw_res = PyObject_Vectorcall(py_callback, argv, nargs, nullptr);
  if (!raw_res) {
    if constexpr (!std::is_void_v<Return>) {
      return Return{};
    } else {
      return;
    }
  }
  if constexpr (std::is_void_v<Return>) {
    Py_DECREF(raw_res);
    ok = true;
    return;
  } else {
    py::object res = py::reinterpret_steal<py::object>(raw_res);
    try {
      Return result = res.cast<Return>();
      ok = true;
      return result;
    } catch (py::error_already_set& e) {
      e.restore();
    } catch (const py::cast_error&) {
      std::ostringstream msg;
      msg << name << " callback did not return ";
      if constexpr (std::is_integral_v<Return>) {
        msg << "an integer";
      } else if constexpr (std::is_floating_point_v<Return>) {
        msg << "a number";
      } else {
        msg << "the correct type";
      }
      PyErr_SetString(PyExc_TypeError, msg.str().c_str());
    }
    return Return{};
  }
}

template <typename Return, typename... IntArgs>
static Return InvokeModelDataCallback(const char* name, PyObject** slot,
                                      const raw::MjModel* m,
                                      const raw::MjData* d,
                                      IntArgs... extra_ints) {
  static_assert(sizeof...(IntArgs) <= 2);
  bool ok = false;
  using Storage = std::conditional_t<std::is_void_v<Return>, int, Return>;
  Storage ret{};
  {
    py::gil_scoped_acquire gil;
    PyObject* cb = AcquireCallbackLocked(slot);
    LookupRef py_m;
    LookupRef py_d;
    std::array<PyObject*, 2> extras{nullptr, nullptr};
    std::size_t nextra = 0;
    bool args_ok = true;
    if (cb) {
      py_m = LookupWrapperLocked(const_cast<raw::MjModel*>(m));
      if (!py_m.obj) {
        args_ok = false;
      } else {
        py_d = LookupWrapperLocked(const_cast<raw::MjData*>(d));
        if (!py_d.obj) {
          args_ok = false;
        }
      }
      if (args_ok && sizeof...(IntArgs) > 0) {
        int vals[] = {0, static_cast<int>(extra_ints)...};
        for (std::size_t i = 0; i < sizeof...(IntArgs); ++i) {
          extras[i] = PyLong_FromLong(vals[i + 1]);
          if (!extras[i]) {
            args_ok = false;
            break;
          }
          ++nextra;
        }
      }
    }
    if (args_ok) {
      PyObject* argv[4] = {py_m.obj, py_d.obj, extras[0], extras[1]};
      if constexpr (std::is_void_v<Return>) {
        CallPyCallbackLocked<void>(name, cb, argv, 2 + sizeof...(IntArgs), ok);
      } else {
        ret = CallPyCallbackLocked<Return>(name, cb, argv,
                                           2 + sizeof...(IntArgs), ok);
      }
    }
    for (std::size_t i = 0; i < nextra; ++i) {
      Py_XDECREF(extras[i]);
    }
    py_d.Release();
    py_m.Release();
    Py_XDECREF(cb);
  }
  if (!ok) {
    EscapeWithPythonException();
  }
  if constexpr (!std::is_void_v<Return>) {
    return ret;
  }
}

static PyObject* py_mju_user_warning = nullptr;
static void PyMjuUserWarning(const char* msg) {
  bool ok = false;
  {
    py::gil_scoped_acquire gil;
    PyObject* cb = AcquireCallbackLocked(&py_mju_user_warning);
    PyObject* py_msg = PyUnicode_FromString(msg ? msg : "");
    if (py_msg) {
      CallPyCallbackLocked<void>("mju_user_warning", cb, &py_msg, 1, ok);
      Py_DECREF(py_msg);
    }
    Py_XDECREF(cb);
  }
  if (!ok) {
    EscapeWithPythonException();
  }
}

// We only support ctypes function pointers for these.
// The PyObject* are only here so that we can return the ctypes pointers back
// through the getters.
static PyObject* py_mju_user_malloc = nullptr;
static PyObject* py_mju_user_free = nullptr;

static PyObject* py_mjcb_passive = nullptr;
static void PyMjcbPassive(const raw::MjModel* m, raw::MjData* d) {
  InvokeModelDataCallback<void>("mjcb_passive", &py_mjcb_passive, m, d);
}

static PyObject* py_mjcb_control = nullptr;
static void PyMjcbControl(const raw::MjModel* m, raw::MjData* d) {
  InvokeModelDataCallback<void>("mjcb_control", &py_mjcb_control, m, d);
}

static PyObject* py_mjcb_contactfilter = nullptr;
static int PyMjcbContactfilter(
    const raw::MjModel* m, raw::MjData* d, int geom1, int geom2) {
  return InvokeModelDataCallback<int>("mjcb_contactfilter",
                                      &py_mjcb_contactfilter, m, d, geom1,
                                      geom2);
}

static PyObject* py_mjcb_sensor = nullptr;
static void
PyMjcbSensor(const raw::MjModel* m, raw::MjData* d, int stage) {
  InvokeModelDataCallback<void>("mjcb_sensor", &py_mjcb_sensor, m, d, stage);
}

static PyObject* py_mjcb_time = nullptr;
static mjtNum PyMjcbTime() {
  bool ok = false;
  mjtNum ret{};
  {
    py::gil_scoped_acquire gil;
    PyObject* cb = AcquireCallbackLocked(&py_mjcb_time);
    ret = CallPyCallbackLocked<mjtNum>("mjcb_time", cb, nullptr, 0, ok);
    Py_XDECREF(cb);
  }
  if (!ok) {
    EscapeWithPythonException();
  }
  return ret;
}

static PyObject* py_mjcb_act_dyn = nullptr;
static mjtNum
PyMjcbActDyn(const raw::MjModel* m, const raw::MjData* d, int id) {
  return InvokeModelDataCallback<mjtNum>("mjcb_act_dyn", &py_mjcb_act_dyn, m, d,
                                         id);
}

static PyObject* py_mjcb_act_gain = nullptr;
static mjtNum
PyMjcbActGain(const raw::MjModel* m, const raw::MjData* d, int id) {
  return InvokeModelDataCallback<mjtNum>("mjcb_act_gain", &py_mjcb_act_gain, m,
                                         d, id);
}

static PyObject* py_mjcb_act_bias = nullptr;
static mjtNum
PyMjcbActBias(const raw::MjModel* m, const raw::MjData* d, int id) {
  return InvokeModelDataCallback<mjtNum>("mjcb_act_bias", &py_mjcb_act_bias, m,
                                         d, id);
}

// If the Python object is a ctypes function pointer, returns the corresponding
// C function pointer. Otherwise, returns a null pointer.
template <typename FuncPtr>
static FuncPtr GetCFuncPtr(py::handle h) {
  struct CTypes { PyObject* cfuncptr; PyObject* cast; PyObject* c_void_p; };
  static std::atomic<const CTypes*> ctypes_cache{nullptr};
  const CTypes* ctypes = ctypes_cache.load(std::memory_order_acquire);
  if (!ctypes) {
    CTypes loaded{nullptr, nullptr, nullptr};
    try {
      auto m = py::module_::import("ctypes");
      loaded.cfuncptr = py::object(m.attr("_CFuncPtr")).release().ptr();
      loaded.cast = py::object(m.attr("cast")).release().ptr();
      loaded.c_void_p = py::object(m.attr("c_void_p")).release().ptr();
    } catch (const py::error_already_set&) {
      Py_XDECREF(loaded.cfuncptr);
      Py_XDECREF(loaded.cast);
      Py_XDECREF(loaded.c_void_p);
      loaded = {nullptr, nullptr, nullptr};
    }
    auto* fresh = new CTypes(loaded);
    const CTypes* expected = nullptr;
    if (ctypes_cache.compare_exchange_strong(expected, fresh,
                                             std::memory_order_release,
                                             std::memory_order_acquire)) {
      ctypes = fresh;
    } else {
      Py_XDECREF(fresh->cfuncptr);
      Py_XDECREF(fresh->cast);
      Py_XDECREF(fresh->c_void_p);
      delete fresh;
      ctypes = expected;
    }
  }

  if (!ctypes->cfuncptr) {
    throw UnexpectedError("cannot find `ctypes._CFuncPtr`");
  }
  const int is_cfuncptr = PyObject_IsInstance(h.ptr(), ctypes->cfuncptr);
  if (is_cfuncptr == -1) {
    throw py::error_already_set();
  } else if (is_cfuncptr) {
    if (!ctypes->cast) {
      throw UnexpectedError("cannot find `ctypes.cast`");
    }
    if (!ctypes->c_void_p) {
      throw UnexpectedError("cannot find `ctypes.c_void_p`");
    }
    const uintptr_t func_address =
        py::handle(ctypes->cast)(h, py::handle(ctypes->c_void_p))
            .attr("value")
            .template cast<std::uintptr_t>();
    return reinterpret_cast<FuncPtr>(func_address);
  } else {
    return nullptr;
  }
}

static bool IsCallable(py::handle h) {
  return PyCallable_Check(h.ptr()) != 0;
}

template <typename CFuncPtr>
void SetCallback(py::handle h, CFuncPtr py_trampoline,
                 PyObject** py_callback, CFuncPtr* mj_callback) {
  CFuncPtr cfuncptr = GetCFuncPtr<CFuncPtr>(h);
  PyObject* old = nullptr;
  if (h.is_none()) {
    {
      ScopedCallbackWriteLock lock(GetStripedCallbackLock());
      *mj_callback = nullptr;
      old = *py_callback;
      *py_callback = nullptr;
    }
  } else if (cfuncptr) {
    Py_INCREF(h.ptr());
    {
      ScopedCallbackWriteLock lock(GetStripedCallbackLock());
      *mj_callback = cfuncptr;
      old = *py_callback;
      *py_callback = h.ptr();
    }
  } else if (IsCallable(h)) {
    Py_INCREF(h.ptr());
    {
      ScopedCallbackWriteLock lock(GetStripedCallbackLock());
      old = *py_callback;
      *py_callback = h.ptr();
      *mj_callback = py_trampoline;
    }
  } else {
    throw py::type_error("callback is not an Optional[Callable]");
  }
  // XDECREF outside mutex: __del__ may re-enter callback setters/getters.
  Py_XDECREF(old);
}

// Default timer callback (seconds).
static mjtNum DefaultTimer() {
  using Clock = std::chrono::steady_clock;
  using Seconds = std::chrono::duration<mjtNum>;
  static const Clock::time_point tm_start = Clock::now();
  return Seconds(Clock::now() - tm_start).count();
}

static void InstallDefaultTimer() {
  // Warm up static tm_start during single-threaded module initialization to
  // avoid later thread contention on the static guard mutex.
  static_cast<void>(DefaultTimer());

  PyObject* old = nullptr;
  {
    ScopedCallbackWriteLock lock(GetStripedCallbackLock());
    ::mjcb_time = DefaultTimer;
    old = std::exchange(py_mjcb_time, nullptr);
  }
  Py_XDECREF(old);
}

py::object GetCallback(PyObject** py_callback) {
  PyObject* cb = AcquireCallbackLocked(py_callback);
  if (!cb) {
    return py::none();
  }
  return py::reinterpret_steal<py::object>(cb);
}

PYBIND11_MODULE(_callbacks, pymodule, pybind11::mod_gil_not_used()) {
  InstallDefaultTimer();
  if (!RegisterInterpreterCapsule(
          kGetActiveCallbackContext,
          reinterpret_cast<void*>(&GetActiveCallbackContextSlot))) {
    throw py::error_already_set();
  }

  // Setters
  pymodule.def("set_mju_user_warning", [](py::handle h) {
    SetCallback(h, PyMjuUserWarning, &py_mju_user_warning,
               &::mju_user_warning);
  });
  pymodule.def("set_mju_user_malloc", [](py::handle h) {
    PyObject* old = nullptr;
    if (h.is_none()) {
      {
        ScopedCallbackWriteLock lock(GetStripedCallbackLock());
        ::mju_user_malloc = nullptr;
        old = py_mju_user_malloc;
        py_mju_user_malloc = nullptr;
      }
    } else {
      auto* cfuncptr = GetCFuncPtr<decltype(::mju_user_malloc)>(h);
      if (!cfuncptr) {
        throw py::type_error("mju_user_malloc must be a C function pointer");
      }
      Py_XINCREF(h.ptr());
      {
        ScopedCallbackWriteLock lock(GetStripedCallbackLock());
        old = py_mju_user_malloc;
        py_mju_user_malloc = h.ptr();
        ::mju_user_malloc = cfuncptr;
      }
    }
    Py_XDECREF(old);
  });
  pymodule.def("set_mju_user_free", [](py::handle h) {
    PyObject* old = nullptr;
    if (h.is_none()) {
      {
        ScopedCallbackWriteLock lock(GetStripedCallbackLock());
        ::mju_user_free = nullptr;
        old = py_mju_user_free;
        py_mju_user_free = nullptr;
      }
    } else {
      auto* cfuncptr = GetCFuncPtr<decltype(::mju_user_free)>(h);
      if (!cfuncptr) {
        throw py::type_error("mju_user_free must be a C function pointer");
      }
      Py_XINCREF(h.ptr());
      {
        ScopedCallbackWriteLock lock(GetStripedCallbackLock());
        old = py_mju_user_free;
        py_mju_user_free = h.ptr();
        ::mju_user_free = cfuncptr;
      }
    }
    Py_XDECREF(old);
  });
  pymodule.def("set_mjcb_passive", [](py::handle h) {
    SetCallback(h, PyMjcbPassive, &py_mjcb_passive, &::mjcb_passive);
  });
  pymodule.def("set_mjcb_control", [](py::handle h) {
    SetCallback(h, PyMjcbControl, &py_mjcb_control, &::mjcb_control);
  });
  pymodule.def("set_mjcb_contactfilter", [](py::handle h) {
    SetCallback(h, PyMjcbContactfilter,
                &py_mjcb_contactfilter, &::mjcb_contactfilter);
  });
  pymodule.def("set_mjcb_sensor", [](py::handle h) {
    SetCallback(h, PyMjcbSensor, &py_mjcb_sensor, &::mjcb_sensor);
  });
  pymodule.def("set_mjcb_time", [](py::handle h) {
    // Passing None restores DefaultTimer (rather than setting ::mjcb_time
    // to null). This preserves the idiomatic Python save/restore pattern
    // (get_mjcb_time() returning None -> set_mjcb_time(None)), and matches
    // historical bindings behavior where MjData construction ensured a timer
    // was present.
    if (h.is_none()) {
      InstallDefaultTimer();
    } else {
      SetCallback(h, PyMjcbTime, &py_mjcb_time, &::mjcb_time);
    }
  });
  pymodule.def("set_mjcb_act_dyn", [](py::handle h) {
    SetCallback(h, PyMjcbActDyn, &py_mjcb_act_dyn, &::mjcb_act_dyn);
  });
  pymodule.def("set_mjcb_act_gain", [](py::handle h) {
    SetCallback(h, PyMjcbActGain, &py_mjcb_act_gain, &::mjcb_act_gain);
  });
  pymodule.def("set_mjcb_act_bias", [](py::handle h) {
    SetCallback(h, PyMjcbActBias, &py_mjcb_act_bias, &::mjcb_act_bias);
  });

  // Getters
  pymodule.def("get_mju_user_warning", []() {
    return GetCallback(&py_mju_user_warning);
  });
  pymodule.def("get_mju_user_malloc", []() {
    return GetCallback(&py_mju_user_malloc);
  });
  pymodule.def("get_mju_user_free", []() {
    return GetCallback(&py_mju_user_free);
  });
  pymodule.def("get_mjcb_passive", []() {
    return GetCallback(&py_mjcb_passive);
  });
  pymodule.def("get_mjcb_control", []() {
    return GetCallback(&py_mjcb_control);
  });
  pymodule.def("get_mjcb_contactfilter", []() {
    return GetCallback(&py_mjcb_contactfilter);
  });
  pymodule.def("get_mjcb_sensor", []() {
    return GetCallback(&py_mjcb_sensor);
  });
  pymodule.def("get_mjcb_time", []() {
    return GetCallback(&py_mjcb_time);
  });
  pymodule.def("get_mjcb_act_dyn", []() {
    return GetCallback(&py_mjcb_act_dyn);
  });
  pymodule.def("get_mjcb_act_gain", []() {
    return GetCallback(&py_mjcb_act_gain);
  });
  pymodule.def("get_mjcb_act_bias", []() {
    return GetCallback(&py_mjcb_act_bias);
  });

  InitResourceProvider(pymodule);
}  // PYBIND11_MODULE

}  // namespace
}  // namespace mujoco::python
