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
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Python.h>

#include "enum_traits.h"
#include "util/crossplatform.h"
#include <pybind11/pybind11.h>

namespace mujoco::python {
namespace {
namespace py = ::pybind11;

struct EnumEntry {
  const char* name;
  std::int64_t value;
};

struct EnumMeta {
  const char* name = nullptr;
  const EnumEntry* entries = nullptr;
  std::size_t count = 0;
  void* (*alloc)(std::int64_t) = nullptr;
  std::int64_t (*read)(const void*) = nullptr;

  bool Contains(std::int64_t v) const {
    for (std::size_t i = 0; i < count; ++i) {
      if (entries[i].value == v) {
        return true;
      }
    }
    return false;
  }
};

// Populated solely during single-phase module init before any enum is exposed;
// read-only thereafter (safe under Py_GIL_DISABLED). std::unordered_map
// guarantees pointer stability for stored EnumMeta values.
std::unordered_map<const PyTypeObject*, EnumMeta>& RegisteredEnums() {
  static auto* map = []() {
    auto* m = new std::unordered_map<const PyTypeObject*, EnumMeta>();
    m->reserve(128);
    return m;
  }();
  return *map;
}

bool ReadEnumInstance(PyObject* obj, const EnumMeta& meta, std::int64_t& out) {
  auto* inst = reinterpret_cast<py::detail::instance*>(obj);
  auto v_h = inst->get_value_and_holder(nullptr, /*throw_if_missing=*/false);
  if (!v_h || !v_h.value_ptr()) {
    return false;
  }
  out = meta.read(v_h.value_ptr());
  return true;
}

struct EnumSelf {
  const PyTypeObject* type = nullptr;
  const EnumMeta* meta = nullptr;
  std::int64_t value = 0;
};
}  // namespace
}  // namespace mujoco::python

namespace pybind11::detail {
template <>
struct type_caster<mujoco::python::EnumSelf> {
  PYBIND11_TYPE_CASTER(mujoco::python::EnumSelf, const_name("object"));

  bool load(handle src, bool) {
    const PyTypeObject* tp = Py_TYPE(src.ptr());
    const auto& map = mujoco::python::RegisteredEnums();
    auto it = map.find(tp);
    if (it == map.end()) {
      return false;
    }
    std::int64_t val = 0;
    if (!mujoco::python::ReadEnumInstance(src.ptr(), it->second, val)) {
      return false;
    }
    value = {tp, &it->second, val};
    return true;
  }
};
}  // namespace pybind11::detail

namespace mujoco::python {
namespace {
constexpr const char* kEnumBaseAttrs[] = {
    "__repr__", "name", "__str__", "__doc__", "__members__", "__getstate__",
    "__hash__",
};

inline void ZeroDenominatorCheck(double b) {
  if (b == 0) {
    PyErr_SetString(PyExc_ZeroDivisionError, "division by zero");
    throw py::error_already_set();
  }
}

template <typename T>
inline T FloorDiv(T a, T b) {
  ZeroDenominatorCheck(b);
  return std::floor(static_cast<double>(a) / static_cast<double>(b));
}

[[noreturn]] PYBIND11_NOINLINE void ThrowInvalidEnumValue(const char* name,
                                                          int value) {
  throw py::value_error(std::string("Invalid int value for ") + name + ": " +
                        std::to_string(value));
}

bool EnumEq(EnumSelf a, const py::object& b) {
  PyObject* bp = b.ptr();
  const PyTypeObject* tp = Py_TYPE(bp);
  if (tp == a.type) {
    std::int64_t bv = 0;
    return ReadEnumInstance(bp, *a.meta, bv) && a.value == bv;
  }
  if (PyLong_Check(bp)) {
    int overflow = 0;
    long long bv = PyLong_AsLongLongAndOverflow(bp, &overflow);
    return overflow == 0 && a.value == static_cast<std::int64_t>(bv);
  }
  // Reject other MuJoCo enums before PyIndex_Check so mjtFrame(0) != mjtGeom(0)
  // while still matching NumPy integer scalars and other __index__ types.
  if (RegisteredEnums().find(tp) != RegisteredEnums().end() ||
      !PyIndex_Check(bp)) {
    return false;
  }
  PyObject* idx = PyNumber_Index(bp);
  if (!idx) {
    PyErr_Clear();
    return false;
  }
  int overflow = 0;
  long long bv = PyLong_AsLongLongAndOverflow(idx, &overflow);
  Py_DECREF(idx);
  return overflow == 0 && a.value == static_cast<std::int64_t>(bv);
}

bool EnumNe(EnumSelf a, const py::object& b) { return !EnumEq(a, b); }

// Single shared set of non-constructor descriptors reused across all enum
// classes so pybind11 compiles and registers them once instead of once per
// enum type.
struct SharedEnumMethods {
  std::vector<std::pair<const char*, py::object>> entries;
  std::array<py::object, std::size(kEnumBaseAttrs)> base_attrs;
  bool has_base_attrs = false;

  void AddUnary(py::handle scope, const char* name,
                std::int64_t (*fn)(std::int64_t)) {
    entries.emplace_back(
        name, py::cpp_function([fn](EnumSelf a) { return fn(a.value); },
                               py::name(name), py::is_method(scope),
                               py::is_operator()));
  }

  void AddInt(py::handle scope, const char* name,
              std::int64_t (*fn)(std::int64_t, std::int64_t)) {
    entries.emplace_back(
        name,
        py::cpp_function([fn](EnumSelf a, std::int64_t b) {
                           return fn(a.value, b);
                         },
                         py::name(name), py::is_method(scope),
                         py::is_operator()));
  }

  void AddDbl(py::handle scope, const char* name, double (*fn)(double, double)) {
    entries.emplace_back(
        name,
        py::cpp_function([fn](EnumSelf a, double b) {
                           return fn(static_cast<double>(a.value), b);
                         },
                         py::name(name), py::is_method(scope)));
  }

  void AddIntDbl(py::handle scope, const char* name,
                 std::int64_t (*fi)(std::int64_t, std::int64_t),
                 double (*fd)(double, double), bool is_op) {
    auto bi = [fi](EnumSelf a, std::int64_t b) { return fi(a.value, b); };
    auto bd = [fd](EnumSelf a, double b) {
      return fd(static_cast<double>(a.value), b);
    };
    if (is_op) {
      py::cpp_function f1(bi, py::name(name), py::is_method(scope),
                          py::is_operator());
      py::cpp_function f2(bd, py::name(name), py::is_method(scope),
                          py::is_operator(), py::sibling(f1));
      entries.emplace_back(name, std::move(f1));
    } else {
      py::cpp_function f1(bi, py::name(name), py::is_method(scope));
      py::cpp_function f2(bd, py::name(name), py::is_method(scope),
                          py::sibling(f1));
      entries.emplace_back(name, std::move(f1));
    }
  }
};

SharedEnumMethods MakeSharedEnumMethods(py::handle scope) {
  SharedEnumMethods ops;
  auto prop = py::handle(reinterpret_cast<PyObject*>(&PyProperty_Type));
  ops.entries.emplace_back(
      "value",
      prop(py::cpp_function([](EnumSelf a) { return a.value; },
                            py::name("value"), py::is_method(scope),
                            py::pos_only())));
  ops.entries.emplace_back(
      "__int__",
      py::cpp_function([](EnumSelf a) { return a.value; }, py::name("__int__"),
                       py::is_method(scope), py::pos_only()));
  ops.entries.emplace_back(
      "__index__",
      py::cpp_function([](EnumSelf a) { return a.value; },
                       py::name("__index__"), py::is_method(scope),
                       py::pos_only()));
  ops.entries.emplace_back(
      "__eq__", py::cpp_function(&EnumEq, py::name("__eq__"),
                                 py::is_method(scope), py::arg("other"),
                                 py::pos_only()));
  ops.entries.emplace_back(
      "__ne__", py::cpp_function(&EnumNe, py::name("__ne__"),
                                 py::is_method(scope), py::arg("other"),
                                 py::pos_only()));

  // Arithmetic operators
  ops.AddUnary(scope, "__neg__", [](std::int64_t a) { return -a; });
  ops.AddIntDbl(
      scope, "__add__", [](std::int64_t a, std::int64_t b) { return a + b; },
      [](double a, double b) { return a + b; }, /*is_op=*/true);
  ops.AddIntDbl(
      scope, "__radd__", [](std::int64_t a, std::int64_t b) { return b + a; },
      [](double a, double b) { return b + a; }, /*is_op=*/true);
  ops.AddIntDbl(
      scope, "__sub__", [](std::int64_t a, std::int64_t b) { return a - b; },
      [](double a, double b) { return a - b; }, /*is_op=*/true);
  ops.AddIntDbl(
      scope, "__rsub__", [](std::int64_t a, std::int64_t b) { return b - a; },
      [](double a, double b) { return b - a; }, /*is_op=*/true);
  ops.AddIntDbl(
      scope, "__mul__", [](std::int64_t a, std::int64_t b) { return a * b; },
      [](double a, double b) { return a * b; }, /*is_op=*/true);
  ops.AddIntDbl(
      scope, "__rmul__", [](std::int64_t a, std::int64_t b) { return b * a; },
      [](double a, double b) { return b * a; }, /*is_op=*/true);
  ops.AddDbl(scope, "__truediv__", [](double a, double b) {
    ZeroDenominatorCheck(b);
    return a / b;
  });
  ops.AddDbl(scope, "__rtruediv__", [](double b, double a) {
    ZeroDenominatorCheck(b);
    return a / b;
  });
  ops.AddIntDbl(
      scope, "__floordiv__",
      [](std::int64_t a, std::int64_t b) { return FloorDiv<std::int64_t>(a, b); },
      [](double a, double b) { return FloorDiv<double>(a, b); },
      /*is_op=*/false);
  ops.AddIntDbl(
      scope, "__rfloordiv__",
      [](std::int64_t b, std::int64_t a) { return FloorDiv<std::int64_t>(a, b); },
      [](double b, double a) { return FloorDiv<double>(a, b); },
      /*is_op=*/false);
  ops.AddIntDbl(
      scope, "__mod__",
      [](std::int64_t a, std::int64_t b) {
        return a - FloorDiv<std::int64_t>(a, b) * b;
      },
      [](double a, double b) { return a - FloorDiv<double>(a, b) * b; },
      /*is_op=*/false);
  ops.AddIntDbl(
      scope, "__rmod__",
      [](std::int64_t b, std::int64_t a) {
        return a - FloorDiv<std::int64_t>(a, b) * b;
      },
      [](double b, double a) { return a - FloorDiv<double>(a, b) * b; },
      /*is_op=*/false);

  // Bitwise operators
  ops.AddInt(scope, "__and__",
             [](std::int64_t a, std::int64_t b) { return a & b; });
  ops.AddInt(scope, "__rand__",
             [](std::int64_t a, std::int64_t b) { return b & a; });
  ops.AddInt(scope, "__or__",
             [](std::int64_t a, std::int64_t b) { return a | b; });
  ops.AddInt(scope, "__ror__",
             [](std::int64_t a, std::int64_t b) { return b | a; });
  ops.AddInt(scope, "__xor__",
             [](std::int64_t a, std::int64_t b) { return a ^ b; });
  ops.AddInt(scope, "__rxor__",
             [](std::int64_t a, std::int64_t b) { return b ^ a; });

  // Bit shifts
  ops.AddInt(scope, "__lshift__", [](std::int64_t a, std::int64_t b) {
    if (b < 0) {
      throw py::value_error("negative shift count");
    }
    if (b >= 64) {
      return std::int64_t{0};
    }
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(a) << b);
  });
  ops.AddInt(scope, "__rshift__", [](std::int64_t a, std::int64_t b) {
    if (b < 0) {
      throw py::value_error("negative shift count");
    }
    if (b >= 64) {
      return a < 0 ? std::int64_t{-1} : std::int64_t{0};
    }
    return a >> b;
  });
  return ops;
}

PYBIND11_NOINLINE void InitEnum(py::handle e, py::handle parent,
                                const EnumMeta& meta_in,
                                SharedEnumMethods& ops) {
  auto [it, _] = RegisteredEnums().emplace(
      reinterpret_cast<const PyTypeObject*>(e.ptr()), meta_in);
  const EnumMeta* meta = &it->second;

  if (!ops.has_base_attrs) {
    py::detail::enum_base(e, parent).init(/*is_arithmetic=*/false,
                                          /*is_convertible=*/true);
    py::object cls_dict = e.attr("__dict__");
    for (std::size_t i = 0; i < std::size(kEnumBaseAttrs); ++i) {
      ops.base_attrs[i] = cls_dict[kEnumBaseAttrs[i]];
    }
    ops.has_base_attrs = true;
  } else {
    e.attr("__entries") = py::dict();
    for (std::size_t i = 0; i < std::size(kEnumBaseAttrs); ++i) {
      e.attr(kEnumBaseAttrs[i]) = ops.base_attrs[i];
    }
  }

  for (const auto& [name, attr] : ops.entries) {
    e.attr(name) = attr;
  }

  // Constructors must carry is_method(e) because pybind11's dispatcher checks
  // overloads->scope against self when setting up value_and_holder.
  e.attr("__init__") = py::cpp_function(
      [meta](py::detail::value_and_holder& v_h, int value) {
        if (!meta->Contains(value)) {
          ThrowInvalidEnumValue(meta->name, value);
        }
        v_h.value_ptr() = meta->alloc(value);
      },
      py::detail::is_new_style_constructor(), py::name("__init__"),
      py::is_method(e), py::arg("value"));
  e.attr("__setstate__") = py::cpp_function(
      [meta](py::detail::value_and_holder& v_h, int state) {
        if (!meta->Contains(state)) {
          ThrowInvalidEnumValue(meta->name, state);
        }
        v_h.value_ptr() = meta->alloc(state);
      },
      py::detail::is_new_style_constructor(), py::name("__setstate__"),
      py::is_method(e), py::arg("state"), py::pos_only());

  py::dict entries = e.attr("__entries");
  py::object none = py::none();
  for (std::size_t i = 0; i < meta->count; ++i) {
    py::object inst = e(static_cast<int>(meta->entries[i].value));
    py::str key(meta->entries[i].name);
    entries[key] = py::make_tuple(inst, none);
    e.attr(key) = std::move(inst);
  }
}

template <typename Trait>
constexpr auto MakeEnumEntries() {
  constexpr std::size_t kN = Trait::values.size();
  std::array<EnumEntry, kN> out{};
  for (std::size_t i = 0; i < kN; ++i) {
    out[i] = {Trait::values[i].first,
              static_cast<std::int64_t>(Trait::values[i].second)};
  }
  return out;
}

template <typename Trait>
PYBIND11_NOINLINE void DefEnum(py::module_& m, SharedEnumMethods& ops) {
  using T = typename Trait::type;
  static constexpr auto kEntries = MakeEnumEntries<Trait>();
  py::class_<T> e(m, Trait::name);
  const EnumMeta meta{
      Trait::name,
      kEntries.data(),
      kEntries.size(),
      +[](std::int64_t v) -> void* { return new T(static_cast<T>(v)); },
      +[](const void* p) -> std::int64_t {
        return static_cast<std::int64_t>(*static_cast<const T*>(p));
      },
  };
  InitEnum(e, m, meta, ops);
}

template <typename... Trait>
void DefAllEnums(py::module_& m, const std::tuple<Trait...>&) {
  SharedEnumMethods ops = MakeSharedEnumMethods(m);
  (DefEnum<Trait>(m, ops), ...);
}

PYBIND11_MODULE(_enums, pymodule, pybind11::mod_gil_not_used()) {
  DefAllEnums(pymodule, python_traits::kAllEnums);
}
}  // namespace
}  // namespace mujoco::python
