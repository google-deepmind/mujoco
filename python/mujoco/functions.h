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

#ifndef MUJOCO_PYTHON_FUNCTIONS_H_
#define MUJOCO_PYTHON_FUNCTIONS_H_

#include <array>
#include <atomic>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

#include <Eigen/Core>
#include <mujoco/mujoco.h>
#include "errors.h"
#include "structs.h"
#include "util/array_traits.h"
#include "util/crossplatform.h"
#include "util/func_wrap.h"
#include "util/tuple_tools.h"
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

// Performs a compile-time check that the omitted argument name list is a
// subset of the underlying function parameter names, and returns a helper that
// defines a pybind11 function whose argument names obtained by removing
// __VA_ARGS__ from the param_names tuple in the given MjTraits.
// (This has to be implemented as a a macro because we cannot perform a
// constexpr comparison of a tuple that is passed as a function argument.)
#define DEF_WITH_OMITTED_PY_ARGS(MJTRAITS, ...)                                \
  static_assert(                                                               \
      util::is_subset_strings(std::make_tuple(__VA_ARGS__),                    \
                              MJTRAITS::param_names),                          \
      "omitted argument names is not a subset of function parameter names");   \
  DefWithOmittedPyArgsImpl<MJTRAITS, decltype(std::make_tuple(__VA_ARGS__))> { \
    std::make_tuple(__VA_ARGS__)                                               \
  }

namespace mujoco::util {
template <typename RawMj>
struct wrapped<RawMj*, python::enable_if_mj_struct_t<RawMj>> {
  MUJOCO_ALWAYS_INLINE
  static constexpr RawMj* unwrap(python::MjWrapper<RawMj>& wrapper) {
    return wrapper.get();
  }
};

// We use std::optional on pointer arguments to indicate that Python callers
// can pass None.
template <typename RawMj>
struct wrapped<std::optional<RawMj*>, python::enable_if_mj_struct_t<RawMj>> {
  MUJOCO_ALWAYS_INLINE
  static constexpr std::optional<RawMj*> unwrap(
      std::optional<python::MjWrapper<RawMj>*> wrapper) {
    if (wrapper.has_value()) {
      return (*wrapper)->get();
    }
    return std::nullopt;
  }
};

// Zero-allocation wrapper for fixed-size 1D/2D arithmetic C arrays.
// Avoids pybind11's Eigen::Ref type_caster heap allocations (new Map + new Ref)
// and NumPy C API calls on contiguous native-endian ndarray arguments.
template <typename Arr>
struct FixedArrayRef {
  Arr* data = nullptr;
};

template <typename Arr>
using enable_if_arithmetic_array_t = std::enable_if_t<
    std::is_array_v<Arr> &&
    std::is_arithmetic_v<std::remove_all_extents_t<Arr>>>;

template <typename Arr>
struct wrapped<Arr*, enable_if_arithmetic_array_t<Arr>> {
  using Wrapper = std::conditional_t<(array_ndim_v<Arr> <= 2),
                                     FixedArrayRef<Arr>,
                                     Eigen::Ref<array_eigen_t<Arr>>>;
  MUJOCO_ALWAYS_INLINE
  static constexpr Arr* unwrap(Wrapper wrapper) {
    if constexpr (array_ndim_v<Arr> <= 2) {
      return wrapper.data;
    } else {
      return reinterpret_cast<Arr*>(wrapper.data());
    }
  }
};
// Zero-allocation wrapper for 1D column-vector and 2D row-major Eigen::Ref
// arguments (including std::optional<Eigen::Ref<...>>).
template <typename PlainObject>
struct EigenRefArg {
  using Scalar = std::conditional_t<std::is_const_v<PlainObject>,
                                    const typename PlainObject::Scalar,
                                    typename PlainObject::Scalar>;
  using Ref = Eigen::Ref<PlainObject>;
  Scalar* data = nullptr;
  Eigen::Index rows = 0;
  Eigen::Index cols = 0;
  Eigen::Index outer_stride = 0;

  MUJOCO_ALWAYS_INLINE Ref AsEigenRef() const {
    if constexpr (PlainObject::ColsAtCompileTime == 1) {
      return Ref(Eigen::Map<PlainObject, Eigen::Unaligned>(data, rows));
    } else {
      return Ref(
          Eigen::Map<PlainObject, Eigen::Unaligned, Eigen::OuterStride<>>(
              data, rows, cols, Eigen::OuterStride<>(outer_stride)));
    }
  }
};

template <typename PlainObject>
using enable_if_fast_eigen_ref_t = std::enable_if_t<
    std::is_arithmetic_v<typename PlainObject::Scalar> &&
    (PlainObject::ColsAtCompileTime == 1 ||
     (PlainObject::IsRowMajor &&
      PlainObject::RowsAtCompileTime == Eigen::Dynamic &&
      PlainObject::ColsAtCompileTime == Eigen::Dynamic))>;

template <typename PlainObject>
struct wrapped<Eigen::Ref<PlainObject>,
               enable_if_fast_eigen_ref_t<PlainObject>> {
  MUJOCO_ALWAYS_INLINE
  static Eigen::Ref<PlainObject> unwrap(EigenRefArg<PlainObject> wrapper) {
    return wrapper.AsEigenRef();
  }
};

template <typename PlainObject>
struct wrapped<std::optional<Eigen::Ref<PlainObject>>,
               enable_if_fast_eigen_ref_t<PlainObject>> {
  MUJOCO_ALWAYS_INLINE
  static std::optional<Eigen::Ref<PlainObject>> unwrap(
      std::optional<EigenRefArg<PlainObject>> wrapper) {
    if (!wrapper.has_value()) {
      return std::nullopt;
    }
    return wrapper->AsEigenRef();
  }
};
}  // namespace mujoco::util

namespace pybind11::detail {
PYBIND11_NOINLINE PyTypeObject* LoadPyArrayType(
    std::atomic<PyTypeObject*>& cached) {
  PyTypeObject* tp = npy_api::get().PyArray_Type_;
  if (!has_seen_non_main_interpreter()) {
    cached.store(tp, std::memory_order_release);
  }
  return tp;
}

inline PyTypeObject* FastPyArrayType() {
  static std::atomic<PyTypeObject*> cached{nullptr};
  PyTypeObject* tp = cached.load(std::memory_order_acquire);
  if (tp != nullptr && !has_seen_non_main_interpreter()) {
    return tp;
  }
  return LoadPyArrayType(cached);
}

template <typename Arr>
struct type_caster<mujoco::util::FixedArrayRef<Arr>> {
  using Value = mujoco::util::FixedArrayRef<Arr>;
  using Scalar = std::remove_cv_t<std::remove_all_extents_t<Arr>>;
  using EigenRef = Eigen::Ref<mujoco::util::array_eigen_t<Arr>>;
  using Props = EigenProps<EigenRef>;
  using Array = array_t<
      Scalar,
      array::forcecast |
          ((Props::row_major ? Props::inner_stride : Props::outer_stride) == 1
               ? array::c_style
           : (Props::row_major ? Props::outer_stride : Props::inner_stride) == 1
               ? array::f_style
               : 0)>;
  static constexpr bool kIsConst =
      std::is_const_v<std::remove_all_extents_t<Arr>>;
  static constexpr int kNdim = mujoco::util::array_ndim_v<Arr>;
  static constexpr ssize_t kDim0 = static_cast<ssize_t>(std::extent_v<Arr, 0>);
  static constexpr ssize_t kDim1 = static_cast<ssize_t>(std::extent_v<Arr, 1>);
  static_assert(kNdim == 1 || kNdim == 2);

  PYBIND11_TYPE_CASTER(Value, type_caster<EigenRef>::name);

  MUJOCO_ALWAYS_INLINE bool load(handle src, bool convert) {
    if (Py_IS_TYPE(src.ptr(), FastPyArrayType())) {
      const auto* arr = array_proxy(src.ptr());
      const auto* descr = array_descriptor_proxy(arr->descr);
      constexpr int kReqFlags = npy_api::NPY_ARRAY_C_CONTIGUOUS_ |
                                npy_api::NPY_ARRAY_ALIGNED_ |
                                (kIsConst ? 0 : npy_api::NPY_ARRAY_WRITEABLE_);
      if ((arr->flags & kReqFlags) == kReqFlags &&
          descr->type_num == npy_format_descriptor<Scalar>::value &&
          (descr->byteorder == '=' || descr->byteorder == '|')) {
        if constexpr (kNdim == 1) {
          if (arr->nd == 1) {
            if (arr->dimensions[0] != kDim0) {
              return false;
            }
            value.data = reinterpret_cast<Arr*>(arr->data);
            return true;
          }
          if (arr->nd == 2 && arr->dimensions[0] == kDim0 &&
              arr->dimensions[1] == 1) {
            value.data = reinterpret_cast<Arr*>(arr->data);
            return true;
          }
          return false;
        } else {
          if (arr->nd == 2 && arr->dimensions[0] == kDim0 &&
              arr->dimensions[1] == kDim1) {
            value.data = reinterpret_cast<Arr*>(arr->data);
            return true;
          }
        }
      }
    }
    return LoadSlow(src, convert);
  }

 private:
  PYBIND11_NOINLINE bool LoadSlow(handle src, bool convert) {
    bool need_copy = !isinstance<Array>(src);
    if (!need_copy) {
      auto aref = reinterpret_borrow<Array>(src);
      if (aref && (kIsConst || aref.writeable())) {
        auto fits = Props::conformable(aref);
        if (!fits) {
          return false;
        }
        if (fits.template stride_compatible<Props>()) {
          if constexpr (kIsConst) {
            value.data = reinterpret_cast<Arr*>(aref.data());
          } else {
            value.data = reinterpret_cast<Arr*>(aref.mutable_data());
          }
          return true;
        }
      }
      need_copy = true;
    }
    if constexpr (!kIsConst) {
      return false;
    } else {
      if (!convert) {
        return false;
      }
      Array copy = Array::ensure(src);
      if (!copy) {
        return false;
      }
      auto fits = Props::conformable(copy);
      if (!fits || !fits.template stride_compatible<Props>()) {
        return false;
      }
      value.data = reinterpret_cast<Arr*>(copy.data());
      copy_ = std::move(copy);
      return true;
    }
  }

  // Use py::object (null-initialized) instead of py::array_t whose default
  // constructor allocates a 0-element ndarray on every call.
  std::conditional_t<kIsConst, object, char> copy_{};
};

template <typename PlainObject>
struct type_caster<mujoco::util::EigenRefArg<PlainObject>> {
  using Value = mujoco::util::EigenRefArg<PlainObject>;
  using Scalar = std::remove_cv_t<typename PlainObject::Scalar>;
  using EigenRef = Eigen::Ref<PlainObject>;
  using Props = EigenProps<EigenRef>;
  using Array = array_t<
      Scalar,
      array::forcecast |
          ((Props::row_major ? Props::inner_stride : Props::outer_stride) == 1
               ? array::c_style
           : (Props::row_major ? Props::outer_stride : Props::inner_stride) == 1
               ? array::f_style
               : 0)>;
  static constexpr bool kIsConst = std::is_const_v<PlainObject>;
  static constexpr bool kIsVec = PlainObject::ColsAtCompileTime == 1;
  static constexpr ssize_t kFixedRows = PlainObject::RowsAtCompileTime;

  PYBIND11_TYPE_CASTER(Value, type_caster<EigenRef>::name);

  MUJOCO_ALWAYS_INLINE bool load(handle src, bool convert) {
    if (Py_IS_TYPE(src.ptr(), FastPyArrayType())) {
      const auto* arr = array_proxy(src.ptr());
      const auto* descr = array_descriptor_proxy(arr->descr);
      constexpr int kReqFlags = npy_api::NPY_ARRAY_C_CONTIGUOUS_ |
                                npy_api::NPY_ARRAY_ALIGNED_ |
                                (kIsConst ? 0 : npy_api::NPY_ARRAY_WRITEABLE_);
      if ((arr->flags & kReqFlags) == kReqFlags &&
          descr->type_num == npy_format_descriptor<Scalar>::value &&
          (descr->byteorder == '=' || descr->byteorder == '|')) {
        if constexpr (kIsVec) {
          if (arr->nd == 1 || (arr->nd == 2 && arr->dimensions[1] == 1)) {
            const ssize_t n = arr->dimensions[0];
            if constexpr (kFixedRows != Eigen::Dynamic) {
              if (n != kFixedRows) {
                return false;
              }
            }
            value = {reinterpret_cast<typename Value::Scalar*>(arr->data), n, 1,
                     n};
            return true;
          }
          return false;
        } else if (arr->nd == 2) {
          const ssize_t r = arr->dimensions[0];
          const ssize_t c = arr->dimensions[1];
          value = {reinterpret_cast<typename Value::Scalar*>(arr->data), r, c,
                   c};
          return true;
        }
      }
    }
    return LoadSlow(src, convert);
  }

 private:
  void Assign(typename Value::Scalar* ptr,
              const EigenConformable<Props::row_major>& fits) {
    value = {ptr, fits.rows, fits.cols, fits.stride.outer()};
  }

  PYBIND11_NOINLINE bool LoadSlow(handle src, bool convert) {
    if (isinstance<Array>(src)) {
      auto aref = reinterpret_borrow<Array>(src);
      if (aref && (kIsConst || aref.writeable())) {
        auto fits = Props::conformable(aref);
        if (!fits) {
          return false;
        }
        if (fits.template stride_compatible<Props>()) {
          if constexpr (kIsConst) {
            Assign(aref.data(), fits);
          } else {
            Assign(aref.mutable_data(), fits);
          }
          return true;
        }
      }
    }
    if constexpr (!kIsConst) {
      return false;
    } else {
      if (!convert) {
        return false;
      }
      Array copy = Array::ensure(src);
      if (!copy) {
        return false;
      }
      auto fits = Props::conformable(copy);
      if (!fits || !fits.template stride_compatible<Props>()) {
        return false;
      }
      Assign(copy.data(), fits);
      copy_ = std::move(copy);
      return true;
    }
  }

  std::conditional_t<kIsConst, object, char> copy_{};
};

// Keep the inner caster as a member (unlike pybind11's optional_caster, which
// uses a local variable) so any converting copy_ stays alive through the call
// without touching loader_life_support.
template <typename PlainObject>
struct type_caster<std::optional<mujoco::util::EigenRefArg<PlainObject>>> {
  using Arg = mujoco::util::EigenRefArg<PlainObject>;
  using Inner = type_caster<Arg>;
  using Type = std::optional<Arg>;

  PYBIND11_TYPE_CASTER(Type, Inner::name | make_caster<none>::name);

  MUJOCO_ALWAYS_INLINE bool load(handle src, bool convert) {
    if (!src) {
      return false;
    }
    if (src.is_none()) {
      return true;
    }
    if (!inner_.load(src, convert)) {
      return false;
    }
    value.emplace(static_cast<Arg&>(inner_));
    return true;
  }

 private:
  Inner inner_;
};
}  // namespace pybind11::detail

namespace mujoco::python {
namespace _impl {
template <typename, typename>
struct py_arg_helper {};

template <typename... PyArg, typename... OmittedArg>
struct py_arg_helper<std::tuple<PyArg...>, std::tuple<OmittedArg...>> {
  std::tuple<PyArg...> py_args;
  std::tuple<OmittedArg...> omitted_args;

  static constexpr int n_py_args = std::tuple_size_v<decltype(py_args)>;
  static constexpr int n_omitted_args =
      std::tuple_size_v<decltype(omitted_args)>;
  static_assert(n_omitted_args <= n_py_args,
                "more omitted argument names than function parameters");
  static constexpr int n_kept_args = n_py_args - n_omitted_args;

  // The signature of m.def depends only on the number of named arguments,
  // which is known from the tuple sizes. Which names are kept is decided by a
  // loop at module import, so that the cost of compiling a binding is linear in
  // its number of parameters.
  template <typename... T>
  void def(::pybind11::module_& m, T&&... t) {
    const auto names = names_array(py_args);
    const auto omitted = names_array(omitted_args);
    std::array<const char*, n_kept_args> kept{};
    int n_kept = 0;
    for (const char* name : names) {
      if (is_omitted(name, omitted)) {
        continue;
      }
      if (n_kept < n_kept_args) {
        kept[n_kept] = name;
      }
      ++n_kept;
    }
    if (n_kept != n_kept_args) {
      // This should ideally be a static_assert, but we need C++20 consteval
      // to do that. When using the DEF_WITH_OMITTED_PY_ARGS macro, the
      // static_assert in that macro would trigger first, rendering this
      // branch unreachable.
      throw UnexpectedError(
          "omitted argument names do not match the underlying function "
          "parameter names");
    }
    def_with_names(m, kept, std::make_index_sequence<n_kept_args>(),
                   std::forward<T>(t)...);
  }

 private:
  template <typename... Str>
  static constexpr std::array<const char*, sizeof...(Str)> names_array(
      const std::tuple<Str...>& names) {
    return std::apply(
        [](const auto&... name) {
          return std::array<const char*, sizeof...(Str)>{name...};
        },
        names);
  }

  template <std::size_t N>
  static constexpr bool is_omitted(
      const char* name, const std::array<const char*, N>& omitted) {
    for (const char* omitted_name : omitted) {
      // string_view comparison can be constexpr
      if (std::string_view(name) == std::string_view(omitted_name)) {
        return true;
      }
    }
    return false;
  }

  template <std::size_t N, std::size_t... I, typename... T>
  static void def_with_names(::pybind11::module_& m,
                             const std::array<const char*, N>& kept,
                             std::index_sequence<I...>, T&&... t) {
    m.def(std::forward<T>(t)..., ::pybind11::arg(kept[I])...);
  }
};
}  // namespace _impl

template <typename Tuple>
MUJOCO_ALWAYS_INLINE
static constexpr auto WithNamedArgs(Tuple&& py_args) {
  using ArgTuple = std::remove_cv_t<std::remove_reference_t<Tuple>>;
  return _impl::py_arg_helper<ArgTuple, std::tuple<>>{
    std::forward<Tuple>(py_args), std::tuple<>()};
}

template <typename Tuple1, typename Tuple2>
MUJOCO_ALWAYS_INLINE
static constexpr auto WithNamedArgs(Tuple1&& py_args, Tuple2&& omitted_args) {
  using ArgTuple = std::remove_cv_t<std::remove_reference_t<Tuple1>>;
  using OmittedTuple = std::remove_cv_t<std::remove_reference_t<Tuple2>>;
  return _impl::py_arg_helper<ArgTuple, OmittedTuple>{
    std::forward<Tuple1>(py_args), std::forward<Tuple2>(omitted_args)};
}

template <typename MjTraits>
MUJOCO_ALWAYS_INLINE
static constexpr void Def(::pybind11::module_& m) {
  WithNamedArgs(MjTraits::param_names).def(
      m, MjTraits::name,
      util::UnwrapArgs(InterceptMjErrors(MjTraits::GetFunc())),
      ::pybind11::doc(MjTraits::doc),
      ::pybind11::call_guard<::pybind11::gil_scoped_release>());
}

template <typename MjTraits, typename Func>
MUJOCO_ALWAYS_INLINE
static constexpr void Def(::pybind11::module_& m, Func&& func) {
  WithNamedArgs(MjTraits::param_names).def(
      m, MjTraits::name, util::UnwrapArgs(std::forward<Func>(func)),
      ::pybind11::doc(MjTraits::doc),
      ::pybind11::call_guard<::pybind11::gil_scoped_release>());
}

template <typename MjTraits, typename OmittedArgs, typename Func>
MUJOCO_ALWAYS_INLINE
static constexpr void Def(
    ::pybind11::module_& m, OmittedArgs&& omitted_args, Func&& func) {
  WithNamedArgs(MjTraits::param_names, std::forward<OmittedArgs>(omitted_args))
      .def(m, MjTraits::name, util::UnwrapArgs(std::forward<Func>(func)),
           ::pybind11::doc(MjTraits::doc),
           ::pybind11::call_guard<::pybind11::gil_scoped_release>());
}

// Like Def, but keeps the GIL and omits InterceptMjErrors for trivial,
// infallible O(1) helpers that never log, allocate, or invoke callbacks.
template <typename MjTraits>
MUJOCO_ALWAYS_INLINE
static constexpr void DefLeaf(::pybind11::module_& m) {
  WithNamedArgs(MjTraits::param_names).def(
      m, MjTraits::name,
      util::UnwrapArgs(MjTraits::GetFunc()),
      ::pybind11::doc(MjTraits::doc));
}

template <typename MjTraits, typename Func>
MUJOCO_ALWAYS_INLINE
static constexpr void DefWithGil(::pybind11::module_& m, Func&& func) {
  WithNamedArgs(MjTraits::param_names).def(
      m, MjTraits::name, util::UnwrapArgs(std::forward<Func>(func)),
      ::pybind11::doc(MjTraits::doc));
}

// Should only be invoked via the DEF_WITH_OMITTED_PY_ARGS macro.
template <typename MjTraits, typename OmittedArgsTuple>
struct DefWithOmittedPyArgsImpl {
  OmittedArgsTuple omitted_args;
  template <typename Func>
  constexpr auto operator()(::pybind11::module_& m, Func&& func) {
    return Def<MjTraits>(m, omitted_args, std::forward<Func>(func));
  }
};
}  // namespace mujoco::python

#endif  // MUJOCO_PYTHON_FUNCTIONS_H_
