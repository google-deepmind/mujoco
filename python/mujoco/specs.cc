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

#include <Python.h>

#include <algorithm>
#include <array>
#include <cstddef>  // IWYU pragma: keep
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>  // IWYU pragma: keep
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>  // IWYU pragma: keep

#include <mujoco/mjspec.h>  // IWYU pragma: keep
#include <mujoco/mujoco.h>
#include "errors.h"
#include "indexers.h"  // IWYU pragma: keep
#include "raw.h"
#include "specs_wrapper.h"  // IWYU pragma: keep
#include "structs.h"        // IWYU pragma: keep
#include "vfs.h"
#include <pybind11/cast.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

namespace py = ::pybind11;

namespace mujoco::python {

namespace {
MjVfs::Lease GetOpenVfs(MjVfs* vfs) {
  if (vfs) {
    MjVfs::Lease lease = vfs->AcquireLease();
    if (!lease) {
      throw py_runtime_error("VFS is closed");
    }
    return lease;
  }
  return {};
}

MjVfs::Lease GetOpenVfs(std::optional<MjVfs*> vfs) {
  return GetOpenVfs(vfs.value_or(nullptr));
}

bool DefaultBelongsToSpec(const raw::MjSpec* spec,
                          const raw::MjsDefault* default_) {
  const mjString* name = mjs_getName(default_->element);
  return name && mjs_findDefault(spec, name->c_str()) == default_;
}

raw::MjsFlex* AddFlexWithDefault(raw::MjSpec* spec,
                                 const raw::MjsDefault* default_) {
  if (default_ && !DefaultBelongsToSpec(spec, default_)) {
    throw pybind11::value_error("default does not belong to this spec");
  }
  return mjs_addFlexDefault(spec, default_);
}

void RequireAttachedElement(const raw::MjsElement* el) {
  // Embedded plugins have el == nullptr; elements whose owning spec was
  // destroyed have mjs_getSpec(el) == nullptr. spec.copy() copies mjCPlugin via
  // CopyPlugin/CopyExplicitPlugin without setting compiler, so attached copied
  // plugins have mjs_getCompiler(el) == nullptr.
  if (!el || !mjs_getSpec(el) ||
      (el->elemtype != mjOBJ_PLUGIN && !mjs_getCompiler(el))) {
    throw pybind11::value_error("Element is not attached to a spec.");
  }
}

void SetFrameImpl(raw::MjsElement* el, raw::MjsFrame& frame) {
  RequireAttachedElement(el);
  if (!frame.element || !mjs_getParent(frame.element)) {
    throw pybind11::value_error("Frame has no parent body.");
  }
  if (el->elemtype == mjOBJ_FRAME) {
    for (const raw::MjsFrame* cur = &frame; cur;
         cur = cur->element ? mjs_getFrame(cur->element) : nullptr) {
      if (cur->element == el) {
        throw pybind11::value_error("Frame cycle detected.");
      }
    }
  }
  if (mjs_setFrame(el, &frame) != 0) {
    throw pybind11::value_error(mjs_getError(mjs_getSpec(el)));
  }
}
}  // namespace

template <typename LoadFunc>
static raw::MjSpec* LoadSpecFileImpl(const std::string& filename,
                                     const std::vector<_impl::VfsAsset>& assets,
                                     LoadFunc&& loadfunc) {
  mjVFS vfs;
  std::unique_ptr<mjVFS, decltype(&mj_deleteVFS)> vfs_guard(nullptr,
                                                            &mj_deleteVFS);
  if (!assets.empty()) {
    mj_defaultVFS(&vfs);
    vfs_guard.reset(&vfs);
    for (const auto& asset : assets) {
      std::string buffer_name = _impl::StripPath(asset.name);
      const int vfs_error = _impl::MountBorrowedBufferVFS(
          vfs_guard.get(), buffer_name.c_str(), asset.content,
          asset.content_size);
      if (vfs_error) {
        if (vfs_error == 2) {
          throw py::value_error("Repeated file name in assets dict: " +
                                buffer_name);
        } else {
          throw py::value_error("Asset failed to load: " + buffer_name);
        }
      }
    }
  }

  return loadfunc(filename.c_str(), vfs_guard.get());
}

template <typename T>
struct MjTypeVec {
  struct Iterator {
    using iterator_category = std::input_iterator_tag;
    using value_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = const T*;
    using reference = const T&;

    const MjTypeVec* vec;
    int index;

    const T& operator*() const { return vec->data()[index]; }
    Iterator& operator++() {
      ++index;
      return *this;
    }
    bool operator==(const Iterator& other) const {
      if (other.index < 0) return index >= vec->size();
      if (index < 0) return other.index >= vec->size();
      return index == other.index;
    }
    bool operator!=(const Iterator& other) const { return !(*this == other); }
  };

  MjTypeVec(T* data, int size) : ptr(data), fixed_size(size) {}
  explicit MjTypeVec(std::vector<T>* vec) : vec(vec) {}

  T* data() const { return vec ? vec->data() : ptr; }
  int size() const { return vec ? static_cast<int>(vec->size()) : fixed_size; }

  std::vector<T>* vec = nullptr;
  T* ptr = nullptr;
  int fixed_size = 0;
};

template <typename T>
void DefineArray(py::module& m, const std::string& typestr) {
  using Class = MjTypeVec<T>;
  using Iterator = typename Class::Iterator;
  py::class_<Class>(m, typestr.c_str())
      .def("__getitem__",
           [](Class& v, int i) {
             if (i < 0 || i >= v.size()) {
               throw py::index_error("Index out of range.");
             }
             return v.data()[i];
           })
      .def("__setitem__",
           [](Class& v, int i, T c) {
             if (i < 0 || i >= v.size()) {
               throw py::index_error("Index out of range.");
             }
             v.data()[i] = std::move(c);
           })
      .def("__len__", [](Class& v) { return v.size(); })
      .def(
          "__iter__",
          [](Class& v) {
            return py::make_iterator(Iterator{&v, 0}, Iterator{&v, -1});
          },
          py::keep_alive<0, 1>(), py::return_value_policy::reference_internal);
};

static std::string addPrefixAndSuffix(const std::string& original_path,
                                      const std::string& prefix_to_add,
                                      const std::string& suffix_to_add) {
  size_t slash = original_path.find_last_of("/\\");
  size_t filename = slash == std::string::npos ? 0 : slash + 1;
  size_t extension = original_path.rfind('.');
  if (extension == std::string::npos || extension < filename) {
    extension = original_path.size();
  }
  return original_path.substr(0, filename) + prefix_to_add +
         original_path.substr(filename, extension - filename) + suffix_to_add +
         original_path.substr(extension);
}

constexpr std::array<mjtObj, 4> kFileAssetTypes = {
    mjOBJ_MESH, mjOBJ_TEXTURE, mjOBJ_HFIELD, mjOBJ_SKIN};

// Preserve URI and drive prefixes when normalizing a VFS path.
static std::size_t AssetPathPrefix(const std::string& path) {
  if (const auto* provider = mjp_findProvider(path.c_str())) {
    std::size_t n = std::strlen(provider->prefix) + 1;
    while (n < path.size() && (path[n] == '/' || path[n] == '\\')) ++n;
    return n;
  }
  if (!path.empty() && (path[0] == '/' || path[0] == '\\')) return 1;
  std::size_t n = path.find(":/");
  if (n == std::string::npos) n = path.find(":\\");
  return n == std::string::npos ? 0 : n + 2;
}

static std::string NormalizeAssetPath(std::string path) {
  std::replace(path.begin(), path.end(), '\\', '/');
  std::size_t prefix = AssetPathPrefix(path);
  std::filesystem::path relative(path.substr(prefix));
  return path.substr(0, prefix) + relative.lexically_normal().generic_string();
}

static std::string ResolveAssetPath(raw::MjsElement* asset, std::string path) {
  const auto* compiler = mjs_getCompiler(asset);
  auto* origin = mjs_getOriginSpec(asset);
  if (!origin) origin = mjs_getSpec(asset);
  if (mjs_getSpec(asset)->strippath) {
    path = path.substr(path.find_last_of("/\\") + 1);
  }
  auto combine = [](const char* dir, const std::string& file) {
    return NormalizeAssetPath(AssetPathPrefix(file) || !*dir
                                  ? file : std::string(dir) + "/" + file);
  };
  const char* dir = mjs_getString(asset->elemtype == mjOBJ_TEXTURE
                                    ? compiler->texturedir : compiler->meshdir);
  return combine(mjs_getString(origin->modelfiledir), combine(dir, path));
}

static void RenameAssetFiles(raw::MjsElement* asset, const std::string& prefix,
                             const std::string& suffix,
                             const std::unordered_set<std::string>& asset_paths,
                             const std::unordered_set<std::string>& asset_names) {
  auto renamed_path = [&](const char* path) -> std::optional<std::string> {
    if (!*path || !asset_names.count(_impl::StripPath(path))) {
      return std::nullopt;
    }
    std::string resolved = ResolveAssetPath(asset, path);
    // Exact dictionary paths win over providers, which win over the VFS's
    // legacy case-insensitive basename fallback.
    if (!asset_paths.count(resolved)) {
      if (mjp_findProvider(resolved.c_str())) return std::nullopt;
      for (std::size_t end = resolved.find_last_of("/\\");
           end != std::string::npos;) {
        if (mjp_findArchiveProvider(resolved.substr(0, end).c_str())) {
          return std::nullopt;
        }
        if (!end) break;
        end = resolved.find_last_of("/\\", end - 1);
      }
    }
    return addPrefixAndSuffix(path, prefix, suffix);
  };
  mjString* file = nullptr;
  switch (asset->elemtype) {
    case mjOBJ_MESH:
      file = mjs_asMesh(asset)->file;
      break;
    case mjOBJ_HFIELD:
      file = mjs_asHField(asset)->file;
      break;
    case mjOBJ_SKIN:
      file = mjs_asSkin(asset)->file;
      break;
    case mjOBJ_TEXTURE: {
      auto* texture = mjs_asTexture(asset);
      file = texture->file;
      for (int i = 0;; ++i) {
        const char* cubefile = mjs_getInStringVec(texture->cubefiles, i);
        if (!cubefile) break;
        if (auto renamed = renamed_path(cubefile)) {
          mjs_setInStringVec(texture->cubefiles, i, renamed->c_str());
        }
      }
      break;
    }
    default:
      return;
  }
  if (auto renamed = renamed_path(mjs_getString(file))) {
    mjs_setString(file, renamed->c_str());
  }
}

namespace {

enum ElementCap : std::uint8_t {
  kCapNone = 0,
  kCapSignature = 1 << 0,
  kCapId = 1 << 1,
  kCapName = 1 << 2,
  kCapCompiler = 1 << 3,
  kCapClassname = 1 << 4,
  kCapFrame = 1 << 5,
};

struct BoundClassMeta {
  const PyTypeObject* type = nullptr;
  const py::detail::type_info* tinfo = nullptr;
  bool is_mjspec = false;
};

struct ElementClassMeta {
  const PyTypeObject* type = nullptr;
  const py::detail::type_info* tinfo = nullptr;
  std::size_t element_offset = 0;
  std::uint8_t caps = kCapNone;
  bool delete_checks_error = true;
  bool classname_checks_spec = false;
};

// Populated solely during single-phase module init before any spec object is
// exposed; read-only thereafter (safe under Py_GIL_DISABLED).
std::unordered_map<const PyTypeObject*, ElementClassMeta>&
RegisteredElements() {
  static auto* map = []() {
    auto* m = new std::unordered_map<const PyTypeObject*, ElementClassMeta>();
    m->reserve(32);
    return m;
  }();
  return *map;
}

const BoundClassMeta* MakeBoundClassMeta(py::handle cls, bool is_mjspec) {
  static auto* metas = new std::vector<std::unique_ptr<BoundClassMeta>>();
  auto* py_type = reinterpret_cast<PyTypeObject*>(cls.ptr());
  // Pin a process-lifetime strong reference so py_type and its pybind11
  // type_info can never be deallocated or ABA-reused.
  Py_INCREF(cls.ptr());
  auto meta = std::make_unique<BoundClassMeta>(BoundClassMeta{
      py_type, py::detail::get_type_info(py_type), is_mjspec});
  const BoundClassMeta* ptr = meta.get();
  metas->push_back(std::move(meta));
  return ptr;
}

template <typename Raw>
void RegisterElementClass(py::handle cls, bool delete_checks_error = true,
                          bool classname_checks_spec = false) {
  auto* py_type = reinterpret_cast<PyTypeObject*>(cls.ptr());
  auto [it, inserted] = RegisteredElements().emplace(
      py_type, ElementClassMeta{py_type, py::detail::get_type_info(py_type),
                                offsetof(Raw, element), kCapNone,
                                delete_checks_error, classname_checks_spec});
  if (inserted) {
    // Pin a process-lifetime strong reference so py_type and its pybind11
    // type_info can never be deallocated or ABA-reused.
    Py_INCREF(cls.ptr());
  }
}

void AddElementCaps(py::handle cls, std::uint8_t caps) {
  auto* py_type = reinterpret_cast<PyTypeObject*>(cls.ptr());
  auto it = RegisteredElements().find(py_type);
  if (it != RegisteredElements().end()) {
    it->second.caps |= caps;
  }
}

PYBIND11_NOINLINE void* ExtractStructPtr(py::handle self,
                                         const BoundClassMeta* cls_meta) {
  PyObject* obj = self.ptr();
  if (!PyObject_TypeCheck(obj, const_cast<PyTypeObject*>(cls_meta->type))) {
    throw py::type_error(std::string("incompatible self argument: expected ") +
                         cls_meta->type->tp_name);
  }
  auto* inst = reinterpret_cast<py::detail::instance*>(obj);
  auto v_h = inst->get_value_and_holder(cls_meta->tinfo,
                                        /*throw_if_missing=*/false);
  if (!v_h.inst || !v_h.instance_registered() || !v_h.value_ptr()) {
    throw py::type_error("uninitialized spec object");
  }
  void* ptr = v_h.value_ptr();
  if (cls_meta->is_mjspec) {
    void* raw_spec = static_cast<MjSpec*>(ptr)->ptr;
    if (!raw_spec) {
      throw py::type_error("uninitialized spec object");
    }
    return raw_spec;
  }
  return ptr;
}

template <typename T>
PYBIND11_NOINLINE T* ExtractInitializedPtr(py::handle obj,
                                           bool allow_none = false) {
  if (allow_none && obj.is_none()) {
    return nullptr;
  }
  const py::detail::type_info* ti = py::detail::get_type_info(typeid(T));
  if (!ti || !PyObject_TypeCheck(obj.ptr(), ti->type)) {
    throw py::type_error(std::string("expected ") +
                         (ti ? ti->type->tp_name : "object") + ", got " +
                         Py_TYPE(obj.ptr())->tp_name);
  }
  auto* inst = reinterpret_cast<py::detail::instance*>(obj.ptr());
  auto v_h = inst->get_value_and_holder(ti, /*throw_if_missing=*/false);
  if (!v_h.inst || !v_h.instance_registered() || !v_h.value_ptr()) {
    throw py::type_error("uninitialized spec object");
  }
  return static_cast<T*>(v_h.value_ptr());
}

PYBIND11_NOINLINE MjSpec* ExtractInitializedSpec(py::handle obj) {
  MjSpec* spec = ExtractInitializedPtr<MjSpec>(obj);
  if (!spec->ptr) {
    throw py::type_error("uninitialized spec object");
  }
  return spec;
}

PYBIND11_NOINLINE std::pair<raw::MjsElement*, const ElementClassMeta*>
ExtractElement(py::handle obj, std::uint8_t required_cap = kCapNone,
               bool allow_null_element = false) {
  PyTypeObject* tp = Py_TYPE(obj.ptr());
  const auto& map = RegisteredElements();
  auto extract_from =
      [&](const ElementClassMeta* meta) -> std::pair<bool, raw::MjsElement*> {
    auto* inst = reinterpret_cast<py::detail::instance*>(obj.ptr());
    auto v_h =
        inst->get_value_and_holder(meta->tinfo, /*throw_if_missing=*/false);
    if (!v_h.inst || !v_h.instance_registered() || !v_h.holder_constructed() ||
        !v_h.value_ptr()) {
      return {false, nullptr};
    }
    auto* base = static_cast<char*>(v_h.value_ptr());
    raw::MjsElement* el =
        *reinterpret_cast<raw::MjsElement**>(base + meta->element_offset);
    if (!allow_null_element && !el) {
      throw py::value_error("Element is not attached to a spec.");
    }
    return {true, el};
  };

  // Fast path: direct lookup by exact type without locking pybind11 internals.
  if (auto it = map.find(tp); it != map.end()) {
    const ElementClassMeta* meta = &it->second;
    if ((meta->caps & required_cap) != required_cap) {
      throw py::type_error(std::string("operation not supported on ") +
                           tp->tp_name);
    }
    auto [ok, el] = extract_from(meta);
    if (!ok) {
      throw py::type_error("uninitialized spec element");
    }
    return {el, meta};
  }

  // Slow path: Python subclasses (or non-element objects); walk __mro__
  // instead of py::detail::all_type_info(tp) so arbitrary types neither lock
  // pybind11 internals nor insert weakrefs into pybind11's type cache.
  bool found_any = false;
  bool found_cap = false;
  py::object mro = py::getattr(py::handle(reinterpret_cast<PyObject*>(tp)),
                               "__mro__", py::none());
  if (py::isinstance<py::tuple>(mro)) {
    for (py::handle base_obj : py::reinterpret_borrow<py::tuple>(mro)) {
      auto it = map.find(reinterpret_cast<const PyTypeObject*>(base_obj.ptr()));
      if (it == map.end()) {
        continue;
      }
      const ElementClassMeta* meta = &it->second;
      if (!PyObject_TypeCheck(obj.ptr(),
                              const_cast<PyTypeObject*>(meta->type))) {
        continue;
      }
      found_any = true;
      if ((meta->caps & required_cap) != required_cap) {
        continue;
      }
      found_cap = true;
      auto [ok, el] = extract_from(meta);
      if (!ok) {
        continue;
      }
      return {el, meta};
    }
  }
  if (found_cap) {
    throw py::type_error("uninitialized spec element");
  }
  if (found_any) {
    throw py::type_error(std::string("operation not supported on ") +
                         tp->tp_name);
  }
  throw py::type_error(std::string("expected a MuJoCo spec element, got ") +
                       tp->tp_name);
}

template <typename T>
T CastArg(py::handle val, const char* name) {
  try {
    return py::cast<T>(val);
  } catch (const py::cast_error&) {
    throw py::type_error(std::string("Invalid type for argument '") + name +
                         "'.");
  }
}

template <typename T>
std::vector<T> CastSequenceArg(py::handle val, const char* name) {
  if (py::isinstance<py::str>(val) || py::isinstance<py::bytes>(val)) {
    throw py::type_error(std::string("Invalid type for argument '") + name +
                         "'.");
  }
  return CastArg<std::vector<T>>(val, name);
}

template <typename T>
PYBIND11_NOINLINE void ReadFixedArrayInto(T* dst, std::size_t n, py::handle val,
                                          bool allow_iterable,
                                          const char* arg_name) {
  auto make_type_error = [&](const char* prop_msg) {
    if (arg_name) {
      return py::type_error(std::string("Invalid type for argument '") +
                            arg_name + "'.");
    }
    return py::type_error(prop_msg);
  };
  auto make_len_error = [&](const char* prop_kind) {
    if (arg_name) {
      return py::value_error(std::string(arg_name) +
                             " should be a list/array of size " +
                             std::to_string(n) + ".");
    }
    return py::value_error(std::string("expected ") + prop_kind + " of size " +
                           std::to_string(n));
  };
  if (py::isinstance<py::str>(val) || py::isinstance<py::bytes>(val)) {
    throw make_type_error("expected a numeric array or sequence");
  }
  if (py::isinstance<py::array>(val)) {
    auto raw_arr = py::reinterpret_borrow<py::array>(val);
    char kind = raw_arr.dtype().kind();
    if constexpr (std::is_integral_v<T>) {
      if (kind != 'i' && kind != 'u' && kind != 'b') {
        throw make_type_error("expected an integer array");
      }
    } else {
      if (kind != 'i' && kind != 'u' && kind != 'f' && kind != 'b') {
        throw make_type_error("expected a numeric array");
      }
    }
    bool ok_shape = (raw_arr.ndim() == 1 &&
                     static_cast<std::size_t>(raw_arr.shape(0)) == n) ||
                    (raw_arr.ndim() == 2 &&
                     ((static_cast<std::size_t>(raw_arr.shape(0)) == n &&
                       raw_arr.shape(1) == 1) ||
                      (raw_arr.shape(0) == 1 &&
                       static_cast<std::size_t>(raw_arr.shape(1)) == n)));
    if (!ok_shape) {
      throw make_len_error("an array");
    }
    auto arr =
        py::array_t<T, py::array::c_style | py::array::forcecast>::ensure(val);
    if (!arr) {
      throw make_type_error("could not convert array to target dtype");
    }
    std::memmove(dst, arr.data(), n * sizeof(T));
    return;
  }
  std::array<T, 16> stack_buf;
  T* buf = n <= stack_buf.size() ? stack_buf.data() : nullptr;
  std::vector<T> heap_buf;
  if (!buf) {
    heap_buf.resize(n);
    buf = heap_buf.data();
  }
  if (PySequence_Check(val.ptr())) {
    Py_ssize_t len = PySequence_Size(val.ptr());
    if (len < 0) {
      throw py::error_already_set();
    }
    if (static_cast<std::size_t>(len) != n) {
      throw make_len_error("a sequence");
    }
    for (std::size_t i = 0; i < n; ++i) {
      py::object item = py::reinterpret_steal<py::object>(
          PySequence_GetItem(val.ptr(), static_cast<Py_ssize_t>(i)));
      if (!item) {
        throw py::error_already_set();
      }
      try {
        buf[i] = py::cast<T>(item);
      } catch (const py::cast_error&) {
        throw make_type_error("expected numeric elements");
      }
    }
    std::memcpy(dst, buf, n * sizeof(T));
    return;
  }
  if (!allow_iterable) {
    throw make_type_error("expected a numeric array or sequence");
  }
  py::iterator it;
  try {
    it = py::iter(val);
  } catch (py::error_already_set& e) {
    if (!e.matches(PyExc_TypeError)) {
      throw;
    }
    throw make_type_error("expected a numeric array or sequence");
  }
  std::size_t count = 0;
  for (; it != py::iterator::sentinel(); ++it) {
    if (count >= n) {
      throw make_len_error("a sequence");
    }
    try {
      buf[count++] = py::cast<T>(*it);
    } catch (const py::cast_error&) {
      throw make_type_error("expected numeric elements");
    }
  }
  if (count != n) {
    throw make_len_error("a sequence");
  }
  std::memcpy(dst, buf, n * sizeof(T));
}

template <typename T>
void AssignFixedArray(T* dst, std::size_t n, py::handle rhs) {
  ReadFixedArrayInto(dst, n, rhs, /*allow_iterable=*/false,
                     /*arg_name=*/nullptr);
}

template <typename T>
PYBIND11_NOINLINE void AssignStdVector(std::vector<T>* dst, py::handle rhs) {
  std::vector<T> tmp;
  tmp.reserve(py::len(rhs));
  for (auto val : rhs) {
    tmp.push_back(py::cast<T>(val));
  }
  *dst = std::move(tmp);
}

PYBIND11_NOINLINE void SetByteVec(mjByteVec* dst, py::handle rhs) {
  _impl::ScopedBuffer buf(rhs);
  if (buf.size() == 0) {
    dst->clear();
    return;
  }
  mjByteVec tmp;
  {
    py::gil_scoped_release no_gil;
    const auto* src = static_cast<const std::byte*>(buf.data());
    tmp.assign(src, src + buf.size());
  }
  dst->swap(tmp);
}

template <typename T>
PYBIND11_NOINLINE py::list GetVecVec(const std::vector<std::vector<T>>& src) {
  py::list list;
  for (const auto& inner_vec : src) {
    py::list inner_list;
    for (const auto& val : inner_vec) {
      inner_list.append(val);
    }
    list.append(std::move(inner_list));
  }
  return list;
}

template <typename T>
PYBIND11_NOINLINE void SetVecVec(std::vector<std::vector<T>>* dst,
                                 py::handle rhs) {
  std::vector<std::vector<T>> tmp;
  tmp.reserve(py::len(rhs));
  for (auto inner_list : rhs) {
    tmp.push_back(py::cast<std::vector<T>>(inner_list));
  }
  *dst = std::move(tmp);
}

using BoxEnumFn = py::object (*)(int);

template <typename E>
py::object BoxEnum(int v) {
  static_assert(sizeof(E) == sizeof(int));
  return py::cast(static_cast<E>(v));
}

struct SubStructOps {
  py::object (*get)(void* field_ptr, py::handle parent);
  void (*set)(void* field_ptr, py::handle rhs);
};

template <typename T>
inline constexpr SubStructOps kSubStructOps = {
    +[](void* field_ptr, py::handle parent) -> py::object {
      return py::cast(static_cast<T*>(field_ptr),
                      py::return_value_policy::reference_internal, parent);
    },
    +[](void* field_ptr, py::handle rhs) {
      *static_cast<T*>(field_ptr) = *ExtractInitializedPtr<T>(rhs);
    },
};

template <>
inline constexpr SubStructOps kSubStructOps<raw::MjsPlugin> = {
    +[](void* field_ptr, py::handle parent) -> py::object {
      return py::cast(static_cast<raw::MjsPlugin*>(field_ptr),
                      py::return_value_policy::reference_internal, parent);
    },
    +[](void* field_ptr, py::handle rhs) {
      auto& dst = *static_cast<raw::MjsPlugin*>(field_ptr);
      const auto& src = *ExtractInitializedPtr<raw::MjsPlugin>(rhs);
      if (dst.name && src.name) *dst.name = *src.name;
      if (dst.plugin_name && src.plugin_name) {
        *dst.plugin_name = *src.plugin_name;
      }
      dst.active = src.active;
      if (dst.info && src.info) *dst.info = *src.info;
    },
};

template <>
inline constexpr SubStructOps kSubStructOps<raw::MjsCompiler> = {
    +[](void* field_ptr, py::handle parent) -> py::object {
      return py::cast(static_cast<raw::MjsCompiler*>(field_ptr),
                      py::return_value_policy::reference_internal, parent);
    },
    +[](void* field_ptr, py::handle rhs) {
      auto& dst = *static_cast<raw::MjsCompiler*>(field_ptr);
      const auto& src = *ExtractInitializedPtr<raw::MjsCompiler>(rhs);
      mjString* meshdir = dst.meshdir;
      mjString* texturedir = dst.texturedir;
      dst = src;
      dst.meshdir = meshdir;
      dst.texturedir = texturedir;
      if (dst.meshdir && src.meshdir) *dst.meshdir = *src.meshdir;
      if (dst.texturedir && src.texturedir) {
        *dst.texturedir = *src.texturedir;
      }
    },
};

template <typename T>
inline constexpr SubStructOps kSubStructPtrOps = {
    +[](void* field_ptr, py::handle parent) -> py::object {
      return py::cast(*static_cast<T**>(field_ptr),
                      py::return_value_policy::reference_internal, parent);
    },
    nullptr,
};

enum class FieldKind : std::uint8_t {
  kInt,
  kDouble,
  kFloat,
  kNum,
  kByte,
  kBool,
  kUint64,
  kSize,
  kEnum,
  kIntArray,
  kFloatArray,
  kDoubleArray,
  kNumArray,
  kCharArray,
  kFrameScale,
  kString,
  kIntVec,
  kFloatVec,
  kDoubleVec,
  kByteVec,
  kStringVec,
  kMaterialTextures,
  kIntVecVec,
  kFloatVecVec,
  kSubStruct,
  kSubStructPtr,
};

struct FieldDesc {
  const char* name;
  std::size_t offset;
  FieldKind kind;
  std::uint16_t extent;
  BoxEnumFn box_enum;
  const SubStructOps* sub_struct;
  const char* py_type;
};

template <FieldKind Kind, std::uint16_t Extent, typename MemberT>
constexpr bool ValidateFieldMember() {
  using T = std::remove_cv_t<MemberT>;
  if constexpr (Kind == FieldKind::kInt) {
    return std::is_same_v<T, int> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kDouble) {
    return std::is_same_v<T, double> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kFloat) {
    return std::is_same_v<T, float> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kNum) {
    return std::is_same_v<T, mjtNum> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kByte) {
    return std::is_same_v<T, mjtByte> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kBool) {
    return std::is_same_v<T, mjtBool> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kUint64) {
    return std::is_same_v<T, uint64_t> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kSize) {
    return std::is_same_v<T, mjtSize> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kEnum) {
    return std::is_enum_v<T> && sizeof(T) == sizeof(int) && Extent == 0;
  } else if constexpr (Kind == FieldKind::kIntArray) {
    return std::is_array_v<T> && std::is_same_v<std::remove_extent_t<T>, int> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == FieldKind::kFloatArray) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, float> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == FieldKind::kDoubleArray ||
                       Kind == FieldKind::kFrameScale) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, double> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == FieldKind::kNumArray) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, mjtNum> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == FieldKind::kCharArray) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, char> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == FieldKind::kString) {
    return std::is_same_v<T, mjString*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kIntVec) {
    return std::is_same_v<T, mjIntVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kFloatVec) {
    return std::is_same_v<T, mjFloatVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kDoubleVec) {
    return std::is_same_v<T, mjDoubleVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kByteVec) {
    return std::is_same_v<T, mjByteVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kStringVec ||
                       Kind == FieldKind::kMaterialTextures) {
    return std::is_same_v<T, mjStringVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kIntVecVec) {
    return std::is_same_v<T, mjIntVecVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kFloatVecVec) {
    return std::is_same_v<T, mjFloatVecVec*> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kSubStruct) {
    return std::is_class_v<T> && !std::is_pointer_v<T> && Extent == 0;
  } else if constexpr (Kind == FieldKind::kSubStructPtr) {
    return std::is_pointer_v<T> && std::is_class_v<std::remove_pointer_t<T>> &&
           Extent == 0;
  } else {
    return false;
  }
}

template <FieldKind Kind, std::uint16_t Extent, typename MemberT>
constexpr FieldDesc MakeFieldDesc(const char* name, std::size_t offset,
                                  const char* py_type = nullptr) {
  static_assert(ValidateFieldMember<Kind, Extent, MemberT>(),
                "FieldDesc kind/extent does not match C++ member type");
  using T = std::remove_cv_t<MemberT>;
  BoxEnumFn box_enum = nullptr;
  const SubStructOps* sub_struct = nullptr;
  if constexpr (Kind == FieldKind::kEnum) {
    box_enum = &BoxEnum<T>;
  } else if constexpr (Kind == FieldKind::kSubStruct) {
    sub_struct = &kSubStructOps<T>;
  } else if constexpr (Kind == FieldKind::kSubStructPtr) {
    sub_struct = &kSubStructPtrOps<std::remove_pointer_t<T>>;
  }
  return FieldDesc{name, offset, Kind, Extent, box_enum, sub_struct, py_type};
}

const char* FieldPyType(const FieldDesc* desc) {
  if (desc->py_type) {
    return desc->py_type;
  }
  switch (desc->kind) {
    case FieldKind::kInt:
    case FieldKind::kByte:
    case FieldKind::kUint64:
    case FieldKind::kSize:
      return "int";
    case FieldKind::kDouble:
    case FieldKind::kFloat:
    case FieldKind::kNum:
      return "float";
    case FieldKind::kBool:
      return "bool";
    case FieldKind::kIntArray:
      return "numpy.typing.NDArray[numpy.int32]";
    case FieldKind::kFloatArray:
      return "numpy.typing.NDArray[numpy.float32]";
    case FieldKind::kDoubleArray:
    case FieldKind::kFrameScale:
      return "numpy.typing.NDArray[numpy.float64]";
    case FieldKind::kNumArray:
      return sizeof(mjtNum) == sizeof(float)
                 ? "numpy.typing.NDArray[numpy.float32]"
                 : "numpy.typing.NDArray[numpy.float64]";
    case FieldKind::kCharArray:
      return "mujoco._specs.MjCharVec";
    case FieldKind::kString:
      return "str | None";
    case FieldKind::kIntVec:
      return "mujoco._specs.MjIntVec";
    case FieldKind::kFloatVec:
      return "mujoco._specs.MjFloatVec";
    case FieldKind::kDoubleVec:
      return "mujoco._specs.MjDoubleVec";
    case FieldKind::kByteVec:
      return "bytes";
    case FieldKind::kStringVec:
    case FieldKind::kMaterialTextures:
      return "mujoco._specs.MjStringVec";
    case FieldKind::kIntVecVec:
    case FieldKind::kFloatVecVec:
      return "list";
    case FieldKind::kEnum:
    case FieldKind::kSubStruct:
    case FieldKind::kSubStructPtr:
      return "object";
  }
  return "object";
}

std::string FieldSetterPyType(const FieldDesc* desc) {
  switch (desc->kind) {
    case FieldKind::kEnum:
      return std::string(FieldPyType(desc)) + " | int";
    case FieldKind::kString:
      return "str";
    case FieldKind::kByteVec:
      return PYBIND11_BUFFER_TYPE_HINT;
    case FieldKind::kIntArray:
    case FieldKind::kIntVec:
      return "collections.abc.Sequence[int]";
    case FieldKind::kFloatArray:
    case FieldKind::kDoubleArray:
    case FieldKind::kNumArray:
    case FieldKind::kFloatVec:
    case FieldKind::kDoubleVec:
      return "collections.abc.Sequence[float]";
    case FieldKind::kFrameScale:
      return "float | collections.abc.Sequence[float]";
    case FieldKind::kCharArray:
    case FieldKind::kStringVec:
      return "str | collections.abc.Sequence[str]";
    case FieldKind::kMaterialTextures:
      return "collections.abc.Sequence[str]";
    case FieldKind::kIntVecVec:
      return "collections.abc.Sequence[collections.abc.Sequence[int]]";
    case FieldKind::kFloatVecVec:
      return "collections.abc.Sequence[collections.abc.Sequence[float]]";
    default:
      return FieldPyType(desc);
  }
}

PYBIND11_NOINLINE mjStringVec ReadMaterialTextures(py::handle val,
                                                   bool reject_str) {
  if (reject_str &&
      (py::isinstance<py::str>(val) || py::isinstance<py::bytes>(val))) {
    throw py::type_error("Invalid type for argument 'textures'.");
  }
  auto bad_len = [](std::size_t got) {
    return py::value_error(
        "material.textures must have exactly " + std::to_string(mjNTEXROLE) +
        " elements, got " + std::to_string(got) + ". Assign a list of " +
        std::to_string(mjNTEXROLE) +
        " texture names (use empty strings '' for unused slots).");
  };
  if (py::isinstance<py::array>(val)) {
    auto raw_arr = py::reinterpret_borrow<py::array>(val);
    if (raw_arr.ndim() != 1 || raw_arr.shape(0) != mjNTEXROLE) {
      throw bad_len(raw_arr.ndim() == 1
                        ? static_cast<std::size_t>(raw_arr.shape(0))
                        : static_cast<std::size_t>(raw_arr.size()));
    }
  } else if (py::len(val) != mjNTEXROLE) {
    throw bad_len(py::len(val));
  }
  mjStringVec tmp;
  tmp.reserve(mjNTEXROLE);
  for (auto item : val) {
    if (tmp.size() >= mjNTEXROLE) {
      throw bad_len(tmp.size() + 1);
    }
    if (reject_str) {
      tmp.push_back(CastArg<std::string>(item, "textures"));
    } else {
      tmp.push_back(py::cast<std::string>(item));
    }
  }
  if (tmp.size() != mjNTEXROLE) {
    throw bad_len(tmp.size());
  }
  return tmp;
}

PYBIND11_NOINLINE py::object GetFieldValue(py::handle self,
                                           const BoundClassMeta* cls_meta,
                                           const FieldDesc* desc) {
  char* base = static_cast<char*>(ExtractStructPtr(self, cls_meta));
  void* fp = base + desc->offset;
  switch (desc->kind) {
    case FieldKind::kInt:
      return py::int_(*static_cast<const int*>(fp));
    case FieldKind::kDouble:
      return py::float_(*static_cast<const double*>(fp));
    case FieldKind::kFloat:
      return py::float_(*static_cast<const float*>(fp));
    case FieldKind::kNum:
      return py::float_(*static_cast<const mjtNum*>(fp));
    case FieldKind::kByte:
      return py::int_(*static_cast<const mjtByte*>(fp));
    case FieldKind::kBool:
      return py::bool_(*static_cast<const mjtBool*>(fp));
    case FieldKind::kUint64:
      return py::cast(*static_cast<const uint64_t*>(fp));
    case FieldKind::kSize:
      return py::cast(*static_cast<const mjtSize*>(fp));
    case FieldKind::kEnum: {
      int v = 0;
      std::memcpy(&v, fp, sizeof(int));
      return desc->box_enum(v);
    }
    case FieldKind::kIntArray:
      return py::array_t<int>(static_cast<py::ssize_t>(desc->extent),
                              static_cast<int*>(fp), self);
    case FieldKind::kFloatArray:
      return py::array_t<float>(static_cast<py::ssize_t>(desc->extent),
                                static_cast<float*>(fp), self);
    case FieldKind::kDoubleArray:
    case FieldKind::kFrameScale:
      return py::array_t<double>(static_cast<py::ssize_t>(desc->extent),
                                 static_cast<double*>(fp), self);
    case FieldKind::kNumArray:
      return py::array_t<mjtNum>(static_cast<py::ssize_t>(desc->extent),
                                 static_cast<mjtNum*>(fp), self);
    case FieldKind::kCharArray: {
      py::object res =
          py::cast(MjTypeVec<char>(static_cast<char*>(fp), desc->extent));
      py::detail::keep_alive_impl(res, self);
      return res;
    }
    case FieldKind::kString: {
      auto* s = *static_cast<mjString* const*>(fp);
      if (!s) {
        return py::none();
      }
      return py::cast(std::string_view(*s));
    }
    case FieldKind::kIntVec: {
      py::object res = py::cast(MjTypeVec<int>(*static_cast<mjIntVec**>(fp)));
      py::detail::keep_alive_impl(res, self);
      return res;
    }
    case FieldKind::kFloatVec: {
      py::object res =
          py::cast(MjTypeVec<float>(*static_cast<mjFloatVec**>(fp)));
      py::detail::keep_alive_impl(res, self);
      return res;
    }
    case FieldKind::kDoubleVec: {
      py::object res =
          py::cast(MjTypeVec<double>(*static_cast<mjDoubleVec**>(fp)));
      py::detail::keep_alive_impl(res, self);
      return res;
    }
    case FieldKind::kByteVec: {
      auto* v = *static_cast<mjByteVec* const*>(fp);
      return py::bytes(reinterpret_cast<const char*>(v->data()), v->size());
    }
    case FieldKind::kStringVec:
    case FieldKind::kMaterialTextures: {
      py::object res =
          py::cast(MjTypeVec<std::string>(*static_cast<mjStringVec**>(fp)));
      py::detail::keep_alive_impl(res, self);
      return res;
    }
    case FieldKind::kIntVecVec:
      return GetVecVec(**static_cast<mjIntVecVec* const*>(fp));
    case FieldKind::kFloatVecVec:
      return GetVecVec(**static_cast<mjFloatVecVec* const*>(fp));
    case FieldKind::kSubStruct:
    case FieldKind::kSubStructPtr:
      return desc->sub_struct->get(fp, self);
  }
  return py::none();
}

PYBIND11_NOINLINE void SetFieldValue(py::handle self,
                                     const BoundClassMeta* cls_meta,
                                     const FieldDesc* desc, py::handle rhs) {
  char* base = static_cast<char*>(ExtractStructPtr(self, cls_meta));
  void* fp = base + desc->offset;
  switch (desc->kind) {
    case FieldKind::kInt:
      *static_cast<int*>(fp) = CastArg<int>(rhs, desc->name);
      return;
    case FieldKind::kDouble:
      *static_cast<double*>(fp) = CastArg<double>(rhs, desc->name);
      return;
    case FieldKind::kFloat:
      *static_cast<float*>(fp) = CastArg<float>(rhs, desc->name);
      return;
    case FieldKind::kNum:
      *static_cast<mjtNum*>(fp) = CastArg<mjtNum>(rhs, desc->name);
      return;
    case FieldKind::kByte:
      *static_cast<mjtByte*>(fp) = CastArg<mjtByte>(rhs, desc->name);
      return;
    case FieldKind::kBool:
      *static_cast<mjtBool*>(fp) = CastArg<mjtBool>(rhs, desc->name);
      return;
    case FieldKind::kUint64:
      *static_cast<uint64_t*>(fp) = CastArg<uint64_t>(rhs, desc->name);
      return;
    case FieldKind::kSize:
      *static_cast<mjtSize*>(fp) = CastArg<mjtSize>(rhs, desc->name);
      return;
    case FieldKind::kEnum: {
      int v = CastArg<int>(rhs, desc->name);
      std::memcpy(fp, &v, sizeof(int));
      return;
    }
    case FieldKind::kIntArray:
      AssignFixedArray(static_cast<int*>(fp), desc->extent, rhs);
      return;
    case FieldKind::kFloatArray:
      AssignFixedArray(static_cast<float*>(fp), desc->extent, rhs);
      return;
    case FieldKind::kDoubleArray:
      AssignFixedArray(static_cast<double*>(fp), desc->extent, rhs);
      return;
    case FieldKind::kNumArray:
      AssignFixedArray(static_cast<mjtNum*>(fp), desc->extent, rhs);
      return;
    case FieldKind::kFrameScale: {
      double* dst = static_cast<double*>(fp);
      bool try_scalar = false;
      try {
        AssignFixedArray(dst, 3, rhs);
      } catch (const py::type_error&) {
        try_scalar = true;
      } catch (const py::value_error&) {
        try_scalar = true;
      }
      if (try_scalar) {
        try {
          double v = py::cast<double>(rhs);
          dst[0] = dst[1] = dst[2] = v;
        } catch (const py::cast_error&) {
          throw py::value_error(std::string(desc->name) +
                                ": expected a scalar or a sequence of size 3");
        }
      }
      return;
    }
    case FieldKind::kCharArray: {
      std::vector<char> buf(desc->extent, '\0');
      int i = 0;
      for (auto val : rhs) {
        if (i >= desc->extent) {
          throw py::value_error(std::string(desc->name) + " may have at most " +
                                std::to_string(desc->extent) + " characters");
        }
        buf[i++] = py::cast<char>(val);
      }
      std::memcpy(fp, buf.data(), desc->extent);
      return;
    }
    case FieldKind::kString: {
      auto* s = *static_cast<mjString**>(fp);
      if (!s) {
        throw py::value_error(std::string(desc->name) +
                              " is not available on this object.");
      }
      *s = CastArg<std::string_view>(rhs, desc->name);
      return;
    }
    case FieldKind::kIntVec:
      AssignStdVector(*static_cast<mjIntVec**>(fp), rhs);
      return;
    case FieldKind::kFloatVec:
      AssignStdVector(*static_cast<mjFloatVec**>(fp), rhs);
      return;
    case FieldKind::kDoubleVec:
      AssignStdVector(*static_cast<mjDoubleVec**>(fp), rhs);
      return;
    case FieldKind::kByteVec:
      SetByteVec(*static_cast<mjByteVec**>(fp), rhs);
      return;
    case FieldKind::kMaterialTextures: {
      **static_cast<mjStringVec**>(fp) =
          ReadMaterialTextures(rhs, /*reject_str=*/false);
      return;
    }
    case FieldKind::kStringVec: {
      mjStringVec tmp;
      if (py::isinstance<py::str>(rhs)) {
        auto s = py::cast<std::string>(rhs);
        if (!s.empty()) {
          tmp.push_back(std::move(s));
        }
      } else {
        tmp.reserve(py::len(rhs));
        for (auto val : rhs) {
          tmp.push_back(py::cast<std::string>(val));
        }
      }
      **static_cast<mjStringVec**>(fp) = std::move(tmp);
      return;
    }
    case FieldKind::kIntVecVec:
      SetVecVec(*static_cast<mjIntVecVec**>(fp), rhs);
      return;
    case FieldKind::kFloatVecVec:
      SetVecVec(*static_cast<mjFloatVecVec**>(fp), rhs);
      return;
    case FieldKind::kSubStruct:
    case FieldKind::kSubStructPtr:
      desc->sub_struct->set(fp, rhs);
      return;
  }
}

PYBIND11_NOINLINE void BindSpecFields(py::handle cls, bool is_mjspec,
                                      const FieldDesc* fields,
                                      std::size_t count) {
  const BoundClassMeta* meta = MakeBoundClassMeta(cls, is_mjspec);
  py::options opts;
  opts.disable_function_signatures();
  std::string cls_name = meta->type->tp_name;
  auto prop = py::handle(reinterpret_cast<PyObject*>(&PyProperty_Type));
  py::str empty_doc("");
  for (std::size_t i = 0; i < count; ++i) {
    const FieldDesc* desc = &fields[i];
    const char* py_type = FieldPyType(desc);
    std::string fget_doc = "(self: " + cls_name + ") -> " + py_type;
    auto fget = py::cpp_function(
        [meta, desc](py::handle self) -> py::object {
          return GetFieldValue(self, meta, desc);
        },
        py::name(desc->name), py::is_method(cls), fget_doc.c_str());
    if (desc->sub_struct && !desc->sub_struct->set) {
      cls.attr(desc->name) =
          prop(std::move(fget), py::none(), py::none(), empty_doc);
    } else {
      std::string fset_doc = "(self: " + cls_name +
                             ", arg0: " + FieldSetterPyType(desc) + ") -> None";
      auto fset = py::cpp_function(
          [meta, desc](py::handle self, py::handle rhs) {
            SetFieldValue(self, meta, desc, rhs);
          },
          py::name(desc->name), py::is_method(cls), fset_doc.c_str());
      cls.attr(desc->name) =
          prop(std::move(fget), std::move(fset), py::none(), empty_doc);
    }
  }
}

template <typename T, T* (*AsFn)(raw::MjsElement*)>
py::object BoxElement(raw::MjsElement* el, py::handle parent) {
  T* typed = AsFn(el);
  if (!typed) {
    return py::none();
  }
  return parent ? py::cast(typed, py::return_value_policy::reference_internal,
                           parent)
                : py::cast(typed, py::return_value_policy::reference);
}

enum class AddFieldKind : std::uint8_t {
  kName,
  kInt,
  kByte,
  kBool,
  kEnum,
  kDouble,
  kFloat,
  kNum,
  kString,
  kStrVec,
  kMaterialTextures,
  kIntVec,
  kByteVec,
  kFloatVec,
  kDoubleVec,
  kIntVecVec,
  kFloatVecVec,
  kArrayDouble,
  kArrayFloat,
  kArrayInt,
  kArrayNum,
  kArrayPaddedDouble,
  kArrayPaddedFloat,
  kArrayPaddedNum,
  kArrayBroadcastDouble,
  kCharArray,
  kPlugin,
  kOrientAxisAngle,
  kOrientXyAxes,
  kOrientZAxis,
  kOrientEuler,
};

struct AddFieldDesc {
  const char* name;
  std::size_t offset;
  AddFieldKind kind;
  std::uint16_t extent;
};

template <AddFieldKind Kind, std::uint16_t Extent, typename MemberT>
constexpr bool ValidateAddFieldMember() {
  using T = std::remove_cv_t<MemberT>;
  if constexpr (Kind == AddFieldKind::kName) {
    return std::is_same_v<T, raw::MjsElement*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kInt) {
    return std::is_same_v<T, int> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kByte) {
    return std::is_same_v<T, mjtByte> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kBool) {
    return std::is_same_v<T, mjtBool> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kEnum) {
    return std::is_enum_v<T> && sizeof(T) == sizeof(int) && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kDouble) {
    return std::is_same_v<T, double> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kFloat) {
    return std::is_same_v<T, float> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kNum) {
    return std::is_same_v<T, mjtNum> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kString) {
    return std::is_same_v<T, mjString*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kStrVec ||
                       Kind == AddFieldKind::kMaterialTextures) {
    return std::is_same_v<T, mjStringVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kIntVec) {
    return std::is_same_v<T, mjIntVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kByteVec) {
    return std::is_same_v<T, mjByteVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kFloatVec) {
    return std::is_same_v<T, mjFloatVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kDoubleVec) {
    return std::is_same_v<T, mjDoubleVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kIntVecVec) {
    return std::is_same_v<T, mjIntVecVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kFloatVecVec) {
    return std::is_same_v<T, mjFloatVecVec*> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kArrayDouble ||
                       Kind == AddFieldKind::kArrayPaddedDouble ||
                       Kind == AddFieldKind::kArrayBroadcastDouble) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, double> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == AddFieldKind::kArrayFloat ||
                       Kind == AddFieldKind::kArrayPaddedFloat) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, float> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == AddFieldKind::kArrayInt) {
    return std::is_array_v<T> && std::is_same_v<std::remove_extent_t<T>, int> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == AddFieldKind::kArrayNum ||
                       Kind == AddFieldKind::kArrayPaddedNum) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, mjtNum> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == AddFieldKind::kCharArray) {
    return std::is_array_v<T> &&
           std::is_same_v<std::remove_extent_t<T>, char> &&
           std::extent_v<T> == Extent;
  } else if constexpr (Kind == AddFieldKind::kPlugin) {
    return std::is_same_v<T, raw::MjsPlugin> && Extent == 0;
  } else if constexpr (Kind == AddFieldKind::kOrientAxisAngle ||
                       Kind == AddFieldKind::kOrientXyAxes ||
                       Kind == AddFieldKind::kOrientZAxis ||
                       Kind == AddFieldKind::kOrientEuler) {
    return std::is_same_v<T, raw::MjsOrientation> &&
           (Extent == 0 || Extent == 1);
  } else {
    return false;
  }
}

template <AddFieldKind Kind, std::uint16_t Extent, typename MemberT>
constexpr AddFieldDesc MakeAddFieldDesc(const char* name, std::size_t offset) {
  static_assert(ValidateAddFieldMember<Kind, Extent, MemberT>(),
                "AddFieldDesc kind/extent does not match C++ member type");
  return AddFieldDesc{name, offset, Kind, Extent};
}

enum class AddParentKind : std::uint8_t {
  kSpecWithDefault,
  kSpecNoDefault,
  kBodyWithDefault,
  kBodyFrame,
  kFrameWithDefault,
  kFrameFrame,
};

struct AddMethodDesc {
  const char* name;
  AddParentKind parent_kind;
  std::pair<void*, raw::MjsElement*> (*create)(void* parent, void* arg0);
  py::object (*box)(raw::MjsElement*, py::handle parent);
  const AddFieldDesc* fields;
  std::size_t nfields;
  const char* doc;
};

template <typename T>
std::vector<T> ReadFixedArrayAdd(std::uint16_t size, py::handle val,
                                 const char* name) {
  std::vector<T> out(size);
  ReadFixedArrayInto(out.data(), size, val, /*allow_iterable=*/true,
                     /*arg_name=*/name);
  return out;
}

PYBIND11_NOINLINE std::vector<double> ReadPaddedArrayAdd(std::uint16_t size,
                                                         py::handle val,
                                                         const char* name) {
  auto bad_type = [&]() {
    return py::type_error(std::string(name) +
                          " should be a numeric scalar or list.");
  };
  auto bad_len = [&]() {
    return py::value_error(std::string(name) +
                           " should be a list/array of size 1 to " +
                           std::to_string(size) + ".");
  };
  if (py::isinstance<py::int_>(val) || py::isinstance<py::float_>(val)) {
    return {py::cast<double>(val)};
  }
  if (py::isinstance<py::str>(val) || py::isinstance<py::bytes>(val)) {
    throw bad_type();
  }
  if (py::isinstance<py::array>(val)) {
    auto raw_arr = py::reinterpret_borrow<py::array>(val);
    char kind = raw_arr.dtype().kind();
    if (kind != 'i' && kind != 'u' && kind != 'f' && kind != 'b') {
      throw bad_type();
    }
    if (raw_arr.ndim() == 0) {
      auto arr = py::array_t<double, py::array::c_style |
                                         py::array::forcecast>::ensure(val);
      if (!arr) throw bad_type();
      return {*arr.data()};
    }
    std::size_t n = 0;
    if (raw_arr.ndim() == 1) {
      n = static_cast<std::size_t>(raw_arr.shape(0));
    } else if (raw_arr.ndim() == 2 &&
               (raw_arr.shape(0) == 1 || raw_arr.shape(1) == 1)) {
      n = static_cast<std::size_t>(raw_arr.shape(0) == 1 ? raw_arr.shape(1)
                                                         : raw_arr.shape(0));
    } else {
      throw bad_len();
    }
    if (n == 0 || n > size) {
      throw bad_len();
    }
    auto arr =
        py::array_t<double, py::array::c_style | py::array::forcecast>::ensure(
            val);
    if (!arr) throw bad_type();
    return std::vector<double>(arr.data(), arr.data() + n);
  }
  if (PySequence_Check(val.ptr())) {
    Py_ssize_t len = PySequence_Size(val.ptr());
    if (len < 0) {
      throw py::error_already_set();
    }
    if (len == 0 || static_cast<std::size_t>(len) > size) {
      throw bad_len();
    }
    std::vector<double> out;
    out.reserve(static_cast<std::size_t>(len));
    for (Py_ssize_t i = 0; i < len; ++i) {
      py::object item =
          py::reinterpret_steal<py::object>(PySequence_GetItem(val.ptr(), i));
      if (!item) {
        throw py::error_already_set();
      }
      try {
        out.push_back(py::cast<double>(item));
      } catch (const py::cast_error&) {
        throw bad_type();
      }
    }
    return out;
  }
  try {
    return {py::cast<double>(val)};
  } catch (const py::cast_error&) {
  }
  py::iterator it;
  try {
    it = py::iter(val);
  } catch (py::error_already_set& e) {
    if (!e.matches(PyExc_TypeError)) {
      throw;
    }
    throw bad_type();
  }
  std::vector<double> out;
  out.reserve(size);
  for (; it != py::iterator::sentinel(); ++it) {
    if (out.size() >= size) {
      throw bad_len();
    }
    try {
      out.push_back(py::cast<double>(*it));
    } catch (const py::cast_error&) {
      throw bad_type();
    }
  }
  if (out.empty()) {
    throw bad_len();
  }
  return out;
}

PYBIND11_NOINLINE std::vector<double> ReadBroadcastDoubleArrayAdd(
    std::uint16_t size, py::handle val, const char* name) {
  if (py::isinstance<py::str>(val) || py::isinstance<py::bytes>(val)) {
    throw py::type_error(std::string("Invalid type for argument '") + name +
                         "'.");
  }
  if (py::isinstance<py::int_>(val) || py::isinstance<py::float_>(val)) {
    return std::vector<double>(size, py::cast<double>(val));
  }
  if (py::isinstance<py::array>(val) &&
      py::reinterpret_borrow<py::array>(val).ndim() == 0) {
    return std::vector<double>(size, CastArg<double>(val, name));
  }
  if (!py::isinstance<py::array>(val) && !PySequence_Check(val.ptr())) {
    try {
      return std::vector<double>(size, py::cast<double>(val));
    } catch (const py::cast_error&) {
    }
  }
  try {
    return ReadFixedArrayAdd<double>(size, val, name);
  } catch (const py::value_error&) {
    throw py::value_error(std::string(name) +
                          " should be a scalar or a list/array of size " +
                          std::to_string(size) + ".");
  }
}

PYBIND11_NOINLINE std::string ReadCharArrayAdd(std::uint16_t extent,
                                               py::handle val,
                                               const char* name) {
  std::string chars;
  if (py::isinstance<py::str>(val)) {
    Py_ssize_t ulen = PyUnicode_GET_LENGTH(val.ptr());
    if (static_cast<std::size_t>(ulen) != extent) {
      throw py::value_error(std::string(name) + " should have length " +
                            std::to_string(extent) + ", got " +
                            std::to_string(ulen) + ".");
    }
    chars = py::cast<std::string>(val);
  } else if (py::isinstance<py::list>(val)) {
    py::list list = py::cast<py::list>(val);
    std::size_t len = py::len(list);
    if (len != extent) {
      throw py::value_error(std::string(name) + " should have length " +
                            std::to_string(extent) + ", got " +
                            std::to_string(len) + ".");
    }
    chars.reserve(extent);
    for (auto item : list) {
      if (!py::isinstance<py::str>(item) ||
          PyUnicode_GET_LENGTH(item.ptr()) != 1) {
        throw py::value_error(std::string(name) +
                              " list elements must be single characters.");
      }
      std::string s = py::cast<std::string>(item);
      if (s.size() != 1) {
        throw py::value_error(std::string(name) +
                              " list elements must be single characters.");
      }
      chars.push_back(s[0]);
    }
  } else {
    throw py::type_error(
        std::string(name) +
        " must be a string or a list of single-character strings.");
  }
  if (chars.size() != extent) {
    throw py::value_error(std::string(name) + " should have length " +
                          std::to_string(extent) + ", got " +
                          std::to_string(chars.size()) + ".");
  }
  return chars;
}

struct StagedPlugin {
  std::optional<std::string> name;
  std::optional<std::string> plugin_name;
  std::optional<std::string> info;
  mjtByte active = 0;
};

using StagedAddValue =
    std::variant<int, double, std::string, std::vector<std::string>,
                 std::vector<int>, std::vector<float>, std::vector<double>,
                 std::vector<std::vector<int>>,
                 std::vector<std::vector<double>>, StagedPlugin>;

struct StagedAddField {
  const AddFieldDesc* desc;
  StagedAddValue value;
};

PYBIND11_NOINLINE StagedAddField StageAddField(const AddFieldDesc& f,
                                               py::handle val) {
  switch (f.kind) {
    case AddFieldKind::kName:
    case AddFieldKind::kString:
      return {&f, CastArg<std::string>(val, f.name)};
    case AddFieldKind::kInt:
    case AddFieldKind::kEnum:
    case AddFieldKind::kByte:
    case AddFieldKind::kBool:
      return {&f, CastArg<int>(val, f.name)};
    case AddFieldKind::kDouble:
    case AddFieldKind::kFloat:
    case AddFieldKind::kNum:
      return {&f, CastArg<double>(val, f.name)};
    case AddFieldKind::kStrVec:
      return {&f, CastSequenceArg<std::string>(val, f.name)};
    case AddFieldKind::kMaterialTextures:
      return {&f, ReadMaterialTextures(val, /*reject_str=*/true)};
    case AddFieldKind::kIntVec:
    case AddFieldKind::kByteVec:
      return {&f, CastSequenceArg<int>(val, f.name)};
    case AddFieldKind::kFloatVec:
      return {&f, CastSequenceArg<float>(val, f.name)};
    case AddFieldKind::kDoubleVec:
      return {&f, CastSequenceArg<double>(val, f.name)};
    case AddFieldKind::kIntVecVec:
      return {&f, CastSequenceArg<std::vector<int>>(val, f.name)};
    case AddFieldKind::kFloatVecVec:
      return {&f, CastSequenceArg<std::vector<double>>(val, f.name)};
    case AddFieldKind::kArrayDouble:
    case AddFieldKind::kArrayFloat:
    case AddFieldKind::kArrayNum:
      return {&f, ReadFixedArrayAdd<double>(f.extent, val, f.name)};
    case AddFieldKind::kArrayInt:
      return {&f, ReadFixedArrayAdd<int>(f.extent, val, f.name)};
    case AddFieldKind::kArrayPaddedDouble:
    case AddFieldKind::kArrayPaddedFloat:
    case AddFieldKind::kArrayPaddedNum:
      return {&f, ReadPaddedArrayAdd(f.extent, val, f.name)};
    case AddFieldKind::kArrayBroadcastDouble:
      return {&f, ReadBroadcastDoubleArrayAdd(f.extent, val, f.name)};
    case AddFieldKind::kCharArray:
      return {&f, ReadCharArrayAdd(f.extent, val, f.name)};
    case AddFieldKind::kPlugin: {
      const auto& input = *ExtractInitializedPtr<raw::MjsPlugin>(val);
      StagedPlugin sp;
      if (input.name) sp.name = *input.name;
      if (input.plugin_name) sp.plugin_name = *input.plugin_name;
      if (input.info) sp.info = *input.info;
      sp.active = input.active;
      return {&f, std::move(sp)};
    }
    case AddFieldKind::kOrientAxisAngle:
      return {&f, ReadFixedArrayAdd<double>(4, val, f.name)};
    case AddFieldKind::kOrientXyAxes:
      return {&f, ReadFixedArrayAdd<double>(6, val, f.name)};
    case AddFieldKind::kOrientZAxis:
    case AddFieldKind::kOrientEuler:
      return {&f, ReadFixedArrayAdd<double>(3, val, f.name)};
  }
  throw py::type_error("unsupported add_* field kind");
}

PYBIND11_NOINLINE void ApplyStagedAddField(char* base, StagedAddField& staged) {
  const AddFieldDesc& f = *staged.desc;
  void* fp = base + f.offset;
  switch (f.kind) {
    case AddFieldKind::kName: {
      const auto& name = std::get<std::string>(staged.value);
      auto* el = *static_cast<raw::MjsElement**>(fp);
      if (mjs_setName(el, name.c_str())) {
        throw py::value_error(mjs_getError(mjs_getSpec(el)));
      }
      return;
    }
    case AddFieldKind::kInt:
      *static_cast<int*>(fp) = std::get<int>(staged.value);
      return;
    case AddFieldKind::kEnum: {
      int v = std::get<int>(staged.value);
      std::memcpy(fp, &v, sizeof(int));
      return;
    }
    case AddFieldKind::kByte:
      *static_cast<mjtByte*>(fp) =
          static_cast<mjtByte>(std::get<int>(staged.value));
      return;
    case AddFieldKind::kBool:
      *static_cast<mjtBool*>(fp) =
          static_cast<mjtBool>(std::get<int>(staged.value));
      return;
    case AddFieldKind::kDouble:
      *static_cast<double*>(fp) = std::get<double>(staged.value);
      return;
    case AddFieldKind::kFloat:
      *static_cast<float*>(fp) =
          static_cast<float>(std::get<double>(staged.value));
      return;
    case AddFieldKind::kNum:
      *static_cast<mjtNum*>(fp) =
          static_cast<mjtNum>(std::get<double>(staged.value));
      return;
    case AddFieldKind::kString: {
      auto* s = *static_cast<mjString**>(fp);
      if (!s) {
        throw py::value_error(std::string(f.name) +
                              " is not available on this object.");
      }
      *s = std::move(std::get<std::string>(staged.value));
      return;
    }
    case AddFieldKind::kStrVec:
    case AddFieldKind::kMaterialTextures:
      **static_cast<mjStringVec**>(fp) =
          std::move(std::get<std::vector<std::string>>(staged.value));
      return;
    case AddFieldKind::kIntVec:
      **static_cast<mjIntVec**>(fp) =
          std::move(std::get<std::vector<int>>(staged.value));
      return;
    case AddFieldKind::kByteVec: {
      const auto& vec = std::get<std::vector<int>>(staged.value);
      auto* dst = *static_cast<mjByteVec**>(fp);
      dst->clear();
      dst->reserve(vec.size());
      for (int v : vec) {
        dst->push_back(static_cast<std::byte>(v));
      }
      return;
    }
    case AddFieldKind::kFloatVec:
      **static_cast<mjFloatVec**>(fp) =
          std::move(std::get<std::vector<float>>(staged.value));
      return;
    case AddFieldKind::kDoubleVec:
      **static_cast<mjDoubleVec**>(fp) =
          std::move(std::get<std::vector<double>>(staged.value));
      return;
    case AddFieldKind::kIntVecVec:
      **static_cast<mjIntVecVec**>(fp) =
          std::move(std::get<std::vector<std::vector<int>>>(staged.value));
      return;
    case AddFieldKind::kFloatVecVec: {
      const auto& vec =
          std::get<std::vector<std::vector<double>>>(staged.value);
      auto* dst = *static_cast<mjFloatVecVec**>(fp);
      dst->clear();
      dst->reserve(vec.size());
      for (const auto& inner : vec) {
        std::vector<float> inner_res;
        inner_res.reserve(inner.size());
        for (double v : inner) {
          inner_res.push_back(static_cast<float>(v));
        }
        dst->push_back(std::move(inner_res));
      }
      return;
    }
    case AddFieldKind::kArrayDouble:
    case AddFieldKind::kArrayBroadcastDouble: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<double*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = arr[i];
      }
      return;
    }
    case AddFieldKind::kArrayFloat: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<float*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = static_cast<float>(arr[i]);
      }
      return;
    }
    case AddFieldKind::kArrayInt: {
      const auto& arr = std::get<std::vector<int>>(staged.value);
      auto* dst = static_cast<int*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = arr[i];
      }
      return;
    }
    case AddFieldKind::kArrayNum: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<mjtNum*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = static_cast<mjtNum>(arr[i]);
      }
      return;
    }
    case AddFieldKind::kArrayPaddedDouble: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<double*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = (i < arr.size()) ? arr[i] : 0.0;
      }
      return;
    }
    case AddFieldKind::kArrayPaddedFloat: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<float*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = (i < arr.size()) ? static_cast<float>(arr[i]) : 0.0f;
      }
      return;
    }
    case AddFieldKind::kArrayPaddedNum: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto* dst = static_cast<mjtNum*>(fp);
      for (std::uint16_t i = 0; i < f.extent; ++i) {
        dst[i] = (i < arr.size()) ? static_cast<mjtNum>(arr[i])
                                  : static_cast<mjtNum>(0);
      }
      return;
    }
    case AddFieldKind::kCharArray: {
      const auto& chars = std::get<std::string>(staged.value);
      std::memcpy(fp, chars.data(), f.extent);
      return;
    }
    case AddFieldKind::kPlugin: {
      const auto& input = std::get<StagedPlugin>(staged.value);
      auto& plugin = *static_cast<raw::MjsPlugin*>(fp);
      if (plugin.name && input.name) *plugin.name = *input.name;
      if (plugin.plugin_name && input.plugin_name) {
        *plugin.plugin_name = *input.plugin_name;
      }
      plugin.active = input.active;
      if (plugin.info && input.info) *plugin.info = *input.info;
      return;
    }
    case AddFieldKind::kOrientAxisAngle: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto& orient = *static_cast<raw::MjsOrientation*>(fp);
      for (int i = 0; i < 4; ++i) orient.axisangle[i] = arr[i];
      orient.type = mjORIENTATION_AXISANGLE;
      return;
    }
    case AddFieldKind::kOrientXyAxes: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto& orient = *static_cast<raw::MjsOrientation*>(fp);
      for (int i = 0; i < 6; ++i) orient.xyaxes[i] = arr[i];
      orient.type = mjORIENTATION_XYAXES;
      return;
    }
    case AddFieldKind::kOrientZAxis: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto& orient = *static_cast<raw::MjsOrientation*>(fp);
      for (int i = 0; i < 3; ++i) orient.zaxis[i] = arr[i];
      orient.type = mjORIENTATION_ZAXIS;
      return;
    }
    case AddFieldKind::kOrientEuler: {
      const auto& arr = std::get<std::vector<double>>(staged.value);
      auto& orient = *static_cast<raw::MjsOrientation*>(fp);
      for (int i = 0; i < 3; ++i) orient.euler[i] = arr[i];
      orient.type = mjORIENTATION_EULER;
      return;
    }
  }
}

PYBIND11_NOINLINE py::object RunAddMethod(const AddMethodDesc* desc,
                                          py::handle parent_obj,
                                          void* parent_ptr, void* arg0,
                                          const py::args& args,
                                          const py::kwargs& kwargs) {
  if (args.size() > desc->nfields) {
    const std::size_t max_pos =
        desc->nfields +
        (desc->parent_kind != AddParentKind::kSpecNoDefault ? 1 : 0);
    throw py::type_error(std::string(desc->name) + "() takes at most " +
                         std::to_string(max_pos) + " positional arguments");
  }

  std::vector<std::pair<const AddFieldDesc*, py::handle>> bound;
  bound.reserve(args.size() + kwargs.size());
  std::vector<bool> seen(desc->nfields, false);
  int orient_count[2] = {0, 0};

  auto record = [&](std::size_t idx, py::handle val) {
    if (seen[idx]) {
      throw py::type_error(std::string(desc->name) +
                           "() got multiple values for argument '" +
                           desc->fields[idx].name + "'");
    }
    seen[idx] = true;
    if (val.is_none()) {
      return;
    }
    const AddFieldDesc& f = desc->fields[idx];
    if (f.kind == AddFieldKind::kOrientAxisAngle ||
        f.kind == AddFieldKind::kOrientXyAxes ||
        f.kind == AddFieldKind::kOrientZAxis ||
        f.kind == AddFieldKind::kOrientEuler) {
      if (++orient_count[f.extent] > 1) {
        if (f.extent == 1) {
          throw py::value_error(
              "Only one of: iaxisangle, ixyaxes, izaxis, or ieuler can be "
              "set.");
        }
        throw py::value_error(
            "Only one of: axisangle, xyaxes, zaxis, or euler can be set.");
      }
    }
    bound.emplace_back(&f, val);
  };

  for (std::size_t i = 0; i < args.size(); ++i) {
    record(i, args[i]);
  }
  for (auto item : kwargs) {
    std::string key = py::cast<std::string>(item.first);
    std::size_t found = desc->nfields;
    for (std::size_t i = 0; i < desc->nfields; ++i) {
      if (key == desc->fields[i].name) {
        found = i;
        break;
      }
    }
    if (found == desc->nfields) {
      throw py::type_error(std::string(desc->name) +
                           "() got an unexpected keyword argument '" + key +
                           "'");
    }
    record(found, item.second);
  }

  // Validate and convert all Python arguments into pure C++ values before
  // creating the spec element so no Python callbacks can run while holding an
  // un-boxed element pointer.
  std::vector<StagedAddField> staged;
  staged.reserve(bound.size());
  for (const auto& [field_desc, val] : bound) {
    staged.push_back(StageAddField(*field_desc, val));
  }

  switch (desc->parent_kind) {
    case AddParentKind::kBodyWithDefault:
    case AddParentKind::kBodyFrame:
      RequireAttachedElement(
          static_cast<const raw::MjsBody*>(parent_ptr)->element);
      break;
    case AddParentKind::kFrameWithDefault:
    case AddParentKind::kFrameFrame:
      RequireAttachedElement(
          static_cast<const raw::MjsFrame*>(parent_ptr)->element);
      break;
    case AddParentKind::kSpecWithDefault:
    case AddParentKind::kSpecNoDefault:
      break;
  }
  auto [out_ptr, el] = desc->create(parent_ptr, arg0);
  try {
    char* base = static_cast<char*>(out_ptr);
    for (auto& item : staged) {
      ApplyStagedAddField(base, item);
    }
  } catch (...) {
    if (el) {
      mjs_delete(mjs_getSpec(el), el);
    }
    throw;
  }
  return desc->box(el, parent_obj);
}

PYBIND11_NOINLINE void BindAddMethods(
    py::class_<MjSpec>& mjSpec,
    py::class_<raw::MjsBody, MjsElementRef<raw::MjsBody>>& mjsBody,
    py::class_<raw::MjsFrame, MjsElementRef<raw::MjsFrame>>& mjsFrame,
    const AddMethodDesc* methods, std::size_t count) {
  py::options opts;
  opts.disable_function_signatures();
  for (std::size_t i = 0; i < count; ++i) {
    const AddMethodDesc* desc = &methods[i];
    switch (desc->parent_kind) {
      case AddParentKind::kSpecWithDefault:
        mjSpec.def(
            desc->name,
            [desc](py::handle self, py::handle default_, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self, ExtractInitializedSpec(self),
                                  ExtractInitializedPtr<raw::MjsDefault>(
                                      default_, /*allow_none=*/true),
                                  args, kwargs);
            },
            py::arg("default") = py::none(), desc->doc);
        break;
      case AddParentKind::kSpecNoDefault:
        mjSpec.def(
            desc->name,
            [desc](py::handle self, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self, ExtractInitializedSpec(self),
                                  nullptr, args, kwargs);
            },
            desc->doc);
        break;
      case AddParentKind::kBodyWithDefault:
        mjsBody.def(
            desc->name,
            [desc](py::handle self, py::handle default_, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self,
                                  ExtractInitializedPtr<raw::MjsBody>(self),
                                  ExtractInitializedPtr<raw::MjsDefault>(
                                      default_, /*allow_none=*/true),
                                  args, kwargs);
            },
            py::arg("default") = py::none(), desc->doc);
        break;
      case AddParentKind::kBodyFrame:
        mjsBody.def(
            desc->name,
            [desc](py::handle self, py::handle parentframe_, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self,
                                  ExtractInitializedPtr<raw::MjsBody>(self),
                                  ExtractInitializedPtr<raw::MjsFrame>(
                                      parentframe_, /*allow_none=*/true),
                                  args, kwargs);
            },
            py::arg("default") = py::none(), desc->doc);
        break;
      case AddParentKind::kFrameWithDefault:
        mjsFrame.def(
            desc->name,
            [desc](py::handle self, py::handle default_, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self,
                                  ExtractInitializedPtr<raw::MjsFrame>(self),
                                  ExtractInitializedPtr<raw::MjsDefault>(
                                      default_, /*allow_none=*/true),
                                  args, kwargs);
            },
            py::arg("default") = py::none(), desc->doc);
        break;
      case AddParentKind::kFrameFrame:
        mjsFrame.def(
            desc->name,
            [desc](py::handle self, py::handle parentframe_, py::args args,
                   py::kwargs kwargs) -> py::object {
              return RunAddMethod(desc, self,
                                  ExtractInitializedPtr<raw::MjsFrame>(self),
                                  ExtractInitializedPtr<raw::MjsFrame>(
                                      parentframe_, /*allow_none=*/true),
                                  args, kwargs);
            },
            py::arg("default") = py::none(), desc->doc);
        break;
    }
  }
}

struct SpecFindListDesc {
  const char* find_name;
  const char* list_name;
  const char* ret_type;
  mjtObj objtype;
  py::object (*box)(raw::MjsElement*, py::handle parent);
};

PYBIND11_NOINLINE void BindSpecFindAndList(py::class_<MjSpec>& mjSpec,
                                           const SpecFindListDesc* descs,
                                           std::size_t count) {
  py::options opts;
  opts.disable_function_signatures();
  for (std::size_t i = 0; i < count; ++i) {
    const SpecFindListDesc* d = &descs[i];
    std::string find_doc = std::string(d->find_name) +
                           "(self: mujoco._specs.MjSpec, arg0: str) -> " +
                           d->ret_type;
    mjSpec.def(
        d->find_name,
        [d](py::handle self, const std::string& name) -> py::object {
          auto* spec = ExtractInitializedSpec(self);
          return d->box(mjs_findElement(spec->ptr, d->objtype, name.c_str()),
                        self);
        },
        find_doc.c_str());
    mjSpec.def_property_readonly(
        d->list_name,
        [d](py::handle self) -> py::list {
          auto* spec = ExtractInitializedSpec(self);
          py::list list;
          raw::MjsElement* el = mjs_firstElement(spec->ptr, d->objtype);
          while (el) {
            list.append(d->box(el, self));
            el = mjs_nextElement(spec->ptr, el);
          }
          return list;
        },
        "(self: mujoco._specs.MjSpec) -> list");
  }
}

struct SharedElementMethods {
  py::object signature;
  py::object id;
  py::object name;
  py::object compiler;
  py::object classname;
  py::object parent;
  py::object frame;
  py::object set_frame;
};

PYBIND11_NOINLINE SharedElementMethods
MakeSharedElementMethods(py::handle scope) {
  SharedElementMethods out;
  py::options opts;
  opts.disable_function_signatures();
  auto prop = py::handle(reinterpret_cast<PyObject*>(&PyProperty_Type));
  py::str empty_doc("");
  out.signature = prop(
      py::cpp_function(
          [](py::handle self) -> uint64_t {
            auto [el, _] = ExtractElement(self, kCapSignature);
            RequireAttachedElement(el);
            return mjs_getSpec(el)->element->signature;
          },
          py::name("signature"), py::is_method(scope), "(self: object) -> int"),
      py::none(), py::none(), empty_doc);
  out.id = prop(
      py::cpp_function(
          [](py::handle self) -> int {
            auto [el, _] =
                ExtractElement(self, kCapId, /*allow_null_element=*/true);
            return mjs_getId(el);
          },
          py::name("id"), py::is_method(scope), "(self: object) -> int"),
      py::none(), py::none(), empty_doc);
  out.name = prop(
      py::cpp_function(
          [](py::handle self) -> py::object {
            auto [el, _] = ExtractElement(self, kCapName);
            mjString* s = mjs_getName(el);
            return s ? py::cast(*s) : py::none();
          },
          py::name("name"), py::is_method(scope), "(self: object) -> str"),
      py::cpp_function(
          [](py::handle self, const std::string& name) {
            auto [el, _] = ExtractElement(self, kCapName);
            if (el->elemtype != mjOBJ_DEFAULT) {
              RequireAttachedElement(el);
            }
            if (mjs_setName(el, name.c_str())) {
              throw py::value_error(mjs_getError(mjs_getSpec(el)));
            }
          },
          py::name("name"), py::is_method(scope),
          "(self: object, arg0: str) -> None"),
      py::none(), empty_doc);
  out.compiler = prop(
      py::cpp_function(
          [](py::handle self) -> py::object {
            auto [el, _] = ExtractElement(self, kCapCompiler);
            ::mjsCompiler* compiler = mjs_getCompiler(el);
            if (!compiler) {
              throw py::value_error("Element is not attached to a spec.");
            }
            return py::cast(compiler,
                            py::return_value_policy::reference_internal, self);
          },
          py::name("compiler"), py::is_method(scope),
          "(self: object) -> mujoco._specs.MjsCompiler"),
      py::none(), py::none(), empty_doc);
  out.classname = prop(
      py::cpp_function(
          [](py::handle self) -> py::object {
            auto [el, _] = ExtractElement(self, kCapClassname);
            RequireAttachedElement(el);
            return py::cast(mjs_getDefault(el),
                            py::return_value_policy::reference_internal, self);
          },
          py::name("classname"), py::is_method(scope),
          "(self: object) -> mujoco._specs.MjsDefault"),
      py::cpp_function(
          [](py::handle self, py::handle default_obj) {
            auto [el, meta] = ExtractElement(self, kCapClassname);
            auto* default_ =
                ExtractInitializedPtr<raw::MjsDefault>(default_obj);
            RequireAttachedElement(el);
            if (meta->classname_checks_spec &&
                !DefaultBelongsToSpec(mjs_getSpec(el), default_)) {
              throw py::value_error("default does not belong to this spec");
            }
            mjs_setDefault(el, default_);
          },
          py::name("classname"), py::is_method(scope),
          "(self: object, arg0: mujoco._specs.MjsDefault) -> None"),
      py::none(), empty_doc);
  out.parent = prop(
      py::cpp_function(
          [](py::handle self) -> py::object {
            auto [el, _] = ExtractElement(self, kCapFrame);
            return py::cast(mjs_getParent(el),
                            py::return_value_policy::reference_internal, self);
          },
          py::name("parent"), py::is_method(scope),
          "(self: object) -> mujoco._specs.MjsBody"),
      py::none(), py::none(), empty_doc);
  out.frame = prop(
      py::cpp_function(
          [](py::handle self) -> py::object {
            auto [el, _] = ExtractElement(self, kCapFrame);
            return py::cast(mjs_getFrame(el),
                            py::return_value_policy::reference_internal, self);
          },
          py::name("frame"), py::is_method(scope),
          "(self: object) -> mujoco._specs.MjsFrame"),
      py::none(), py::none(), empty_doc);
  out.set_frame = py::cpp_function(
      [](py::handle self, py::handle frame_obj) {
        auto [el, _] = ExtractElement(self, kCapFrame);
        auto* frame = ExtractInitializedPtr<raw::MjsFrame>(frame_obj);
        SetFrameImpl(el, *frame);
      },
      py::name("set_frame"), py::is_method(scope),
      "set_frame(self: object, arg0: mujoco._specs.MjsFrame) -> None");
  return out;
}

PYBIND11_NOINLINE void BindElementCommon(py::handle cls, bool has_signature,
                                         bool has_id, bool has_name,
                                         bool has_compiler,
                                         const SharedElementMethods& shared) {
  std::uint8_t caps = kCapNone;
  if (has_signature) {
    caps |= kCapSignature;
    cls.attr("signature") = shared.signature;
  }
  if (has_id) {
    caps |= kCapId;
    cls.attr("id") = shared.id;
  }
  if (has_name) {
    caps |= kCapName;
    cls.attr("name") = shared.name;
  }
  if (has_compiler) {
    caps |= kCapCompiler;
    cls.attr("compiler") = shared.compiler;
  }
  AddElementCaps(cls, caps);
}

PYBIND11_NOINLINE void BindClassname(py::handle cls,
                                     const SharedElementMethods& shared) {
  AddElementCaps(cls, kCapClassname);
  cls.attr("classname") = shared.classname;
}

PYBIND11_NOINLINE void BindFrameElementMethods(
    py::handle cls, bool has_classname, const SharedElementMethods& shared) {
  AddElementCaps(cls, kCapFrame);
  cls.attr("set_frame") = shared.set_frame;
  cls.attr("parent") = shared.parent;
  cls.attr("frame") = shared.frame;
  if (has_classname) {
    BindClassname(cls, shared);
  }
}

PYBIND11_NOINLINE py::list FindAllImpl(py::handle self, mjtObj objtype,
                                       bool recursive) {
  auto* body = ExtractInitializedPtr<raw::MjsBody>(self);
  RequireAttachedElement(body->element);
  py::list list;
  raw::MjsElement* el = mjs_firstChild(body, objtype, recursive);
  std::string error = mjs_getError(mjs_getSpec(body->element));
  if (!el && !error.empty()) {
    throw pybind11::value_error(error);
  }
  constexpr auto policy = py::return_value_policy::reference_internal;
  while (el) {
    switch (objtype) {
      case mjOBJ_BODY:
        list.append(py::cast(mjs_asBody(el), policy, self));
        break;
      case mjOBJ_CAMERA:
        list.append(py::cast(mjs_asCamera(el), policy, self));
        break;
      case mjOBJ_FRAME:
        list.append(py::cast(mjs_asFrame(el), policy, self));
        break;
      case mjOBJ_GEOM:
        list.append(py::cast(mjs_asGeom(el), policy, self));
        break;
      case mjOBJ_JOINT:
        list.append(py::cast(mjs_asJoint(el), policy, self));
        break;
      case mjOBJ_LIGHT:
        list.append(py::cast(mjs_asLight(el), policy, self));
        break;
      case mjOBJ_SITE:
        list.append(py::cast(mjs_asSite(el), policy, self));
        break;
      default:
        // this should never happen
        throw pybind11::value_error(
            "body.find_all supports the types: body, frame, geom, site, "
            "joint, light, camera.");
        break;
    }
    el = mjs_nextChild(body, el, recursive);
  }
  return list;  // list of pointers, so they can be copied
}

template <typename T>
PYBIND11_NOINLINE void BindBodyChildAccessors(
    py::class_<raw::MjsBody, MjsElementRef<raw::MjsBody>>& mjsBody,
    const char* first_name, const char* next_name, const char* list_name,
    mjtObj objtype, T* (*as_fn)(raw::MjsElement*)) {
  const py::detail::type_info* ti = py::detail::get_type_info(typeid(T));
  std::string child_type = ti ? ti->type->tp_name : "object";
  py::options opts;
  opts.disable_function_signatures();
  std::string first_doc = std::string(first_name) +
                          "(self: mujoco._specs.MjsBody) -> " + child_type;
  std::string next_doc = std::string(next_name) +
                         "(self: mujoco._specs.MjsBody, arg0: " + child_type +
                         ") -> " + child_type;
  mjsBody.def(
      first_name,
      [objtype, as_fn](py::handle self) -> T* {
        auto* body = ExtractInitializedPtr<raw::MjsBody>(self);
        return as_fn(mjs_firstChild(body, objtype, false));
      },
      py::return_value_policy::reference_internal, first_doc.c_str());
  mjsBody.def(
      next_name,
      [as_fn](py::handle self, py::handle child_obj) -> T* {
        auto* body = ExtractInitializedPtr<raw::MjsBody>(self);
        auto* child = ExtractInitializedPtr<T>(child_obj);
        return as_fn(mjs_nextChild(body, child->element, false));
      },
      py::return_value_policy::reference_internal, next_doc.c_str());
  mjsBody.def_property_readonly(
      list_name,
      [objtype](py::handle self) -> py::list {
        return FindAllImpl(self, objtype, false);
      },
      "(self: mujoco._specs.MjsBody) -> list");
}

PYBIND11_NOINLINE void BindMeshGridLike(
    py::class_<raw::MjsMesh, MjsElementRef<raw::MjsMesh>>& mjsMesh,
    const char* name, mjtMeshBuiltin builtin) {
  py::options opts;
  opts.disable_function_signatures();
  std::string doc =
      std::string(name) +
      "(self: mujoco._specs.MjsMesh, count: collections.abc.Sequence[int], "
      "spacing: collections.abc.Sequence[float], dim: int = 3) -> None";
  mjsMesh.def(
      name,
      [builtin](py::handle self, std::vector<int> count,
                std::vector<double> spacing, int dim) {
        auto* mesh = ExtractInitializedPtr<raw::MjsMesh>(self);
        RequireAttachedElement(mesh->element);
        if (count.size() != 3 || spacing.size() != 3) {
          throw py::value_error("count and spacing must have 3 elements");
        }
        double params[7] = {static_cast<double>(count[0]),
                            static_cast<double>(count[1]),
                            static_cast<double>(count[2]),
                            spacing[0],
                            spacing[1],
                            spacing[2],
                            static_cast<double>(dim)};
        if (mjs_makeMesh(mesh, builtin, params, 7)) {
          throw py::value_error(mjs_getError(mjs_getSpec(mesh->element)));
        }
      },
      py::arg("count"), py::arg("spacing"), py::arg("dim") = 3, doc.c_str());
}

PYBIND11_NOINLINE void BindMeshPlaneLike(
    py::class_<raw::MjsMesh, MjsElementRef<raw::MjsMesh>>& mjsMesh,
    const char* name, mjtMeshBuiltin builtin) {
  py::options opts;
  opts.disable_function_signatures();
  std::string doc =
      std::string(name) +
      "(self: mujoco._specs.MjsMesh, count: collections.abc.Sequence[int], "
      "spacing: collections.abc.Sequence[float]) -> None";
  mjsMesh.def(
      name,
      [builtin](py::handle self, std::vector<int> count,
                std::vector<double> spacing) {
        auto* mesh = ExtractInitializedPtr<raw::MjsMesh>(self);
        RequireAttachedElement(mesh->element);
        if (count.size() < 2 || spacing.size() < 2) {
          throw py::value_error(
              "count and spacing must have at least 2 elements");
        }
        int c2 = (count.size() >= 3) ? count[2] : 1;
        double s2 = (spacing.size() >= 3) ? spacing[2] : 0.0;
        double params[6] = {static_cast<double>(count[0]),
                            static_cast<double>(count[1]),
                            static_cast<double>(c2),
                            spacing[0],
                            spacing[1],
                            s2};
        if (mjs_makeMesh(mesh, builtin, params, 6)) {
          throw py::value_error(mjs_getError(mjs_getSpec(mesh->element)));
        }
      },
      py::arg("count"), py::arg("spacing"), doc.c_str());
}

}  // namespace

PYBIND11_MODULE(_specs, m, pybind11::mod_gil_not_used()) {
  auto structs_m = py::module::import("mujoco._structs");
  py::function mjmodel_from_raw_ptr =
      structs_m.attr("MjModel").attr("_from_model_ptr");
  py::function mjmodel_mjdata_from_spec_ptr =
      structs_m.attr("_recompile_spec_addr");

  py::class_<MjSpec> mjSpec(m, "MjSpec");
  py::class_<raw::MjsElement, MjsElementRef<raw::MjsElement>> mjsElement(
      m, "MjsElement");
  py::class_<raw::MjsDefault, MjsElementRef<raw::MjsDefault>> mjsDefault(
      m, "MjsDefault");
  py::class_<raw::MjsBody, MjsElementRef<raw::MjsBody>> mjsBody(m, "MjsBody");
  py::class_<raw::MjsFrame, MjsElementRef<raw::MjsFrame>> mjsFrame(m,
                                                                   "MjsFrame");
  py::class_<raw::MjsGeom, MjsElementRef<raw::MjsGeom>> mjsGeom(m, "MjsGeom");
  py::class_<raw::MjsJoint, MjsElementRef<raw::MjsJoint>> mjsJoint(m,
                                                                   "MjsJoint");
  py::class_<raw::MjsLight, MjsElementRef<raw::MjsLight>> mjsLight(m,
                                                                   "MjsLight");
  py::class_<raw::MjsMaterial, MjsElementRef<raw::MjsMaterial>> mjsMaterial(
      m, "MjsMaterial");
  py::class_<raw::MjsSite, MjsElementRef<raw::MjsSite>> mjsSite(m, "MjsSite");
  py::class_<raw::MjsMesh, MjsElementRef<raw::MjsMesh>> mjsMesh(m, "MjsMesh");
  py::class_<raw::MjsSkin, MjsElementRef<raw::MjsSkin>> mjsSkin(m, "MjsSkin");
  py::class_<raw::MjsTexture, MjsElementRef<raw::MjsTexture>> mjsTexture(
      m, "MjsTexture");
  py::class_<raw::MjsText, MjsElementRef<raw::MjsText>> mjsText(m, "MjsText");
  py::class_<raw::MjsTuple, MjsElementRef<raw::MjsTuple>> mjsTuple(m,
                                                                   "MjsTuple");
  py::class_<raw::MjsCamera, MjsElementRef<raw::MjsCamera>> mjsCamera(
      m, "MjsCamera");
  py::class_<raw::MjsFlex, MjsElementRef<raw::MjsFlex>> mjsFlex(m, "MjsFlex");
  py::class_<raw::MjsHField, MjsElementRef<raw::MjsHField>> mjsHField(
      m, "MjsHField");
  py::class_<raw::MjsKey, MjsElementRef<raw::MjsKey>> mjsKey(m, "MjsKey");
  py::class_<raw::MjsNumeric, MjsElementRef<raw::MjsNumeric>> mjsNumeric(
      m, "MjsNumeric");
  py::class_<raw::MjsPair, MjsElementRef<raw::MjsPair>> mjsPair(m, "MjsPair");
  py::class_<raw::MjsExclude, MjsElementRef<raw::MjsExclude>> mjsExclude(
      m, "MjsExclude");
  py::class_<raw::MjsEquality, MjsElementRef<raw::MjsEquality>> mjsEquality(
      m, "MjsEquality");
  py::class_<raw::MjsTendon, MjsElementRef<raw::MjsTendon>> mjsTendon(
      m, "MjsTendon");
  py::class_<raw::MjsSensor, MjsElementRef<raw::MjsSensor>> mjsSensor(
      m, "MjsSensor");
  py::class_<raw::MjsActuator, MjsElementRef<raw::MjsActuator>> mjsActuator(
      m, "MjsActuator");
  py::class_<raw::MjsPlugin, MjsElementRef<raw::MjsPlugin>> mjsPlugin(
      m, "MjsPlugin");
  py::class_<raw::MjsOrientation> mjsOrientation(m, "MjsOrientation");
  py::class_<raw::MjsWrap, MjsElementRef<raw::MjsWrap>> mjsWrap(m, "MjsWrap");
  py::class_<raw::MjOption> mjOption(m, "MjOption");
  py::class_<raw::MjStatistic> mjStatistic(m, "MjStatistic");
  py::class_<raw::MjVisual> mjVisual(m, "MjVisual");
  py::class_<raw::MjVisualHeadlight> mjVisualHeadlight(m, "MjVisualHeadlight");
  py::class_<raw::MjVisualRgba> mjVisualRgba(m, "MjVisualRgba");
  py::class_<raw::MjsCompiler> mjsCompiler(m, "MjsCompiler");
  py::class_<raw::MjsAuthored> mjsAuthored(m, "MjsAuthored");

  RegisterElementClass<raw::MjsDefault>(mjsDefault);
  RegisterElementClass<raw::MjsBody>(mjsBody);
  RegisterElementClass<raw::MjsFrame>(mjsFrame);
  RegisterElementClass<raw::MjsGeom>(mjsGeom);
  RegisterElementClass<raw::MjsJoint>(mjsJoint);
  RegisterElementClass<raw::MjsLight>(mjsLight);
  RegisterElementClass<raw::MjsMaterial>(mjsMaterial);
  RegisterElementClass<raw::MjsSite>(mjsSite);
  RegisterElementClass<raw::MjsMesh>(mjsMesh);
  RegisterElementClass<raw::MjsSkin>(mjsSkin);
  RegisterElementClass<raw::MjsTexture>(mjsTexture);
  RegisterElementClass<raw::MjsText>(mjsText);
  RegisterElementClass<raw::MjsTuple>(mjsTuple);
  RegisterElementClass<raw::MjsCamera>(mjsCamera);
  RegisterElementClass<raw::MjsFlex>(mjsFlex, /*delete_checks_error=*/true,
                                     /*classname_checks_spec=*/true);
  RegisterElementClass<raw::MjsHField>(mjsHField);
  RegisterElementClass<raw::MjsKey>(mjsKey);
  RegisterElementClass<raw::MjsNumeric>(mjsNumeric);
  RegisterElementClass<raw::MjsPair>(mjsPair, /*delete_checks_error=*/false);
  RegisterElementClass<raw::MjsExclude>(mjsExclude);
  RegisterElementClass<raw::MjsEquality>(mjsEquality,
                                         /*delete_checks_error=*/false);
  RegisterElementClass<raw::MjsTendon>(mjsTendon,
                                       /*delete_checks_error=*/false);
  RegisterElementClass<raw::MjsSensor>(mjsSensor,
                                       /*delete_checks_error=*/false);
  RegisterElementClass<raw::MjsActuator>(mjsActuator,
                                         /*delete_checks_error=*/false);
  RegisterElementClass<raw::MjsPlugin>(mjsPlugin,
                                       /*delete_checks_error=*/false);
  SharedElementMethods shared_elem = MakeSharedElementMethods(m);

  DefineArray<char>(m, "MjCharVec");
  DefineArray<std::string>(m, "MjStringVec");
  DefineArray<std::byte>(m, "MjByteVec");
  DefineArray<double>(m, "MjDoubleVec");
  DefineArray<float>(m, "MjFloatVec");
  DefineArray<int>(m, "MjIntVec");

  // ============================= MJVFS =====================================
  struct OwnedBytesNode : RetiredVfsNode {
    PyObject* owner = nullptr;
    std::shared_ptr<RetiredVfsQueue> retired;
  };
  auto destroy_owned_bytes = +[](RetiredVfsNode* raw, bool acquire_gil) {
    auto* node = static_cast<OwnedBytesNode*>(raw);
    PyObject* owner = node->owner;
    delete node;
    bool finalizing = false;
#if PY_VERSION_HEX >= 0x030D0000
    finalizing = Py_IsFinalizing() != 0;
#elif !defined(Py_LIMITED_API)
    finalizing = _Py_IsFinalizing() != 0;
#endif
    if (owner && Py_IsInitialized() && !finalizing) {
      if (acquire_gil) {
        py::gil_scoped_acquire gil;
        Py_DECREF(owner);
      } else {
        Py_DECREF(owner);
      }
    }
  };
  auto retire_owned_bytes = +[](void* ctx) {
    auto* node = static_cast<OwnedBytesNode*>(ctx);
    auto queue = std::move(node->retired);
    queue->Push(node);
  };
  auto close_vfs = [](MjVfs& self) {
    {
      py::gil_scoped_release no_gil;
      self.Close();
    }
    self.DrainRetired();
  };
  py::class_<MjVfs>(m, "MjVfs")
      .def(py::init<>())
      .def("close", close_vfs)
      .def("__enter__", [](MjVfs& self) -> MjVfs& { return self; })
      .def("__exit__", [close_vfs](MjVfs& self, py::object, py::object,
                                   py::object) { close_vfs(self); })
      .def("__setitem__",
           [destroy_owned_bytes, retire_owned_bytes](
               MjVfs& self, const std::string& name, const py::buffer& data) {
             MjVfs::Lease lease = self.AcquireLease();
             if (!lease) {
               throw py_runtime_error("VFS is closed");
             }
             int err = 0;
             if (PyBytes_CheckExact(data.ptr())) {
               // Exact `bytes` is immutable: retain a reference instead of
               // copying or eagerly hashing into the VFS. Defer Py_DECREF via
               // `retired()` so unmount never touches Python while detached.
               const char* ptr = PyBytes_AS_STRING(data.ptr());
               const std::size_t size =
                   static_cast<std::size_t>(PyBytes_GET_SIZE(data.ptr()));
               py::object keep = py::reinterpret_borrow<py::object>(data.ptr());
               auto node = std::make_unique<OwnedBytesNode>();
               node->destroy = destroy_owned_bytes;
               node->owner = keep.ptr();
               node->retired = self.retired();
               {
                 py::gil_scoped_release no_gil;
                 err = _impl::MountBorrowedBufferVFS(
                     lease.get(), name.c_str(), ptr, size, retire_owned_bytes,
                     node.get());
                 if (err == 0) {
                   // Release ownership before dropping the handle so a
                   // concurrent close() cannot retire `node` while locals still
                   // own it.
                   node.release();
                   keep.release();
                 }
                 lease.ReleaseVfs();
               }
             } else {
               // Copy potentially mutable buffers to preserve snapshot
               // semantics if the caller mutates them after insertion.
               _impl::ScopedBuffer buffer(data);
               if (buffer.size() >
                   static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                 err = 1;
               } else {
                 py::gil_scoped_release no_gil;
                 err = mj_addBufferVFS(lease.get(), name.c_str(), buffer.data(),
                                       static_cast<int>(buffer.size()));
                 lease.ReleaseVfs();
               }
             }
             lease.Reset();
             if (err == 2) {
               throw py::value_error("Repeated file name in VFS: " + name);
             } else if (err) {
               throw py::value_error("Failed to add buffer to VFS: " + name);
             }
           })
      .def("__delitem__",
           [](MjVfs& self, const std::string& name) {
             MjVfs::Lease lease = self.AcquireLease();
             if (!lease) {
               throw py_runtime_error("VFS is closed");
             }
             int err = 0;
             {
               py::gil_scoped_release no_gil;
               err = mj_deleteFileVFS(lease.get(), name.c_str());
               lease.ReleaseVfs();
             }
             lease.Reset();
             if (err) {
               throw py::key_error(name);
             }
           })
      .def("__contains__", [](MjVfs& self, const std::string& name) {
        MjVfs::Lease lease = self.AcquireLease();
        if (!lease) {
          throw py_runtime_error("VFS is closed");
        }
        int present = 0;
        {
          py::gil_scoped_release no_gil;
          present = mj_containsBufferVFS(lease.get(), name.c_str());
          lease.ReleaseVfs();
        }
        lease.Reset();
        return present == 1;
      });

  // ============================= MJSPEC =====================================
  mjSpec.def(py::init<>());
  mjSpec.def_property_readonly(
      "parent", [](MjSpec& self) -> MjSpec* { return self.parent; });
  mjSpec.def_static(
      "from_file",
      [](std::string& filename,
         const std::optional<std::unordered_map<std::string, py::buffer>>&
             include,
         std::optional<py::dict>& assets, MjVfs* vfs) -> MjSpec {
        if (vfs && (include.has_value() || assets.has_value())) {
          throw py::value_error(
              "Cannot specify both 'vfs' and 'include'/'assets'.");
        }
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        mjVFS* vfs_ptr = vfs_handle.get();
        if (vfs_ptr) {
          raw::MjSpec* spec;
          {
            py::gil_scoped_release no_gil;
            char error[1024];
            spec = InterceptMjErrors(mj_parse)(
                filename.c_str(), nullptr, vfs_ptr, error, sizeof(error));
            if (!spec) {
              throw py::value_error(error);
            }
          }
          return MjSpec(spec);
        }
        const auto files = _impl::ConvertAssetsDict(include);
        raw::MjSpec* spec;
        {
          py::gil_scoped_release no_gil;
          char error[1024];
          spec = LoadSpecFileImpl(
              filename, files.assets,
              [&error](const char* filename, const mjVFS* vfs) {
                return InterceptMjErrors(mj_parse)(filename, nullptr, vfs,
                                                   error, sizeof(error));
              });
          if (!spec) {
            throw py::value_error(error);
          }
        }
        if (assets.has_value()) {
          return MjSpec(spec, assets.value());
        }
        return MjSpec(spec);
      },
      py::arg("filename"), py::arg("include") = py::none(),
      py::arg("assets") = py::none(), py::arg("vfs") = py::none(),
      R"mydelimiter(
    Creates a spec from an XML file.

    Parameters
    ----------
    filename : str
        Path to the XML file.
    include : dict, optional
        A dictionary of xml files included by the model. The keys are file names
        and the values are file contents.
    assets : dict, optional
        A dictionary of assets to be used by the spec. The keys are asset names
        and the values are asset contents.
    vfs : MjVfs, optional
        A VFS to use for resolving includes and assets. Cannot be used with
        include or assets.
  )mydelimiter",
      py::return_value_policy::move);
  mjSpec.def_static(
      "from_string",
      [](std::string& xml,
         const std::optional<std::unordered_map<std::string, py::buffer>>&
             include,
         std::optional<py::dict>& assets, MjVfs* vfs) -> MjSpec {
        if (vfs && (include.has_value() || assets.has_value())) {
          throw py::value_error(
              "Cannot specify both 'vfs' and 'include'/'assets'.");
        }
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        mjVFS* vfs_ptr = vfs_handle.get();
        if (vfs_ptr) {
          raw::MjSpec* spec;
          {
            py::gil_scoped_release no_gil;
            char error[1024];
            spec = InterceptMjErrors(mj_parseXMLString)(xml.c_str(), vfs_ptr,
                                                        error, sizeof(error));
            if (!spec) {
              throw py::value_error(error);
            }
          }
          return MjSpec(spec);
        }
        auto files = _impl::ConvertAssetsDict(include);
        raw::MjSpec* spec;
        {
          py::gil_scoped_release no_gil;
          std::string model_filename = "model_.xml";
          if (include.has_value()) {
            while (include->find(model_filename) != include->end()) {
              model_filename =
                  model_filename.substr(0, model_filename.size() - 4) + "_.xml";
            }
          }
          files.assets.emplace_back(model_filename.c_str(), xml.c_str(),
                                    xml.length());
          char error[1024];
          spec = LoadSpecFileImpl(
              model_filename, files.assets,
              [&error](const char* filename, const mjVFS* vfs) {
                return InterceptMjErrors(mj_parseXML)(filename, vfs, error,
                                                      sizeof(error));
              });
          if (!spec) {
            throw py::value_error(error);
          }
        }
        if (assets.has_value()) {
          return MjSpec(spec, assets.value());
        }
        return MjSpec(spec);
      },
      py::arg("xml"), py::arg("include") = py::none(),
      py::arg("assets") = py::none(), py::arg("vfs") = py::none(),
      R"mydelimiter(
    Creates a spec from an XML string.

    Parameters
    ----------
    xml : str
        XML string.
    include : dict, optional
        A dictionary of xml files included by the model. The keys are file names
        and the values are file contents.
    assets : dict, optional
        A dictionary of assets to be used by the spec. The keys are asset names
        and the values are asset contents.
    vfs : MjVfs, optional
        A VFS to use for resolving includes and assets. Cannot be used with
        include or assets.
  )mydelimiter",
      py::return_value_policy::move);
  mjSpec.def(
      "recompile",
      [mjmodel_mjdata_from_spec_ptr](MjSpec& self, py::object m, py::object d,
                                     std::optional<MjVfs*> vfs) {
        const MjVfs::Lease user_vfs = GetOpenVfs(vfs);
        ScopedAssetsVfs local_vfs;
        mjVFS* vfs_ptr = self.AssetsVfs(user_vfs.get(), local_vfs);
        return mjmodel_mjdata_from_spec_ptr(
            reinterpret_cast<uintptr_t>(self.ptr), m, d,
            reinterpret_cast<uintptr_t>(vfs_ptr));
      },
      py::arg("m"), py::arg("d"), py::arg("vfs") = py::none());
  mjSpec.def("copy", [](const MjSpec& self) -> MjSpec { return MjSpec(self); });
  mjSpec.def_property_readonly("_address", [](const MjSpec& self) {
    return reinterpret_cast<uintptr_t>(self.ptr);
  });
  {
    py::options opts;
    opts.disable_function_signatures();
    auto prop = py::handle(reinterpret_cast<PyObject*>(&PyProperty_Type));
    mjSpec.attr("timer") = prop(
        py::cpp_function(
            [](py::handle self) -> py::array_t<double> {
              auto* spec = ExtractInitializedSpec(self);
              return py::array_t<double>(
                  9, const_cast<double*>(mjs_getTimer(spec->ptr)), self);
            },
            py::name("timer"), py::is_method(mjSpec),
            "(self: mujoco._specs.MjSpec) -> "
            "numpy.typing.NDArray[numpy.float64]"),
        py::none(), py::none(), py::str(""));
  }
  mjSpec.def_property(
      "copy_during_attach",
      [](MjSpec& self) {
        throw pybind11::value_error("copy_during_attach can only be set.");
      },
      [](MjSpec& self, bool deepcopy) {
        return mjs_setDeepCopy(self.ptr, deepcopy);
      });
  mjSpec.def_property_readonly(
      "worldbody",
      [](MjSpec& self) -> raw::MjsBody* {
        return mjs_findBody(self.ptr, "world");
      },
      py::return_value_policy::reference_internal);
  mjSpec.def(
      "find_default",
      [](MjSpec& self, std::string& classname) -> raw::MjsDefault* {
        return mjs_findDefault(self.ptr, classname.c_str());
      },
      py::return_value_policy::reference_internal);
  mjSpec.def(
      "compile",
      [mjmodel_from_raw_ptr](MjSpec& self,
                             std::optional<MjVfs*> vfs) -> py::object {
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        mjVFS* vfs_ptr = vfs_handle.get();
        return mjmodel_from_raw_ptr(
            reinterpret_cast<uintptr_t>(self.Compile(vfs_ptr)));
      },
      py::arg("vfs") = py::none());
  mjSpec.def(
      "fuse_static",
      [](MjSpec& self, std::optional<MjVfs*> vfs) {
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        return self.FuseStatic(vfs_handle.get());
      },
      py::arg("vfs") = py::none(),
      R"mydelimiter(
    Fuses the static bodies of the spec with their parents.

    Each fused body becomes a frame in its parent, holding what the body held.
    Objects referring to the fused bodies must not be used afterwards. Assets
    are read as in compile(). Returns the number of bodies fused.

    Parameters
    ----------
    vfs : MjVfs, optional
        A VFS to read assets from. Cannot be used with assets.
    )mydelimiter");
  mjSpec.def(
      "discard_visual",
      [](MjSpec& self, std::optional<MjVfs*> vfs) {
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        return self.DiscardVisual(vfs_handle.get());
      },
      py::arg("vfs") = py::none(),
      R"mydelimiter(
    Discards the visual elements of the spec.

    All materials and textures are discarded, as are the geoms which do not
    collide and are not referenced, and the meshes which are then not used.
    Objects referring to the discarded elements must not be used afterwards.
    Assets are read as in compile(), and only if body inertia is inferred from
    a discarded geom. Returns the number of elements discarded.

    Parameters
    ----------
    vfs : MjVfs, optional
        A VFS to read assets from. Cannot be used with assets.
    )mydelimiter");
  mjSpec.def(
      "dedup_assets", [](MjSpec& self) { return self.DedupAssets(); },
      R"mydelimiter(
    Merges the duplicate textures and meshes of the spec.

    Textures and meshes which would compile to the same asset, with the same
    resolved file or buffers and the same parameters, are merged: the first of
    each group keeps its name, every reference to the others is rewritten to it
    and the others are deleted. Objects referring to the deleted elements must
    not be used afterwards. Nothing is read from disk. Returns the number of
    assets merged.
    )mydelimiter");
  mjSpec.def(
      "adopt_inertial",
      [](MjSpec& self, raw::MjsBody* body, std::optional<MjVfs*> vfs) {
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        self.AdoptInertial(body, vfs_handle.get());
      },
      py::arg("body"), py::arg("vfs") = py::none(),
      R"mydelimiter(
    Makes the inertial which compilation infers for a body part of the spec.

    The mass, inertia and inertial frame calculated from the geoms of the body
    become its explicit inertial, and no longer follow changes to the geoms.
    Assets are read as in compile().

    Parameters
    ----------
    body : MjsBody
        A body of this spec.
    vfs : MjVfs, optional
        A VFS to read assets from. Cannot be used with assets.
    )mydelimiter");
  mjSpec.def(
      "copy_back",
      [](MjSpec& self, py::object model) {
        auto& wrapper = py::cast<_impl::MjModelWrapper&>(model);
        if (!mj_copyBack(self.ptr, wrapper.get())) {
          throw py::value_error(mjs_getError(self.ptr));
        }
      },
      py::arg("model"),
      R"mydelimiter(
    Writes to the spec what was changed in a model compiled from it.

    Each value of the model which is not the one that the spec was compiled to
    is written to the spec as what compiles to it, so that it is in the models
    which are compiled from the spec afterwards and in the XML which is saved.
    Raises ValueError, and writes nothing, if a change cannot be expressed in
    the spec.

    Parameters
    ----------
    model : MjModel
        The model which was last compiled from this spec.
    )mydelimiter");
  mjSpec.def_property(
      "assets", [](MjSpec& self) -> py::dict { return self.assets; },
      [](MjSpec& self, py::dict& assets) {
        for (auto item : assets) {
          self.assets[item.first] = item.second;
        };
      },
      py::return_value_policy::reference_internal);
  mjSpec.def_property(
      "override_assets",
      [](MjSpec& self) -> bool { return self.override_assets; },
      [](MjSpec& self, bool override_assets) {
        self.override_assets = override_assets;
      });
  mjSpec.def("to_xml", [](MjSpec& self) -> std::string {
    mj_deleteModel(self.Compile());
    std::array<char, 1024> err;
    int size = mj_saveXMLString(self.ptr, nullptr, 0, nullptr, 0);
    std::unique_ptr<char[]> buf(new char[size + 1]);
    buf[0] = '\0';
    err[0] = '\0';
    mj_saveXMLString(self.ptr, buf.get(), size + 1, err.data(), err.size());
    if (err[0] != '\0') {
      throw FatalError(std::string(err.data()));
    }
    return std::string(buf.get());
  });
  mjSpec.def("to_file", [](MjSpec& self, std::string& file) {
    std::array<char, 1024> err;
    if (mj_saveXML(self.ptr, file.c_str(), err.data(), err.size()) < 0) {
      throw FatalError(std::string(err.data()));
    }
  });
  mjSpec.def(
      "encode",
      [](MjSpec& self, std::string filename, std::optional<py::object> model,
         std::optional<std::string> content_type) -> mjtSize {
        raw::MjModel* m = nullptr;
        if (model.has_value() && !model->is_none()) {
          auto& wrapper = py::cast<_impl::MjModelWrapper&>(*model);
          m = wrapper.get();
        }

        ScopedAssetsVfs local_vfs;
        mjVFS* vfs_ptr =
            self.assets.empty() ? nullptr : self.AssetsVfs(nullptr, local_vfs);

        std::array<char, 1024> err;
        err[0] = '\0';
        const char* ct =
            content_type.has_value() ? content_type->c_str() : nullptr;
        mjtSize nbytes;
        {
          py::gil_scoped_release no_gil;
          nbytes = mj_encode(self.ptr, m, filename.c_str(), ct, vfs_ptr,
                             err.data(), err.size());
        }
        local_vfs.Reset();

        if (nbytes < 0) {
          throw FatalError(std::string(err.data()));
        }
        return nbytes;
      },
      py::arg("filename"), py::arg("model") = py::none(),
      py::arg("content_type") = py::none());
  mjSpec.def(
      "add_default",
      [](MjSpec* spec, std::string& classname,
         raw::MjsDefault* parent) -> raw::MjsDefault* {
        return mjs_addDefault(spec->ptr, classname.c_str(), parent);
      },
      py::return_value_policy::reference_internal);
  {
    py::options opts;
    opts.disable_function_signatures();
    mjSpec.def(
        "delete",
        [](py::handle self, py::handle obj) {
          auto* spec = ExtractInitializedSpec(self);
          auto [el, meta] =
              ExtractElement(obj, kCapNone, /*allow_null_element=*/true);
          if (mjs_delete(spec->ptr, el) != 0 && meta->delete_checks_error) {
            throw pybind11::value_error(mjs_getError(spec->ptr));
          }
        },
        "delete(self: mujoco._specs.MjSpec, arg0: mujoco._specs.MjsDefault | "
        "mujoco._specs.MjsBody | mujoco._specs.MjsFrame | "
        "mujoco._specs.MjsGeom | mujoco._specs.MjsJoint | "
        "mujoco._specs.MjsSite | mujoco._specs.MjsCamera | "
        "mujoco._specs.MjsLight | mujoco._specs.MjsMaterial | "
        "mujoco._specs.MjsMesh | mujoco._specs.MjsPair | "
        "mujoco._specs.MjsEquality | mujoco._specs.MjsActuator | "
        "mujoco._specs.MjsTendon | mujoco._specs.MjsSensor | "
        "mujoco._specs.MjsFlex | mujoco._specs.MjsHField | "
        "mujoco._specs.MjsSkin | mujoco._specs.MjsTexture | "
        "mujoco._specs.MjsKey | mujoco._specs.MjsText | "
        "mujoco._specs.MjsNumeric | mujoco._specs.MjsExclude | "
        "mujoco._specs.MjsTuple | mujoco._specs.MjsPlugin) -> None");
  }
  mjSpec.def_property_readonly(
      "default",
      [](MjSpec& self) -> raw::MjsDefault* {
        return mjs_getSpecDefault(self.ptr);
      },
      py::return_value_policy::reference_internal);
  mjSpec.def(
      "attach",
      [](MjSpec& self, MjSpec& child, std::optional<std::string>& prefix,
         std::optional<std::string>& suffix, std::optional<py::object>& site,
         std::optional<py::object>& frame) -> raw::MjsFrame* {
        if (!frame.has_value() && !site.has_value()) {
          throw pybind11::value_error(
              "One of frame or site must be specified.");
        }
        if (frame.has_value() && site.has_value()) {
          throw pybind11::value_error(
              "Only one of frame or site can be specified.");
        }
        const char* p = prefix.has_value() ? prefix.value().c_str() : "/";
        const char* s = suffix.has_value() ? suffix.value().c_str() : "";
        raw::MjsElement* parent_elem = nullptr;
        if (frame.has_value()) {
          raw::MjsFrame* frame_ptr = nullptr;
          try {
            frame_ptr = frame->cast<raw::MjsFrame*>();
          } catch (const py::cast_error& e) {
            frame_ptr =
                mjs_findFrame(self.ptr, frame->cast<std::string>().c_str());
          }
          if (!frame_ptr) {
            throw pybind11::value_error("Frame not found.");
          }
          RequireAttachedElement(frame_ptr->element);
          if (mjs_getSpec(frame_ptr->element) != self.ptr) {
            throw pybind11::value_error(
                "Frame spec does not match parent spec.");
          }
          parent_elem = frame_ptr->element;
        }
        if (site.has_value()) {
          raw::MjsSite* site_ptr = nullptr;
          try {
            site_ptr = site->cast<raw::MjsSite*>();
          } catch (const py::cast_error& e) {
            site_ptr = mjs_asSite(mjs_findElement(
                self.ptr, mjOBJ_SITE, site->cast<std::string>().c_str()));
          }
          if (!site_ptr) {
            throw pybind11::value_error("Site not found.");
          }
          RequireAttachedElement(site_ptr->element);
          if (mjs_getSpec(site_ptr->element) != self.ptr) {
            throw pybind11::value_error(
                "Site spec does not match parent spec.");
          }
          parent_elem = site_ptr->element;
        }
        // add prefix and suffix to the assets keys
        std::string pre(p);
        std::string suf(s);
        std::vector<std::pair<py::str, py::object>> new_assets;
        std::unordered_set<std::string> asset_paths;
        std::unordered_set<std::string> asset_names;
        new_assets.reserve(child.assets.size());
        for (const auto& asset : child.assets) {
          std::string key = asset.first.cast<std::string>();
          asset_paths.insert(NormalizeAssetPath(key));
          asset_names.insert(_impl::StripPath(key.c_str()));
          std::string asset_name = addPrefixAndSuffix(key, pre, suf);
          py::str py_asset_name(asset_name);
          if (self.assets.contains(py_asset_name) && !self.override_assets) {
            throw pybind11::value_error("Asset " + key +
                                        " already exists in parent spec.");
          }
          new_assets.emplace_back(
              std::move(py_asset_name),
              py::reinterpret_borrow<py::object>(asset.second));
        }
        // Asset elements may be moved or copied by mjs_attach. Remember the
        // parent's existing elements so only the imported files are renamed.
        std::unordered_set<raw::MjsElement*> existing_assets;
        if (!child.assets.empty()) {
          for (mjtObj type : kFileAssetTypes) {
            for (auto* asset = mjs_firstElement(self.ptr, type); asset;
                 asset = mjs_nextElement(self.ptr, asset)) {
              existing_assets.insert(asset);
            }
          }
        }
        raw::MjsElement* attached_frame =
            mjs_attach(parent_elem, child.ptr->element, p, s);
        if (!attached_frame) {
          throw pybind11::value_error(mjs_getError(self.ptr));
        }
        for (const auto& [asset_name, asset_val] : new_assets) {
          self.assets[asset_name] = asset_val;
        }
        bool child_has_assets = false;
        bool parent_has_assets = false;
        for (mjtObj type : kFileAssetTypes) {
          child_has_assets |= mjs_firstElement(child.ptr, type) != nullptr;
          parent_has_assets |= mjs_firstElement(self.ptr, type) != nullptr;
        }
        bool child_use_asset_dict = !child.assets.empty();
        bool parent_use_asset_dict = !self.assets.empty();
        if (!child_use_asset_dict && child_has_assets &&
            parent_use_asset_dict) {
          PyErr_WarnEx(
              PyExc_Warning,
              "Attaching a child without asset dict to a parent with an "
              "asset dict might result in missing assets when attaching again.",
              1);
        }
        if (!parent_use_asset_dict && parent_has_assets &&
            child_use_asset_dict) {
          PyErr_WarnEx(
              PyExc_Warning,
              "Attaching a child with asset dict to a parent without an "
              "asset dict might result in missing assets when attaching again.",
              1);
        }
        if (child_use_asset_dict) {
          for (mjtObj type : kFileAssetTypes) {
            for (auto* asset = mjs_firstElement(self.ptr, type); asset;
                 asset = mjs_nextElement(self.ptr, asset)) {
              if (!existing_assets.count(asset)) {
                RenameAssetFiles(asset, pre, suf, asset_paths, asset_names);
              }
            }
          }
        }
        child.parent = &self;
        return mjs_asFrame(attached_frame);
      },
      py::arg("child"), py::arg("prefix") = py::none(),
      py::arg("suffix") = py::none(), py::arg("site") = py::none(),
      py::arg("frame") = py::none(),
      py::return_value_policy::reference_internal);
  mjSpec.def(
      "activate_plugin",
      [](MjSpec& self, std::string& name) {
        mjs_activatePlugin(self.ptr, name.c_str());
      },
      py::arg("name"), py::return_value_policy::reference_internal);
  mjSpec.def_static(
      "resolve_orientation",
      [](bool degree, const MjTypeVec<char>& sequence,
         const raw::MjsOrientation& orientation) -> std::array<double, 4> {
        std::array<double, 4> quat = {0, 0, 0, 0};
        const char* err = mjs_resolveOrientation(quat.data(), degree,
                                                 sequence.data(), &orientation);
        if (err) {
          throw pybind11::value_error(err);
        }
        return quat;
      },
      py::arg("degree"), py::arg("sequence") = py::none(),
      py::arg("orientation"), py::return_value_policy::copy);
  mjSpec.def_property(
      "meshdir",
      [](MjSpec& self) -> std::string_view {
        return *self.ptr->compiler.meshdir;
      },
      [](MjSpec& self, std::string_view meshdir) {
        *(self.ptr->compiler.meshdir) = meshdir;
      });
  mjSpec.def_property(
      "texturedir",
      [](MjSpec& self) -> std::string_view {
        return *self.ptr->compiler.texturedir;
      },
      [](MjSpec& self, std::string_view texturedir) {
        *(self.ptr->compiler.texturedir) = texturedir;
      });

  // ============================= MJSBODY =====================================
  mjsBody.def(
      "add_freejoint",
      [](raw::MjsBody& self, py::kwargs kwargs) -> raw::MjsJoint* {
        RequireAttachedElement(self.element);
        auto out = mjs_addFreeJoint(&self);
        py::dict kwarg_dict = kwargs;
        for (auto item : kwarg_dict) {
          std::string key = py::str(item.first);
          if (key == "align") {
            try {
              out->align =
                  static_cast<mjtAlignFree>(kwargs["align"].cast<int>());
            } catch (const py::cast_error& e) {
              throw pybind11::value_error("align is the wrong type.");
            }
          } else if (key == "name") {
            try {
              mjs_setName(out->element,
                          kwargs["name"].cast<std::string>().c_str());
            } catch (const py::cast_error& e) {
              throw pybind11::value_error("name is the wrong type.");
            }
          } else if (key == "group") {
            try {
              out->group = kwargs["group"].cast<int>();
            } catch (const py::cast_error& e) {
              throw pybind11::value_error("group is the wrong type.");
            }
          } else {
            throw pybind11::type_error(
                "Invalid " + key +
                " keyword argument. Valid options are: align, group, name.");
          }
        }
        return out;
      },
      py::return_value_policy::reference_internal);
  BindFrameElementMethods(mjsBody, /*has_classname=*/true, shared_elem);
  {
    py::options opts;
    opts.disable_function_signatures();
    mjsBody.def(
        "find_all",
        [](py::handle self, mjtObj objtype) -> py::list {
          return FindAllImpl(self, objtype, true);
        },
        "find_all(self: mujoco._specs.MjsBody, arg0: mujoco._enums.mjtObj) "
        "-> list");
    mjsBody.def(
        "find_all",
        [](py::handle self, std::string& name) -> py::list {
          mjtObj objtype = mjOBJ_UNKNOWN;
          if (name == "body") {
            objtype = mjOBJ_BODY;
          } else if (name == "frame") {
            objtype = mjOBJ_FRAME;
          } else if (name == "geom") {
            objtype = mjOBJ_GEOM;
          } else if (name == "site") {
            objtype = mjOBJ_SITE;
          } else if (name == "joint") {
            objtype = mjOBJ_JOINT;
          } else if (name == "light") {
            objtype = mjOBJ_LIGHT;
          } else if (name == "camera") {
            objtype = mjOBJ_CAMERA;
          } else {
            throw pybind11::value_error(
                "body.find_all supports the types: body, frame, geom, site, "
                "joint, light, camera.");
          }
          return FindAllImpl(self, objtype, true);
        },
        "find_all(self: mujoco._specs.MjsBody, arg0: str) -> list");
  }
  mjsBody.def(
      "make_flex",
      [](raw::MjsBody& self, const std::string& name,
         std::optional<std::string> type, int dim,
         std::optional<std::string> dof, std::optional<std::vector<int>> count,
         std::optional<std::vector<int>> cellcount,
         std::optional<std::vector<double>> spacing,
         std::optional<std::vector<double>> scale, std::optional<double> radius,
         double mass, double inertiabox, int equality, int rigid,
         std::optional<int> flatskin, std::optional<int> elastic2d,
         std::optional<std::vector<double>> pos,
         std::optional<std::vector<double>> quat,
         std::optional<std::vector<double>> origin,
         std::optional<std::string> file, std::optional<std::string> mesh,
         MjVfs* vfs, raw::MjsDefault* default_) -> raw::MjsFlex* {
        RequireAttachedElement(self.element);
        if (default_ &&
            !DefaultBelongsToSpec(mjs_getSpec(self.element), default_)) {
          throw pybind11::value_error("default does not belong to this spec");
        }
        const char* type_str = type.has_value() ? type->c_str() : nullptr;
        const char* dof_str = dof.has_value() ? dof->c_str() : nullptr;
        const char* file_str = file.has_value() ? file->c_str() : nullptr;
        if (mesh.has_value()) {
          if (file.has_value()) {
            throw pybind11::value_error(
                "both 'file' and 'mesh' specified");
          }
          if (!mjs_findElement(mjs_getSpec(self.element), mjOBJ_MESH,
                               mesh->c_str())) {
            throw pybind11::value_error("mesh '" + *mesh + "' not found");
          }
          file_str = mesh->c_str();
        }
        const MjVfs::Lease vfs_handle = GetOpenVfs(vfs);
        const mjVFS* vfs_ptr = vfs_handle.get();

        int count_arr[3] = {10, 10, 10};
        if (count.has_value()) {
          if (count->size() != 3) {
            throw pybind11::value_error("count must have 3 elements");
          }
          for (int i = 0; i < 3; i++) count_arr[i] = (*count)[i];
        }
        const int* count_ptr = count.has_value() ? count_arr : nullptr;

        int cellcount_arr[3] = {-1, -1, -1};
        if (cellcount.has_value()) {
          if (cellcount->size() != 3) {
            throw pybind11::value_error("cellcount must have 3 elements");
          }
          for (int i = 0; i < 3; i++) cellcount_arr[i] = (*cellcount)[i];
        }
        const int* cellcount_ptr =
            cellcount.has_value() ? cellcount_arr : nullptr;

        double spacing_arr[3] = {0.02, 0.02, 0.02};
        if (spacing.has_value()) {
          if (spacing->size() != 3) {
            throw pybind11::value_error("spacing must have 3 elements");
          }
          for (int i = 0; i < 3; i++) spacing_arr[i] = (*spacing)[i];
        }
        const double* spacing_ptr = spacing.has_value() ? spacing_arr : nullptr;

        double scale_arr[3] = {1, 1, 1};
        if (scale.has_value()) {
          if (scale->size() != 3) {
            throw pybind11::value_error("scale must have 3 elements");
          }
          for (int i = 0; i < 3; i++) scale_arr[i] = (*scale)[i];
        }
        const double* scale_ptr = scale.has_value() ? scale_arr : nullptr;

        double pos_arr[3] = {0, 0, 0};
        if (pos.has_value()) {
          if (pos->size() != 3) {
            throw pybind11::value_error("pos must have 3 elements");
          }
          for (int i = 0; i < 3; i++) pos_arr[i] = (*pos)[i];
        }
        const double* pos_ptr = pos.has_value() ? pos_arr : nullptr;

        double quat_arr[4] = {1, 0, 0, 0};
        if (quat.has_value()) {
          if (quat->size() != 4) {
            throw pybind11::value_error("quat must have 4 elements");
          }
          for (int i = 0; i < 4; i++) quat_arr[i] = (*quat)[i];
        }
        const double* quat_ptr = quat.has_value() ? quat_arr : nullptr;

        double origin_arr[3] = {0, 0, 0};
        if (origin.has_value()) {
          if (origin->size() != 3) {
            throw pybind11::value_error("origin must have 3 elements");
          }
          for (int i = 0; i < 3; i++) origin_arr[i] = (*origin)[i];
        }
        const double* origin_ptr = origin.has_value() ? origin_arr : nullptr;

        auto out = mjs_makeFlexDefault(
            &self, name.c_str(), type_str, dim, dof_str, count_ptr,
            cellcount_ptr, spacing_ptr, scale_ptr, radius.value_or(-1.0), mass,
            inertiabox, equality, rigid, flatskin.value_or(-1),
            elastic2d.value_or(-1), pos_ptr, quat_ptr, origin_ptr, file_str,
            vfs_ptr, default_);
        if (!out) {
          raw::MjSpec* spec = mjs_getSpec(self.element);
          throw pybind11::value_error(mjs_getError(spec));
        }
        return out;
      },
      py::arg("name"), py::arg("type") = py::none(), py::arg("dim") = 3,
      py::arg("dof") = py::none(), py::arg("count") = py::none(),
      py::arg("cellcount") = py::none(), py::arg("spacing") = py::none(),
      py::arg("scale") = py::none(), py::arg("radius") = py::none(),
      py::arg("mass") = 1.0, py::arg("inertiabox") = 0.005,
      py::arg("equality") = 0, py::arg("rigid") = 0,
      py::arg("flatskin") = py::none(), py::arg("elastic2d") = py::none(),
      py::arg("pos") = py::none(), py::arg("quat") = py::none(),
      py::arg("origin") = py::none(), py::arg("file") = py::none(),
      py::arg("mesh") = py::none(), py::arg("vfs") = py::none(),
      py::arg_v("default", nullptr),
      py::return_value_policy::reference_internal);
  mjsBody.def(
      "find_child",
      [](raw::MjsBody& self, std::string& name) -> raw::MjsBody* {
        return mjs_findChild(&self, name.c_str());
      },
      py::return_value_policy::reference_internal);
  BindBodyChildAccessors(mjsBody, "first_body", "next_body", "bodies",
                         mjOBJ_BODY, &mjs_asBody);
  BindBodyChildAccessors(mjsBody, "first_camera", "next_camera", "cameras",
                         mjOBJ_CAMERA, &mjs_asCamera);
  BindBodyChildAccessors(mjsBody, "first_light", "next_light", "lights",
                         mjOBJ_LIGHT, &mjs_asLight);
  BindBodyChildAccessors(mjsBody, "first_joint", "next_joint", "joints",
                         mjOBJ_JOINT, &mjs_asJoint);
  BindBodyChildAccessors(mjsBody, "first_geom", "next_geom", "geoms",
                         mjOBJ_GEOM, &mjs_asGeom);
  BindBodyChildAccessors(mjsBody, "first_site", "next_site", "sites",
                         mjOBJ_SITE, &mjs_asSite);
  BindBodyChildAccessors(mjsBody, "first_frame", "next_frame", "frames",
                         mjOBJ_FRAME, &mjs_asFrame);
  mjsBody.def(
      "attach_frame",
      [](raw::MjsBody& self, raw::MjsFrame& frame,
         std::optional<std::string>& prefix,
         std::optional<std::string>& suffix) -> raw::MjsFrame* {
        RequireAttachedElement(self.element);
        RequireAttachedElement(frame.element);
        const char* p = prefix.has_value() ? prefix.value().c_str() : "";
        const char* s = suffix.has_value() ? suffix.value().c_str() : "";
        auto new_frame = mjs_attach(self.element, frame.element, p, s);
        if (!new_frame) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
        return mjs_asFrame(new_frame);
      },
      py::arg("frame"), py::arg("prefix") = py::none(),
      py::arg("suffix") = py::none(),
      py::return_value_policy::reference_internal);
  mjsBody.def(
      "to_frame",
      [](raw::MjsBody* self) -> raw::MjsFrame* {
        RequireAttachedElement(self ? self->element : nullptr);
        raw::MjsFrame* frame = mjs_bodyToFrame(&self);
        if (!frame) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self->element)));
        }
        // TODO: set the body to py::none
        return frame;
      },
      py::return_value_policy::reference_internal);

  // ============================= MJSFRAME ====================================
  BindFrameElementMethods(mjsFrame, /*has_classname=*/false, shared_elem);
  mjsFrame.def(
      "attach_body",
      [](raw::MjsFrame& self, raw::MjsBody& body,
         std::optional<std::string>& prefix,
         std::optional<std::string>& suffix) -> raw::MjsBody* {
        RequireAttachedElement(self.element);
        RequireAttachedElement(body.element);
        const char* p = prefix.has_value() ? prefix.value().c_str() : "";
        const char* s = suffix.has_value() ? suffix.value().c_str() : "";
        auto new_body = mjs_attach(self.element, body.element, p, s);
        if (!new_body) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
        return mjs_asBody(new_body);
      },
      py::arg("body"), py::arg("prefix") = py::none(),
      py::arg("suffix") = py::none(),
      py::return_value_policy::reference_internal);

  // ============================= MJSGEOM / JOINT / SITE / CAMERA / LIGHT =====
  BindFrameElementMethods(mjsGeom, /*has_classname=*/true, shared_elem);
  BindFrameElementMethods(mjsJoint, /*has_classname=*/true, shared_elem);
  BindFrameElementMethods(mjsSite, /*has_classname=*/true, shared_elem);
  mjsSite.def(
      "attach_body",
      [](raw::MjsSite& self, raw::MjsBody& body,
         std::optional<std::string>& prefix,
         std::optional<std::string>& suffix) -> raw::MjsBody* {
        RequireAttachedElement(self.element);
        RequireAttachedElement(body.element);
        const char* p = prefix.has_value() ? prefix.value().c_str() : "";
        const char* s = suffix.has_value() ? suffix.value().c_str() : "";
        auto new_body = mjs_attach(self.element, body.element, p, s);
        if (!new_body) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
        return mjs_asBody(new_body);
      },
      py::arg("body"), py::arg("prefix") = py::none(),
      py::arg("suffix") = py::none(),
      py::return_value_policy::reference_internal);
  BindFrameElementMethods(mjsCamera, /*has_classname=*/true, shared_elem);
  BindFrameElementMethods(mjsLight, /*has_classname=*/true, shared_elem);

  // ============================= MJSMATERIAL =================================
  BindClassname(mjsMaterial, shared_elem);

  // ============================= MJSMESH =====================================
  BindClassname(mjsMesh, shared_elem);
  mjsMesh.def(
      "make_wedge",
      [](raw::MjsMesh& self, std::array<int, 2>& resolution,
         std::array<double, 2>& fov, double gamma) {
        RequireAttachedElement(self.element);
        double params[5] = {static_cast<double>(resolution[0]),
                            static_cast<double>(resolution[1]), fov[0], fov[1],
                            gamma};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_WEDGE, params, 5)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("resolution") = std::array<int, 2>{0, 0},
      py::arg("fov") = std::array<double, 2>{0, 0}, py::arg("gamma") = 0);
  mjsMesh.def(
      "make_sphere",
      [](raw::MjsMesh& self, int subdivision) {
        RequireAttachedElement(self.element);
        double params[1] = {static_cast<double>(subdivision)};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_SPHERE, params, 1)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("subdivision"));
  mjsMesh.def(
      "make_hemisphere",
      [](raw::MjsMesh& self, int resolution) {
        RequireAttachedElement(self.element);
        double params[1] = {static_cast<double>(resolution)};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_HEMISPHERE, params, 1)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("resolution"));
  mjsMesh.def(
      "make_cone",
      [](raw::MjsMesh& self, int nedge, double radius) {
        RequireAttachedElement(self.element);
        double params[2] = {static_cast<double>(nedge), radius};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_CONE, params, 2)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("nedge"), py::arg("radius"));
  mjsMesh.def(
      "make_supersphere",
      [](raw::MjsMesh& self, int resolution, double e, double n) {
        RequireAttachedElement(self.element);
        double params[3] = {static_cast<double>(resolution), e, n};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_SUPERSPHERE, params, 3)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("resolution"), py::arg("e"), py::arg("n"));
  mjsMesh.def(
      "make_supertorus",
      [](raw::MjsMesh& self, int resolution, double radius, double s,
         double t) {
        RequireAttachedElement(self.element);
        double params[4] = {static_cast<double>(resolution), radius, s, t};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_SUPERTORUS, params, 4)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("resolution"), py::arg("radius"), py::arg("s"), py::arg("t"));
  mjsMesh.def(
      "make_plate",
      [](raw::MjsMesh& self, std::array<int, 2>& resolution) {
        RequireAttachedElement(self.element);
        double params[2] = {static_cast<double>(resolution[0]),
                            static_cast<double>(resolution[1])};
        if (mjs_makeMesh(&self, mjMESH_BUILTIN_PLATE, params, 2)) {
          throw pybind11::value_error(mjs_getError(mjs_getSpec(self.element)));
        }
      },
      py::arg("resolution") = std::array<int, 2>{0, 0});
  BindMeshGridLike(mjsMesh, "make_grid", mjMESH_BUILTIN_GRID);
  BindMeshGridLike(mjsMesh, "make_box", mjMESH_BUILTIN_BOX);
  BindMeshGridLike(mjsMesh, "make_cylinder", mjMESH_BUILTIN_CYLINDER);
  BindMeshGridLike(mjsMesh, "make_ellipsoid", mjMESH_BUILTIN_ELLIPSOID);
  BindMeshPlaneLike(mjsMesh, "make_square", mjMESH_BUILTIN_SQUARE);
  BindMeshPlaneLike(mjsMesh, "make_disc", mjMESH_BUILTIN_DISC);

  // ============================= MJSPAIR / MJSEQUAL / MJSACTUATOR ============
  BindClassname(mjsPair, shared_elem);
  BindClassname(mjsEquality, shared_elem);
  BindClassname(mjsActuator, shared_elem);
  mjsActuator.def("set_to_motor", [](raw::MjsActuator* self) {
    std::string err = mjs_setToMotor(self);
    if (!err.empty()) {
      throw pybind11::value_error(err);
    }
  });
  mjsActuator.def(
      "set_to_position",
      [](raw::MjsActuator* self, double kp, double kv, double dampratio,
         double timeconst, bool inheritrange) {
        std::string err = mjs_setToPosition(
            self, kp, kv == -1 ? nullptr : &kv,
            dampratio == -1 ? nullptr : &dampratio,
            timeconst == -1 ? nullptr : &timeconst, inheritrange);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kp"), py::arg("kv") = -1, py::arg("dampratio") = -1,
      py::arg("timeconst") = -1, py::arg("inheritrange") = false);
  mjsActuator.def(
      "set_to_intvelocity",
      [](raw::MjsActuator* self, double kp, double kv, double dampratio,
         double timeconst, bool inheritrange) {
        std::string err = mjs_setToIntVelocity(
            self, kp, kv == -1 ? nullptr : &kv,
            dampratio == -1 ? nullptr : &dampratio,
            timeconst == -1 ? nullptr : &timeconst, inheritrange);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kp"), py::arg("kv") = -1, py::arg("dampratio") = -1,
      py::arg("timeconst") = -1, py::arg("inheritrange") = false);
  mjsActuator.def(
      "set_to_velocity",
      [](raw::MjsActuator* self, double kv) {
        std::string err = mjs_setToVelocity(self, kv);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kv"));
  mjsActuator.def(
      "set_to_orientation",
      [](raw::MjsActuator* self, double kp, double kv, double dampratio,
         int ctrlspec) {
        std::string err = mjs_setToOrientation(
            self, kp, kv == -1 ? nullptr : &kv,
            dampratio == -1 ? nullptr : &dampratio, ctrlspec);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kp"), py::arg("kv") = -1, py::arg("dampratio") = -1,
      py::arg("ctrlspec") = 0);
  mjsActuator.def(
      "set_to_pid",
      [](raw::MjsActuator* self, double kp, double kv, double dampratio,
         double ki, double imax, double slewmax, double inheritrange,
         int ctrlspec) {
        std::string err = mjs_setToPID(
            self, kp, kv == -1 ? nullptr : &kv,
            dampratio == -1 ? nullptr : &dampratio, ki == -1 ? nullptr : &ki,
            imax == -1 ? nullptr : &imax, slewmax == -1 ? nullptr : &slewmax,
            inheritrange, ctrlspec);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kp"), py::arg("kv") = -1, py::arg("dampratio") = -1,
      py::arg("ki") = -1, py::arg("imax") = -1, py::arg("slewmax") = -1,
      py::arg("inheritrange") = 0, py::arg("ctrlspec") = 0);
  mjsActuator.def(
      "set_to_damper",
      [](raw::MjsActuator* self, double kv) {
        std::string err = mjs_setToDamper(self, kv);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("kv"));
  mjsActuator.def(
      "set_to_cylinder",
      [](raw::MjsActuator* self, double timeconst, double bias, double area,
         double diameter) {
        std::string err =
            mjs_setToCylinder(self, timeconst, bias, area, diameter);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("timeconst"), py::arg("bias"), py::arg("area"),
      py::arg("diameter") = -1);
  mjsActuator.def(
      "set_to_muscle",
      [](raw::MjsActuator* self, std::array<double, 2> timeconst,
         double tausmooth, std::array<double, 2> range, double force,
         double scale, double lmin, double lmax, double vmax, double fpmax,
         double fvmax) {
        std::string err =
            mjs_setToMuscle(self, timeconst.data(), tausmooth, range.data(),
                            force, scale, lmin, lmax, vmax, fpmax, fvmax);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("timeconst") = std::array<double, 2>{-1, -1},
      py::arg("tausmooth"), py::arg("range") = std::array<double, 2>{-1, -1},
      py::arg("force") = -1, py::arg("scale") = -1, py::arg("lmin") = -1,
      py::arg("lmax") = -1, py::arg("vmax") = -1, py::arg("fpmax") = -1,
      py::arg("fvmax") = -1);
  mjsActuator.def(
      "set_to_adhesion",
      [](raw::MjsActuator* self, double gain) {
        std::string err = mjs_setToAdhesion(self, gain);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("gain"));
  mjsActuator.def(
      "set_to_dcmotor",
      [](raw::MjsActuator* self, std::array<double, 2> motorconst,
         double resistance, std::array<double, 3> nominal,
         std::array<double, 3> saturation, std::array<double, 2> inductance,
         std::array<double, 3> cogging, std::array<double, 6> controller,
         std::array<double, 6> thermal, std::array<double, 5> lugre,
         int ctrlspec, double ironsat) {
        std::string err = mjs_setToDCMotor(
            self, motorconst.data(), resistance, nominal.data(),
            saturation.data(), inductance.data(), cogging.data(),
            controller.data(), thermal.data(), lugre.data(), ctrlspec, ironsat);
        if (!err.empty()) {
          throw pybind11::value_error(err);
        }
      },
      py::arg("motorconst"), py::arg("resistance"),
      py::arg("nominal") = std::array<double, 3>{0, 0, 0},
      py::arg("saturation") = std::array<double, 3>{0, 0, 0},
      py::arg("inductance") = std::array<double, 2>{0, 0},
      py::arg("cogging") = std::array<double, 3>{0, 0, 0},
      py::arg("controller") = std::array<double, 6>{0, 0, 0, 0, 0, 0},
      py::arg("thermal") = std::array<double, 6>{0, 0, 0, 0, 0, 0},
      py::arg("lugre") = std::array<double, 5>{0, 0, 0, 0, 0},
      py::arg("ctrlspec") = 0, py::arg("ironsat") = 0.0);

  // ============================= MJSTENDONPATH ===============================
  // helper struct for tendon path indexing
  struct MjsTendonPath {
    raw::MjsTendon* tendon;
  };

  py::class_<MjsTendonPath>(m, "MjsTendonPath")
      .def(
          "__getitem__",
          [](MjsTendonPath& self, int i) -> const raw::MjsWrap* {
            int num_wrap = mjs_getWrapNum(self.tendon);
            if (i < 0 || i >= num_wrap) {
              throw py::index_error("Index out of range.");
            }
            return mjs_getWrap(self.tendon, i);
          },
          py::return_value_policy::reference_internal)
      .def("__len__",
           [](MjsTendonPath& self) { return mjs_getWrapNum(self.tendon); });

  // ============================= MJSWRAP =====================================
  {
    py::options opts;
    opts.disable_function_signatures();
    auto prop = py::handle(reinterpret_cast<PyObject*>(&PyProperty_Type));
    mjsWrap.attr("target") = prop(
        py::cpp_function(
            [](py::handle self) -> py::object {
              raw::MjsWrap* wrap = ExtractInitializedPtr<raw::MjsWrap>(self);
              raw::MjsElement* target = mjs_getWrapTarget(wrap);
              if (!target) {
                return py::none();
              }
              constexpr auto policy =
                  py::return_value_policy::reference_internal;
              switch (target->elemtype) {
                case mjOBJ_SITE:
                  return py::cast(mjs_asSite(target), policy, self);
                case mjOBJ_GEOM:
                  return py::cast(mjs_asGeom(target), policy, self);
                case mjOBJ_JOINT:
                  return py::cast(mjs_asJoint(target), policy, self);
                default:
                  throw pybind11::value_error(
                      "Unsupported wrap target type: " +
                      std::to_string(target->elemtype));
              }
              return py::none();
            },
            py::name("target"), py::is_method(mjsWrap),
            "(self: mujoco._specs.MjsWrap) -> mujoco._specs.MjsSite | "
            "mujoco._specs.MjsGeom | mujoco._specs.MjsJoint | None"),
        py::none(), py::none(), py::str(""));
  }

  mjsWrap.def_property_readonly(
      "sidesite",
      [](raw::MjsWrap& self) -> raw::MjsSite* {
        return mjs_getWrapSideSite(&self);
      },
      py::return_value_policy::reference_internal);

  mjsWrap.def_property_readonly(
      "divisor",
      [](raw::MjsWrap& self) -> py::object {
        if (self.type != mjWRAP_PULLEY) {
          return py::none();
        }
        return py::cast(mjs_getWrapDivisor(&self));
      },
      py::return_value_policy::reference_internal);

  mjsWrap.def_property_readonly(
      "coef",
      [](raw::MjsWrap& self) -> py::object {
        if (self.type != mjWRAP_JOINT) {
          return py::none();
        }
        return py::cast(mjs_getWrapCoef(&self));
      },
      py::return_value_policy::reference_internal);

  // ============================= MJSTENDON ===================================
  mjsTendon.def(
      "default",
      [](raw::MjsTendon& self) -> raw::MjsDefault* {
        RequireAttachedElement(self.element);
        return mjs_getDefault(self.element);
      },
      py::return_value_policy::reference_internal);
  mjsTendon.def_property_readonly(
      "path", py::cpp_function(
                  [](raw::MjsTendon& self) { return MjsTendonPath{&self}; },
                  py::return_value_policy::move, py::keep_alive<0, 1>()));
  mjsTendon.def(
      "wrap_site",
      [](raw::MjsTendon& self, std::string& name) {
        RequireAttachedElement(self.element);
        return mjs_wrapSite(&self, name.c_str());
      },
      py::return_value_policy::reference_internal);
  mjsTendon.def(
      "wrap_geom",
      [](raw::MjsTendon& self, std::string& name, std::string& sidesite) {
        RequireAttachedElement(self.element);
        return mjs_wrapGeom(&self, name.c_str(), sidesite.c_str());
      },
      py::return_value_policy::reference_internal);
  mjsTendon.def(
      "wrap_joint",
      [](raw::MjsTendon& self, std::string& name, double coef) {
        RequireAttachedElement(self.element);
        return mjs_wrapJoint(&self, name.c_str(), coef);
      },
      py::return_value_policy::reference_internal);
  mjsTendon.def(
      "wrap_pulley",
      [](raw::MjsTendon& self, double divisor) {
        RequireAttachedElement(self.element);
        return mjs_wrapPulley(&self, divisor);
      },
      py::return_value_policy::reference_internal);

  // ============================= MJSSENSOR ===================================
  mjsSensor.def("get_data_size", [](raw::MjsSensor& self) -> int {
    return mjs_sensorDim(&self);
  });

  // ============================= MJSFLEX / MJSTEXTURE ========================
  BindClassname(mjsFlex, shared_elem);
  BindClassname(mjsTexture, shared_elem);

  // ============================= MJSPLUGIN ===================================
  mjsPlugin.def_property(
      "config",
      [](raw::MjsPlugin& self) -> py::dict {
        RequireAttachedElement(self.element);
        const std::map<std::string, std::string, std::less<>>* config_attribs =
            static_cast<const std::map<std::string, std::string, std::less<>>*>(
                mjs_getPluginAttributes(&self));
        py::dict config;
        for (const auto& [key, value] : *config_attribs) {
          config[py::str(key)] = value;
        }
        return config;
      },
      [](raw::MjsPlugin& self, py::dict& config) {
        RequireAttachedElement(self.element);
        std::map<std::string, std::string, std::less<>> config_attribs;
        for (const auto& [key, value] : config) {
          std::string key_str = key.cast<std::string>();
          if (config_attribs.find(key_str) != config_attribs.end()) {
            throw pybind11::value_error("Duplicate config key: " + key_str);
          }
          config_attribs[key_str] = value.cast<std::string>();
        }
        mjs_setPluginAttributes(&self, &config_attribs);
      },
      py::return_value_policy::reference_internal);
  // ============================= MJVISUAL ====================================
  mjVisual.def_property(
      "global_",
      [](raw::MjVisual& self) -> raw::MjVisualGlobal& { return self.global; },
      [](raw::MjVisual& self, raw::MjVisualGlobal& value) {
        self.global = value;
      });

#include "specs.cc.inc"
}  // PYBIND11_MODULE // NOLINT
}  // namespace mujoco::python
