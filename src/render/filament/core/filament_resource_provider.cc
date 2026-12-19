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

#include "render/filament/core/filament_resource_provider.h"

#ifndef __EMSCRIPTEN__
#include <atomic>
#include <cstddef>
#ifdef __APPLE__
#include <cstdint>
#endif
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <ios>
#include <limits>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#if defined(_WIN32) || defined(__CYGWIN__)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#undef near
#undef far
#undef min
#undef max
#else
#include <dlfcn.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#endif

#include <mujoco/mujoco.h>

#endif  // !__EMSCRIPTEN__

namespace mujoco {

#ifndef __EMSCRIPTEN__
namespace {

constexpr std::string_view kSentinelAsset = "pbr.filamat";

class FileResource {
 public:
  explicit FileResource(const std::filesystem::path& path) {
    std::error_code ec;
    if (path.empty() || !std::filesystem::is_regular_file(path, ec)) {
      return;
    }
    file_.open(path, std::ios::binary | std::ios::ate);
    if (!file_.is_open() || !file_) {
      return;
    }
    const std::streamoff pos = file_.tellg();
    if (pos <= 0 ||
        pos > static_cast<std::streamoff>(std::numeric_limits<int>::max())) {
      file_.close();
      return;
    }
    size_ = static_cast<int>(pos);
    file_.seekg(0, std::ios::beg);
  }

  int Read(const void** buffer) {
    if (size_ <= 0) {
      return -1;
    }
    if (!is_read_) {
      buffer_.resize(size_);
      const bool ok = static_cast<bool>(file_.read(buffer_.data(), size_));
      file_.close();
      if (!ok) {
        buffer_.clear();
        size_ = 0;
        return -1;
      }
      is_read_ = true;
    }
    *buffer = buffer_.data();
    return size_;
  }

  int Size() const { return size_; }

  FileResource(const FileResource&) = delete;
  FileResource& operator=(const FileResource&) = delete;

 private:
  std::ifstream file_;
  std::vector<char> buffer_;
  int size_ = 0;
  bool is_read_ = false;
};

#if defined(_WIN32) || defined(__CYGWIN__)
// Uses wide Win32 path APIs with a growing buffer to handle non-ASCII user
// profile directories and paths longer than MAX_PATH.
std::filesystem::path GetWin32ModuleDir(HMODULE module) {
  DWORD size = MAX_PATH;
  while (size <= 32768) {
    std::wstring buf(size, L'\0');
    DWORD written = GetModuleFileNameW(module, buf.data(), size);
    if (written == 0) {
      return {};
    }
    if (written < size) {
      buf.resize(written);
      return std::filesystem::path(buf).parent_path();
    }
    size *= 2;
  }
  return {};
}
#endif

std::filesystem::path GetModuleDir(const void* addr) {
#if defined(_WIN32) || defined(__CYGWIN__)
  HMODULE module = nullptr;
  if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                             GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                         reinterpret_cast<LPCWSTR>(addr), &module)) {
    return GetWin32ModuleDir(module);
  }
  return {};
#else
  Dl_info info;
  if (dladdr(addr, &info) != 0 && info.dli_fname != nullptr) {
    std::filesystem::path p(info.dli_fname);
    if (p.is_absolute()) {
      return p.parent_path();
    }
    std::error_code ec;
    std::filesystem::path cwd = std::filesystem::current_path(ec);
    if (!ec) {
      return (cwd / p).parent_path();
    }
    return p.parent_path();
  }
  return {};
#endif
}

std::filesystem::path GetExecutableDir() {
#if defined(_WIN32) || defined(__CYGWIN__)
  return GetWin32ModuleDir(nullptr);
#elif defined(__APPLE__)
  uint32_t size = 0;
  _NSGetExecutablePath(nullptr, &size);
  std::string buf(size, '\0');
  if (_NSGetExecutablePath(buf.data(), &size) == 0) {
    return std::filesystem::path(buf.c_str()).parent_path();
  }
  return {};
#else
  std::error_code ec;
  std::filesystem::path exe =
      std::filesystem::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    return exe.parent_path();
  }
  return {};
#endif
}

bool HasFilamentAssets(const std::filesystem::path& dir) {
  std::error_code ec;
  return !dir.empty() &&
         std::filesystem::is_regular_file(dir / kSentinelAsset, ec);
}

// Locates the directory containing Filament shader and IBL assets across Python
// wheel, CMake install, macOS bundle/framework, and standalone executable
// layouts, probing for kSentinelAsset so unrelated "assets/" directories cannot
// shadow valid assets.
std::filesystem::path FindFilamentAssetsDir() {

  const std::filesystem::path module_dir =
      GetModuleDir(reinterpret_cast<const void*>(&FindFilamentAssetsDir));
  if (!module_dir.empty()) {
    for (const std::filesystem::path& assets_dir : {
             module_dir / "assets",
             module_dir / "Resources" / "assets",
             module_dir.parent_path() / "assets",
             module_dir.parent_path() / "Resources" / "assets",
             module_dir.parent_path() / "bin" / "assets",
             module_dir.parent_path()
                     .parent_path()
                     .parent_path()
                     .parent_path() /
                 "Resources" / "assets",
         }) {
      if (HasFilamentAssets(assets_dir)) {
        return assets_dir;
      }
    }
  }

  const std::filesystem::path exe_dir = GetExecutableDir();
  if (!exe_dir.empty()) {
    for (const std::filesystem::path& assets_dir : {
             exe_dir / "assets",
             exe_dir.parent_path() / "assets",
             exe_dir.parent_path() / "Resources" / "assets",
         }) {
      if (HasFilamentAssets(assets_dir)) {
        return assets_dir;
      }
    }
  }

  return std::filesystem::path("assets");
}

// Resolves and caches the Filament assets directory once per process using a
// lock-free atomic pointer. Avoiding a C++ mutex or function-local static
// initialization guard prevents lock-order inversion with the Python GIL when
// runfiles resolution calls into Python, and ensures concurrent registrations
// pass the same provider.data pointer to mjp_registerProvider.
const std::filesystem::path* GetCachedAssetsDir() {
  static std::atomic<const std::filesystem::path*> cached_dir{nullptr};
  const std::filesystem::path* dir = cached_dir.load(std::memory_order_acquire);
  if (dir != nullptr) {
    return dir;
  }
  const std::filesystem::path* computed =
      new std::filesystem::path(FindFilamentAssetsDir());
  const std::filesystem::path* expected = nullptr;
  if (!cached_dir.compare_exchange_strong(
          expected, computed, std::memory_order_acq_rel,
          std::memory_order_acquire)) {
    delete computed;
    return expected;
  }
  return computed;
}

// Extracts and validates the relative asset subpath after "filament:",
// rejecting absolute paths and parent traversals so global provider
// registration cannot escape the resolved assets directory.
std::filesystem::path ExtractSafeSubpath(std::string_view path) {
  const size_t colon = path.find(':');
  std::string_view raw_subpath =
      (colon == std::string_view::npos) ? path : path.substr(colon + 1);
  if (raw_subpath.empty() || raw_subpath.find('\\') != std::string_view::npos) {
    return {};
  }
  std::filesystem::path subpath(raw_subpath);
  if (subpath.empty() || subpath.is_absolute() || subpath.has_root_name() ||
      subpath.has_root_directory()) {
    return {};
  }
  for (const std::filesystem::path& part : subpath) {
    if (part.empty() || part == "." || part == "..") {
      return {};
    }
  }
  return subpath;
}

}  // namespace
#endif  // !__EMSCRIPTEN__

void RegisterFilamentResourceProvider() {
#ifndef __EMSCRIPTEN__
  // MuJoCo's global resource provider table is per-process and serializes
  // registration internally (treating identical callbacks and data pointers as
  // an idempotent no-op); check first to avoid overwriting a custom "filament:"
  // provider.
  if (mjp_findProvider("filament:") != nullptr) {
    return;
  }

  mjpResourceProvider provider;
  mjp_defaultProvider(&provider);
  provider.prefix = "filament";
  provider.data = const_cast<std::filesystem::path*>(GetCachedAssetsDir());
  provider.open = [](mjResource* resource) {
    if (resource->name == nullptr) {
      return 0;
    }
    if (resource->provider == nullptr) {
      return 0;
    }
    const auto* assets_dir =
        static_cast<const std::filesystem::path*>(resource->provider->data);
    if (assets_dir == nullptr) {
      return 0;
    }
    const std::filesystem::path subpath = ExtractSafeSubpath(resource->name);
    if (subpath.empty()) {
      return 0;
    }
    FileResource* f = new FileResource(*assets_dir / subpath);
    if (f->Size() <= 0) {
      delete f;
      return 0;
    }
    resource->data = f;
    return f->Size();
  };
  provider.read = [](mjResource* resource, const void** buffer) {
    return static_cast<FileResource*>(resource->data)->Read(buffer);
  };
  provider.close = [](mjResource* resource) {
    delete static_cast<FileResource*>(resource->data);
    resource->data = nullptr;
  };
  mjp_registerProvider(&provider);
#endif  // !__EMSCRIPTEN__
}

}  // namespace mujoco
