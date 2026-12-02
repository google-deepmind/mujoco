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

#include "studio/io/resources.h"

#include <cstddef>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <ios>
#include <limits>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#if defined(_WIN32) || defined(__CYGWIN__)
  #include <windows.h>
  #undef min
  #undef max
#else
  #include <dlfcn.h>
#endif

#include <mujoco/mujoco.h>

namespace mujoco::studio {

namespace {

std::string Resolve(std::string_view path) {
  std::string_view raw_subpath = path;
  const size_t colon = path.find(':');
  if (colon != std::string_view::npos) {
    raw_subpath.remove_prefix(colon + 1);
  }
  if (raw_subpath.empty() || raw_subpath.find('\\') != std::string_view::npos) {
    return "";
  }
  std::filesystem::path subpath(raw_subpath);
  if (subpath.empty() || subpath.is_absolute() || subpath.has_root_name() ||
      subpath.has_root_directory()) {
    return "";
  }
  for (const std::filesystem::path& part : subpath) {
    if (part.empty() || part == "." || part == "..") {
      return "";
    }
  }
  std::filesystem::path module_dir = GetModuleDir((void*)&Resolve);
  if (module_dir.empty()) {
    return (std::filesystem::path("assets") / subpath).string();
  }
  std::error_code ec;
  std::filesystem::path resources_dir = module_dir.parent_path() / "Resources";
  std::filesystem::path bundle_path = resources_dir / "assets" / subpath;
  if (std::filesystem::is_regular_file(bundle_path, ec)) {
    return bundle_path.string();
  }
  return (module_dir / "assets" / subpath).string();
}

class FileResource {
 public:
  explicit FileResource(const std::string& path) {
    std::error_code ec;
    if (path.empty() || !std::filesystem::is_regular_file(path, ec)) {
      mju_warning("Cannot open file %s", path.c_str());
      return;
    }
    file_.open(path, std::ios::binary | std::ios::ate);
    if (!file_.is_open() || !file_) {
      mju_warning("Cannot open file %s", path.c_str());
      return;
    }
    constexpr std::streamoff kMaxSize = std::numeric_limits<int>::max();
    const std::streamoff pos = file_.tellg();
    if (pos <= 0 || pos > kMaxSize) {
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

}  // namespace

std::string GetModuleDir(void* addr) {
#if defined(_WIN32) || defined(__CYGWIN__)
  HMODULE hModule = NULL;
  if (GetModuleHandleExA(
          GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
          (LPCSTR)addr, &hModule)) {
    char path[MAX_PATH];
    DWORD written = GetModuleFileNameA(hModule, path, sizeof(path));
    if (written > 0 && written < sizeof(path)) {
      return std::filesystem::path(path).parent_path().string();
    }
  }
  return "";
#else
  Dl_info info;
  if (dladdr(addr, &info) != 0 && info.dli_fname != nullptr) {
    std::filesystem::path p(info.dli_fname);
    if (p.is_absolute()) {
      return p.parent_path().string();
    }
    std::error_code ec;
    std::filesystem::path cwd = std::filesystem::current_path(ec);
    if (!ec) {
      return (cwd / p).parent_path().string();
    }
    return p.parent_path().string();
  }
  return "";
#endif
}

void RegisterProviders() {
  // Every executable and extension module links its own copy of this
  // library, but the engine's provider table is per process and
  // registering a prefix twice is an error: the first caller's providers
  // serve everyone.
  if (mjp_findProvider("font:") != nullptr) {
    return;
  }

  mjpResourceProvider resource_provider;
  mjp_defaultProvider(&resource_provider);

  resource_provider.open = [](mjResource* resource) {
    const std::string resolved_path = Resolve(resource->name);
    if (resolved_path.empty()) {
      return 0;
    }
    FileResource* f = new FileResource(resolved_path);
    if (f->Size() <= 0) {
      delete f;
      return 0;
    }
    resource->data = f;
    return f->Size();
  };
  resource_provider.read = [](mjResource* resource, const void** buffer) {
    FileResource* f = static_cast<FileResource*>(resource->data);
    return f->Read(buffer);
  };
  resource_provider.close = [](mjResource* resource) {
    delete static_cast<FileResource*>(resource->data);
    resource->data = nullptr;
  };

  resource_provider.prefix = "font";
  mjp_registerProvider(&resource_provider);
}

}  // namespace mujoco::studio
