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

// Plugin registration is implemented in C++, unlike the rest of the engine code which is in C.
// This is because C++ provides a standard cross-platform mutex, which we use to guard the global
// plugin table in order to make the API thread-safe. We only expose a C API externally, and this
// entire file can in principle be re-implemented in C if necessary, without breaking any external
// or internal MuJoCo code elsewhere.

#include "engine/engine_plugin.h"

#include <cctype>
#include <cstdio>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <string_view>

extern "C" {
#if defined(_WIN32) || defined(__CYGWIN__)
  #include <windows.h>
#else
  #include <dirent.h>
  #include <dlfcn.h>
  #include <sys/stat.h>
#endif
}

#include <mujoco/mjplugin.h>
#include "engine/engine_global_table.h"
#include "engine/engine_util_errmem.h"

namespace {
using mujoco::GlobalTable;

constexpr int kMaxNameLength = 1024;
constexpr int kMaxAttributes = 255;

// return the length of a null-terminated string, or -1 if it is not terminated after kMaxNameLength
int strklen(const char* s) {
  for (int i = 0; i < kMaxNameLength; ++i) {
    if (!s[i]) {
      return i;
    }
  }
  return -1;
}

// return filename extension
std::string getext(std::string_view filename) {
  size_t dot = filename.find_last_of('.');

  if (dot == std::string::npos) {
    return "";
  }
  return std::string(filename.substr(dot, filename.size() - dot));
}

// copy a null-terminated string into a new heap-allocated char array managed by a unique_ptr
std::unique_ptr<char[]> CopyName(const char* s) {
  int len = strklen(s);
  if (len == -1) {
    return nullptr;
  }
  std::unique_ptr<char[]> out(new(std::nothrow) char[len + 1]);
  if (!out) {
    return nullptr;
  }
  std::strncpy(out.get(), s, len);
  out.get()[len] = '\0';
  return out;
}

// check if prefix is a valid URI scheme format
bool IsValidURISchemeFormat(const char* prefix) {
  int len;

  // prefix is NULL or empty
  if (prefix == nullptr || !(len = std::strlen(prefix))) {
    return false;
  }

  // first character must be a letter
  if (!std::isalpha(static_cast<unsigned char>(prefix[0]))) {
    return false;
  }

  for (int i = 1; i < len; i++) {
    // each following character must be a letter, digit, '+', '.', or '-'
    if (!std::isalnum(static_cast<unsigned char>(prefix[i])) &&
        (prefix[i] != '+') &&
        (prefix[i] != '.') &&
        (prefix[i] != '-')) {
      return false;
    }
  }
  return true;
}

// seek the nth config attrib of a plugin instance by counting null terminators
const char* PluginAttrSeek(const mjModel* m, int plugin_id, int attrib_id) {
  const char* ptr = m->plugin_attr + m->plugin_attradr[plugin_id];
  for (int i = 0; i < attrib_id; ++i) {
    while (*ptr) {
      ++ptr;
    }
    ++ptr;
  }
  return ptr;
}

template <typename Fn>
void ForEachPipeSeparated(std::string_view str, Fn&& fn) {
  // use a stack buffer so no non-trivial destructor is live if fn triggers mju_error (longjmp)
  char buf[kMaxNameLength + 2];
  while (!str.empty()) {
    std::size_t pos = str.find('|');
    std::string_view item = (pos == std::string_view::npos) ? str : str.substr(0, pos);
    if (!item.empty()) {
      std::size_t len = item.size() < sizeof(buf) - 1 ? item.size() : sizeof(buf) - 1;
      std::memcpy(buf, item.data(), len);
      buf[len] = '\0';
      fn(buf);
    }
    if (pos == std::string_view::npos) {
      break;
    }
    str.remove_prefix(pos + 1);
  }
}

struct ArchiveTag {};

// resource provider helpers
std::string_view ProviderKey(const mjpResourceProvider& provider) {
  return std::string_view(provider.prefix, strklen(provider.prefix));
}

bool ProviderEqual(const mjpResourceProvider& p1, const mjpResourceProvider& p2) {
  return (mujoco::CaseInsensitiveEqual(p1.prefix, p2.prefix) &&
          p1.open == p2.open &&
          p1.read == p2.read &&
          p1.close == p2.close &&
          p1.mount == p2.mount &&
          p1.unmount == p2.unmount &&
          p1.modified == p2.modified &&
          p1.write == p2.write &&
          p1.data == p2.data);
}

std::unique_ptr<char[]> CopyStringField(const char* src, const char* field_expr,
                                        const char* alloc_desc, char (&err)[512]) {
  std::unique_ptr<char[]> copy = CopyName(src);
  if (!copy) {
    if (strklen(src) == -1) {
      std::snprintf(err, sizeof(err), "%s length exceeds the maximum limit of %d", field_expr,
                    kMaxNameLength);
    } else {
      std::snprintf(err, sizeof(err), "failed to allocate memory for %s", alloc_desc);
    }
  }
  return copy;
}

bool NullableBoundedEqual(const char* s1, const char* s2) {
  if (!s1 || !s2) {
    return s1 == s2;
  }
  return !std::strncmp(s1, s2, kMaxNameLength);
}

bool NullableCaseInsensitiveEqual(const char* s1, const char* s2) {
  if (!s1 || !s2) {
    return s1 == s2;
  }
  return mujoco::CaseInsensitiveEqual(s1, s2);
}

// When registering decoders/encoders with both content_type and extension, two separate entries
// are inserted (one with each field populated), so each stored entry carries only one key.
template <typename T>
std::string_view CodecKey(const T& codec) {
  if (codec.content_type) {
    if (int len = strklen(codec.content_type); len != -1) {
      return std::string_view(codec.content_type, len);
    }
  }
  return std::string_view(codec.extension, strklen(codec.extension));
}

template <typename T>
bool CodecMetaEqual(const T& c1, const T& c2) {
  return NullableCaseInsensitiveEqual(c1.content_type, c2.content_type) &&
         NullableCaseInsensitiveEqual(c1.extension, c2.extension);
}

template <typename T>
bool CodecCopy(T& dst, const T& src, const char* kind, char (&err)[512]) {
  dst = src;
  dst.content_type = nullptr;
  dst.extension = nullptr;
  auto copy_field = [&](const char* value, const char* field, const char*& out) {
    if (!value) {
      return true;
    }
    char expr[64];
    char desc[64];
    std::snprintf(expr, sizeof(expr), "%s->%s", kind, field);
    std::snprintf(desc, sizeof(desc), "%s %s", kind, field);
    std::unique_ptr<char[]> copy = CopyStringField(value, expr, desc, err);
    if (!copy) {
      return false;
    }
    out = copy.release();
    return true;
  };
  return copy_field(src.content_type, "content_type", dst.content_type) &&
         copy_field(src.extension, "extension", dst.extension);
}

bool ProviderCopy(mjpResourceProvider& dst, const mjpResourceProvider& src, char (&err)[512]) {
  std::unique_ptr<char[]> prefix =
      CopyStringField(src.prefix, "provider->prefix", "resource provider prefix", err);
  if (!prefix) {
    return false;
  }

  dst = src;
  dst.prefix = prefix.release();
  return true;
}
}  // namespace

template <>
const char* GlobalTable<mjpPlugin>::HumanReadableTypeName() {
  return "plugin";
}

template <>
std::string_view GlobalTable<mjpPlugin>::ObjectKey(const mjpPlugin& plugin) {
  return std::string_view(plugin.name, strklen(plugin.name));
}

// check if two plugins are identical
template <>
bool GlobalTable<mjpPlugin>::ObjectEqual(const mjpPlugin& plugin1, const mjpPlugin& plugin2) {
  if (!NullableBoundedEqual(plugin1.name, plugin2.name)) {
    return false;
  }

  if (plugin1.nattribute != plugin2.nattribute) {
    return false;
  }
  for (int i = 0; i < plugin1.nattribute; ++i) {
    if (!NullableBoundedEqual(plugin1.attributes[i], plugin2.attributes[i])) {
      return false;
    }
  }

  const char* ptr1 = reinterpret_cast<const char*>(&plugin1.attributes) +
                     sizeof(plugin1.attributes);
  const char* ptr2 = reinterpret_cast<const char*>(&plugin2.attributes) +
                     sizeof(plugin2.attributes);
  std::size_t remaining_size =
      sizeof(mjpPlugin) - (ptr1 - reinterpret_cast<const char*>(&plugin1));
  return !std::memcmp(ptr1, ptr2, remaining_size);
}

template <>
bool GlobalTable<mjpPlugin>::CopyObject(mjpPlugin& dst, const mjpPlugin& src, ErrorMessage& err) {
  // check and copy the plugin name
  std::unique_ptr<char[]> name = CopyStringField(src.name, "plugin->name", "plugin name", err);
  if (!name) {
    return false;
  }

  // check and copy plugin attributes
  std::unique_ptr<std::unique_ptr<char[]>[]> attributes_list;
  if (src.nattribute > 0) {
    attributes_list.reset(new(std::nothrow) std::unique_ptr<char[]>[src.nattribute]);
    if (!attributes_list) {
      std::snprintf(err, sizeof(err), "failed to allocate memory for plugin attribute list");
      return false;
    }
    for (int i = 0; i < src.nattribute; ++i) {
      std::unique_ptr<char[]> attr = CopyName(src.attributes[i]);
      if (!attr) {
        if (strklen(src.attributes[i]) == -1) {
          std::snprintf(
              err, sizeof(err),
              "length of plugin attribute %d exceeds the maximum limit of %d", i, kMaxNameLength);
        } else {
          std::snprintf(err, sizeof(err), "failed to allocate memory for plugin attribute %d", i);
        }
        return false;
      }
      attributes_list[i].swap(attr);
    }
  }

  // release the attribute names from unique_ptr into a plain array
  const char** attributes = nullptr;
  if (src.nattribute > 0) {
    attributes = new(std::nothrow) const char*[src.nattribute];
    if (!attributes) {
      std::snprintf(err, sizeof(err), "failed to allocate memory for plugin attribute array");
      return false;
    }
    for (int i = 0; i < src.nattribute; ++i) {
      attributes[i] = attributes_list[i].release();
    }
  }

  dst = src;
  dst.name = name.release();
  dst.attributes = attributes;

  return true;
}



// Standard URI resource provider table specialization
template <>
const char* GlobalTable<mjpResourceProvider>::HumanReadableTypeName() {
  return "resource provider";
}

template <>
std::string_view GlobalTable<mjpResourceProvider>::ObjectKey(const mjpResourceProvider& plugin) {
  return ProviderKey(plugin);
}

// check if two resource providers are identical
template <>
bool GlobalTable<mjpResourceProvider>::ObjectEqual(const mjpResourceProvider& p1, const mjpResourceProvider& p2) {
  return ProviderEqual(p1, p2);
}

template <>
bool GlobalTable<mjpResourceProvider>::CopyObject(mjpResourceProvider& dst, const mjpResourceProvider& src, ErrorMessage& err) {
  return ProviderCopy(dst, src, err);
}

// Archive resource provider table specialization
template <>
const char* GlobalTable<mjpResourceProvider, ArchiveTag>::HumanReadableTypeName() {
  return "archive resource provider";
}

template <>
std::string_view GlobalTable<mjpResourceProvider, ArchiveTag>::ObjectKey(const mjpResourceProvider& plugin) {
  return ProviderKey(plugin);
}

template <>
bool GlobalTable<mjpResourceProvider, ArchiveTag>::ObjectEqual(const mjpResourceProvider& p1, const mjpResourceProvider& p2) {
  return ProviderEqual(p1, p2);
}

template <>
bool GlobalTable<mjpResourceProvider, ArchiveTag>::CopyObject(mjpResourceProvider& dst, const mjpResourceProvider& src, ErrorMessage& err) {
  return ProviderCopy(dst, src, err);
}

template <>
const char* GlobalTable<mjpDecoder>::HumanReadableTypeName() {
  return "resource decoder";
}

template <>
std::string_view GlobalTable<mjpDecoder>::ObjectKey(const mjpDecoder& decoder) {
  return CodecKey(decoder);
}

// return true if two decoders are identical
template <>
bool GlobalTable<mjpDecoder>::ObjectEqual(const mjpDecoder& d1, const mjpDecoder& d2) {
  return CodecMetaEqual(d1, d2) && d1.decode == d2.decode && d1.can_decode == d2.can_decode;
}

template <>
bool GlobalTable<mjpDecoder>::CopyObject(mjpDecoder& dst, const mjpDecoder& src, ErrorMessage& err) {
  return CodecCopy(dst, src, "decoder", err);
}

template <>
const char* GlobalTable<mjpEncoder>::HumanReadableTypeName() {
  return "resource encoder";
}

template <>
std::string_view GlobalTable<mjpEncoder>::ObjectKey(const mjpEncoder& encoder) {
  return CodecKey(encoder);
}

template <>
bool GlobalTable<mjpEncoder>::ObjectEqual(const mjpEncoder& e1,
                                          const mjpEncoder& e2) {
  return CodecMetaEqual(e1, e2) && e1.encode == e2.encode && e1.close_resource == e2.close_resource;
}

template <>
bool GlobalTable<mjpEncoder>::CopyObject(mjpEncoder& dst, const mjpEncoder& src, ErrorMessage& err) {
  return CodecCopy(dst, src, "encoder", err);
}

namespace {
template <typename T>
void RegisterCodec(const T& codec) {
  T copy = codec;

  // Register with content_type
  if (codec.content_type) {
    copy.extension = nullptr;
    GlobalTable<T>::GetSingleton().AppendIfUnique(copy);
  }

  // Register with extensions
  if (codec.extension) {
    copy.content_type = nullptr;
    ForEachPipeSeparated(codec.extension, [&](const char* ext) {
      copy.extension = ext;
      GlobalTable<T>::GetSingleton().AppendIfUnique(copy);
    });
  }
}

template <typename T, typename Pred>
const T* FindCodec(const char* filename, const char* content_type, const char* fn_name,
                   Pred accept) {
  auto extension = getext(filename ? filename : "");
  bool has_content_type = content_type && strklen(content_type) > 0;
  if (!has_content_type && extension.empty()) {
    mju_warning("Must provide extension or content_type to %s.", fn_name);
    return nullptr;
  }

  if (has_content_type) {
    auto* entry = GlobalTable<T>::GetSingleton().GetByKey(content_type, nullptr);
    if (entry && accept(entry)) {
      return entry;
    }
  }

  if (!extension.empty()) {
    auto* entry = GlobalTable<T>::GetSingleton().GetByKey(extension.c_str(), nullptr);
    if (entry && accept(entry)) {
      return entry;
    }
  }

  return nullptr;
}
}  // namespace



// set default plugin definition
void mjp_defaultPlugin(mjpPlugin* plugin) {
  std::memset(plugin, 0, sizeof(*plugin));
}


// globally register a plugin (thread-safe), return new slot id
int mjp_registerPlugin(const mjpPlugin* plugin) {
  if (!plugin->name) {
    mju_error("plugin->name is a null pointer");
  } else if (plugin->name[0] == '\0') {
    mju_error("plugin->name is an empty string");
  } else if (plugin->nattribute < 0) {
    mju_error("plugin->nattribute is negative");
  } else if (plugin->nattribute > kMaxAttributes) {
    mju_error("plugin->nattribute exceeds the maximum limit of %i",
              kMaxAttributes);
  }

  return GlobalTable<mjpPlugin>::GetSingleton().AppendIfUnique(*plugin);
}

// look up plugin by slot number, assuming that mjp_pluginCount has already been called
const mjpPlugin* mjp_getPluginAtSlotUnsafe(int slot, int nslot) {
  return GlobalTable<mjpPlugin>::GetSingleton().GetAtSlotUnsafe(slot, nslot);
}

// look up plugin by name, assuming that mjp_pluginCount has already been called
const mjpPlugin* mjp_getPluginUnsafe(const char* name, int* slot, int nslot) {
  return GlobalTable<mjpPlugin>::GetSingleton().GetByKeyUnsafe(name, slot, nslot);
}

// return the number of globally registered plugins
int mjp_pluginCount() {
  return GlobalTable<mjpPlugin>::GetSingleton().count();
}

// look up a plugin by slot number
const mjpPlugin* mjp_getPluginAtSlot(int slot) {
  return GlobalTable<mjpPlugin>::GetSingleton().GetAtSlot(slot);
}

// look up a plugin by name, optionally also get its registered slot number
const mjpPlugin* mjp_getPlugin(const char* name, int* slot) {
  return GlobalTable<mjpPlugin>::GetSingleton().GetByKey(name, slot);
}

// return a config attribute of a plugin instance
// NULL: invalid plugin instance ID or attribute name
const char* mj_getPluginConfig(const mjModel* m, int plugin_id, const char* attrib) {
  if (plugin_id < 0 || plugin_id >= m->nplugin || attrib == nullptr) {
    return nullptr;
  }

  const mjpPlugin* plugin = mjp_getPluginAtSlot(m->plugin[plugin_id]);
  if (!plugin) {
    return nullptr;
  }

  for (int i = 0; i < plugin->nattribute; ++i) {
    if (std::strcmp(plugin->attributes[i], attrib) == 0) {
      return PluginAttrSeek(m, plugin_id, i);
    }
  }

  return nullptr;
}

// set default resource provider definition
void mjp_defaultProvider(mjpResourceProvider* provider) {
  std::memset(provider, 0, sizeof(*provider));
}

// globally register a resource provider (thread-safe), return new slot id
int mjp_registerProvider(const mjpResourceProvider* provider) {
  // check if prefix is valid URI scheme format
  if (!IsValidURISchemeFormat(provider->prefix)) {
    mju_warning("provider->prefix is '%s' which is not a valid URI scheme format",
                provider->prefix);
    return -1;
  }

  if (!provider->open || !provider->read || !provider->close) {
    mju_warning("provider must have the open, read, and close callbacks defined");
    return -1;
  }

  return GlobalTable<mjpResourceProvider>::GetSingleton().AppendIfUnique(*provider) + 1;
}

// return the number of globally registered resource providers
int mjp_providerCount() {
  return GlobalTable<mjpResourceProvider>::GetSingleton().count();
}

// look up a resource provider that matches its prefix against the given resource scheme
const mjpResourceProvider* mjp_findProvider(const char* resource_name) {
  if (!resource_name || !resource_name[0]) {
    return nullptr;
  }

  const char* ch = std::strchr(resource_name, ':');
  if (ch == nullptr) {
    return nullptr;
  }

  int n = ch - resource_name;
  std::string file_prefix = std::string(resource_name, n);

  // return NULL if file_prefix doesn't have a valid URI scheme syntax
  if (!IsValidURISchemeFormat(file_prefix.c_str())) {
    return nullptr;
  }

  return GlobalTable<mjpResourceProvider>::GetSingleton().GetByKey(file_prefix.c_str(), nullptr);
}

// look up a resource provider by slot number
const mjpResourceProvider* mjp_getProviderAtSlot(int slot) {
  // shift slot to be zero-indexed
  return GlobalTable<mjpResourceProvider>::GetSingleton().GetAtSlot(slot - 1);
}

// register a resource decoder
void mjp_registerDecoder(const mjpDecoder* decoder) {
  if (!decoder->decode || !decoder->can_decode) {
    mju_warning("decoder must provide decode and can_decode callbacks.");
    return;
  }

  if (!decoder->content_type && !decoder->extension) {
    mju_warning("decoder must provide content_type and/or extensions.");
    return;
  }

  RegisterCodec(*decoder);
}

// set default resource decoder definition
void mjp_defaultDecoder(mjpDecoder* decoder) {
  std::memset(decoder, 0, sizeof(*decoder));
}

// find a decoder that can process a given resource and content_type
const mjpDecoder* mjp_findDecoder(const mjResource* resource, const char* content_type) {
  bool has_content_type = content_type && strklen(content_type) > 0;
  if (has_content_type) {
    auto* decoder = GlobalTable<mjpDecoder>::GetSingleton().GetByKey(content_type, nullptr);
    // an explicit content type takes precedence over filename-based probing
    if (decoder) {
      return decoder;
    }
  }

  return FindCodec<mjpDecoder>(
      resource->name, content_type, "mjp_findDecoder",
      [resource](const mjpDecoder* decoder) { return decoder->can_decode(resource); });
}

void mjp_registerEncoder(const mjpEncoder* encoder) {
  if (!encoder->encode) {
    mju_warning("encoder must provide an encode callback.");
    return;
  }

  if (!encoder->close_resource) {
    mju_warning("encoder must provide a close_resource callback.");
    return;
  }

  if (!encoder->content_type && !encoder->extension) {
    mju_warning("encoder must provide content_type and/or extensions.");
    return;
  }

  RegisterCodec(*encoder);
}

void mjp_defaultEncoder(mjpEncoder* encoder) {
  std::memset(encoder, 0, sizeof(*encoder));
}

const mjpEncoder* mjp_findEncoder(const char* filename,
                                  const char* content_type) {
  return FindCodec<mjpEncoder>(filename, content_type, "mjp_findEncoder",
                               [](const mjpEncoder*) { return true; });
}

// registers an archive resource provider
void mjp_registerArchiveProvider(const mjpResourceProvider* provider) {
  if (!provider || !provider->open || !provider->read || !provider->close) {
    mju_error("archive provider must provide open, read, and close callbacks.");
    return;
  }

  if (!provider->prefix) {
    mju_error("archive provider must provide prefix (file extensions).");
    return;
  }

  char ext_buf[kMaxNameLength + 1];
  ForEachPipeSeparated(provider->prefix, [&](std::string_view ext) {
    if (ext.size() <= kMaxNameLength) {
      std::memcpy(ext_buf, ext.data(), ext.size());
      ext_buf[ext.size()] = '\0';
      mjpResourceProvider provider_copy = *provider;
      provider_copy.prefix = ext_buf;
      GlobalTable<mjpResourceProvider, ArchiveTag>::GetSingleton().AppendIfUnique(provider_copy);
    }
  });
}

// find an archive resource provider that matches a given resource or content type
const mjpResourceProvider* mjp_findArchiveProvider(const char* resource_name) {
  std::string extension = resource_name ? getext(resource_name) : "";
  if (extension.empty()) {
    return nullptr;
  }

  return GlobalTable<mjpResourceProvider, ArchiveTag>::GetSingleton().GetByKey(
      extension.c_str(), nullptr);
}

// return the number of globally registered archive resource providers
int mjp_archiveProviderCount() {
  return GlobalTable<mjpResourceProvider, ArchiveTag>::GetSingleton().count();
}


#if defined(_WIN32) || defined(__CYGWIN__)
// convert UTF-8 string to wide string
static std::wstring Utf8ToWide(std::string_view str) {
  if (str.empty()) {
    return L"";
  }
  int wlen = MultiByteToWideChar(
      CP_UTF8, MB_ERR_INVALID_CHARS, str.data(), static_cast<int>(str.size()), nullptr, 0);
  if (wlen <= 0) {
    return L"";
  }
  std::wstring wstr(wlen, L'\0');
  MultiByteToWideChar(
      CP_UTF8, MB_ERR_INVALID_CHARS, str.data(), static_cast<int>(str.size()), wstr.data(), wlen);
  return wstr;
}

// convert wide string to UTF-8 string
static std::string WideToUtf8(std::wstring_view wstr) {
  if (wstr.empty()) {
    return "";
  }
  int len = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wstr.data(),
                                static_cast<int>(wstr.size()), nullptr, 0, nullptr, nullptr);
  if (len <= 0) {
    return "";
  }
  std::string str(len, '\0');
  WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wstr.data(),
                      static_cast<int>(wstr.size()), str.data(), len, nullptr, nullptr);
  return str;
}
#endif

// load plugins from a dynamic library, return false and write error message on failure
static bool LoadPluginLibrary(const char* path, char* error, int error_sz) {
#if defined(_WIN32) || defined(__CYGWIN__)
  std::wstring wpath = path ? Utf8ToWide(path) : std::wstring();
  if (wpath.empty() || !LoadLibraryW(wpath.c_str())) {
    std::snprintf(error, error_sz, "Error loading plugin library '%s': error %lu",
                  path ? path : "", static_cast<unsigned long>(GetLastError()));
    return false;
  }
#else
  void* handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!handle) {
    const char* dlerr = dlerror();
    if (dlerr) {
      std::snprintf(error, error_sz, "Error loading plugin library '%s': %s", path, dlerr);
    } else {
      std::snprintf(error, error_sz, "Unknown error loading plugin library '%s'", path);
    }
    return false;
  }
#endif
  return true;
}

// load plugins from a dynamic library
void mj_loadPluginLibrary(const char* path) {
  char error[1024];
  if (!LoadPluginLibrary(path, error, sizeof(error))) {
    mju_error("%s", error);
  }
}

// scan a directory and load all dynamic libraries
void mj_loadAllPluginLibraries(const char* directory,
                               mjfPluginLibraryLoadCallback callback) {
  auto load_dso_and_call_callback = [&](const std::string& filename,
                                        const std::string& dso_path) {
    int nplugin_before;
    int nplugin_after;
    bool loaded;
    char error[1024];

    auto& plugin_table = GlobalTable<mjpPlugin>::GetSingleton();
    {
      auto lock = plugin_table.LockExclusively();
      nplugin_before = mjp_pluginCount();
      loaded = LoadPluginLibrary(dso_path.c_str(), error, sizeof(error));
      nplugin_after = mjp_pluginCount();
    }

    // skip a library that cannot be loaded (e.g. missing dependencies or wrong architecture) with
    // a warning, so that one bad library in the directory does not abort the application
    if (!loaded) {
      mju_warning("%s", error);
      return;
    }

    if (callback) {
      int count = nplugin_after - nplugin_before;
      int first = count ? nplugin_before : -1;
      callback(filename.c_str(), first, count);
    }
  };

  if (!directory || !directory[0]) {
    return;
  }

  // define platform-specific strings
#if defined(_WIN32) || defined(__CYGWIN__)
  const std::string sep = "\\";
  WIN32_FIND_DATAW find_data;
  std::wstring wpattern = Utf8ToWide(directory + sep + "*.dll");
  if (wpattern.empty()) {
    return;
  }
  HANDLE hfile = FindFirstFileW(wpattern.c_str(), &find_data);
  if (hfile == INVALID_HANDLE_VALUE) {
    return;
  }

  // go through each file in the directory
  bool keep_going = true;
  while (keep_going) {
    const std::string name = WideToUtf8(find_data.cFileName);
    if (!name.empty()) {
      // load the library and check for plugins
      const std::string dso_path = directory + sep + name;
      load_dso_and_call_callback(name, dso_path);
    }
    keep_going = FindNextFileW(hfile, &find_data);
  }
  FindClose(hfile);
#else
  const std::string sep = "/";
  #if defined(__APPLE__)
    const std::string dso_suffix = ".dylib";
  #else
    const std::string dso_suffix = ".so";
  #endif

  DIR* dirp = opendir(directory);
  if (!dirp) {
    return;
  }

  // go through each entry in the directory
  for (struct dirent* dp; (dp = readdir(dirp));) {
    const std::string name(dp->d_name);
    if (name.size() > dso_suffix.size() &&
        name.substr(name.size() - dso_suffix.size()) == dso_suffix) {
      const std::string dso_path = directory + sep + name;

      // use stat to resolve symlinks and check that the target is a regular file
      struct stat file_stat;
      if (stat(dso_path.c_str(), &file_stat) == 0 && S_ISREG(file_stat.st_mode)) {
        load_dso_and_call_callback(name, dso_path);
      }
    }
  }
  closedir(dirp);
#endif
}
