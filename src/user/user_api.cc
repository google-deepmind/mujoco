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

#include "user/user_api.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>  // NOLINT
#include <functional>
#include <iterator>
#include <map>
#include <new>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <mujoco/mjspecmacro.h>
#include <mujoco/mjxmacro.h>
#include <mujoco/mujoco.h>
#include "engine/engine_io.h"
#include "engine/engine_support.h"
#include "engine/engine_util_errmem.h"
#include "user/user_cache.h"
#include "user/user_flexcomp.h"
#include "user/user_model.h"
#include "user/user_objects.h"
#include "user/user_resolver.h"
#include "user/user_resource.h"
#include "user/user_util.h"

namespace {

using mujoco::user::StringToVector;

}  // namespace

// global cache size in bytes (default 500MB)
static constexpr std::size_t kGlobalCacheSize = 500 * (1 << 20);


// create model
mjSpec* mj_makeSpec() {
  mjCModel* modelC = new mjCModel;
  return &modelC->spec;
}


// copy model
mjSpec* mj_copySpec(const mjSpec* s) {
  mjCModel* modelC = nullptr;
  try {
    modelC = new mjCModel(*static_cast<mjCModel*>(s->element));
  } catch (mjCError& e) {
    static_cast<mjCModel*>(s->element)->SetError(e);
    return nullptr;
  }
  return &modelC->spec;
}

// parse file into spec
mjSpec* mj_parse(
    const char* filename, const char* content_type, const mjVFS* vfs, char* error, int error_sz) {
  mjVFS                 local_vfs;
  mujoco::user::Cleanup cleanup;

  // early exit for existing XML workflow
  auto filepath = mujoco::user::FilePath(filename);
  if (filepath.Ext() == ".xml" ||
      filepath.Ext() == ".urdf" ||
      (content_type && std::strcmp(content_type, "text/xml") == 0)) {
    return mj_parseXML(filename, vfs, error, error_sz);
  }

  // If no VFS is provided, we'll create our own temporary one for the duration
  // of this function.
  if (vfs == nullptr) {
    mj_defaultVFS(&local_vfs);
    cleanup += [&local_vfs]() { mj_deleteVFS(&local_vfs); };

    vfs = &local_vfs;
  }

  mjResource  fallback = {};
  std::string fullname;
  mjResource* resource = mju_openResource("", filename, vfs, error, error_sz);
  // If we are unable to open the resource, we will create our own resource with
  // just the filename. This allows decoders that rely on other systems to fetch
  // their content to function without a custom resource provider.
  // For example, USD may use identifiers to assets that are strictly in memory
  // or that are fetched on a need-be basis via URI.
  if (resource) {
    cleanup += [resource]() { mju_closeResource(resource); };

    // A resource provider may only determine the content's format when it
    // opens the resource, and record it as the extension of the resource's
    // name (e.g. mjdb://kind/origin/uid becomes mjdb://kind/origin/uid.xml).
    // XML has no decoder, so hand such resources to the XML parser.
    auto resolved = mujoco::user::FilePath(resource->name);
    if (resolved.Ext() == ".xml" || resolved.Ext() == ".urdf") {
      return mj_parseXML(filename, vfs, error, error_sz);
    }
  } else {
    fullname      = filename;
    fallback.name = fullname.data();
    resource      = &fallback;
  }

  mjSpec* spec = mju_decodeResource(resource, content_type, vfs, error, error_sz);
  if (spec == nullptr) {
    if (error && error_sz > 0 && !error[0]) {
      mju_strncpy(error, "could not decode content", error_sz);
    }
  }
  return spec;
}


// get encoded file size without throwing filesystem errors across the C API
static mjtSize EncodedFileSize(const char* filename, char* error, int error_sz) {
  std::error_code ec;
  auto            size = std::filesystem::file_size(filename, ec);
  if (ec) {
    if (error && error_sz > 0) {
      std::snprintf(error,
                    error_sz,
                    "could not determine encoded file size: %s",
                    ec.message().c_str());
    }
    return -1;
  }
  return static_cast<mjtSize>(size);
}


// Encode spec or model as MJCF XML.
//
// If a spec is provided, it is saved directly to XML. This preserves the original
// structure and any user modifications in the spec.
// If spec is null, the model must be provided, and it is saved using mj_saveLastXML.
// mj_saveLastXML reconstructs the XML from the compiled model state, which may
// differ from the original XML (e.g., losing comments, reordering elements) but
// reflects the actual compiled model.
//
// Returns file size in bytes on success, -1 on failure.
static mjtSize EncodeXml(
    const mjSpec* s, const mjModel* m, const char* filename, char* error, int error_sz) {
  if (s) {
    // Save directly from the spec
    if (mj_saveXML(s, filename, error, error_sz) < 0) { return -1; }
  } else {
    if (!m) {
      if (error) {
        mju_strncpy(error, "model is required for XML encoding when spec is null", error_sz);
      }
      return -1;
    }
    // Reconstruct XML from the compiled model, this will copy values back
    // from the mjModel into the last compiled spec and write that out
    // to disk. If there was no last compiled spec, such as when loading from
    // MJB, this will return fail and we return -1.
    if (!mj_saveLastXML(filename, m, error, error_sz)) { return -1; }
  }
  return EncodedFileSize(filename, error, error_sz);
}

// Encode model as MJB (MuJoCo binary format).
// Requires a compiled model; spec-only encoding is not supported.
// Returns file size in bytes on success, -1 on failure.
static mjtSize EncodeMjb(const mjModel* m, const char* filename, char* error, int error_sz) {
  if (!m) {
    if (error) { mju_strncpy(error, "model is required for MJB encoding", error_sz); }
    return -1;
  }
  mj_saveModel(m, filename, nullptr, 0);
  return EncodedFileSize(filename, error, error_sz);
}

// Encode model as human-readable TXT (via mj_printModel).
// Requires a compiled model; spec-only encoding is not supported.
// Returns file size in bytes on success, -1 on failure.
static mjtSize EncodeTxt(const mjModel* m, const char* filename, char* error, int error_sz) {
  if (!m) {
    if (error) { mju_strncpy(error, "model is required for TXT encoding", error_sz); }
    return -1;
  }
  mj_printModel(m, filename);
  return EncodedFileSize(filename, error, error_sz);
}

// encode spec/model to file
mjtSize mj_encode(const mjSpec*  s,
                  const mjModel* m,
                  const char*    filename,
                  const char*    content_type,
                  const mjVFS*   vfs,
                  char*          error,
                  int            error_sz) {
  // special case handling
  // TODO(shaves) write encoder/decoder paths for MJCF, TXT, MJB
  auto        filepath = mujoco::user::FilePath(filename);
  std::string ext      = filepath.Ext();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
    return std::tolower(c);
  });

  if (ext == ".xml" || (content_type && std::strcmp(content_type, "text/xml") == 0)) {
    return EncodeXml(s, m, filename, error, error_sz);
  }

  if (ext == ".mjb" || (content_type && std::strcmp(content_type, "model/vnd.mujoco.mjb") == 0)) {
    return EncodeMjb(m, filename, error, error_sz);
  }

  if (ext == ".txt" || (content_type && std::strcmp(content_type, "text/plain") == 0)) {
    return EncodeTxt(m, filename, error, error_sz);
  }

  const mjpEncoder* encoder = mjp_findEncoder(filename, content_type);
  if (!encoder) {
    if (error) { mju_strncpy(error, "no encoder found", error_sz); }
    return -1;
  }

  mjResource resource;
  memset(&resource, 0, sizeof(resource));
  resource.name = const_cast<char*>(filename);

  const mjtSize nbytes = encoder->encode(s, m, vfs, &resource);
  if (nbytes < 0 || !resource.data) {
    if (error) { mju_strncpy(error, "encoder failed", error_sz); }
    return -1;
  }

  mjtSize written = mju_writeResource(filename, resource.data, nbytes, vfs, error, error_sz);
  encoder->close_resource(&resource);

  if (written != nbytes) {
    if (error && error_sz > 0 && error[0] == '\0') { mju_strncpy(error, "write failed", error_sz); }
    return -1;
  }

  return written;
}

// helper function to log compile time diagnostics
static void LogCompileTime(const double* t) {
  std::string body(1024, '\0');

  int n = std::snprintf(body.data(),
                        body.size(),
                        "  total:     %8.1f   (wall clock)\n"
                        "  assets:    %8.1f   -\n"
                        "    load:    %8.1f     (CPU time)\n"
                        "    hull:    %8.1f     -\n"
                        "    polygon: %8.1f     -\n"
                        "    inertia: %8.1f     -\n"
                        "    bvh:     %8.1f     -\n"
                        "    octree:  %8.1f     -\n"
                        "    texture: %8.1f     -\n"
                        "  other:     %8.1f   (wall clock)",
                        1e3 * t[mjCTIMER_TOTAL],
                        1e3 * t[mjCTIMER_ASSETS],
                        1e3 * t[mjCTIMER_MESH_LOAD],
                        1e3 * t[mjCTIMER_MESH_HULL],
                        1e3 * t[mjCTIMER_MESH_POLYGON],
                        1e3 * t[mjCTIMER_MESH_INERTIA],
                        1e3 * t[mjCTIMER_MESH_BVH],
                        1e3 * t[mjCTIMER_MESH_OCTREE],
                        1e3 * t[mjCTIMER_TEXTURE],
                        1e3 * (t[mjCTIMER_TOTAL] - t[mjCTIMER_ASSETS]));
  if (n > 0 && n < body.size()) { body.resize(n); }

  // send log message
  mjLogMessage msg = {.level   = mjLOG_INFO,
                      .topic   = mjTOPIC_TIME_CMP,
                      .subject = "compile time (ms)",
                      .body    = body.c_str()};
  mju_message(&msg);
}

// compile model
mjModel* mj_compile(mjSpec* s, const mjVFS* vfs) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjModel*  m      = modelC->Compile(vfs);

  // log compile time if model was compiled successfully
  if (m) { LogCompileTime(modelC->timer); }

  return m;
}


// recompile spec to model, preserving the state, return 0 on success
[[nodiscard]] int mj_recompile(mjSpec* s, const mjVFS* vfs, mjModel* m, mjData* d) {
  mjCModel*   modelC     = static_cast<mjCModel*>(s->element);
  std::string state_name = "state";

  mjCModel::mjRecompileState state;
  try {
    if (d) { modelC->SaveState(state_name, m, d, &state); }
    if (!modelC->Compile(vfs, &m)) {
      if (d) { mj_deleteData(d); }
      return -1;
    }
    if (d) {
      modelC->MakeData(m, &d);
      modelC->RestoreState(state_name, m, d, &state);
    }
  } catch (mjCError& e) {
    modelC->SetError(e);

    // m and d are deleted on failure, as when compilation fails
    if (d) { mj_deleteData(d); }
    mj_deleteModel(m);
    return -1;
  }
  return 0;
}


// copy a message into the user's error buffer, if any
static void CopyError(char* error, int error_sz, const std::string& msg) {
  if (error && error_sz > 0) { mju_strncpy(error, msg.c_str(), error_sz); }
}


// inferred content type of texture id (authored content_type, else from resolved path extension)
static std::string TextureContentType(const mjModel* m, int id) {
  const char* path = m->tex_pathadr[id] >= 0 ? m->paths + m->tex_pathadr[id] : "";
  const char* type = m->tex_contenttypeadr[id] >= 0 ? m->paths + m->tex_contenttypeadr[id] : "";
  return mjCBase::GetAssetContentType(path, type);
}


// whether texture id holds verbatim raw file bytes in tex_data
static bool IsRawTexture(const mjModel* m, int id) {
  return m->tex_adr[id] >= 0 && m->tex_width[id] == 0 && m->tex_height[id] == 0;
}


// decode texture id into pixels (or raw bytes with width=height=0 for KTX)
int mj_loadTexture(const mjModel* m,
                   int            id,
                   mjtByte**      data,
                   mjtSize*       nbytes,
                   int*           width,
                   int*           height,
                   int*           colorspace,
                   char*          error,
                   int            error_sz) {
  if (id < 0 || id >= m->ntex) {
    CopyError(error, error_sz, "texture id " + std::to_string(id) + " out of range");
    return 1;
  }

  // embedded decoded pixels: a copy of the slice
  if (m->tex_adr[id] >= 0 && !IsRawTexture(m, id)) {
    mjtSize sz = m->tex_datanum[id];
    *data      = static_cast<mjtByte*>(mju_malloc(sz));
    memcpy(*data, m->tex_data + m->tex_adr[id], sz);
    if (nbytes) { *nbytes = sz; }
    if (width) { *width = m->tex_width[id]; }
    if (height) { *height = m->tex_height[id]; }
    if (colorspace) { *colorspace = m->tex_colorspace[id]; }
    return 0;
  }

  // decode raw embedded bytes or a by-reference file
  std::string            content_type = TextureContentType(m, id);
  std::vector<std::byte> image;
  unsigned int           w, h;
  bool                   is_srgb;
  int                    nch = m->tex_nchannel[id];
  if (IsRawTexture(m, id)) {
    const char* name = m->tex_pathadr[id] >= 0 ? m->paths + m->tex_pathadr[id] : "";
    try {
      mjCTexture::DecodeBytes(nullptr,
                              name,
                              m->tex_data + m->tex_adr[id],
                              m->tex_datanum[id],
                              content_type,
                              nch,
                              image,
                              w,
                              h,
                              is_srgb);
    } catch (mjCError& e) {
      CopyError(error, error_sz, e.message);
      return 1;
    }
  } else {
    // by reference: the path and content type are in the model, the file is read with no VFS
    if (m->tex_pathadr[id] < 0) {
      CopyError(error, error_sz, "texture " + std::to_string(id) + " has no path");
      return 1;
    }
    const char*            path = m->paths + m->tex_pathadr[id];
    std::array<char, 1024> err;
    mjResource*            resource = mju_openResource("", path, nullptr, err.data(), err.size());
    if (!resource) {
      CopyError(error, error_sz, err.data());
      return 1;
    }
    try {
      mjCTexture::Decode(nullptr, resource, content_type, nch, image, w, h, is_srgb);
    } catch (mjCError& e) {
      mju_closeResource(resource);
      CopyError(error, error_sz, e.message);
      return 1;
    }
    mju_closeResource(resource);
  }

  // cube or skybox from a single file: a square 3-channel image, repeated on the six faces
  if (m->tex_type[id] != mjTEXTURE_2D) {
    if (nch != 3) {
      CopyError(error, error_sz, "cube and skybox textures loaded from files must have 3 channels");
      return 1;
    }
    if (w != h) {
      CopyError(error, error_sz, "cube and skybox textures loaded from a file must be square");
      return 1;
    }
  }

  *data = static_cast<mjtByte*>(mju_malloc(image.size()));
  memcpy(*data, image.data(), image.size());
  if (nbytes) { *nbytes = static_cast<mjtSize>(image.size()); }
  if (width) { *width = w; }
  if (height) { *height = h; }
  if (colorspace) {
    *colorspace = m->tex_colorspace[id];
    if (*colorspace == mjCOLORSPACE_AUTO) {
      *colorspace = is_srgb ? mjCOLORSPACE_SRGB : mjCOLORSPACE_LINEAR;
    }
  }
  return 0;
}


// copy of m with every by-reference asset loaded into it; NULL with error on a file that does not
// resolve
mjModel* mj_embedAssets(const mjModel* m, char* error, int error_sz) {
  // the bytes of a by-reference texture, as mj_loadTexture returns them
  struct Pixels {
    mjtByte* data   = nullptr;
    mjtSize  nbytes = 0;
    int      width = 0, height = 0, colorspace = 0;
  };
  std::vector<Pixels> pixels(m->ntex);
  auto                free_pixels = [&pixels]() {
    for (Pixels& p : pixels) { mju_free(p.data); }
  };

  // load every by-reference texture before allocating anything, so that a failure leaves nothing
  mjtSize ntexdata = m->ntexdata;
  for (int i = 0; i < m->ntex; i++) {
    if (m->tex_adr[i] != -1) { continue; }
    Pixels&                p = pixels[i];
    std::array<char, 1024> err;
    if (mj_loadTexture(m,
                       i,
                       &p.data,
                       &p.nbytes,
                       &p.width,
                       &p.height,
                       &p.colorspace,
                       err.data(),
                       err.size())) {
      free_pixels();
      CopyError(error, error_sz, "texture " + std::to_string(i) + ": " + err.data());
      return nullptr;
    }
    ntexdata += p.nbytes;
  }

  // a new model, with ntexdata and nbuffer for the embedded textures
  mjModel* dest  = nullptr;
  mjModel  sizes = *m;
  sizes.ntexdata = ntexdata;
  mj_makeModel(&dest, &sizes);

  if (!dest) {
    free_pixels();
    CopyError(error, error_sz, "could not allocate model");
    return nullptr;
  }

  // every scalar field, keeping the new buffer and sizes
  void*   buffer  = dest->buffer;
  mjtSize nbuffer = dest->nbuffer;
  *dest           = *m;
  dest->buffer    = buffer;
  dest->nbuffer   = nbuffer;
  dest->ntexdata  = ntexdata;
  mj_setPtrModel(dest);

  // every array but tex_data
  {
    MJMODEL_POINTERS_PREAMBLE(m)
#define X(type, name, nr, nc)                                                         \
  if (static_cast<const void*>(&m->name) != static_cast<const void*>(&m->tex_data)) { \
    memcpy(dest->name, m->name, sizeof(type) * (m->nr) * nc);                         \
  }
    MJMODEL_POINTERS
#undef X
  }

  // tex_data in texture order, as compilation lays it out
  mjtSize adr = 0;
  for (int i = 0; i < m->ntex; i++) {
    const Pixels& p = pixels[i];
    mjtSize       nbytes;
    if (m->tex_adr[i] >= 0) {
      nbytes = m->tex_datanum[i];
      memcpy(dest->tex_data + adr, m->tex_data + m->tex_adr[i], nbytes);
    } else {
      nbytes = p.nbytes;
      memcpy(dest->tex_data + adr, p.data, nbytes);
      dest->tex_datanum[i] = nbytes;
      dest->tex_width[i]   = p.width;
      dest->tex_height[i]  = p.height;
      dest->tex_colorspace[i] =
          (p.width == 0 && p.height == 0) ? m->tex_colorspace[i] : p.colorspace;
    }
    dest->tex_adr[i]  = adr;
    adr              += nbytes;
  }

  free_pixels();
  return dest;
}


// set frame for all elements of a body
static void SetFrame(mjsBody* body, mjtObj objtype, mjsFrame* frame) {
  mjsElement* el = mjs_firstChild(body, objtype, 0);
  while (el) {
    if (frame->element != el && mjs_getFrame(el) == nullptr) { mjs_setFrame(el, frame); }
    el = mjs_nextChild(body, el, 0);
  }
}


// check if an element of the list, inside the frame if one is given, is not in the model
template <class T>
static bool InOtherModel(const std::vector<T*>& list,
                         const mjCModel*        model,
                         const mjCFrame*        frame) {
  for (const T* element : list) {
    if ((!frame || frame->IsAncestor(element->frame)) && element->model != model) { return true; }
  }
  return false;
}


// check if attaching a body, or the part of it inside a frame if one is given, takes an element
// which is not in the model of the body: an earlier attachment by reference moved it
static bool TakesMoved(const mjCBody* body, const mjCFrame* frame = nullptr) {
  const mjCModel* model = body->model;
  if (InOtherModel(body->GetList<mjCBody>(), model, frame) ||
      InOtherModel(body->GetList<mjCFrame>(), model, frame) ||
      InOtherModel(body->GetList<mjCGeom>(), model, frame) ||
      InOtherModel(body->GetList<mjCJoint>(), model, frame) ||
      InOtherModel(body->GetList<mjCSite>(), model, frame) ||
      InOtherModel(body->GetList<mjCCamera>(), model, frame) ||
      InOtherModel(body->GetList<mjCLight>(), model, frame)) {
    return true;
  }
  for (const mjCBody* child : body->GetList<mjCBody>()) {
    if ((!frame || frame->IsAncestor(child->frame)) && TakesMoved(child)) { return true; }
  }
  return false;
}


// attach child body or frame to parent frame or body
template <typename Parent, typename Child>
static mjsElement* AttachElement(Parent*      parent,
                                 const Child* child,
                                 const char*  prefix,
                                 const char*  suffix) {
  Child*      mutable_child = const_cast<Child*>(child);
  std::string oldprefix     = mutable_child->prefix;
  std::string oldsuffix     = mutable_child->suffix;
  mutable_child->prefix     = prefix ? prefix : "";
  mutable_child->suffix     = suffix ? suffix : "";
  mjsElement* result        = nullptr;
  try {
    *parent               += *mutable_child;
    result                 = parent->last_attached->element;
    parent->last_attached  = nullptr;
  } catch (mjCError& e) { parent->model->SetError(e); }

  // a copy, or a failed attachment, leaves the child as it was; the namespace which the attachment
  // gives the model of the child is cleared only when it succeeds
  if (!result || parent->model->GetDeepCopy()) {
    mutable_child->prefix = oldprefix;
    mutable_child->suffix = oldsuffix;
  }
  if (!result && mutable_child->model) {
    mutable_child->model->prefix.clear();
    mutable_child->model->suffix.clear();
  }
  return result;
}


// create a temporary frame matching a parent site's pose
static mjCFrame* CreateSiteFrame(mjCSite* parent) {
  mjSpec*   spec  = mjs_getSpec(parent->spec.element);
  mjCBody*  body  = parent->Body();
  mjCFrame* frame = body->AddFrame(parent->frame);
  frame->SetParent(body);
  mjuu_copyvec(frame->spec.pos, parent->spec.pos, 3);
  mjuu_copyvec(frame->spec.quat, parent->spec.quat, 4);
  mjs_resolveOrientation(frame->spec.quat,
                         spec->compiler.degree,
                         spec->compiler.eulerseq,
                         &parent->spec.alt);
  return frame;
}


// attach child body to a parent site
static mjsElement* AttachToSite(mjCSite*       parent,
                                const mjCBody* child,
                                const char*    prefix,
                                const char*    suffix) {
  mjCBody*  body  = parent->Body();
  mjCFrame* frame = CreateSiteFrame(parent);

  // the frame which was added for the attachment is removed if it fails, keeping its error
  mjsElement* attached = AttachElement(frame, child, prefix, suffix);
  if (!attached) {
    try {
      *body->model -= frame;
    } catch (mjCError&) {}
  }
  return attached;
}


// attach child frame to a parent site
static mjsElement* AttachFrameToSite(mjCSite*        parent,
                                     const mjCFrame* child,
                                     const char*     prefix,
                                     const char*     suffix) {
  mjCBody*    body           = parent->Body();
  mjCFrame*   frame          = CreateSiteFrame(parent);
  mjsElement* attached_frame = AttachElement(body, child, prefix, suffix);
  if (!attached_frame) {
    try {
      *body->model -= frame;
    } catch (mjCError&) {}
    return nullptr;
  }
  mjs_setFrame(attached_frame, &frame->spec);
  return attached_frame;
}

mjsElement* mjs_attach(mjsElement*       parent,
                       const mjsElement* child,
                       const char*       prefix,
                       const char*       suffix) {
  if (!parent) {
    mju_error("parent element is null");
    return nullptr;
  }
  if (!child) {
    mju_error("child element is null");
    return nullptr;
  }
  mjSpec* parent_spec = mjs_getSpec(parent);
  if (!parent_spec) { return nullptr; }
  mjCModel*     model      = static_cast<mjCModel*>(parent_spec->element);
  const mjSpec* child_spec = mjs_getSpec(child);
  if (!child_spec) {
    model->SetError(mjCError(0, "Child element is not attached to a live spec."));
    return nullptr;
  }

  // the elements of a spec attached by reference are now in the spec it was attached to
  if (child->elemtype == mjOBJ_MODEL && static_cast<const mjCModel*>(child)->IsAttached()) {
    model->SetError(mjCError(0,
                             "Child spec is already attached by reference; enable deep copy to "
                             "attach a spec more than once."));
    return nullptr;
  }

  // check the parent and the child before anything is modified; a spec is attached as a frame
  if (parent->elemtype != mjOBJ_FRAME &&
      parent->elemtype != mjOBJ_BODY &&
      parent->elemtype != mjOBJ_SITE) {
    model->SetError(mjCError(0, "parent element is not a frame, body or site"));
    return nullptr;
  }
  if (parent->elemtype == mjOBJ_FRAME && !mjs_getParent(parent)) {
    model->SetError(mjCError(0, "Frame does not have a parent body."));
    return nullptr;
  }
  mjtObj childtype = child->elemtype == mjOBJ_MODEL ? mjOBJ_FRAME : child->elemtype;
  if (parent->elemtype == mjOBJ_BODY && childtype != mjOBJ_FRAME) {
    model->SetError(mjCError(0, "child element is not a frame"));
    return nullptr;
  }
  if (childtype != mjOBJ_BODY && childtype != mjOBJ_FRAME) {
    model->SetError(mjCError(0, "child element is not a body or frame"));
    return nullptr;
  }

  // attaching by reference moves elements of the child to the parent: an element which is in the
  // parent, its own or moved there by an earlier attachment, cannot be moved there, and an element
  // which an earlier attachment moved cannot be moved again with a body or frame which holds it
  if (!model->GetDeepCopy()) {
    if (child_spec == &model->spec) {
      model->SetError(mjCError(0,
                               "Child element is in the parent spec; enable deep copy to attach "
                               "a copy of it."));
      return nullptr;
    }
    bool moved = false;
    if (child->elemtype == mjOBJ_BODY) {
      moved = TakesMoved(static_cast<const mjCBody*>(child));
    } else if (child->elemtype == mjOBJ_FRAME) {
      const mjCFrame* frame = static_cast<const mjCFrame*>(child);
      moved                 = frame->GetParent() && TakesMoved(frame->GetParent(), frame);
    }
    if (moved) {
      model->SetError(mjCError(0,
                               "Child element contains elements which are already attached by "
                               "reference; enable deep copy to attach a copy of it."));
      return nullptr;
    }
  }

  // handle global attribute conflicts
  if (child_spec && child_spec != &model->spec) {
    std::string error_msg, warning_subject, warning_body;
    bool success = mujoco::ResolveConflicts(&model->spec,
                                            child_spec,
                                            static_cast<mjtConflict>(model->spec.compiler.conflict),
                                            &error_msg,
                                            &warning_subject,
                                            &warning_body);

    if (!success) {
      model->SetError(mjCError(0, "%s", error_msg.c_str()));
      return nullptr;
    }

    if (!warning_body.empty()) { model->AddGroupedWarning(warning_subject, warning_body); }
  }

  if (child->elemtype == mjOBJ_MODEL) {
    mjCModel* child_model = static_cast<mjCModel*>(const_cast<mjsElement*>(child));
    mjsBody*  worldbody   = mjs_findBody(&child_model->spec, "world");
    if (!worldbody) {
      model->SetError(mjCError(0, "Child does not have a world body."));
      return nullptr;
    }
    mjsFrame* worldframe = mjs_addFrame(worldbody, nullptr);
    SetFrame(worldbody, mjOBJ_BODY, worldframe);
    SetFrame(worldbody, mjOBJ_SITE, worldframe);
    SetFrame(worldbody, mjOBJ_FRAME, worldframe);
    SetFrame(worldbody, mjOBJ_JOINT, worldframe);
    SetFrame(worldbody, mjOBJ_GEOM, worldframe);
    SetFrame(worldbody, mjOBJ_LIGHT, worldframe);
    SetFrame(worldbody, mjOBJ_CAMERA, worldframe);
    child = worldframe->element;
  }
  mjsElement* result = nullptr;
  switch (parent->elemtype) {
    case mjOBJ_FRAME:
      if (child->elemtype == mjOBJ_BODY) {
        result = AttachElement(static_cast<mjCFrame*>(parent),
                               static_cast<const mjCBody*>(child),
                               prefix,
                               suffix);
      } else {
        mjsBody*    parent_body    = mjs_getParent(parent);
        mjCFrame*   frame          = static_cast<mjCFrame*>(parent);
        mjsElement* attached_frame = AttachElement(static_cast<mjCBody*>(parent_body->element),
                                                   static_cast<const mjCFrame*>(child),
                                                   prefix,
                                                   suffix);
        if (mjs_setFrame(attached_frame, &frame->spec)) { return nullptr; }
        result = attached_frame;
      }
      break;
    case mjOBJ_BODY:
      result = AttachElement(static_cast<mjCBody*>(parent),
                             static_cast<const mjCFrame*>(child),
                             prefix,
                             suffix);
      break;
    case mjOBJ_SITE:
      if (child->elemtype == mjOBJ_BODY) {
        result = AttachToSite(static_cast<mjCSite*>(parent),
                              static_cast<const mjCBody*>(child),
                              prefix,
                              suffix);
      } else {
        result = AttachFrameToSite(static_cast<mjCSite*>(parent),
                                   static_cast<const mjCFrame*>(child),
                                   prefix,
                                   suffix);
      }
      break;
    default:
      model->SetError(mjCError(0, "parent element is not a frame, body or site"));
      return nullptr;
  }

  if (result) {
    if (child_spec != &model->spec && (!prefix || !prefix[0])) {
      model->AddWarning(
          "Attaching a spec with an empty prefix may prevent the model from being saved "
          "correctly.");
    }

    // mark all warnings accumulated so far as attach-phase
    model->SetAttachWarningBoundary();
  }
  return result;
}


// get error message from model
const char* mjs_getError(mjSpec* s) {
  if (!s) {
    mju_error("spec is null");
    return nullptr;
  }
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  return modelC->GetError().message;
}


// get compiler timers from spec
const double* mjs_getTimer(mjSpec* s) {
  if (!s) { return nullptr; }
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  return modelC->timer;
}

// check if model has warnings (but no error)
// TODO(tassa): delete this function
int mjs_isWarning(mjSpec* s) {
  if (!s) { return 0; }
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  return modelC->GetError().message[0] == '\0' && !modelC->GetWarnings().empty();
}

// get number of warnings
int mjs_numWarnings(const mjSpec* spec) {
  if (!spec) { return 0; }
  const mjCModel* modelC = static_cast<const mjCModel*>(spec->element);
  return static_cast<int>(modelC->GetWarnings().size());
}

// get the i-th warning message
const char* mjs_getWarning(const mjSpec* spec, int index) {
  if (!spec) { return nullptr; }
  const mjCModel* modelC = static_cast<const mjCModel*>(spec->element);
  if (index < 0 || index >= static_cast<int>(modelC->GetWarnings().size())) { return nullptr; }
  return modelC->GetWarnings()[index].c_str();
}

// delete model
void mj_deleteSpec(mjSpec* s) {
  if (s) {
    mjCModel* model = static_cast<mjCModel*>(s->element);
    model->Release();
  }
}


// add spec (model asset) to spec
void mjs_addSpec(mjSpec* s, mjSpec* child) {
  mjCModel* model = static_cast<mjCModel*>(s->element);
  model->AppendSpec(child);
}


// activate plugin
int mjs_activatePlugin(mjSpec* s, const char* name) {
  int              plugin_slot = -1;
  const mjpPlugin* plugin      = mjp_getPlugin(name, &plugin_slot);
  if (!plugin) { return -1; }
  mjCModel* model = static_cast<mjCModel*>(s->element);
  model->ActivatePlugin(plugin, plugin_slot);
  return 0;
}


// set deep copy flag
int mjs_setDeepCopy(mjSpec* s, int deepcopy) {
  mjCModel* model = static_cast<mjCModel*>(s->element);
  model->SetDeepCopy(deepcopy);
  return 0;
}


// copy real-valued arrays from model to spec, returns 1 on success
int mj_copyBack(mjSpec* s, const mjModel* m) {
  mjCModel* model = static_cast<mjCModel*>(s->element);
  return model->CopyBack(m);
}


// run an operation on an unattached model, recording mjCError and returning -1 on failure
template <typename Fn>
static int RunOnUnattachedModel(mjSpec* s, const char* attached_error, Fn&& fn) {
  mjCModel* model = static_cast<mjCModel*>(s->element);
  if (model->IsAttached()) {
    model->SetError(mjCError(nullptr, "%s", attached_error));
    return -1;
  }
  try {
    return fn(model);
  } catch (mjCError& e) {
    model->SetError(e);
    return -1;
  }
}


namespace {

// downcast mjsElement to mjCBase; return null for mjOBJ_MODEL and mjOBJ_DEFAULT
const mjCBase* AsBase(const mjsElement* element) {
  if (!element || element->elemtype == mjOBJ_MODEL || element->elemtype == mjOBJ_DEFAULT) {
    return nullptr;
  }
  return static_cast<const mjCBase*>(element);
}

mjCBase* AsBase(mjsElement* element) {
  return const_cast<mjCBase*>(AsBase(const_cast<const mjsElement*>(element)));
}

}  // namespace


// unwrap optional mjsDefault handle to internal mjCDef pointer
static mjCDef* UnwrapDefault(const mjsDefault* defspec) {
  return defspec ? static_cast<mjCDef*>(defspec->element) : nullptr;
}


// remove body from mjSpec, return 0 on success
int mjs_delete(mjSpec* s, mjsElement* element) {
  return RunOnUnattachedModel(s,
                              "Cannot delete element from an attached mjSpec.",
                              [&](mjCModel* model) {
                                if (!element) {
                                  model->SetError(mjCError(nullptr, "Element is null."));
                                  return -1;
                                }
                                if (element->elemtype == mjOBJ_DEFAULT) {
                                  mjCDef* def  = static_cast<mjCDef*>(element);
                                  *model      -= *def;
                                } else {
                                  *model -= element;
                                }
                                return 0;
                              });
}


// add child body to body, return child spec
mjsBody* mjs_addBody(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCBody* body = parent->AddBody(UnwrapDefault(defspec));
  return &body->spec;
}


// add site to body, return site spec
mjsSite* mjs_addSite(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCSite* site = parent->AddSite(UnwrapDefault(defspec));
  return &site->spec;
}


// add joint to body
mjsJoint* mjs_addJoint(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCJoint* joint = parent->AddJoint(UnwrapDefault(defspec));
  return &joint->spec;
}


// add free joint to body
mjsJoint* mjs_addFreeJoint(mjsBody* bodyspec) {
  mjCBody* body = static_cast<mjCBody*>(bodyspec->element);
  if (!body->model) { return nullptr; }
  mjCJoint* joint = body->AddFreeJoint();
  return &joint->spec;
}


// add geom to body
mjsGeom* mjs_addGeom(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCGeom* geom = parent->AddGeom(UnwrapDefault(defspec));
  return &geom->spec;
}


// add camera to body
mjsCamera* mjs_addCamera(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCCamera* camera = parent->AddCamera(UnwrapDefault(defspec));
  return &camera->spec;
}


// add light to body
mjsLight* mjs_addLight(mjsBody* bodyspec, const mjsDefault* defspec) {
  mjCBody* parent = static_cast<mjCBody*>(bodyspec->element);
  if (!parent->model) { return nullptr; }
  mjCLight* light = parent->AddLight(UnwrapDefault(defspec));
  return &light->spec;
}


// add flex to model
mjsFlex* mjs_addFlex(mjSpec* s) {
  return mjs_addFlexDefault(s, nullptr);
}


// add flex to model with default class
mjsFlex* mjs_addFlexDefault(mjSpec* s, const mjsDefault* defspec) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCFlex*  flex   = modelC->AddFlex(UnwrapDefault(defspec));
  return &flex->spec;
}


// helper: convert type string to mjtFcompType
static mjtFcompType FlexcompTypeFromStr(const char* type) {
  // clang-format off
  if (!type || !strcmp(type, "grid"))    return mjFCOMPTYPE_GRID;
  if (!strcmp(type, "box"))              return mjFCOMPTYPE_BOX;
  if (!strcmp(type, "cylinder"))         return mjFCOMPTYPE_CYLINDER;
  if (!strcmp(type, "ellipsoid"))        return mjFCOMPTYPE_ELLIPSOID;
  if (!strcmp(type, "square"))           return mjFCOMPTYPE_SQUARE;
  if (!strcmp(type, "disc"))             return mjFCOMPTYPE_DISC;
  if (!strcmp(type, "circle"))           return mjFCOMPTYPE_CIRCLE;
  if (!strcmp(type, "mesh"))             return mjFCOMPTYPE_MESH;
  if (!strcmp(type, "gmsh"))             return mjFCOMPTYPE_GMSH;
  if (!strcmp(type, "direct"))           return mjFCOMPTYPE_DIRECT;
  return mjFCOMPTYPE_GRID;  // default
  // clang-format on
}

// helper: convert dof string to mjtDof
static mjtDof FlexcompDofFromStr(const char* dof) {
  // clang-format off
  if (!dof || !strcmp(dof, "full"))      return mjFCOMPDOF_FULL;
  if (!strcmp(dof, "radial"))            return mjFCOMPDOF_RADIAL;
  if (!strcmp(dof, "trilinear"))         return mjFCOMPDOF_TRILINEAR;
  if (!strcmp(dof, "quadratic"))         return mjFCOMPDOF_QUADRATIC;
  if (!strcmp(dof, "2d"))                return mjFCOMPDOF_2D;
  return mjFCOMPDOF_FULL;  // default
  // clang-format on
}


// add flexcomp: create flex with auto-generated bodies/joints
mjsFlex* mjs_makeFlex(mjsBody*     body,
                      const char*  name,
                      const char*  type,
                      int          dim,
                      const char*  dof,
                      const int    count[3],
                      const int    cellcount[3],
                      const double spacing[3],
                      const double scale[3],
                      double       radius,
                      double       mass,
                      double       inertiabox,
                      int          equality,
                      int          rigid,
                      int          flatskin,
                      int          elastic2d,
                      const double pos[3],
                      const double quat[4],
                      const double origin[3],
                      const char*  file,
                      const mjVFS* vfs) {
  return mjs_makeFlexDefault(body,
                             name,
                             type,
                             dim,
                             dof,
                             count,
                             cellcount,
                             spacing,
                             scale,
                             radius,
                             mass,
                             inertiabox,
                             equality,
                             rigid,
                             flatskin,
                             elastic2d,
                             pos,
                             quat,
                             origin,
                             file,
                             vfs,
                             nullptr);
}


// add flexcomp with default class: create flex with auto-generated bodies/joints
mjsFlex* mjs_makeFlexDefault(mjsBody*          body,
                             const char*       name,
                             const char*       type,
                             int               dim,
                             const char*       dof,
                             const int         count[3],
                             const int         cellcount[3],
                             const double      spacing[3],
                             const double      scale[3],
                             double            radius,
                             double            mass,
                             double            inertiabox,
                             int               equality,
                             int               rigid,
                             int               flatskin,
                             int               elastic2d,
                             const double      pos[3],
                             const double      quat[4],
                             const double      origin[3],
                             const char*       file,
                             const mjVFS*      vfs,
                             const mjsDefault* defspec) {
  if (!body || !name) {
    mju_error("mjs_makeFlex: body and name must not be null");
    return nullptr;
  }

  mjCModel* model = static_cast<mjCBody*>(body->element)->model;
  if (!model) { return nullptr; }

  // create temporary flexcomp, inheriting defspec, parent body's default class, or main
  mjCFlexcomp       fcomp;
  const mjsDefault* def = defspec ? defspec : mjs_getDefault(body->element);
  if (!def) { def = mjs_getSpecDefault(&model->spec); }
  if (def) { fcomp.CopyDefault(static_cast<const mjCDef*>(def->element)); }
  fcomp.name    = name;
  fcomp.type    = FlexcompTypeFromStr(type);
  fcomp.doftype = FlexcompDofFromStr(dof);

  // topology
  if (count) { mjuu_copyvec(fcomp.count, count, 3); }
  if (cellcount) { mjuu_copyvec(fcomp.cellcount, cellcount, 3); }
  if (spacing) { mjuu_copyvec(fcomp.spacing, spacing, 3); }
  if (scale) { mjuu_copyvec(fcomp.scale, scale, 3); }
  if (origin) {
    fcomp.has_origin = true;
    mjuu_copyvec(fcomp.origin, origin, 3);
  }

  // physics (negative radius/flatskin/elastic2d inherit from the default class)
  fcomp.has_dim            = (dim >= 0);
  fcomp.def.spec.flex->dim = dim;
  if (radius >= 0) { fcomp.def.spec.flex->radius = radius; }
  if (mass > 0) fcomp.mass = mass;
  if (inertiabox > 0) {
    fcomp.inertiabox     = inertiabox;
    fcomp.has_inertiabox = true;
  }
  fcomp.equality = equality;
  fcomp.rigid    = rigid;

  if (flatskin >= 0) {
    fcomp.def.spec.flex->flatskin = (flatskin != 0);
    fcomp.has_flatskin            = true;
  }
  if (elastic2d >= 0) { fcomp.def.spec.flex->elastic2d = elastic2d; }
  fcomp.gen_texcoord = true;

  // pose
  if (pos) { mjuu_copyvec(fcomp.pos, pos, 3); }
  if (quat) { mjuu_copyvec(fcomp.quat, quat, 4); }

  // file is the name of a mesh asset if one exists, otherwise a file name
  if (file) {
    if (model->FindObject(mjOBJ_MESH, file)) {
      fcomp.mesh = file;
      if (!type) { fcomp.type = mjFCOMPTYPE_MESH; }
    } else {
      fcomp.file         = file;
      fcomp.file_or_mesh = true;
    }
  }

  // call Make
  char error[500] = "";
  if (!fcomp.Make(body, error, sizeof(error), vfs)) {
    model->SetError(mjCError(nullptr, "%s", error));
    return nullptr;
  }

  // return the flex that was created (last flex in model)
  mjCFlex* flex = model->Flexes().back();
  return &flex->spec;
}


// add frame to body
mjsFrame* mjs_addFrame(mjsBody* bodyspec, mjsFrame* parentframe) {
  mjCFrame* parentframeC = 0;
  if (parentframe) { parentframeC = static_cast<mjCFrame*>(parentframe->element); }
  mjCBody* body = static_cast<mjCBody*>(bodyspec->element);
  if (!body->model) { return nullptr; }
  mjCFrame* frameC = body->AddFrame(parentframeC);
  frameC->SetParent(body);
  return &frameC->spec;
}


// add mesh to model
mjsMesh* mjs_addMesh(mjSpec* s, const mjsDefault* defspec) {
  mjCMesh* mesh = static_cast<mjCModel*>(s->element)->AddMesh(UnwrapDefault(defspec));
  return &mesh->spec;
}


// add height field to model
mjsHField* mjs_addHField(mjSpec* s) {
  mjCModel*  modelC      = static_cast<mjCModel*>(s->element);
  mjCHField* heightField = modelC->AddHField();
  return &heightField->spec;
}


// add skin to model
mjsSkin* mjs_addSkin(mjSpec* s) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCSkin*  skin   = modelC->AddSkin();
  return &skin->spec;
}


// add texture to model
mjsTexture* mjs_addTexture(mjSpec* s, const mjsDefault* defspec) {
  mjCTexture* texture = static_cast<mjCModel*>(s->element)->AddTexture(UnwrapDefault(defspec));
  return &texture->spec;
}


// add material to model
mjsMaterial* mjs_addMaterial(mjSpec* s, const mjsDefault* defspec) {
  mjCMaterial* material = static_cast<mjCModel*>(s->element)->AddMaterial(UnwrapDefault(defspec));
  return &material->spec;
}

// Sets the vertices and normals of a mesh.
int mjs_makeMesh(mjsMesh* mesh, mjtMeshBuiltin builtin, double* params, int nparams) {
  mjCMesh*  meshC = static_cast<mjCMesh*>(mesh->element);
  mjCModel* m     = meshC->model;
  if (!m) { return -1; }
  auto fail = [m](const char* msg) {
    m->SetError(mjCError(0, "%s", msg));
    return -1;
  };
  auto read_grid = [params](int count[3], double spacing[3]) {
    for (int i = 0; i < 3; i++) {
      count[i]   = static_cast<int>(params[i]);
      spacing[i] = params[i + 3];
    }
  };
  auto finish_grid = [&](int dim, const char* err_msg) {
    if ((dim == 3 ? mesh->usertet : mesh->userface)->empty()) { return fail(err_msg); }
    if (dim < 3 && mesh->inertia == mjMESH_INERTIA_LEGACY) { mesh->inertia = mjMESH_INERTIA_SHELL; }
    return 0;
  };

  switch (builtin) {
    case mjMESH_BUILTIN_HEMISPHERE: {
      if (nparams != 1) { return fail("Hemisphere mesh type requires 1 parameter"); }
      int subdiv = static_cast<int>(params[0]);
      if (subdiv < 0) { return fail("Hemisphere resolution cannot be negative"); }
      if (subdiv > 10) { return fail("Hemisphere resolution cannot be greater than 10"); }
      meshC->MakeHemisphere(subdiv, /*make_faces*/ true, /*make_cap*/ true);
      return 0;
    }

    case mjMESH_BUILTIN_SPHERE: {
      if (nparams != 1) { return fail("Sphere mesh type requires 1 parameter"); }
      int subdiv = static_cast<int>(params[0]);
      if (subdiv < 0) { return fail("Sphere subdivision cannot be negative"); }
      if (subdiv > 4) { return fail("Sphere subdivision cannot be greater than 4"); }
      meshC->MakeSphere(subdiv, /*make_faces*/ true);
      return 0;
    }

    case mjMESH_BUILTIN_SUPERSPHERE: {
      if (nparams != 3) { return fail("Supersphere mesh type requires 3 parameters"); }
      int res = static_cast<int>(params[0]);
      if (res < 3) { return fail("Supersphere resolution must be greater than 2"); }
      double e = params[1];
      if (e < 0) { return fail("Supersphere 'e' cannot be negative"); }
      double n = params[2];
      if (n < 0) { return fail("Supersphere 'n' cannot be negative"); }
      meshC->MakeSupersphere(res, e, n);
      return 0;
    }

    case mjMESH_BUILTIN_SUPERTORUS: {
      if (nparams != 4) { return fail("Supertorus mesh type requires 4 parameters"); }
      int res = static_cast<int>(params[0]);
      if (res < 3) { return fail("Supertorus resolution must be greater than 2"); }
      double radius = params[1];
      if (radius <= 0 || radius > 1) { return fail("Supertorus radius must be in (0, 1]"); }
      double s = params[2];
      if (s <= 0) { return fail("Supertorus 's' must be greater than 0"); }
      double t = params[3];
      if (t <= 0) { return fail("Supertorus 't' must be greater than 0"); }
      meshC->MakeSupertorus(res, radius, s, t);
      return 0;
    }

    case mjMESH_BUILTIN_WEDGE: {
      if (nparams != 5) { return fail("Wedge builtin mesh types require 5 parameters"); }
      int    resolution[2] = {static_cast<int>(params[0]), static_cast<int>(params[1])};
      double fov[2]        = {params[2], params[3]};
      double gamma         = params[4];
      if (fov[0] <= 0 || fov[0] > 180) {
        return fail("fov[0] must be a float between (0, 180] degrees");
      }
      if (fov[1] <= 0 || fov[1] > 90) {
        return fail("`fov[1]` must be a float between (0, 90] degrees");
      }
      if (resolution[0] <= 0 || resolution[1] <= 0) {
        return fail("Horizontal and vertical resolutions must be positive");
      }
      if (gamma < 0 || gamma > 1) {
        return fail("`gamma` must be a nonnegative float between [0, 1]");
      }
      meshC->MakeWedge(resolution, fov, gamma);
      return 0;
    }

    case mjMESH_BUILTIN_PLATE: {
      if (nparams != 2) { return fail("Plate builtin mesh type requires 2 parameters"); }
      int resolution[2] = {static_cast<int>(params[0]), static_cast<int>(params[1])};
      if (resolution[0] <= 0 || resolution[1] <= 0) {
        return fail("Horizontal and vertical resolutions must be positive");
      }
      meshC->MakeRect(resolution);
      return 0;
    }

    case mjMESH_BUILTIN_CONE: {
      if (nparams != 2) { return fail("Cone mesh type requires 2 parameters"); }
      int nedge = static_cast<int>(params[0]);
      if (nedge < 3) { return fail("Cone nvert must be at least 3"); }
      if (!(params[1] >= 0 && params[1] <= 1)) { return fail("Cone radius must be in [0, 1]"); }
      meshC->MakeCone(nedge, params[1]);
      return 0;
    }

    case mjMESH_BUILTIN_GRID: {
      if (nparams != 6 && nparams != 7) {
        return fail("Grid mesh type requires 6 or 7 parameters (count[3], spacing[3], [dim])");
      }
      int    count[3];
      double spacing[3];
      read_grid(count, spacing);
      int dim = (nparams == 7) ? static_cast<int>(params[6]) : 3;
      if (dim < 2 || dim > 3) { return fail("Grid dim must be 2 or 3"); }
      for (int i = 0; i < dim; i++) {
        if (count[i] < 1) { return fail("Grid count must be positive"); }
      }
      for (int i = dim; i < 3; i++) {
        if (count[i] != 1) { return fail("Grid count must be 1 along dimensions beyond dim"); }
      }
      if (mjuu_gridSize(count) < 0) { return fail("Grid count too large"); }
      meshC->MakeGrid(count, spacing, dim, false);
      return finish_grid(dim, "Failed to create grid mesh");
    }

    case mjMESH_BUILTIN_BOX:
    case mjMESH_BUILTIN_CYLINDER:
    case mjMESH_BUILTIN_ELLIPSOID: {
      if (nparams != 6 && nparams != 7) {
        return fail(
            "Box/cylinder/ellipsoid mesh type requires 6 or 7 parameters "
            "(count[3], spacing[3], [dim])");
      }
      int    count[3];
      double spacing[3];
      read_grid(count, spacing);
      int dim = (nparams == 7) ? static_cast<int>(params[6]) : 3;
      if (dim < 2 || dim > 3) { return fail("Mesh dim must be 2 or 3 for box/cylinder/ellipsoid"); }
      for (int i = 0; i < 3; i++) {
        if (count[i] < 2) { return fail("Box/cylinder/ellipsoid count must be at least 2"); }
      }
      if (mjuu_gridSize(count) < 0) { return fail("Box/cylinder/ellipsoid count too large"); }
      if (builtin == mjMESH_BUILTIN_BOX) {
        meshC->MakeBox(count, spacing, dim, false, true);
      } else if (builtin == mjMESH_BUILTIN_CYLINDER) {
        meshC->MakeCylinder(count, spacing, dim, false, true);
      } else {
        meshC->MakeEllipsoid(count, spacing, dim, false, true);
      }
      return finish_grid(dim, "Failed to create box/cylinder/ellipsoid mesh");
    }

    case mjMESH_BUILTIN_SQUARE:
    case mjMESH_BUILTIN_DISC: {
      if (nparams != 6) {
        return fail("Square/disc mesh type requires 6 parameters (count[3], spacing[3])");
      }
      int    count[3];
      double spacing[3];
      read_grid(count, spacing);
      for (int i = 0; i < 2; i++) {
        if (count[i] < 1) { return fail("Count must be positive"); }
      }
      if (count[2] != 1) { return fail("Square/disc count[2] must be 1"); }
      if (mjuu_gridSize(count) < 0) { return fail("Square/disc count too large"); }
      if (builtin == mjMESH_BUILTIN_SQUARE) {
        meshC->MakeGrid(count, spacing, 2, false);
      } else {
        meshC->MakeDisc(count, spacing, false);
      }
      return finish_grid(2, "Failed to create square/disc mesh");
    }

    default:
      return fail("Unsupported mesh type");
  }
}

// add pair to model
mjsPair* mjs_addPair(mjSpec* s, const mjsDefault* defspec) {
  mjCPair* pair = static_cast<mjCModel*>(s->element)->AddPair(UnwrapDefault(defspec));
  return &pair->spec;
}


// add pair exclusion to model
mjsExclude* mjs_addExclude(mjSpec* s) {
  mjCModel*    modelC   = static_cast<mjCModel*>(s->element);
  mjCBodyPair* bodypair = modelC->AddExclude();
  return &bodypair->spec;
}


// add equality to model
mjsEquality* mjs_addEquality(mjSpec* s, const mjsDefault* defspec) {
  mjCEquality* equality = static_cast<mjCModel*>(s->element)->AddEquality(UnwrapDefault(defspec));
  return &equality->spec;
}


// add tendon to model
mjsTendon* mjs_addTendon(mjSpec* s, const mjsDefault* defspec) {
  mjCTendon* tendon = static_cast<mjCModel*>(s->element)->AddTendon(UnwrapDefault(defspec));
  return &tendon->spec;
}


// wrap site using tendon
mjsWrap* mjs_wrapSite(mjsTendon* tendonspec, const char* name) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  if (!tendon->model) { return nullptr; }
  tendon->WrapSite(name);
  return &tendon->path.back()->spec;
}


// wrap geom using tendon
mjsWrap* mjs_wrapGeom(mjsTendon* tendonspec, const char* name, const char* sidesite) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  if (!tendon->model) { return nullptr; }
  tendon->WrapGeom(name, sidesite);
  return &tendon->path.back()->spec;
}


// wrap joint using tendon
mjsWrap* mjs_wrapJoint(mjsTendon* tendonspec, const char* name, double coef) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  if (!tendon->model) { return nullptr; }
  tendon->WrapJoint(name, coef);
  return &tendon->path.back()->spec;
}


// wrap pulley using tendon
mjsWrap* mjs_wrapPulley(mjsTendon* tendonspec, double divisor) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  if (!tendon->model) { return nullptr; }
  tendon->WrapPulley(divisor);
  return &tendon->path.back()->spec;
}


// add actuator to model
mjsActuator* mjs_addActuator(mjSpec* s, const mjsDefault* defspec) {
  mjCActuator* actuator = static_cast<mjCModel*>(s->element)->AddActuator(UnwrapDefault(defspec));
  return &actuator->spec;
}


// add sensor to model
mjsSensor* mjs_addSensor(mjSpec* s) {
  mjCModel*  modelC = static_cast<mjCModel*>(s->element);
  mjCSensor* sensor = modelC->AddSensor();
  return &sensor->spec;
}


// add numeric to model
mjsNumeric* mjs_addNumeric(mjSpec* s) {
  mjCModel*   modelC  = static_cast<mjCModel*>(s->element);
  mjCNumeric* numeric = modelC->AddNumeric();
  return &numeric->spec;
}


// add text to model
mjsText* mjs_addText(mjSpec* s) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCText*  text   = modelC->AddText();
  return &text->spec;
}


// add tuple to model
mjsTuple* mjs_addTuple(mjSpec* s) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCTuple* tuple  = modelC->AddTuple();
  return &tuple->spec;
}


// add keyframe to model
mjsKey* mjs_addKey(mjSpec* s) {
  mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCKey*   key    = modelC->AddKey();
  return &key->spec;
}


// add plugin to model
mjsPlugin* mjs_addPlugin(mjSpec* s) {
  mjCModel*  modelC    = static_cast<mjCModel*>(s->element);
  mjCPlugin* plugin    = modelC->AddPlugin();
  plugin->spec.element = static_cast<mjsElement*>(plugin);
  return &plugin->spec;
}


// add default to model
mjsDefault* mjs_addDefault(mjSpec* s, const char* classname, const mjsDefault* parent) {
  mjCModel* modelC  = static_cast<mjCModel*>(s->element);
  mjCDef*   parentC = parent ? static_cast<mjCDef*>(parent->element)
                             : static_cast<mjCModel*>(s->element)->Default();
  mjCDef*   def     = modelC->AddDefault(classname, parentC);
  if (def) {
    return &def->spec;
  } else {
    return nullptr;
  }
}


// a shortcut owns the control model and its activation layout: start them from the general defaults
static void SetControl(mjsActuator* actuator, mjtActuator type) {
  mjuu_zerovec(actuator->gainprm, mjNGAIN);
  mjuu_zerovec(actuator->biasprm, mjNBIAS);
  mjuu_zerovec(actuator->dynprm, mjNDYN);
  actuator->gainprm[0] = 1;
  actuator->dynprm[0]  = 1;
  actuator->gaintype   = mjGAIN_FIXED;
  actuator->biastype   = mjBIAS_NONE;
  actuator->dyntype    = mjDYN_NONE;
  actuator->ctrlspec   = 0;
  actuator->actdim     = -1;
  actuator->actearly   = 0;
  actuator->actlimited = mjLIMITED_AUTO;
  actuator->type       = type;
}


// set biasprm[2]; negative: regular damping, positive: dampratio
static const char* SetActuatorDamping(mjsActuator* actuator, double kv[1], double dampratio[1]) {
  if (kv && dampratio) { return "kv and dampratio cannot both be defined"; }
  if (kv) {
    if (*kv < 0) { return "kv cannot be negative"; }
    actuator->biasprm[2] = -(*kv);
  }
  if (dampratio) {
    if (*dampratio < 0) { return "dampratio cannot be negative"; }
    actuator->biasprm[2] = *dampratio;
  }
  return nullptr;
}


// set actuator to motor
const char* mjs_setToMotor(mjsActuator* actuator) {
  SetControl(actuator, mjACTUATOR_MOTOR);
  return "";
}


// set to position actuator
const char* mjs_setToPosition(mjsActuator* actuator,
                              double       kp,
                              double       kv[1],
                              double       dampratio[1],
                              double       timeconst[1],
                              double       inheritrange) {
  SetControl(actuator, mjACTUATOR_POSITION);
  actuator->gainprm[0] = kp;
  actuator->biasprm[1] = -kp;

  if (const char* err = SetActuatorDamping(actuator, kv, dampratio)) { return err; }
  if (timeconst) {
    if (*timeconst < 0) return "timeconst cannot be negative";
    actuator->dynprm[0] = *timeconst;
    actuator->dyntype   = *timeconst == 0 ? mjDYN_NONE : mjDYN_FILTEREXACT;
  }
  actuator->inheritrange = inheritrange;

  if (inheritrange > 0) {
    if (actuator->ctrlrange[0] || actuator->ctrlrange[1]) {
      return "ctrlrange and inheritrange cannot both be defined";
    }
  }

  actuator->ctrlspec = mjINPUT_POS;
  actuator->gaintype = mjGAIN_FIXED;
  actuator->biastype = mjBIAS_AFFINE;
  return "";
}


// Set to integrated velocity actuator.
const char* mjs_setToIntVelocity(mjsActuator* actuator,
                                 double       kp,
                                 double       kv[1],
                                 double       dampratio[1],
                                 double       timeconst[1],
                                 double       inheritrange) {
  // inheritrange sets actrange, not ctrlrange: skip the position range check
  const char* err = mjs_setToPosition(actuator, kp, kv, dampratio, timeconst, 0);
  if (err[0]) return err;
  actuator->ctrlspec     = mjINPUT_VEL;
  actuator->dyntype      = mjDYN_INTEGRATOR;
  actuator->type         = mjACTUATOR_INTVELOCITY;
  actuator->inheritrange = inheritrange;

  if (inheritrange > 0) {
    if (actuator->actrange[0] || actuator->actrange[1]) {
      return "actrange and inheritrange cannot both be defined";
    }
  }
  return "";
}


// Set to orientation actuator.
const char* mjs_setToOrientation(
    mjsActuator* actuator, double kp, double kv[1], double dampratio[1], int ctrlspec) {
  if (kv && dampratio) { return "kv and dampratio cannot both be defined"; }
  SetControl(actuator, mjACTUATOR_ORIENTATION);
  actuator->gainprm[0] = kp;
  actuator->biasprm[1] = -kp;
  if (const char* err = SetActuatorDamping(actuator, kv, dampratio)) { return err; }
  actuator->ctrlspec = ctrlspec;
  actuator->gaintype = mjGAIN_SO3;
  actuator->biastype = mjBIAS_SO3;
  actuator->dyntype  = mjDYN_NONE;
  return "";
}


// Set to PID actuator.
const char* mjs_setToPID(mjsActuator* actuator,
                         double       kp,
                         double       kv[1],
                         double       dampratio[1],
                         double       ki[1],
                         double       imax[1],
                         double       slewmax[1],
                         double       inheritrange,
                         int          ctrlspec) {
  if (kv && dampratio) { return "kv and dampratio cannot both be defined"; }
  SetControl(actuator, mjACTUATOR_PID);
  actuator->biasprm[1] = -kp;
  if (const char* err = SetActuatorDamping(actuator, kv, dampratio)) { return err; }

  // controller states: ki in gainprm[0], imax in dynprm[0], slewmax in dynprm[1]
  double ki_value   = ki ? *ki : 0;
  double slew_value = slewmax ? *slewmax : 0;
  if (slew_value < 0) return "slewmax cannot be negative";
  actuator->gainprm[0] = ki_value;
  actuator->dynprm[1]  = slew_value;
  actuator->dyntype    = (ki_value || slew_value) ? mjDYN_PID : mjDYN_NONE;
  actuator->dynprm[0]  = (ki_value && imax) ? *imax : 0;

  actuator->inheritrange = inheritrange;
  if (inheritrange > 0) {
    if (actuator->ctrlrange[0] || actuator->ctrlrange[1]) {
      return "posrange and inheritrange cannot both be defined";
    }
  }

  actuator->ctrlspec = ctrlspec;
  actuator->gaintype = mjGAIN_PID;
  actuator->biastype = mjBIAS_AFFINE;
  return "";
}


// Set to velocity actuator.
const char* mjs_setToVelocity(mjsActuator* actuator, double kv) {
  SetControl(actuator, mjACTUATOR_VELOCITY);
  actuator->gainprm[0] = kv;
  actuator->biasprm[2] = -kv;
  actuator->ctrlspec   = mjINPUT_VEL;
  actuator->biastype   = mjBIAS_AFFINE;
  return "";
}


// Set to damper actuator.
const char* mjs_setToDamper(mjsActuator* actuator, double kv) {
  SetControl(actuator, mjACTUATOR_DAMPER);
  actuator->gainprm[0]  = 0;
  actuator->gainprm[2]  = -kv;
  actuator->ctrllimited = mjLIMITED_TRUE;
  actuator->gaintype    = mjGAIN_AFFINE;

  if (kv < 0) { return "damping coefficient cannot be negative"; }
  if (actuator->ctrlrange[0] < 0 || actuator->ctrlrange[1] < 0) {
    return "damper control range cannot be negative";
  }
  return "";
}


// Set to cylinder actuator.
const char* mjs_setToCylinder(
    mjsActuator* actuator, double timeconst, double bias, double area, double diameter) {
  SetControl(actuator, mjACTUATOR_CYLINDER);
  actuator->dynprm[0]  = timeconst;
  actuator->biasprm[0] = bias;
  actuator->gainprm[0] = area;
  if (diameter >= 0) { actuator->gainprm[0] = mjPI / 4 * diameter * diameter; }
  actuator->ctrlspec = mjINPUT_PRESSURE;
  actuator->dyntype  = mjDYN_FILTER;
  actuator->biastype = mjBIAS_AFFINE;
  return "";
}


// Set to muscle actuator.
const char* mjs_setToMuscle(mjsActuator* actuator,
                            double       timeconst[2],
                            double       tausmooth,
                            double       range[2],
                            double       force,
                            double       scale,
                            double       lmin,
                            double       lmax,
                            double       vmax,
                            double       fpmax,
                            double       fvmax) {
  SetControl(actuator, mjACTUATOR_MUSCLE);

  // muscle defaults
  actuator->dynprm[0]  = 0.01;  // tau act
  actuator->dynprm[1]  = 0.04;  // tau deact
  actuator->gainprm[0] = 0.75;  // range[0]
  actuator->gainprm[1] = 1.05;  // range[1]
  actuator->gainprm[2] = -1;    // force
  actuator->gainprm[3] = 200;   // scale
  actuator->gainprm[4] = 0.5;   // lmin
  actuator->gainprm[5] = 1.6;   // lmax
  actuator->gainprm[6] = 1.5;   // vmax
  actuator->gainprm[7] = 1.3;   // fpmax
  actuator->gainprm[8] = 1.2;   // fvmax

  if (tausmooth < 0) { return "muscle tausmooth cannot be negative"; }

  actuator->dynprm[2] = tausmooth;
  if (timeconst) {
    if (timeconst[0] >= 0) actuator->dynprm[0] = timeconst[0];
    if (timeconst[1] >= 0) actuator->dynprm[1] = timeconst[1];
  }
  if (range) {
    if (range[0] >= 0) actuator->gainprm[0] = range[0];
    if (range[1] >= 0) actuator->gainprm[1] = range[1];
  }
  if (force >= 0) actuator->gainprm[2] = force;
  if (scale >= 0) actuator->gainprm[3] = scale;
  if (lmin >= 0) actuator->gainprm[4] = lmin;
  if (lmax >= 0) actuator->gainprm[5] = lmax;
  if (vmax >= 0) actuator->gainprm[6] = vmax;
  if (fpmax >= 0) actuator->gainprm[7] = fpmax;
  if (fvmax >= 0) actuator->gainprm[8] = fvmax;

  // biasprm = gainprm
  for (int n = 0; n < 9; n++) { actuator->biasprm[n] = actuator->gainprm[n]; }

  actuator->dyntype  = mjDYN_MUSCLE;
  actuator->gaintype = mjGAIN_MUSCLE;
  actuator->biastype = mjBIAS_MUSCLE;
  return "";
}


// Set to adhesion actuator.
const char* mjs_setToAdhesion(mjsActuator* actuator, double gain) {
  SetControl(actuator, mjACTUATOR_ADHESION);
  actuator->gainprm[0]  = gain;
  actuator->ctrllimited = mjLIMITED_TRUE;

  if (gain < 0) return "adhesion gain cannot be negative";
  if (actuator->ctrlrange[0] < 0 || actuator->ctrlrange[1] < 0)
    return "adhesion control range cannot be negative";
  return "";
}


// set to DC motor actuator
const char* mjs_setToDCMotor(mjsActuator* actuator,
                             double       motorconst[2],
                             double       resistance,
                             double       nominal[3],
                             double       saturation[3],
                             double       inductance[2],
                             double       cogging[3],
                             double       controller[6],
                             double       thermal[6],
                             double       lugre[5],
                             int          ctrlspec,
                             double       ironsat) {
  double R      = resistance;                      // electrical resistance
  double Kt     = motorconst ? motorconst[0] : 0;  // torque constant
  double Ke     = motorconst ? motorconst[1] : 0;  // back-EMF constant
  double vn     = nominal ? nominal[0] : 0;        // nominal voltage
  double tau0   = nominal ? nominal[1] : 0;        // stall torque
  double omega0 = nominal ? nominal[2] : 0;        // no-load speed

  if (Kt < 0 || Ke < 0) return "DC motor: motor constants must be non-negative";
  if (!std::isfinite(ironsat) || ironsat < 0) return "DC motor: ironsat must be non-negative";

  // derive Ke from nominal: omega0 = vn*Ke / (Ke^2 + R*B)
  if (vn > 0 && Ke <= 0 && omega0 > 0) {
    // viscous damping (linear)
    double B = actuator->damping[0];

    if (B > 0 && R > 0) {
      // R known: solve quadratic Ke^2*omega0 - Ke*vn + R*B*omega0 = 0
      double disc = vn * vn - 4 * R * B * omega0 * omega0;
      Ke          = disc > 0 ? (vn + sqrt(disc)) / (2 * omega0) : vn / omega0;
    } else if (B > 0 && tau0 > 0) {
      // R from nominal (tau0 = Ke*vn/R, so R = Ke*vn/tau0)
      // substituting into omega0 = vn*Ke/(Ke^2 + R*B):
      //   omega0 = vn/(Ke + vn*B/tau0)  =>  Ke = vn/omega0 - vn*B/tau0
      double Ke_exact = vn / omega0 - vn * B / tau0;
      Ke              = Ke_exact > 0 ? Ke_exact : vn / omega0;
    } else {
      // B = 0 or insufficient data for B-correction: omega0 = vn*Ke/Ke^2 = vn/Ke
      Ke = vn / omega0;
    }
  }

  // resolve effective motor constant K from [Kt, Ke]
  double K = (Kt > 0 && Ke > 0) ? sqrt(Kt * Ke) : (Kt > 0) ? Kt : Ke;

  // derive R from nominal: tau0 = K*vn/R
  if (R == 0 && vn > 0 && tau0 > 0 && K > 0) { R = K * vn / tau0; }

  // K = 0 decouples the electrical branch of a passive motor
  if (K <= 0 && ctrlspec != mjINPUT_NONE) return "DC motor: motor constant K must be positive";
  if (R <= 0) return "DC motor: resistance R must be positive";

  // set types
  SetControl(actuator, mjACTUATOR_DCMOTOR);
  actuator->dyntype  = mjDYN_DCMOTOR;
  actuator->gaintype = mjGAIN_DCMOTOR;
  actuator->biastype = mjBIAS_DCMOTOR;

  // gainprm: [R, K, alpha, T0]
  actuator->gainprm[0] = R;
  actuator->gainprm[1] = K;

  // controller parameters: gainprm[4:6] for kp, ki, kd
  actuator->gainprm[4] = controller ? controller[0] : 0;  // kp
  actuator->gainprm[5] = controller ? controller[1] : 0;  // ki
  actuator->gainprm[6] = controller ? controller[2] : 0;  // kd

  // controller parameters: dynprm[7,8] for slewmax, Imax
  actuator->dynprm[7] = controller ? controller[3] : 0;  // slewmax
  actuator->dynprm[8] = controller ? controller[4] : 0;  // Imax

  // controller parameters: gainprm[7] for v_max
  if (controller && controller[5] > 0) {
    actuator->gainprm[7] = controller[5];  // v_max
  }

  // saturation -> forcerange
  if (saturation && (saturation[0] > 0 || saturation[1] > 0)) {
    double tau_max = saturation[0];
    if (tau_max == 0 && saturation[1] > 0) {
      if (K <= 0) return "DC motor: current limit requires a positive motor constant";
      tau_max = K * saturation[1];  // tau_max = K * i_max
      if (ironsat > 0) { tau_max = ironsat * std::tanh(tau_max / ironsat); }
    }
    actuator->forcerange[0] = -tau_max;
    actuator->forcerange[1] = tau_max;
    actuator->forcelimited  = mjLIMITED_TRUE;
  }

  // saturation: [tau_max, i_max, (di/dt)_max]
  if (saturation && saturation[2] > 0) {
    actuator->dynprm[1] = saturation[2];  // (di/dt)_max
  }

  // cogging: [amplitude, periodicity, phase] -> biasprm[0:3]
  actuator->biasprm[0] = cogging ? cogging[0] : 0;  // amplitude
  actuator->biasprm[1] = cogging ? cogging[1] : 0;  // periodicity
  actuator->biasprm[2] = cogging ? cogging[2] : 0;  // phase

  // count activation variables: slot order is slew, integral, temperature, bristle, current
  int actdim = 0;

  // inductance: [L, te]
  if (inductance && inductance[0] < 0) return "DC motor: inductance must be non-negative";
  if (inductance && inductance[1] < 0)
    return "DC motor: electrical time constant must be non-negative";
  double te =
      (inductance && inductance[0] > 0) ? inductance[0] / R : (inductance ? inductance[1] : 0);
  actuator->dynprm[0] = te;
  if (te > 0) { actdim++; }

  // controller states: slew rate limiting
  if (controller && controller[3] > 0) {  // slewmax
    actdim++;
  }

  // controller states: integral
  if (controller && controller[1] > 0) {  // ki
    actdim++;
  }

  // thermal -> temperature activation
  if (thermal && (thermal[0] > 0 || thermal[1] > 0 || thermal[2] > 0)) {
    double RT    = thermal[0];  // thermal resistance
    double C     = thermal[1];  // thermal capacitance
    double tth   = thermal[2];  // thermal time constant
    double alpha = thermal[3];  // temperature coefficient
    double T0    = thermal[4];  // reference temperature
    double Ta    = thermal[5];  // ambient temperature

    // any two of RT, C, tth; tth takes precedence over C
    if (tth > 0 && RT > 0) {
      C = tth / RT;
    } else if (tth > 0 && C > 0 && RT == 0) {
      RT = tth / C;
    } else if (tth == 0 && RT > 0 && C > 0) {
      tth = RT * C;
    }

    if (RT <= 0) return "DC motor: thermal resistance must be positive";
    if (C <= 0) return "DC motor: thermal capacitance must be positive";

    actuator->dynprm[2]  = RT;
    actuator->dynprm[3]  = C;
    actuator->dynprm[4]  = Ta;
    actuator->gainprm[2] = alpha;
    actuator->gainprm[3] = T0;
    actdim++;
  }

  // lugre: {stiffness, damping, coulomb, static, stribeck}
  if (lugre && lugre[0] > 0) {
    actuator->dynprm[5]  = lugre[0];  // stiffness -> sigma0
    actuator->dynprm[6]  = lugre[1];  // damping   -> sigma1
    actuator->biasprm[3] = lugre[2];  // coulomb   -> tau_c
    actuator->biasprm[4] = lugre[3];  // static    -> tau_s
    actuator->biasprm[5] = lugre[4];  // stribeck  -> omega_s
    actdim++;
  }

  // set magnetic saturation, input mode, and activation dimension
  actuator->gainprm[8] = ironsat;  // magnetic saturation torque (0: disabled; gainprm[9] reserved)
  actuator->ctrlspec   = ctrlspec;
  actuator->actdim     = actdim;

  // enforce actlimited = 0; homogeneous bounds are invalid across DC motor states
  actuator->actlimited = mjLIMITED_FALSE;

  // DC motor always uses actearly
  actuator->actearly = 1;

  return "";
}


// get spec from element
mjSpec* mjs_getSpec(const mjsElement* element) {
  if (!element) { return nullptr; }
  if (element->elemtype == mjOBJ_MODEL) {
    return &const_cast<mjCModel*>(static_cast<const mjCModel*>(element))->spec;
  }
  mjCModel* model = element->elemtype == mjOBJ_DEFAULT
                        ? static_cast<const mjCDef*>(element)->model.get()
                        : static_cast<const mjCBase*>(element)->model.get();
  return model ? &model->spec : nullptr;
}


// get spec that originally defined an element
// contrary to mjs_getSpec, this does not change after attachment
mjSpec* mjs_getOriginSpec(const mjsElement* element) {
  const mjCBase* base = AsBase(element);
  if (!base || !base->model) { return nullptr; }
  return base->model->FindSpec(base->compiler);
}


// get compiler options that apply to an element
mjsCompiler* mjs_getCompiler(const mjsElement* element) {
  const mjCBase* base = AsBase(element);
  return (base && base->model) ? base->compiler : nullptr;
}


// find spec (model asset) by name
mjSpec* mjs_findSpec(const mjSpec* s, const char* name) {
  const mjCModel* model = static_cast<mjCModel*>(s->element);
  return model->FindSpec(name);
}


// get default
mjsDefault* mjs_getDefault(const mjsElement* element) {
  const mjCBase* base = AsBase(element);
  if (!base || !base->model) { return nullptr; }
  auto it = base->model->def_map.find(base->classname);
  return (it != base->model->def_map.end()) ? &it->second->spec : nullptr;
}


// Find default with given name in model.
mjsDefault* mjs_findDefault(const mjSpec* s, const char* classname) {
  const mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCDef*         cdef   = modelC->FindDefault(classname);
  return cdef ? &cdef->spec : nullptr;
}


// get default[0] from model
mjsDefault* mjs_getSpecDefault(const mjSpec* s) {
  const mjCModel* modelC = static_cast<mjCModel*>(s->element);
  mjCDef*         def    = modelC->Default();
  return def ? &def->spec : nullptr;
}


// find body in model by name
mjsBody* mjs_findBody(const mjSpec* s, const char* name) {
  mjsElement* body = mjs_findElement(s, mjOBJ_BODY, name);
  return body ? &(static_cast<mjCBody*>(body)->spec) : nullptr;
}


// return true for element types living in the kinematic body tree
static bool IsTreeObject(mjtObj type) {
  switch (type) {
    case mjOBJ_BODY:
    case mjOBJ_FRAME:
    case mjOBJ_JOINT:
    case mjOBJ_GEOM:
    case mjOBJ_SITE:
    case mjOBJ_CAMERA:
    case mjOBJ_LIGHT:
      return true;
    default:
      return false;
  }
}


// find element in spec by name
mjsElement* mjs_findElement(const mjSpec* s, mjtObj type, const char* name) {
  mjCModel* model = static_cast<mjCModel*>(s->element);

  // fast lookup in the maps from names to positions; they describe the lists as they were last
  // processed, so an element added, removed or moved since then is searched for instead
  if (model->IsCompiled() && type != mjOBJ_FRAME) {
    try {
      mjCBase* found = model->FindObject(type, std::string(name));
      if (found && found->name == name) { return found; }
    } catch (mjCError&) {
      // a position which is out of range
    }
  }

  if (IsTreeObject(type)) {
    return model->FindTree(model->GetWorld(), type, name);  // recursive search
  }
  return model->SearchObject(type, name);
}


// find child of a body by name
mjsBody* mjs_findChild(const mjsBody* bodyspec, const char* name) {
  const mjCBody* body  = static_cast<mjCBody*>(bodyspec->element);
  mjCBase*       child = body->FindObject(mjOBJ_BODY, std::string(name));
  return child ? &(static_cast<mjCBody*>(child)->spec) : nullptr;
}


// get parent body
mjsBody* mjs_getParent(const mjsElement* element) {
  if (!IsTreeObject(element->elemtype)) { return nullptr; }
  mjCBody* parent = static_cast<mjCBody*>(static_cast<const mjCBase*>(element)->GetParent());
  return parent ? &parent->spec : nullptr;
}


// get parent frame
mjsFrame* mjs_getFrame(const mjsElement* element) {
  if (!IsTreeObject(element->elemtype)) { return nullptr; }
  const mjCBase* base = static_cast<const mjCBase*>(element);
  return base->frame ? &(base->frame->spec) : nullptr;
}


// find frame by name
mjsFrame* mjs_findFrame(const mjSpec* s, const char* name) {
  mjsElement* frame = mjs_findElement(s, mjOBJ_FRAME, name);
  return frame ? &(static_cast<mjCFrame*>(frame)->spec) : nullptr;
}


// set frame
int mjs_setFrame(mjsElement* dest, mjsFrame* frame) {
  mjCBase* baseC = AsBase(dest);
  if (!frame || !baseC) { return -1; }
  mjCFrame* frameC = static_cast<mjCFrame*>(frame->element);
  if (!baseC->model || !frameC->model) { return -1; }
  try {
    baseC->SetFrame(frameC);
    return 0;
  } catch (mjCError& e) {
    baseC->model->SetError(e);
    return -1;
  }
}


// Resolve alternative orientations.
const char* mjs_resolveOrientation(double                quat[4],
                                   mjtByte               degree,
                                   const char*           sequence,
                                   const mjsOrientation* orientation) {
  return ResolveOrientation(quat, degree, sequence, *orientation);
}


// fuse the static bodies of the spec with their parents
int mjs_fuseStatic(mjSpec* s, const mjVFS* vfs) {
  return RunOnUnattachedModel(s,
                              "Cannot fuse the static bodies of an attached mjSpec.",
                              [&](mjCModel* model) { return model->FuseStatic(vfs); });
}


// discard the visual elements of the spec
int mjs_discardVisual(mjSpec* s, const mjVFS* vfs) {
  return RunOnUnattachedModel(s,
                              "Cannot discard the visual elements of an attached mjSpec.",
                              [&](mjCModel* model) { return model->DiscardVisual(vfs); });
}


// merge the duplicate textures and meshes of the spec
int mjs_dedupAssets(mjSpec* s) {
  return RunOnUnattachedModel(s,
                              "Cannot merge the assets of an attached mjSpec.",
                              [](mjCModel* model) { return model->DedupAssets(); });
}


// make the inertial which compilation infers for a body part of the spec
int mjs_adoptInertial(mjsBody* bodyspec, const mjVFS* vfs) {
  mjCBody*  body  = static_cast<mjCBody*>(bodyspec->element);
  mjCModel* model = body->model;
  if (!model) { return -1; }
  try {
    if (!body->GetParent()) { throw mjCError(body, "the world body has no inertial"); }
    int inertiafromgeom = mjs_getCompiler(bodyspec->element)->inertiafromgeom;
    if (inertiafromgeom == mjINERTIAFROMGEOM_TRUE) {
      throw mjCError(body,
                     "an inertial cannot be adopted when inertiafromgeom is 'true', which infers "
                     "the inertia of every body from its geoms");
    }

    // nothing is inferred for this body
    if (inertiafromgeom == mjINERTIAFROMGEOM_FALSE || mjuu_defined(bodyspec->ipos[0])) { return 0; }

    if (!model->Resolve(vfs)) { return -1; }
    body->AdoptInertial();
    return 0;
  } catch (mjCError& e) {
    model->SetError(e);
    return -1;
  }
}


// transform body into a frame
mjsFrame* mjs_bodyToFrame(mjsBody** body) {
  mjCBody* bodyC = static_cast<mjCBody*>((*body)->element);
  if (!bodyC->model) { return nullptr; }
  try {
    // store keyframes before ToFrame moves children or detaches bodyC, so joint
    // order stays intact and an invalid keyframe fails without leaking bodyC
    if (bodyC->GetParent()) { bodyC->model->StoreKeyframes(bodyC->model); }
    mjCFrame* frameC  = bodyC->ToFrame();
    *bodyC->model    -= (*body)->element;
    *body             = nullptr;
    return &frameC->spec;
  } catch (mjCError& e) {
    if (bodyC->model) { bodyC->model->SetError(e); }
    return nullptr;
  }
}

// set user payload
void mjs_setUserValue(mjsElement* element, const char* key, const void* data) {
  mjs_setUserValueWithCleanup(element, key, data, nullptr);
}

// set user payload
void mjs_setUserValueWithCleanup(mjsElement* element,
                                 const char* key,
                                 const void* data,
                                 void (*cleanup)(const void*)) {
  if (mjCBase* baseC = AsBase(element)) { baseC->SetUserValue(key, data, cleanup); }
}

// return user payload or NULL if none found
const void* mjs_getUserValue(mjsElement* element, const char* key) {
  mjCBase* baseC = AsBase(element);
  return baseC ? baseC->GetUserValue(key) : nullptr;
}


// delete user payload
void mjs_deleteUserValue(mjsElement* element, const char* key) {
  if (mjCBase* baseC = AsBase(element)) { baseC->DeleteUserValue(key); }
}


// return sensor dimension
int mjs_sensorDim(const mjsSensor* sensor) {
  switch (sensor->type) {
    case mjSENS_TOUCH:
    case mjSENS_JOINTPOS:
    case mjSENS_JOINTVEL:
    case mjSENS_TENDONPOS:
    case mjSENS_TENDONVEL:
    case mjSENS_ACTUATORPOS:
    case mjSENS_ACTUATORVEL:
    case mjSENS_ACTUATORFRC:
    case mjSENS_JOINTACTFRC:
    case mjSENS_TENDONACTFRC:
    case mjSENS_JOINTLIMITPOS:
    case mjSENS_JOINTLIMITVEL:
    case mjSENS_JOINTLIMITFRC:
    case mjSENS_TENDONLIMITPOS:
    case mjSENS_TENDONLIMITVEL:
    case mjSENS_TENDONLIMITFRC:
    case mjSENS_GEOMDIST:
    case mjSENS_INSIDESITE:
    case mjSENS_E_POTENTIAL:
    case mjSENS_E_KINETIC:
    case mjSENS_CLOCK:
      return 1;

    case mjSENS_CAMPROJECTION:
      return 2;

    case mjSENS_ACCELEROMETER:
    case mjSENS_VELOCIMETER:
    case mjSENS_GYRO:
    case mjSENS_FORCE:
    case mjSENS_TORQUE:
    case mjSENS_MAGNETOMETER:
    case mjSENS_BALLANGVEL:
    case mjSENS_FRAMEPOS:
    case mjSENS_FRAMEXAXIS:
    case mjSENS_FRAMEYAXIS:
    case mjSENS_FRAMEZAXIS:
    case mjSENS_FRAMELINVEL:
    case mjSENS_FRAMEANGVEL:
    case mjSENS_FRAMELINACC:
    case mjSENS_FRAMEANGACC:
    case mjSENS_SUBTREECOM:
    case mjSENS_SUBTREELINVEL:
    case mjSENS_SUBTREEANGMOM:
    case mjSENS_GEOMNORMAL:
      return 3;

    case mjSENS_GEOMFROMTO:
      return 6;

    case mjSENS_BALLQUAT:
    case mjSENS_FRAMEQUAT:
      return 4;

    case mjSENS_CONTACT:
      return sensor->intprm[2] * mju_condataSize(sensor->intprm[0]);

    case mjSENS_TACTILE:
      return 3 * static_cast<const mjCMesh*>(static_cast<mjCSensor*>(sensor->element)->get_obj())
                     ->nvert();

    case mjSENS_RANGEFINDER: {
      int size     = mju_raydataSize(sensor->intprm[0]);
      int num_rays = 1;
      if (sensor->objtype == mjOBJ_CAMERA) {
        const mjCCamera* camera =
            static_cast<const mjCCamera*>(static_cast<mjCSensor*>(sensor->element)->get_obj());
        num_rays = camera->spec.resolution[0] * camera->spec.resolution[1];
      }
      return size * num_rays;
    }

    case mjSENS_USER:
      return sensor->dim;

    case mjSENS_PLUGIN:
      return 0;  // to be filled in by plugin
  }
  return -1;
}


// get id
int mjs_getId(const mjsElement* element) {
  const mjCBase* base = AsBase(element);
  return base ? base->id : -1;
}


// set default
void mjs_setDefault(mjsElement* element, const mjsDefault* defspec) {
  if (mjCBase* baseC = AsBase(element)) {
    baseC->classname = static_cast<mjCDef*>(defspec->element)->name;
  }
}


// return first child of selected type
mjsElement* mjs_firstChild(const mjsBody* body, mjtObj type, int recurse) {
  const mjCBody* bodyC = static_cast<const mjCBody*>(body->element);
  try {
    return bodyC->NextChild(NULL, type, recurse);
  } catch (mjCError& e) {
    if (bodyC->model) { bodyC->model->SetError(e); }
    return nullptr;
  }
}


// return body's next child; return NULL if child is last
mjsElement* mjs_nextChild(const mjsBody* body, const mjsElement* child, int recurse) {
  const mjCBody* bodyC = static_cast<const mjCBody*>(body->element);
  try {
    return bodyC->NextChild(child, child->elemtype, recurse);
  } catch (mjCError& e) {
    if (bodyC->model) { bodyC->model->SetError(e); }
    return nullptr;
  }
}


// return spec's first element of selected type
mjsElement* mjs_firstElement(const mjSpec* s, mjtObj type) {
  const mjCModel* modelC = static_cast<mjCModel*>(s->element);
  return modelC->NextObject(NULL, type);
}


// return spec's next element; return NULL if element is last
mjsElement* mjs_nextElement(const mjSpec* s, const mjsElement* element) {
  const mjCModel* modelC = static_cast<mjCModel*>(s->element);
  return modelC->NextObject(element);
}


// get wrapped element in tendon path
mjsElement* mjs_getWrapTarget(const mjsWrap* wrap) {
  const mjCWrap* cwrap = static_cast<const mjCWrap*>(wrap->element);
  mjtObj         type  = mjOBJ_UNKNOWN;
  switch (cwrap->Type()) {
    case mjWRAP_SPHERE:
    case mjWRAP_CYLINDER:
    case mjWRAP_SPOOL:
      type = mjOBJ_GEOM;
      break;
    case mjWRAP_SITE:
      type = mjOBJ_SITE;
      break;
    case mjWRAP_JOINT:
      type = mjOBJ_JOINT;
      break;
    case mjWRAP_PULLEY:
      // Pulleys have no target.
      return nullptr;
    default:
      return nullptr;
  }
  const mjSpec* spec = mjs_getSpec(wrap->element);
  if (!spec) { return nullptr; }
  return mjs_findElement(spec, type, cwrap->name.c_str());
}


// get side site of mjsWrap wrapping a geom
mjsSite* mjs_getWrapSideSite(const mjsWrap* wrap) {
  const mjCWrap* cwrap = static_cast<const mjCWrap*>(wrap->element);
  // only sphere and cylinder (geoms) have side sites
  if ((cwrap->Type() != mjWRAP_SPHERE && cwrap->Type() != mjWRAP_CYLINDER) ||
      cwrap->sidesite.empty()) {
    return nullptr;
  }

  const mjSpec* spec = mjs_getSpec(wrap->element);
  if (!spec) { return nullptr; }
  mjsElement* site = mjs_findElement(spec, mjOBJ_SITE, cwrap->sidesite.c_str());
  if (site == nullptr) {
    mju_warning("Could not find side site %s for wrap %s in spec",
                cwrap->sidesite.c_str(),
                cwrap->name.c_str());
    return nullptr;
  }
  return mjs_asSite(site);
}


// get divisor of mjsWrap wrapping a pulley
double mjs_getWrapDivisor(const mjsWrap* wrap) {
  const mjCWrap* cwrap = static_cast<const mjCWrap*>(wrap->element);
  if (cwrap->Type() != mjWRAP_PULLEY) {
    mju_warning("Querying divisor attribute of non-pulley wrap: %s", cwrap->name.c_str());
    return 1.0;
  }
  return cwrap->prm;
}


// get coefficient of mjsWrap wrapping a joint
double mjs_getWrapCoef(const mjsWrap* wrap) {
  const mjCWrap* cwrap = static_cast<const mjCWrap*>(wrap->element);
  if (cwrap->Type() != mjWRAP_JOINT) {
    mju_warning("Querying coef attribute of non-joint wrap: %s", cwrap->name.c_str());
    return 1.0;
  }
  return cwrap->prm;
}


// downcast mjsElement to its spec struct when the type tag matches
template <typename CType, mjtObj ObjType>
static auto* AsElement(mjsElement* element) {
  if (element && element->elemtype == ObjType) { return &(static_cast<CType*>(element)->spec); }
  return static_cast<decltype(&(static_cast<CType*>(element)->spec))>(nullptr);
}


// return body given mjsElement
mjsBody* mjs_asBody(mjsElement* element) {
  return AsElement<mjCBody, mjOBJ_BODY>(element);
}


// return geom given mjsElement
mjsGeom* mjs_asGeom(mjsElement* element) {
  return AsElement<mjCGeom, mjOBJ_GEOM>(element);
}


// return joint given mjsElement
mjsJoint* mjs_asJoint(mjsElement* element) {
  return AsElement<mjCJoint, mjOBJ_JOINT>(element);
}


// Return site given mjsElement
mjsSite* mjs_asSite(mjsElement* element) {
  return AsElement<mjCSite, mjOBJ_SITE>(element);
}


// return camera given mjsElement
mjsCamera* mjs_asCamera(mjsElement* element) {
  return AsElement<mjCCamera, mjOBJ_CAMERA>(element);
}


// return light given mjsElement
mjsLight* mjs_asLight(mjsElement* element) {
  return AsElement<mjCLight, mjOBJ_LIGHT>(element);
}


// return frame given mjsElement
mjsFrame* mjs_asFrame(mjsElement* element) {
  return AsElement<mjCFrame, mjOBJ_FRAME>(element);
}


// return actuator given mjsElement
mjsActuator* mjs_asActuator(mjsElement* element) {
  return AsElement<mjCActuator, mjOBJ_ACTUATOR>(element);
}


// return sensor given mjsElement
mjsSensor* mjs_asSensor(mjsElement* element) {
  return AsElement<mjCSensor, mjOBJ_SENSOR>(element);
}


// return flex given mjsElement
mjsFlex* mjs_asFlex(mjsElement* element) {
  return AsElement<mjCFlex, mjOBJ_FLEX>(element);
}


// return pair given mjsElement
mjsPair* mjs_asPair(mjsElement* element) {
  return AsElement<mjCPair, mjOBJ_PAIR>(element);
}


// return equality given mjsElement
mjsEquality* mjs_asEquality(mjsElement* element) {
  return AsElement<mjCEquality, mjOBJ_EQUALITY>(element);
}


// return exclude given mjsElement
mjsExclude* mjs_asExclude(mjsElement* element) {
  return AsElement<mjCBodyPair, mjOBJ_EXCLUDE>(element);
}


// return tendon given mjsElement
mjsTendon* mjs_asTendon(mjsElement* element) {
  return AsElement<mjCTendon, mjOBJ_TENDON>(element);
}


// return numeric given mjsElement
mjsNumeric* mjs_asNumeric(mjsElement* element) {
  return AsElement<mjCNumeric, mjOBJ_NUMERIC>(element);
}


// return text given mjsElement
mjsText* mjs_asText(mjsElement* element) {
  return AsElement<mjCText, mjOBJ_TEXT>(element);
}


// return tuple given mjsElement
mjsTuple* mjs_asTuple(mjsElement* element) {
  return AsElement<mjCTuple, mjOBJ_TUPLE>(element);
}


// return key given mjsElement
mjsKey* mjs_asKey(mjsElement* element) {
  return AsElement<mjCKey, mjOBJ_KEY>(element);
}


// return mesh given mjsElement
mjsMesh* mjs_asMesh(mjsElement* element) {
  return AsElement<mjCMesh, mjOBJ_MESH>(element);
}


// return hfield given mjsElement
mjsHField* mjs_asHField(mjsElement* element) {
  return AsElement<mjCHField, mjOBJ_HFIELD>(element);
}


// return skin given mjsElement
mjsSkin* mjs_asSkin(mjsElement* element) {
  return AsElement<mjCSkin, mjOBJ_SKIN>(element);
}


// return texture given mjsElement
mjsTexture* mjs_asTexture(mjsElement* element) {
  return AsElement<mjCTexture, mjOBJ_TEXTURE>(element);
}


// return material given mjsElement
mjsMaterial* mjs_asMaterial(mjsElement* element) {
  return AsElement<mjCMaterial, mjOBJ_MATERIAL>(element);
}


// return plugin given mjsElement
mjsPlugin* mjs_asPlugin(mjsElement* element) {
  return AsElement<mjCPlugin, mjOBJ_PLUGIN>(element);
}


// set element name
int mjs_setName(mjsElement* element, const char* name) {
  if (!element) { return -1; }
  if (element->elemtype == mjOBJ_MODEL) {
    static_cast<mjCModel*>(element)->SetError(
        mjCError(nullptr, "model spec cannot be renamed; set modelname instead"));
    return -1;
  }
  if (element->elemtype == mjOBJ_DEFAULT) {
    mjCDef*     def     = static_cast<mjCDef*>(element);
    mjCModel*   model   = def->model;
    std::string newname = std::string(name);
    if (newname == def->name) { return 0; }

    // the global default is looked up by name, it cannot be renamed
    if (def->id == 0) {
      model->SetError(mjCError(nullptr, "cannot rename the global default ('main')"));
      return -1;
    }

    // default names must be unique, as in mjs_addDefault
    if (model->FindDefault(newname)) {
      model->SetError(mjCError(nullptr, "repeated default name '%s'", newname.c_str()));
      return -1;
    }

    // rekey the class name map so that lookups by the new name find this default
    std::string oldname = def->name;
    auto it = model->def_map.find(oldname);
    if (it != model->def_map.end() && it->second == def) { model->def_map.erase(it); }
    def->name               = newname;
    model->def_map[newname] = def;

    // update the elements that refer to the default by name, so that they keep their class and
    // the saved XML can be loaded again; for bodies and frames this is the childclass
    auto rename_in = [&](mjtObj type) {
      for (mjsElement* e = model->NextObject(nullptr, type); e; e = model->NextObject(e, type)) {
        mjCBase* obj = static_cast<mjCBase*>(e);
        if (obj->classname == oldname) { obj->classname = newname; }
      }
    };
    for (int type = mjOBJ_UNKNOWN + 1; type < mjNOBJECT; type++) {
      rename_in(static_cast<mjtObj>(type));
    }
    rename_in(mjOBJ_FRAME);
    return 0;
  }
  mjCBase* baseC = static_cast<mjCBase*>(element);
  if (!baseC->model) { return -1; }
  try {
    baseC->model->CheckNameChange(element->elemtype, baseC->name, name);
  } catch (mjCError& e) {
    baseC->model->SetError(e);
    return -1;
  }
  baseC->name = std::string(name);
  return 0;
}


// replace vector contents with size elements from array
template <typename T>
static void AssignArray(std::vector<T>* dest, const T* array, int size) {
  if (size > 0) {
    dest->assign(array, array + size);
  } else {
    dest->clear();
  }
}


// copy buffer to destination buffer
void mjs_setBuffer(mjByteVec* dest, const void* array, int size) {
  AssignArray(dest, static_cast<const std::byte*>(array), size);
}


// set string
void mjs_setString(mjString* dest, const char* text) {
  std::string* str = static_cast<std::string*>(dest);
  *str             = std::string(text);
}


// Set specific entry in destination string vector.
mjtBool mjs_setInStringVec(mjStringVec* dest, int i, const char* text) {
  if (dest->size() <= i) {
    mju_error("Requested index in mjs_setInStringVec is out of bounds");
    return false;
  }
  dest->at(i) = std::string(text);
  return true;
}


// split text and copy into string array
void mjs_setStringVec(mjStringVec* dest, const char* text) {
  std::vector<std::string>* v = static_cast<std::vector<std::string>*>(dest);
  *v                          = StringToVector<std::string>(text);
}


// add text entry to destination string vector
void mjs_appendString(mjStringVec* dest, const char* text) {
  dest->push_back(std::string(text));
}


// copy int array to vector
void mjs_setInt(mjIntVec* dest, const int* array, int size) {
  AssignArray(dest, array, size);
}


// append int array to vector of arrays
void mjs_appendIntVec(mjIntVecVec* dest, const int* array, int size) {
  dest->push_back(std::vector<int>(array, array + size));
}


// copy float array to vector
void mjs_setFloat(mjFloatVec* dest, const float* array, int size) {
  AssignArray(dest, array, size);
}


// append float array to vector of arrays
void mjs_appendFloatVec(mjFloatVecVec* dest, const float* array, int size) {
  dest->push_back(std::vector<float>(array, array + size));
}


// copy double array to vector
void mjs_setDouble(mjDoubleVec* dest, const double* array, int size) {
  AssignArray(dest, array, size);
}


// get name
mjString* mjs_getName(mjsElement* element) {
  if (element && element->elemtype == mjOBJ_DEFAULT) {
    return &(static_cast<mjCDef*>(element)->name);
  }
  mjCBase* base = AsBase(element);
  return base ? &base->name : nullptr;
}


// get string
const char* mjs_getString(const mjString* source) {
  return source->c_str();
}


// get entry in string vector
const char* mjs_getInStringVec(const mjStringVec* source, int i) {
  if (i < 0 || static_cast<size_t>(i) >= source->size()) { return nullptr; }
  return (*source)[i].c_str();
}


// get double array
const double* mjs_getDouble(const mjDoubleVec* source, int* size) {
  if (size) { *size = source->size(); }
  return source->data();
}

// get number of elements a tendon wraps
int mjs_getWrapNum(const mjsTendon* tendonspec) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  return tendon->NumWraps();
}

// get i-th wrap element in tendon path
mjsWrap* mjs_getWrap(const mjsTendon* tendonspec, int i) {
  mjCTendon* tendon = static_cast<mjCTendon*>(tendonspec->element);
  if (i < 0 || i >= tendon->NumWraps()) {
    mju_error("Wrap index out of range (0, %d)", tendon->NumWraps());
  }
  return &const_cast<mjCWrap*>(tendon->GetWrap(i))->spec;
}

// set plugin attributes
void mjs_setPluginAttributes(mjsPlugin* plugin, void* attributes) {
  mjCPlugin* pluginC = static_cast<mjCPlugin*>(plugin->element);
  std::map<std::string, std::string, std::less<>>* config_attribs =
      reinterpret_cast<std::map<std::string, std::string, std::less<>>*>(attributes);
  pluginC->config_attribs = std::move(*config_attribs);
}


// get plugin attributes
const void* mjs_getPluginAttributes(const mjsPlugin* plugin) {
  mjCPlugin* pluginC = static_cast<mjCPlugin*>(plugin->element);
  return &pluginC->config_attribs;
}


// -------------------------- GLOBAL ASSET CACHE -------------------------------

static mjCCache* UpcastCache(mjCache* cache) {
  return cache ? reinterpret_cast<mjCCache*>(cache->impl_) : nullptr;
}


static const mjCCache* UpcastCache(const mjCache* cache) {
  return cache ? reinterpret_cast<const mjCCache*>(cache->impl_) : nullptr;
}


// get the capacity of the asset cache in bytes
size_t mj_getCacheCapacity(const mjCache* cache) {
  const mjCCache* ccache = UpcastCache(cache);
  return ccache ? ccache->Capacity() : 0;
}


// set the capacity of the asset cache in bytes (0 to disable)
size_t mj_setCacheCapacity(mjCache* cache, size_t size) {
  mjCCache* ccache = UpcastCache(cache);
  if (!ccache) { return 0; }
  ccache->SetCapacity(size);
  return ccache->Capacity();
}


// get the current size of the asset cache in bytes
size_t mj_getCacheSize(const mjCache* cache) {
  const mjCCache* ccache = UpcastCache(cache);
  return ccache ? ccache->Size() : 0;
}


// clear the asset cache
void mj_clearCache(mjCache* cache) {
  if (mjCCache* ccache = UpcastCache(cache)) { ccache->Reset(); }
}

// get the internal asset cache used by the compiler
mjCache* mj_getCache() {
  static mjCache cache_cwrapper = []() {
    mjCache c = {0};
    // mjCCache is not trivially destructible and so the global cache needs to
    // be allocated on the heap
    if constexpr (kGlobalCacheSize != 0) {
      static mjCCache* cache = new (std::nothrow) mjCCache(kGlobalCacheSize);
      c.impl_                = (cache && cache->Capacity() > 0) ? cache : nullptr;
    }
    return c;
  }();
  return &cache_cwrapper;
}


namespace {

struct AuthoredBit {
  uint64_t* mask = nullptr;
  uint64_t  bit  = 0;
};

// locate the authored tracking bitmask and bit matching field_ptr
AuthoredBit FindAuthoredBit(const void* elem_ptr, const void* field_ptr) {
  if (!elem_ptr || !field_ptr) { return {}; }
  mjsElement* el = const_cast<mjsElement*>(*reinterpret_cast<const mjsElement* const*>(elem_ptr));
  if (!el) { return {}; }

  // model-level sub-structs (compiler, option, visual)
  if (el->elemtype == mjOBJ_MODEL) {
    mjCModel* cel = static_cast<mjCModel*>(el);
    int       idx = 0;

#define MATCH_FIELD(FIELD_PATH, AUTHORED_MASK)                          \
  if (field_ptr == &FIELD_PATH) return {&(AUTHORED_MASK), 1ULL << idx}; \
  idx++;
#define MATCH_FIELD_VEC(FIELD_PATH, AUTHORED_MASK)                                                 \
  if (field_ptr == FIELD_PATH || field_ptr == &FIELD_PATH) return {&(AUTHORED_MASK), 1ULL << idx}; \
  idx++;

#define X(type, name, dim) MATCH_FIELD(cel->spec.compiler.name, cel->spec.compiler.authored)
#define XVEC(type, name, dim) MATCH_FIELD_VEC(cel->spec.compiler.name, cel->spec.compiler.authored)
    idx = 0;
    MJSCOMPILER_FIELDS
#undef X
#undef XVEC

#define X(type, name, dim) MATCH_FIELD(cel->spec.option.name, cel->spec.authored.option)
#define XVEC(type, name, dim) MATCH_FIELD_VEC(cel->spec.option.name, cel->spec.authored.option)
    idx = 0;
    MJOPTION_FIELDS
#undef X
#undef XVEC

#define X(type, name, dim) \
  MATCH_FIELD(cel->spec.visual.global.name, cel->spec.authored.visual_global)
    idx = 0;
    MJVISUAL_GLOBAL_FIELDS
#undef X

#define X(type, name, dim) \
  MATCH_FIELD(cel->spec.visual.quality.name, cel->spec.authored.visual_quality)
    idx = 0;
    MJVISUAL_QUALITY_FIELDS
#undef X

#define X(type, name, dim) \
  MATCH_FIELD(cel->spec.visual.headlight.name, cel->spec.authored.visual_headlight)
#define XVEC(type, name, dim) \
  MATCH_FIELD_VEC(cel->spec.visual.headlight.name, cel->spec.authored.visual_headlight)
    idx = 0;
    MJVISUAL_HEADLIGHT_FIELDS
#undef X
#undef XVEC

#define X(type, name, dim) MATCH_FIELD(cel->spec.visual.map.name, cel->spec.authored.visual_map)
    idx = 0;
    MJVISUAL_MAP_FIELDS
#undef X

#define X(type, name, dim) MATCH_FIELD(cel->spec.visual.scale.name, cel->spec.authored.visual_scale)
    idx = 0;
    MJVISUAL_SCALE_FIELDS
#undef X

#define XVEC(type, name, dim) \
  MATCH_FIELD_VEC(cel->spec.visual.rgba.name, cel->spec.authored.visual_rgba)
    idx = 0;
    MJVISUAL_RGBA_FIELDS
#undef XVEC

#undef MATCH_FIELD
#undef MATCH_FIELD_VEC
  }

  return {};
}

}  // namespace


// return 1 if a field was authored, 0 otherwise
int mjs_isAuthored(const void* elem_ptr, const void* field_ptr) {
  AuthoredBit loc = FindAuthoredBit(elem_ptr, field_ptr);
  return loc.mask ? (*loc.mask & loc.bit) != 0 : 0;
}


// record explicit authoring of an element's field
void mjs_setAuthored(const void* elem_ptr, const void* field_ptr, int authored) {
  AuthoredBit loc = FindAuthoredBit(elem_ptr, field_ptr);
  if (!loc.mask) { return; }
  if (authored) {
    *loc.mask |= loc.bit;
  } else {
    *loc.mask &= ~loc.bit;
  }
}


// increment reference count of element (for internal bindings use only)
void _mjPRIVATE_addRefElement(mjsElement* element) {
  if (!element) { return; }
  if (element->elemtype == mjOBJ_MODEL) {
    static_cast<mjCModel*>(element)->AddRef();
    return;
  }
  if (element->elemtype == mjOBJ_DEFAULT) {
    static_cast<mjCDef*>(element)->AddRef();
    return;
  }
  // embedded sub-elements inside mjCDef are by-value members that were never bound to a model
  mjCBase* base = static_cast<mjCBase*>(element);
  if (base->model.managed()) { base->AddRef(); }
}


// decrement reference count of element (for internal bindings use only)
void _mjPRIVATE_releaseElement(mjsElement* element) {
  if (!element) { return; }
  if (element->elemtype == mjOBJ_MODEL) {
    static_cast<mjCModel*>(element)->Release();
    return;
  }
  if (element->elemtype == mjOBJ_DEFAULT) {
    static_cast<mjCDef*>(element)->Release();
    return;
  }
  // embedded sub-elements inside mjCDef are by-value members that were never bound to a model
  mjCBase* base = static_cast<mjCBase*>(element);
  if (base->model.managed()) { base->Release(); }
}
