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

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <utility>
#include <vector>

#include <mujoco/mjplugin.h>
#include <mujoco/mjspec.h>
#include <mujoco/mujoco.h>
#include "cgltf.h"

namespace {

// limit on the vertices and on the faces of a file: nodes can share a mesh, so
// a small file can describe a huge one
constexpr std::size_t kMaxElements = 1 << 24;

// largest distance in bytes between two elements, from the glTF specification
constexpr std::size_t kMaxStride = 252;

// column-major 4x4 matrix
struct Transform {
  float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

Transform operator*(const Transform& a, const Transform& b) {
  Transform c;
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      float sum = 0;
      for (int i = 0; i < 4; i++) {
        sum += a.m[4 * i + row] * b.m[4 * col + i];
      }
      c.m[4 * col + row] = sum;
    }
  }
  return c;
}

// cofactors of the upper left 3x3 block, which transform normals; return the
// determinant of the block
float Cofactors(float res[9], const Transform& t) {
  const float *x = t.m, *y = t.m + 4, *z = t.m + 8;
  const float* column[3][2] = {{y, z}, {z, x}, {x, y}};
  for (int i = 0; i < 3; i++) {
    const float *a = column[i][0], *b = column[i][1];
    res[3 * i + 0] = a[1] * b[2] - a[2] * b[1];
    res[3 * i + 1] = a[2] * b[0] - a[0] * b[2];
    res[3 * i + 2] = a[0] * b[1] - a[1] * b[0];
  }
  return x[0] * res[0] + x[1] * res[1] + x[2] * res[2];
}

// reads all triangles of the default scene of a glTF file into one mesh
class GltfReader {
 public:
  GltfReader(const char* name, char* error, int error_sz)
      : name_(name), error_(error), error_sz_(error_sz) {}

  // read the file; return false and write the error on failure
  bool Read(const void* bytes, std::size_t size) {
    cgltf_options options = {};
    cgltf_data* parsed = nullptr;
    if (cgltf_parse(&options, bytes, size, &parsed) != cgltf_result_success) {
      return Fail("not a valid glTF 2.0 file");
    }
    std::unique_ptr<cgltf_data, decltype(&cgltf_free)> data(parsed, cgltf_free);
    return LoadBuffers(options, data.get()) && ReadScene(*data);
  }

  mjSpec* MakeSpec() const {
    mjSpec* spec = mj_makeSpec();
    mjsMesh* mesh = mjs_addMesh(spec, nullptr);
    mjs_setString(mesh->file, name_);
    mjs_setFloat(mesh->uservert, vert_.data(), vert_.size());
    mjs_setInt(mesh->userface, face_.data(), face_.size());
    if (!normal_.empty()) {
      mjs_setFloat(mesh->usernormal, normal_.data(), normal_.size());
      mjs_setInt(mesh->userfacenormal, face_.data(), face_.size());
    }
    if (!texcoord_.empty()) {
      mjs_setFloat(mesh->usertexcoord, texcoord_.data(), texcoord_.size());
      mjs_setInt(mesh->userfacetexcoord, face_.data(), face_.size());
    }
    return spec;
  }

 private:
  // write the error; return false
  bool Fail(const char* format, ...) {
    if (!error_ || error_sz_ <= 0) return false;
    char message[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    std::snprintf(error_, error_sz_,
                  "gltf_decoder: could not read glTF file '%s': %s", name_,
                  message);
    return false;
  }

  // load the buffers, which have to be inside the file
  bool LoadBuffers(const cgltf_options& options, cgltf_data* data) {
    for (std::size_t i = 0; i < data->buffers_count; i++) {
      const char* uri = data->buffers[i].uri;
      if (!uri) continue;
      if (std::strncmp(uri, "data:", 5) != 0) {
        return Fail(
            "buffer %zu is the external file '%.128s', but only embedded "
            "buffers are supported",
            i, uri);
      }

      // checked before memory is allocated for it
      if (data->buffers[i].size > std::strlen(uri)) {
        return Fail("buffer %zu is shorter than its size", i);
      }
    }
    if (cgltf_load_buffers(&options, data, nullptr) != cgltf_result_success) {
      return Fail("the buffers could not be loaded");
    }
    return true;
  }

  // read the nodes of the default scene, or all nodes if there is no scene
  bool ReadScene(const cgltf_data& data) {
    const cgltf_scene* scene = data.scene;
    if (!scene && data.scenes_count) scene = data.scenes;

    std::vector<std::pair<const cgltf_node*, Transform>> stack;
    if (scene) {
      for (std::size_t i = 0; i < scene->nodes_count; i++) {
        stack.push_back({scene->nodes[i], Transform()});
      }
    } else {
      for (std::size_t i = 0; i < data.nodes_count; i++) {
        if (!data.nodes[i].parent) {
          stack.push_back({&data.nodes[i], Transform()});
        }
      }
    }

    // cgltf has checked that a node has at most one parent and the nodes of a
    // scene none, so there is no cycle
    while (!stack.empty()) {
      auto [node, transform] = stack.back();
      stack.pop_back();
      Transform local;
      cgltf_node_transform_local(node, local.m);
      transform = transform * local;
      for (std::size_t i = 0; i < node->children_count; i++) {
        stack.push_back({node->children[i], transform});
      }
      if (node->mesh && !ReadNode(data, *node, transform)) return false;
    }

    if (face_.empty()) return Fail("there are no triangles");

    // a mesh has normals and texture coordinates for all vertices or for none;
    // the compiler makes missing normals
    if (normal_.size() != vert_.size()) normal_.clear();
    if (texcoord_.size() / 2 != vert_.size() / 3) {
      if (!texcoord_.empty()) {
        mju_warning(
            "gltf_decoder: some primitives in '%s' have no texture "
            "coordinates; discarding texture coordinates",
            name_);
      }
      texcoord_.clear();
    }
    return true;
  }

  bool ReadNode(const cgltf_data& data, const cgltf_node& node,
                const Transform& transform) {
    if (node.has_mesh_gpu_instancing) {
      return Fail("EXT_mesh_gpu_instancing is not supported");
    }
    std::size_t mesh = cgltf_mesh_index(&data, node.mesh);
    for (std::size_t i = 0; i < node.mesh->primitives_count; i++) {
      // the transform of a skinned mesh is that of its joints: use its stored
      // pose
      if (!ReadPrimitive(node.mesh->primitives[i], mesh,
                         node.skin ? Transform() : transform)) {
        return false;
      }
    }
    return true;
  }

  bool ReadPrimitive(const cgltf_primitive& primitive, std::size_t mesh,
                     const Transform& transform) {
    if (primitive.has_draco_mesh_compression) {
      return Fail("mesh %zu has Draco compression, which is not supported",
                  mesh);
    }
    if (primitive.type != cgltf_primitive_type_triangles) {
      return Fail(
          "mesh %zu has points, lines, strips or fans, but only triangles are "
          "supported",
          mesh);
    }

    // positions
    const cgltf_accessor* position =
        cgltf_find_accessor(&primitive, cgltf_attribute_type_position, 0);
    if (!position) return Fail("mesh %zu has no POSITION", mesh);
    std::size_t first = vert_.size() / 3;
    if (!Append(vert_, *position, cgltf_type_vec3, mesh, "POSITION")) {
      return false;
    }
    std::size_t nvert = vert_.size() / 3 - first;
    const float* m = transform.m;
    for (std::size_t i = first; i < first + nvert; i++) {
      float* v = &vert_[3 * i];
      float p[3] = {v[0], v[1], v[2]};
      for (int k = 0; k < 3; k++) {
        v[k] = m[k] * p[0] + m[4 + k] * p[1] + m[8 + k] * p[2] + m[12 + k];
      }
    }

    // normals: the cofactors keep them perpendicular to their face
    float cofactor[9];
    float det = Cofactors(cofactor, transform);
    float sign = det < 0 ? -1 : 1;
    const cgltf_accessor* normal =
        cgltf_find_accessor(&primitive, cgltf_attribute_type_normal, 0);
    if (normal && normal->count == nvert) {
      std::size_t adr = normal_.size();
      if (!Append(normal_, *normal, cgltf_type_vec3, mesh, "NORMAL")) {
        return false;
      }
      for (std::size_t i = adr; i < normal_.size(); i += 3) {
        float n[3] = {normal_[i], normal_[i + 1], normal_[i + 2]};
        for (int k = 0; k < 3; k++) {
          normal_[i + k] = sign * (cofactor[k] * n[0] + cofactor[3 + k] * n[1] +
                                   cofactor[6 + k] * n[2]);
        }
      }
    }

    // texture coordinates: like MuJoCo's, their origin is the upper left corner
    const cgltf_accessor* texcoord =
        cgltf_find_accessor(&primitive, cgltf_attribute_type_texcoord, 0);
    if (texcoord && texcoord->count == nvert &&
        !Append(texcoord_, *texcoord, cgltf_type_vec2, mesh, "TEXCOORD_0")) {
      return false;
    }

    return ReadFaces(primitive.indices, mesh, first, nvert, det < 0);
  }

  // read the faces of a primitive whose vertices begin at first
  bool ReadFaces(const cgltf_accessor* indices, std::size_t mesh,
                 std::size_t first, std::size_t nvert, bool mirrored) {
    if (indices) {
      if (!Check(*indices, cgltf_type_scalar, mesh, "indices")) return false;
      if (indices->component_type != cgltf_component_type_r_8u &&
          indices->component_type != cgltf_component_type_r_16u &&
          indices->component_type != cgltf_component_type_r_32u) {
        return Fail("indices of mesh %zu are not unsigned integers", mesh);
      }
    }

    std::size_t nindex = indices ? indices->count : nvert;
    if (nindex % 3) {
      return Fail("number of indices of mesh %zu is not a multiple of 3", mesh);
    }
    std::size_t adr = face_.size();
    if (adr + nindex > 3 * kMaxElements) return Fail("the mesh is too large");
    face_.resize(adr + nindex);
    for (std::size_t i = 0; i < nindex; i++) {
      std::size_t vertex = indices ? cgltf_accessor_read_index(indices, i) : i;
      if (vertex >= nvert) {
        return Fail("vertex %zu of mesh %zu does not exist", vertex, mesh);
      }

      // a mirrored triangle would face inward: swap its last two vertices
      std::size_t corner = mirrored && i % 3 ? i + 3 - 2 * (i % 3) : i;
      face_[adr + corner] = static_cast<int>(first + vertex);
    }
    return true;
  }

  // append the floats of an accessor
  bool Append(std::vector<float>& values, const cgltf_accessor& accessor,
              cgltf_type type, std::size_t mesh, const char* what) {
    if (!Check(accessor, type, mesh, what)) return false;
    std::size_t adr = values.size();
    std::size_t nvalue = accessor.count * cgltf_num_components(type);
    if (adr + nvalue > 3 * kMaxElements) return Fail("the mesh is too large");
    values.resize(adr + nvalue);
    if (cgltf_accessor_unpack_floats(&accessor, &values[adr], nvalue) !=
        nvalue) {
      return Fail("could not read %s of mesh %zu", what, mesh);
    }
    return true;
  }

  // check that an accessor can be read; cgltf_validate is no replacement, since
  // sizes from the file can wrap around in it
  bool Check(const cgltf_accessor& accessor, cgltf_type type, std::size_t mesh,
             const char* what) {
    if (accessor.is_sparse) {
      return Fail("%s of mesh %zu are sparse, which is not supported", what,
                  mesh);
    }
    std::size_t size = cgltf_calc_size(accessor.type, accessor.component_type);
    if (accessor.type != type || size == 0) {
      return Fail("%s of mesh %zu have the wrong type", what, mesh);
    }
    const cgltf_buffer_view* view = accessor.buffer_view;
    if (view && view->has_meshopt_compression) {
      return Fail("mesh %zu has meshopt compression, which is not supported",
                  mesh);
    }

    // written so that no sum or product can wrap around
    if (!view || !view->buffer->data || view->offset > view->buffer->size ||
        view->size > view->buffer->size - view->offset ||
        accessor.offset > view->size || accessor.count == 0 ||
        accessor.count > 3 * kMaxElements || accessor.stride < size ||
        accessor.stride > kMaxStride ||
        (accessor.count - 1) * accessor.stride + size >
            view->size - accessor.offset) {
      return Fail("%s of mesh %zu are not inside their buffer", what, mesh);
    }

    // cgltf reads whole components, which is undefined if they are not aligned
    auto address = reinterpret_cast<std::uintptr_t>(
        cgltf_buffer_view_data(view) + accessor.offset);
    std::size_t component = cgltf_component_size(accessor.component_type);
    if (address % component || accessor.stride % component) {
      return Fail("%s of mesh %zu are not aligned", what, mesh);
    }
    return true;
  }

  const char* name_;
  char* error_;
  int error_sz_;
  std::vector<float> vert_;
  std::vector<float> normal_;
  std::vector<float> texcoord_;
  std::vector<int> face_;
};

mjSpec* Decode(mjResource* resource, const mjVFS* vfs, char* error,
               int error_sz) {
  const void* bytes = nullptr;
  int size = mju_readResource(resource, &bytes);
  if (size < 0) {
    if (error && error_sz > 0) {
      std::snprintf(error, error_sz,
                    "gltf_decoder: could not read glTF file '%s'",
                    resource->name);
    }
    return nullptr;
  }
  GltfReader reader(resource->name, error, error_sz);
  return reader.Read(bytes, size) ? reader.MakeSpec() : nullptr;
}

// the content type or the extension has chosen this decoder
int CanDecode(const mjResource* resource) { return 1; }

}  // namespace

mjPLUGIN_LIB_INIT(gltf_decoder) {
  mjpDecoder decoder;
  mjp_defaultDecoder(&decoder);
  decoder.content_type = "model/gltf-binary";
  decoder.extension = ".glb|.gltf";
  decoder.decode = Decode;
  decoder.can_decode = CanDecode;
  mjp_registerDecoder(&decoder);

  // the JSON form has a content type of its own
  decoder.content_type = "model/gltf+json";
  decoder.extension = nullptr;
  mjp_registerDecoder(&decoder);
}
