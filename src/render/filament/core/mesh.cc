// Copyright 2025 DeepMind Technologies Limited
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

#include "render/filament/core/mesh.h"

#include <cfloat>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>

#include <backend/BufferDescriptor.h>
#include <filament/Box.h>
#include <filament/Engine.h>
#include <filament/IndexBuffer.h>
#include <filament/VertexBuffer.h>
#include <filament/MaterialEnums.h>
#include <math/TVecHelpers.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/core/releaser.h"
#include "render/filament/support/filament_util.h"

namespace mujoco {

using filament::math::float3;
using filament::math::float4;

static bool IsValidUsage(int usage) {
  switch (usage) {
    case mjVERTEX_ATTRIBUTE_USAGE_POSITION:
    case mjVERTEX_ATTRIBUTE_USAGE_NORMAL:
    case mjVERTEX_ATTRIBUTE_USAGE_TANGENTS:
    case mjVERTEX_ATTRIBUTE_USAGE_UV:
    case mjVERTEX_ATTRIBUTE_USAGE_COLOR:
      return true;
    default:
      return false;
  }
}

static bool IsValidAttributeType(int type) {
  switch (type) {
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT2:
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT3:
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT4:
    case mjVERTEX_ATTRIBUTE_TYPE_UBYTE4:
      return true;
    default:
      return false;
  }
}

static filament::VertexAttribute GetUsage(const mjrVertexAttribute& attrib) {
  switch (attrib.usage) {
    case mjVERTEX_ATTRIBUTE_USAGE_POSITION:
      return filament::VertexAttribute::POSITION;
    case mjVERTEX_ATTRIBUTE_USAGE_NORMAL:
      return filament::VertexAttribute::TANGENTS;
    case mjVERTEX_ATTRIBUTE_USAGE_TANGENTS:
      return filament::VertexAttribute::TANGENTS;
    case mjVERTEX_ATTRIBUTE_USAGE_UV:
      return filament::VertexAttribute::UV0;
    case mjVERTEX_ATTRIBUTE_USAGE_COLOR:
      return filament::VertexAttribute::COLOR;
    default:
      mju_warning("Unsupported vertex attribute usage: %d", attrib.usage);
      return filament::VertexAttribute::POSITION;
  }
}

static filament::VertexBuffer::AttributeType GetType(
    const mjrVertexAttribute& attrib) {
  switch (attrib.type) {
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT2:
      return filament::VertexBuffer::AttributeType::FLOAT2;
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT3:
      return filament::VertexBuffer::AttributeType::FLOAT3;
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT4:
      return filament::VertexBuffer::AttributeType::FLOAT4;
    case mjVERTEX_ATTRIBUTE_TYPE_UBYTE4:
      return filament::VertexBuffer::AttributeType::UBYTE4;
    default:
      mju_warning("Unsupported vertex attribute type: %d", attrib.type);
      return filament::VertexBuffer::AttributeType::FLOAT3;
  }
}

int VertexAttributeTypeSize(const mjrVertexAttribute& attrib) {
  switch (attrib.type) {
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT2:
      return sizeof(float) * 2;
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT3:
      return sizeof(float) * 3;
    case mjVERTEX_ATTRIBUTE_TYPE_FLOAT4:
      return sizeof(float) * 4;
    case mjVERTEX_ATTRIBUTE_TYPE_UBYTE4:
      return sizeof(uint8_t) * 4;
    default:
      mju_warning("Unsupported vertex attribute type: %d", attrib.type);
      return 0;
  }
}

static int TotalVertexSize(const mjrfMeshConfig& config) {
  int total_vertex_size = 0;
  for (int i = 0; i < config.num_attributes; ++i) {
    total_vertex_size += VertexAttributeTypeSize(config.attributes[i]);
  }
  return total_vertex_size;
}

// Fills an index buffer with a basic incrementing sequence.
template <typename T>
int FillSequence(std::byte* buffer, std::size_t num_bytes) {
  const T num = num_bytes / sizeof(T);
  T* ptr = reinterpret_cast<T*>(buffer);
  for (T i = 0; i < num; ++i) {
    ptr[i] = i;
  }
  return num;
}

bool Mesh::ValidateConfig(const mjrfMeshConfig& config) {
  if (config.max_vertices <= 0) {
    mju_warning("Mesh has no vertices.");
    return false;
  }
  if (config.max_indices < 0) {
    mju_warning("Invalid max_indices: %lld",
                static_cast<long long>(config.max_indices));
    return false;
  }
  if (config.max_wireframe_indices < 0) {
    mju_warning("Invalid max_wireframe_indices: %lld",
                static_cast<long long>(config.max_wireframe_indices));
    return false;
  }
  if (config.max_wireframe_indices > std::numeric_limits<int>::max()) {
    mju_warning("max_wireframe_indices exceeds INT_MAX: %lld",
                static_cast<long long>(config.max_wireframe_indices));
    return false;
  }
  if (config.max_wireframe_indices % 2 != 0) {
    mju_warning("max_wireframe_indices must be even: %lld",
                static_cast<long long>(config.max_wireframe_indices));
    return false;
  }
  if (config.num_attributes <= 0) {
    mju_warning("Mesh has no positions.");
    return false;
  }
  if (config.num_attributes > mjMAX_VERTEX_ATTRIBUTES) {
    mju_warning("Invalid num_attributes: %d", config.num_attributes);
    return false;
  }
  if (config.index_type != mjINDEX_TYPE_U16 &&
      config.index_type != mjINDEX_TYPE_U32) {
    mju_warning("Unsupported index type: %d", config.index_type);
    return false;
  }
  if (config.primitive_type != mjMESH_PRIMITIVE_TYPE_TRIANGLES &&
      config.primitive_type != mjMESH_PRIMITIVE_TYPE_LINES &&
      config.primitive_type != mjMESH_PRIMITIVE_TYPE_POINTS) {
    mju_warning("Unsupported primitive type: %d", config.primitive_type);
    return false;
  }
  if (config.max_wireframe_indices > 0 &&
      config.primitive_type != mjMESH_PRIMITIVE_TYPE_TRIANGLES) {
    mju_warning("Custom wireframe indices require triangle primitive type.");
    return false;
  }

  const mjrVertexAttribute* positions = nullptr;
  const mjrVertexAttribute* normals = nullptr;
  const mjrVertexAttribute* tangents = nullptr;
  uint32_t seen_usages = 0;
  for (int i = 0; i < config.num_attributes; ++i) {
    const mjrVertexAttribute& attrib = config.attributes[i];
    if (!IsValidUsage(attrib.usage)) {
      mju_warning("Unsupported vertex attribute usage: %d", attrib.usage);
      return false;
    }
    if (!IsValidAttributeType(attrib.type)) {
      mju_warning("Unsupported vertex attribute type: %d", attrib.type);
      return false;
    }
    const uint32_t bit = 1u << attrib.usage;
    if (seen_usages & bit) {
      mju_warning("Duplicate vertex attribute usage: %d", attrib.usage);
      return false;
    }
    seen_usages |= bit;

    if (attrib.usage == mjVERTEX_ATTRIBUTE_USAGE_POSITION) {
      if (attrib.type != mjVERTEX_ATTRIBUTE_TYPE_FLOAT2 &&
          attrib.type != mjVERTEX_ATTRIBUTE_TYPE_FLOAT3) {
        mju_warning("Unsupported position attribute type: %d", attrib.type);
        return false;
      }
      positions = &attrib;
    } else if (attrib.usage == mjVERTEX_ATTRIBUTE_USAGE_NORMAL) {
      if (attrib.type != mjVERTEX_ATTRIBUTE_TYPE_FLOAT3) {
        mju_warning("Normals must have type FLOAT3.");
        return false;
      }
      normals = &attrib;
    } else if (attrib.usage == mjVERTEX_ATTRIBUTE_USAGE_TANGENTS) {
      tangents = &attrib;
    }
  }
  if (!positions) {
    mju_warning("Mesh has no positions.");
    return false;
  }
  if (config.attributes[0].usage != mjVERTEX_ATTRIBUTE_USAGE_POSITION) {
    mju_warning("Positions must be the first attribute.");
    return false;
  }
  if (normals && tangents) {
    mju_warning("Mesh has both normals and tangents.");
    return false;
  }
  if (normals && config.interleaved) {
    // We need to build orientations from normals and so we require each
    // attribute to be in a separate buffer.
    mju_warning("Cannot support normals with interleaved vertex attributes.");
    return false;
  }
  return true;
}

Mesh::Mesh(filament::Engine* engine, const mjrfMeshConfig& config)
    : engine_(engine),
      config_(config) {
  InitVertexBuffer();
  InitIndexBuffer();
}

Mesh::~Mesh() {
  if (index_buffer_) {
    engine_->destroy(index_buffer_);
  }
  if (wireframe_index_buffer_) {
    engine_->destroy(wireframe_index_buffer_);
  }
  if (vertex_buffer_) {
    engine_->destroy(vertex_buffer_);
  }
}

void Mesh::Upload(const mjrfMeshData& data) {
  Releaser releaser;
  releaser.Add(data.release, data.user_data);

  if (!vertex_buffer_) {
    return;
  }
  if (config_.max_vertices != data.num_vertices) {
    mju_warning("Vertex count does not match config.");
    return;
  }
  if (data.num_indices != 0 && data.num_indices != config_.max_indices) {
    mju_warning("Index count does not match config.");
    return;
  }
  if ((data.num_wireframe_indices != 0 ||
       (config_.max_wireframe_indices > 0 &&
        wireframe_index_buffer_ == nullptr)) &&
      data.num_wireframe_indices != config_.max_wireframe_indices) {
    mju_warning("Wireframe index count does not match config.");
    return;
  }
  if (data.num_wireframe_indices > 0 && data.wireframe_indices == nullptr) {
    mju_warning("Invalid (null) wireframe index data.");
    return;
  }
  const int num_buffers = config_.interleaved ? 1 : config_.num_attributes;
  for (int i = 0; i < num_buffers; ++i) {
    if (data.vertices[i] == nullptr) {
      mju_warning("Invalid (null) vertex data.");
      return;
    }
  }

  UpdateVertexBuffer(data, releaser);
  UpdateIndexBuffer(data, releaser);
  if (config_.max_wireframe_indices > 0 && data.num_wireframe_indices > 0) {
    UpdateWireframeIndexBuffer(data.wireframe_indices, releaser);
  }
  UpdateBounds(data);
}

void Mesh::InitVertexBuffer() {
  filament::VertexBuffer::Builder vb_builder;
  vb_builder.vertexCount(config_.max_vertices);

  if (config_.interleaved) {
    // For an interleaved vertex buffer, we will create a single buffer which
    // contains the data in the order specified by the attributes array,
    // starting from the first attribute's payload.
    vb_builder.bufferCount(1);
    const int total_vertex_size = TotalVertexSize(config_);

    // We assume the buffer is tightly packed with no padding between
    // attributes. As such, the stride is equal to the total vertex size and
    // each offset is the sum of the sizes of the preceding attributes.
    int offset = 0;
    for (int i = 0; i < config_.num_attributes; ++i) {
      const mjrVertexAttribute& attrib = config_.attributes[i];
      const filament::VertexAttribute usage = GetUsage(attrib);
      filament::VertexBuffer::AttributeType type = GetType(attrib);
      vb_builder.attribute(usage, 0, type, offset, total_vertex_size);
      if (usage == filament::VertexAttribute::COLOR) {
        vb_builder.normalized(usage);
      }
      offset += VertexAttributeTypeSize(attrib);
    }
    vertex_buffer_ = vb_builder.build(*engine_);
  } else {
    // For a non-interleaved vertex buffer, we assign a separate buffer to each
    // attribute.
    vb_builder.bufferCount(config_.num_attributes);
    for (int i = 0; i < config_.num_attributes; ++i) {
      const mjrVertexAttribute& attrib = config_.attributes[i];
      const filament::VertexAttribute usage = GetUsage(attrib);
      filament::VertexBuffer::AttributeType type = GetType(attrib);
      if (attrib.usage == mjVERTEX_ATTRIBUTE_USAGE_NORMAL) {
        // We will replace normals with orientations.
        type = filament::VertexBuffer::AttributeType::FLOAT4;
      }
      vb_builder.attribute(usage, i, type);
      if (usage == filament::VertexAttribute::COLOR) {
        vb_builder.normalized(usage);
      }
    }
    vertex_buffer_ = vb_builder.build(*engine_);
  }
}

void Mesh::InitIndexBuffer() {
  if (config_.max_indices == 0) {
    return;
  }

  filament::IndexBuffer::Builder ib_builder;
  ib_builder.indexCount(config_.max_indices);
  ib_builder.bufferType(config_.index_type == mjINDEX_TYPE_U16
                            ? filament::IndexBuffer::IndexType::USHORT
                            : filament::IndexBuffer::IndexType::UINT);
  index_buffer_ = ib_builder.build(*engine_);
}

void Mesh::UpdateVertexBuffer(const mjrfMeshData& data, Releaser& releaser) {
  if (config_.max_vertices != data.num_vertices) {
    mju_warning("Vertex count does not match config.");
    return;
  }

  if (config_.interleaved) {
    const int total_vertex_size = TotalVertexSize(config_);

    const void* bytes = data.vertices[0];
    const size_t nbytes = data.num_vertices * total_vertex_size;

    filament::backend::BufferDescriptor desc{bytes, nbytes, &Releaser::Release,
                                             releaser.Acquire()};
    vertex_buffer_->setBufferAt(*engine_, 0, std::move(desc));
  } else {
    // Assign the individual data buffers.
    for (int i = 0; i < config_.num_attributes; ++i) {
      const mjrVertexAttribute& attrib = config_.attributes[i];
      const void* bytes = data.vertices[i];
      size_t nbytes = data.num_vertices * VertexAttributeTypeSize(attrib);
      if (attrib.usage == mjVERTEX_ATTRIBUTE_USAGE_NORMAL) {
        // Replace normals with orientations.
        nbytes = data.num_vertices * sizeof(float4);
        bytes = BuildOrientationsFromNormals(data.num_vertices, bytes, releaser);
      }

      filament::backend::BufferDescriptor desc{
          bytes, nbytes, &Releaser::Release, releaser.Acquire()};
      vertex_buffer_->setBufferAt(*engine_, i, std::move(desc));
    }
  }
}

void Mesh::UpdateIndexBuffer(const mjrfMeshData& data, Releaser& releaser) {
  if (data.num_indices == 0) {
    return;
  }
  if (data.num_indices != config_.max_indices) {
    mju_warning("Index count does not match config.");
    return;
  }

  const int element_size =
      config_.index_type == mjINDEX_TYPE_U16 ? sizeof(uint16_t) : sizeof(uint32_t);
  const int num_bytes = config_.max_indices * element_size;

  // If indices == 0 and num_indices > 0, then the user is specifying that the
  // vertices are provided "in order", i.e. the indices are 0, 1, 2, 3, ...
  // In this case, we need to create the sequence of indices explicitly.
  const void* indices = data.indices;
  if (indices == nullptr) {
    std::byte* sequence = releaser.Alloc(num_bytes);
    if (config_.index_type == mjINDEX_TYPE_U16) {
      FillSequence<uint16_t>(sequence, num_bytes);
    } else {
      FillSequence<uint32_t>(sequence, num_bytes);
    }
    indices = sequence;
  }
  filament::backend::BufferDescriptor desc(
      indices, num_bytes, &Releaser::Release, releaser.Acquire());
  index_buffer_->setBuffer(*engine_, std::move(desc));

  if (config_.max_wireframe_indices == 0) {
    UpdateWireframeIndexBuffer(indices, releaser);
  }
}

template <typename T>
static void FillWireframeIndices(const void* src, int num_indices, T* out) {
  const T* in = static_cast<const T*>(src);
  for (int i = 0; i < num_indices - 2; i += 3) {
    *out++ = in[i + 0];
    *out++ = in[i + 1];
    *out++ = in[i + 1];
    *out++ = in[i + 2];
    *out++ = in[i + 2];
    *out++ = in[i + 0];
  }
}

void Mesh::UpdateWireframeIndexBuffer(const void* src_indices,
                                      Releaser& releaser) {
  // Line meshes are their own wireframe. When custom wireframe indices are not
  // configured, interior edges shared between two triangles are deliberately
  // not deduplicated so that triangle index ranges map to line index ranges by
  // doubling; see GetWireframeIndexBuffer().
  if (config_.primitive_type != mjMESH_PRIMITIVE_TYPE_TRIANGLES) {
    return;
  }
  const bool use_custom = config_.max_wireframe_indices > 0;
  const int num_line_indices = static_cast<int>(
      use_custom ? config_.max_wireframe_indices : 2 * config_.max_indices);
  if (wireframe_index_buffer_ == nullptr) {
    filament::IndexBuffer::Builder ib_builder;
    ib_builder.indexCount(num_line_indices);
    ib_builder.bufferType(config_.index_type == mjINDEX_TYPE_U16
                              ? filament::IndexBuffer::IndexType::USHORT
                              : filament::IndexBuffer::IndexType::UINT);
    wireframe_index_buffer_ = ib_builder.build(*engine_);
  }

  const std::size_t element_size = config_.index_type == mjINDEX_TYPE_U16
                                       ? sizeof(uint16_t)
                                       : sizeof(uint32_t);
  const std::size_t num_bytes =
      static_cast<std::size_t>(num_line_indices) * element_size;
  const void* lines = src_indices;
  if (!use_custom) {
    std::byte* generated = releaser.Alloc(num_bytes);
    if (config_.index_type == mjINDEX_TYPE_U16) {
      FillWireframeIndices(src_indices, config_.max_indices,
                           reinterpret_cast<uint16_t*>(generated));
    } else {
      FillWireframeIndices(src_indices, config_.max_indices,
                           reinterpret_cast<uint32_t*>(generated));
    }
    lines = generated;
  }
  filament::backend::BufferDescriptor desc(lines, num_bytes, &Releaser::Release,
                                           releaser.Acquire());
  wireframe_index_buffer_->setBuffer(*engine_, std::move(desc));
}

void Mesh::UpdateBounds(const mjrfMeshData& data) {
  float3 bounds_min = ReadFloat3(data.bounds_min);
  float3 bounds_max = ReadFloat3(data.bounds_max);
  if (bounds_min != bounds_max) {
    bounds_.emplace().set(bounds_min, bounds_max);
  } else if (data.compute_bounds) {
    bounds_min = float3(FLT_MAX, FLT_MAX, FLT_MAX);
    bounds_max = float3(-FLT_MAX, -FLT_MAX, -FLT_MAX);

    const mjrVertexAttribute& attrib = config_.attributes[0];
    if (attrib.usage != mjVERTEX_ATTRIBUTE_USAGE_POSITION ||
        data.vertices[0] == nullptr) {
      mju_warning("mjrfMeshData has no positions.");
      return;
    }
    if (attrib.type != mjVERTEX_ATTRIBUTE_TYPE_FLOAT2 &&
        attrib.type != mjVERTEX_ATTRIBUTE_TYPE_FLOAT3) {
      mju_warning("Unsupported position attribute type: %d", attrib.type);
      return;
    }

    const std::byte* position_bytes =
        reinterpret_cast<const std::byte*>(data.vertices[0]);
    const std::size_t size = attrib.type == mjVERTEX_ATTRIBUTE_TYPE_FLOAT2
                                 ? sizeof(float) * 2
                                 : sizeof(float) * 3;
    const int stride = config_.interleaved ? TotalVertexSize(config_)
                                           : VertexAttributeTypeSize(attrib);

    float3 position(0.0f);
    for (int i = 0; i < data.num_vertices; ++i) {
      std::memcpy(position.v, position_bytes, size);
      bounds_min = min(bounds_min, position);
      bounds_max = max(bounds_max, position);
      position_bytes += stride;
    }
    bounds_.emplace().set(bounds_min, bounds_max);
  }
}

float4* Mesh::BuildOrientationsFromNormals(int num_vertices,
                                           const void* normals,
                                           Releaser& releaser) {
  float4* orientations = releaser.Alloc<float4>(num_vertices);
  const float* normals_ptr = reinterpret_cast<const float*>(normals);
  for (int i = 0; i < num_vertices; ++i) {
    orientations[i] = CalculateOrientation(ReadFloat3(normals_ptr, i));
  }
  return orientations;
}

filament::IndexBuffer* Mesh::GetFilamentIndexBuffer() const {
  return index_buffer_;
}

filament::IndexBuffer* Mesh::GetWireframeIndexBuffer() const {
  return wireframe_index_buffer_;
}

std::pair<int, int> Mesh::GetWireframeRange(int elem_offset,
                                            int elem_count) const {
  if (!wireframe_index_buffer_) {
    return {0, 0};
  }
  if (config_.max_wireframe_indices > 0) {
    if (elem_offset == 0 &&
        static_cast<mjtSize>(elem_count) == config_.max_indices) {
      return {0, static_cast<int>(config_.max_wireframe_indices)};
    }
    return {0, 0};
  }
  return {2 * elem_offset, 2 * elem_count};
}

filament::VertexBuffer* Mesh::GetFilamentVertexBuffer() const {
  return vertex_buffer_;
}

filament::RenderableManager::PrimitiveType Mesh::GetPrimitiveType() const {
  if (config_.primitive_type == mjMESH_PRIMITIVE_TYPE_POINTS) {
    return filament::RenderableManager::PrimitiveType::POINTS;
  }
  return config_.primitive_type == mjMESH_PRIMITIVE_TYPE_TRIANGLES
             ? filament::RenderableManager::PrimitiveType::TRIANGLES
             : filament::RenderableManager::PrimitiveType::LINES;
}

bool Mesh::HasVertexAttribute(mjrVertexAttributeUsage attrib) const {
  for (int i = 0; i < config_.num_attributes; ++i) {
    if (config_.attributes[i].usage == attrib) {
      return true;
    }
  }
  return false;
}

bool Mesh::HasBounds() const { return bounds_.has_value(); }

filament::Box Mesh::GetBounds() const { return bounds_.value(); }
}  // namespace mujoco
