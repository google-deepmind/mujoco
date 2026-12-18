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

// Wire-format implementation for the web viewer's state payload and model
// bundle. Compiled into BOTH sides of the wire: the state_payload pybind
// module and the wasm web_client. It must therefore stay free of python- or
// browser-specific dependencies.

#include "state_payload.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"

namespace mujoco::studio {
namespace {

// Render-state and extra-geom structs are raw-copied across the wire between
// host Python (LP64 / Windows LLP64) and wasm32 (web_client); assert exact byte
// sizes so any ABI padding drift fails at compile time.
static_assert(sizeof(mjtNum) == 8 && alignof(mjtNum) == 8);
static_assert(sizeof(mjrfRenderOpts) == 428);
static_assert(kRenderStateSize == 1764);
static_assert(sizeof(mjvGeom) == 256);

// Appends raw bytes to the payload buffer.
void AppendBytes(std::vector<std::byte>& buffer, const void* data,
                 size_t size) {
  const std::byte* bytes = static_cast<const std::byte*>(data);
  buffer.insert(buffer.end(), bytes, bytes + size);
}

// Appends a complete [u32 tag][u32 size][payload] block.
void AppendStateBlock(std::vector<std::byte>& buffer, uint32_t tag,
                      const void* data, size_t size) {
  StateBlockHeader block_header{tag, static_cast<uint32_t>(size)};
  AppendBytes(buffer, &block_header, sizeof(block_header));
  AppendBytes(buffer, data, size);
}

// Serializes the render state (exactly kRenderStateSize bytes) into `ptr`.
// Must copy the same fields in the same order as ParseRenderState.
void SerializeRenderStateInto(std::byte* ptr, const mjvCamera& camera,
                              const mjvPerturb& perturb,
                              const mjvOption& vis_options, const mjOption& opt,
                              const mjVisual& vis, const mjStatistic& stat,
                              const mjrfRenderOpts& render_opts,
                              int32_t draw_mode) {
  memcpy(ptr, &camera, sizeof(mjvCamera));
  ptr += sizeof(mjvCamera);

  memcpy(ptr, &perturb, sizeof(mjvPerturb));
  ptr += sizeof(mjvPerturb);

  memcpy(ptr, &vis_options, sizeof(mjvOption));
  ptr += sizeof(mjvOption);

  memcpy(ptr, &opt, sizeof(mjOption));
  ptr += sizeof(mjOption);

  memcpy(ptr, &vis, sizeof(mjVisual));
  ptr += sizeof(mjVisual);

  memcpy(ptr, &stat, sizeof(mjStatistic));
  ptr += sizeof(mjStatistic);

  memcpy(ptr, &render_opts, sizeof(mjrfRenderOpts));
  ptr += sizeof(mjrfRenderOpts);

  memcpy(ptr, &draw_mode, sizeof(int32_t));
}

// Lookup tables for slicing-by-8 CRC-32: kCrc32Tables[0] is the classic
// byte-at-a-time table, and kCrc32Tables[k][b] advances the CRC of byte b by k
// further zero bytes, so eight input bytes fold in with eight lookups.
using Crc32Tables = std::array<std::array<uint32_t, 256>, 8>;

constexpr Crc32Tables MakeCrc32Tables() {
  Crc32Tables tables{};
  for (uint32_t b = 0; b < 256; ++b) {
    uint32_t crc = b;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (~(crc & 1u) + 1u));
    }
    tables[0][b] = crc;
  }
  for (uint32_t b = 0; b < 256; ++b) {
    for (int k = 1; k < 8; ++k) {
      const uint32_t prev = tables[k - 1][b];
      tables[k][b] = (prev >> 8) ^ tables[0][prev & 0xFFu];
    }
  }
  return tables;
}

constexpr Crc32Tables kCrc32Tables = MakeCrc32Tables();

}  // namespace

// Model bundles can be hundreds of MiB, so this uses slicing-by-8 rather than
// a bit-at-a-time loop.
uint32_t Crc32(const void* data, size_t size) {
  if (size == 0) return 0;
  const auto* bytes = static_cast<const uint8_t*>(data);
  const Crc32Tables& t = kCrc32Tables;
  uint32_t crc = 0xFFFFFFFFu;
  while (size >= 8) {
    const uint32_t lo = crc ^ (static_cast<uint32_t>(bytes[0]) |
                               (static_cast<uint32_t>(bytes[1]) << 8) |
                               (static_cast<uint32_t>(bytes[2]) << 16) |
                               (static_cast<uint32_t>(bytes[3]) << 24));
    crc = t[7][lo & 0xFFu] ^ t[6][(lo >> 8) & 0xFFu] ^
          t[5][(lo >> 16) & 0xFFu] ^ t[4][lo >> 24] ^ t[3][bytes[4]] ^
          t[2][bytes[5]] ^ t[1][bytes[6]] ^ t[0][bytes[7]];
    bytes += 8;
    size -= 8;
  }
  while (size-- > 0) {
    crc = (crc >> 8) ^ t[0][(crc ^ *bytes++) & 0xFFu];
  }
  return crc ^ 0xFFFFFFFFu;
}

// Parses a render state block produced by SerializeStatePayload.
// Must copy the same fields in the same order as SerializeRenderStateInto.
void ParseRenderState(const std::byte* data, RenderStateView* out) {
  const std::byte* ptr = data;

  memcpy(&out->camera, ptr, sizeof(mjvCamera));
  ptr += sizeof(mjvCamera);

  memcpy(&out->perturb, ptr, sizeof(mjvPerturb));
  ptr += sizeof(mjvPerturb);

  memcpy(&out->vis_options, ptr, sizeof(mjvOption));
  ptr += sizeof(mjvOption);

  memcpy(&out->opt, ptr, sizeof(mjOption));
  ptr += sizeof(mjOption);

  memcpy(&out->vis, ptr, sizeof(mjVisual));
  ptr += sizeof(mjVisual);

  memcpy(&out->stat, ptr, sizeof(mjStatistic));
  ptr += sizeof(mjStatistic);

  memcpy(&out->render_opts, ptr, sizeof(mjrfRenderOpts));
  ptr += sizeof(mjrfRenderOpts);

  memcpy(&out->draw_mode, ptr, sizeof(int32_t));
}

ClientCameraMessage MakeClientCameraMessage(const mjvCamera& camera,
                                            uint32_t generation) {
  ClientCameraMessage message;
  message.generation = generation;
  message.type = camera.type;
  message.fixedcamid = camera.fixedcamid;
  message.trackbodyid = camera.trackbodyid;
  message.orthographic = camera.orthographic;
  for (int i = 0; i < 3; ++i) {
    message.lookat[i] = camera.lookat[i];
  }
  message.distance = camera.distance;
  message.azimuth = camera.azimuth;
  message.elevation = camera.elevation;
  return message;
}

bool ParseClientCameraMessage(const void* data, size_t size,
                              ClientCameraMessage* out) {
  if (size != sizeof(ClientCameraMessage)) {
    return false;
  }
  std::memcpy(out, data, sizeof(ClientCameraMessage));
  return out->magic == kClientCameraMagic;
}

size_t MaxStatePayloadSize(size_t physics_bytes) {
  return sizeof(StatePayloadHeader) + 4 * sizeof(StateBlockHeader) +
         (sizeof(int32_t) + physics_bytes) + kRenderStateSize +
         kMaxExtraGeoms * sizeof(mjvGeom) + sizeof(ViewerInputState);
}

std::vector<std::byte> SerializeStatePayload(
    uint32_t model_crc32, int32_t physics_spec, const void* physics,
    size_t physics_bytes, const mjvCamera& camera, const mjvPerturb& perturb,
    const mjvOption& vis_options, const mjOption& opt, const mjVisual& vis,
    const mjStatistic& stat, const mjrfRenderOpts& render_opts,
    int32_t draw_mode, const mjvGeom* extra_geoms, size_t extra_geom_count,
    const ViewerInputState& viewer_input,
    const std::vector<StateBlock>& extra_blocks) {
  extra_geom_count =
      extra_geom_count > kMaxExtraGeoms ? kMaxExtraGeoms : extra_geom_count;
  size_t extra_bytes = 0;
  for (const StateBlock& block : extra_blocks) {
    extra_bytes += sizeof(StateBlockHeader) + block.size;
  }
  std::vector<std::byte> buffer;
  buffer.reserve(MaxStatePayloadSize(physics_bytes) + extra_bytes);

  StatePayloadHeader header;
  header.nblocks = (extra_geom_count > 0 ? 4 : 3) + extra_blocks.size();
  header.model_crc32 = model_crc32;
  AppendBytes(buffer, &header, sizeof(header));

  // Physics state: [i32 spec][mjtNum values...].
  StateBlockHeader physics_header{
      kTagPhysicsState, static_cast<uint32_t>(sizeof(int32_t) + physics_bytes)};
  AppendBytes(buffer, &physics_header, sizeof(physics_header));
  AppendBytes(buffer, &physics_spec, sizeof(int32_t));
  AppendBytes(buffer, physics, physics_bytes);

  // Render state, serialized into place.
  StateBlockHeader render_header{kTagRenderState,
                                 static_cast<uint32_t>(kRenderStateSize)};
  AppendBytes(buffer, &render_header, sizeof(render_header));
  const size_t render_offset = buffer.size();
  buffer.resize(render_offset + kRenderStateSize);
  SerializeRenderStateInto(buffer.data() + render_offset, camera, perturb,
                           vis_options, opt, vis, stat, render_opts, draw_mode);

  // Extra geoms (only when present).
  if (extra_geom_count > 0) {
    AppendStateBlock(buffer, kTagExtraGeoms, extra_geoms,
                     extra_geom_count * sizeof(mjvGeom));
  }

  AppendStateBlock(buffer, kTagViewerInput, &viewer_input,
                   sizeof(viewer_input));

  for (const StateBlock& block : extra_blocks) {
    AppendStateBlock(buffer, block.tag, block.data, block.size);
  }

  return buffer;
}

bool ParseStatePayload(const void* data, size_t size, StatePayloadView* out) {
  const std::byte* bytes = static_cast<const std::byte*>(data);
  if (size < sizeof(StatePayloadHeader)) return false;

  StatePayloadHeader header;
  memcpy(&header, bytes, sizeof(header));
  if (header.magic != kStatePayloadMagic) return false;
  if (header.version != kStatePayloadVersion) return false;
  out->model_crc32 = header.model_crc32;

  size_t offset = sizeof(StatePayloadHeader);
  for (uint16_t i = 0; i < header.nblocks; ++i) {
    if (offset + sizeof(StateBlockHeader) > size) return false;
    StateBlockHeader block;
    memcpy(&block, bytes + offset, sizeof(block));
    offset += sizeof(StateBlockHeader);
    if (offset + block.size > size) return false;
    const std::byte* payload = bytes + offset;

    switch (block.tag) {
      case kTagPhysicsState:
        if (block.size < sizeof(int32_t)) return false;
        // The state is an array of mjtNum; a block that is not a whole number
        // of them is corrupt (see StatePayloadView::physics_bytes).
        if ((block.size - sizeof(int32_t)) % sizeof(mjtNum) != 0) return false;
        memcpy(&out->physics_spec, payload, sizeof(int32_t));
        out->physics = payload + sizeof(int32_t);
        out->physics_bytes = block.size - sizeof(int32_t);
        break;
      case kTagRenderState:
        if (block.size != kRenderStateSize) return false;
        out->render_state = payload;
        break;
      case kTagExtraGeoms:
        if (block.size % sizeof(mjvGeom) != 0) return false;
        out->extra_geoms = payload;
        out->extra_geom_count = block.size / sizeof(mjvGeom);
        break;
      case kTagViewerInput:
        if (block.size != sizeof(ViewerInputState)) return false;
        memcpy(&out->viewer_input, payload, sizeof(ViewerInputState));
        break;
      case kTagBatchStates:
        out->batch_states = payload;
        out->batch_states_bytes = block.size;
        break;
      default:
        break;  // Unknown tag: skip.
    }
    offset += block.size;
  }
  return true;
}

std::vector<std::byte> SerializeModelBundle(
    const mjModel* m, std::vector<std::string>* unreadable) {
  std::vector<std::byte> buffer;

  // Header, patched once the resource count is known.
  ModelBundleHeader header;
  header.mjb_size = mj_sizeModel(m);
  AppendBytes(buffer, &header, sizeof(header));

  // The MJB, saved straight into the bundle.
  const size_t mjb_offset = buffer.size();
  buffer.resize(mjb_offset + header.mjb_size);
  mj_saveModel(m, nullptr, buffer.data() + mjb_offset, header.mjb_size);

  // One entry per distinct by-reference texture path. The VFS keeps any .mjz
  // archive mounted across the reads of this bundle and is deleted with it.
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  std::vector<std::string_view> seen;
  for (int i = 0; i < m->ntex; ++i) {
    if (m->tex_adr[i] != -1 || m->tex_pathadr[i] < 0) continue;
    std::string_view path(m->paths + m->tex_pathadr[i]);
    if (path.empty()) continue;
    if (std::find(seen.begin(), seen.end(), path) != seen.end()) continue;
    seen.push_back(path);

    char error[1024] = "";
    mjResource* resource = mju_openResource("", std::string(path).c_str(),
                                            &vfs, error, sizeof(error));
    const void* data = nullptr;
    int size = resource ? mju_readResource(resource, &data) : -1;
    if (size < 0) {
      if (unreadable) {
        unreadable->push_back(std::string(path) + ": " +
                              (resource ? "read failed" : error));
      }
      if (resource) mju_closeResource(resource);
      continue;
    }

    const uint32_t path_size = static_cast<uint32_t>(path.size());
    const uint64_t data_size = static_cast<uint64_t>(size);
    AppendBytes(buffer, &path_size, sizeof(path_size));
    AppendBytes(buffer, &data_size, sizeof(data_size));
    AppendBytes(buffer, path.data(), path.size());
    AppendBytes(buffer, data, size);
    mju_closeResource(resource);
    ++header.nresources;
  }
  mj_deleteVFS(&vfs);

  memcpy(buffer.data(), &header, sizeof(header));
  return buffer;
}

bool ParseModelBundle(const void* data, size_t size, ModelBundleView* out) {
  const std::byte* bytes = static_cast<const std::byte*>(data);
  if (size < sizeof(ModelBundleHeader)) return false;

  ModelBundleHeader header;
  memcpy(&header, bytes, sizeof(header));
  if (header.magic != kModelBundleMagic) return false;
  if (header.version != kModelBundleVersion) return false;

  size_t offset = sizeof(ModelBundleHeader);
  if (header.mjb_size > size - offset) return false;
  out->mjb = bytes + offset;
  out->mjb_size = header.mjb_size;
  offset += header.mjb_size;

  out->resources.clear();
  out->resources.reserve(header.nresources);
  for (uint32_t i = 0; i < header.nresources; ++i) {
    uint32_t path_size;
    uint64_t data_size;
    if (size - offset < sizeof(path_size) + sizeof(data_size)) return false;
    memcpy(&path_size, bytes + offset, sizeof(path_size));
    offset += sizeof(path_size);
    memcpy(&data_size, bytes + offset, sizeof(data_size));
    offset += sizeof(data_size);
    if (path_size > size - offset) return false;
    ModelBundleResource resource;
    resource.path = std::string_view(
        reinterpret_cast<const char*>(bytes + offset), path_size);
    offset += path_size;
    if (data_size > size - offset) return false;
    resource.data = bytes + offset;
    resource.size = data_size;
    offset += data_size;
    out->resources.push_back(resource);
  }
  return true;
}

bool ParseBatchStates(const std::byte* data, size_t size, const mjModel* model,
                      BatchStatesView* out) {
  if (data == nullptr || model == nullptr || size < sizeof(BatchStatesHeader)) {
    return false;
  }
  memcpy(&out->header, data, sizeof(BatchStatesHeader));
  const BatchStatesHeader& h = out->header;
  constexpr int kMaxStateSig = 1 << mjNSTATE;
  if (h.nsim == 0 ||
      h.nsim > static_cast<uint32_t>(std::numeric_limits<int32_t>::max()) ||
      h.active_sim < -1 || h.active_sim >= static_cast<int32_t>(h.nsim) ||
      h.state_sig < 0 || h.state_sig >= kMaxStateSig ||
      h.others_visibility >
          static_cast<uint8_t>(BatchView::OthersVisibility::kTransparent)) {
    return false;
  }
  const int state_size = mj_stateSize(model, h.state_sig);
  if (state_size <= 0) {
    return false;
  }
  out->state_size = static_cast<size_t>(state_size);
  const bool has_status = (h.flags & kBatchHasStatus) != 0;
  // Check exact payload size with division so untrusted nsim cannot wrap
  // 32-bit size_t on wasm32.
  const size_t remaining = size - sizeof(BatchStatesHeader);
  const size_t per_sim_fixed =
      3 * sizeof(float) + (has_status ? sizeof(int32_t) : 0);
  const size_t per_sim = remaining / h.nsim;
  if (remaining % h.nsim != 0 || per_sim < per_sim_fixed ||
      (per_sim - per_sim_fixed) % sizeof(mjtNum) != 0 ||
      (per_sim - per_sim_fixed) / sizeof(mjtNum) != out->state_size) {
    return false;
  }
  const size_t offsets_bytes = 3 * sizeof(float) * h.nsim;
  const size_t states_bytes = sizeof(mjtNum) * out->state_size * h.nsim;
  out->offsets = data + sizeof(BatchStatesHeader);
  out->states = out->offsets + offsets_bytes;
  out->status = has_status ? out->states + states_bytes : nullptr;
  return true;
}

bool ParseBatchModelFields(const std::byte* data, size_t size,
                           BatchModelFieldsView* out) {
  out->fields.clear();
  if (data == nullptr || size < sizeof(BatchModelFieldsHeader)) {
    return false;
  }
  memcpy(&out->header, data, sizeof(BatchModelFieldsHeader));
  const BatchModelFieldsHeader& h = out->header;
  if (h.nsim == 0) {
    return false;
  }
  constexpr size_t kMinEntryBytes = sizeof(uint16_t) + sizeof(uint32_t);
  if (h.nfields > (size - sizeof(BatchModelFieldsHeader)) / kMinEntryBytes) {
    return false;
  }
  out->fields.reserve(h.nfields);
  size_t offset = sizeof(BatchModelFieldsHeader);
  for (uint32_t i = 0; i < h.nfields; ++i) {
    uint16_t name_len = 0;
    if (size - offset < sizeof(name_len)) {
      return false;
    }
    memcpy(&name_len, data + offset, sizeof(name_len));
    offset += sizeof(name_len);
    if (size - offset < name_len) {
      return false;
    }
    BatchModelFieldView field;
    field.name = std::string_view(reinterpret_cast<const char*>(data + offset),
                                  name_len);
    offset += name_len;
    uint32_t sim_bytes = 0;
    if (size - offset < sizeof(sim_bytes)) {
      return false;
    }
    memcpy(&sim_bytes, data + offset, sizeof(sim_bytes));
    offset += sizeof(sim_bytes);
    if (sim_bytes > (size - offset) / h.nsim) {
      return false;
    }
    const size_t total = static_cast<size_t>(sim_bytes) * h.nsim;
    field.data = data + offset;
    field.sim_bytes = sim_bytes;
    offset += total;
    out->fields.push_back(field);
  }
  return offset == size;
}

std::vector<std::byte> PackBatchStates(const BatchView& batch,
                                       size_t state_size, uint32_t fields_seq) {
  if (batch.nsim <= 0) {
    mju_error("PackBatchStates requires batch.nsim > 0, got %d", batch.nsim);
  }
  const uint32_t n = static_cast<uint32_t>(batch.nsim);
  bool has_status = false;
  for (uint32_t i = 0; batch.status != nullptr && i < n; ++i) {
    has_status |= batch.status[i] != 0;
  }
  BatchStatesHeader header;
  header.nsim = n;
  header.active_sim = batch.active_sim;
  header.state_sig = batch.state_sig;
  uint8_t flags = 0;
  if (batch.others_decorated) flags |= kBatchOthersDecorated;
  if (has_status) flags |= kBatchHasStatus;
  header.flags = flags;
  header.others_visibility = static_cast<uint8_t>(batch.others_visibility);
  header.fields_seq = batch.model_fields.empty() ? 0 : fields_seq;

  std::vector<std::byte> out;
  out.reserve(sizeof(header) + 3 * sizeof(float) * n +
              sizeof(mjtNum) * state_size * n +
              (has_status ? sizeof(int32_t) * n : 0));
  AppendBytes(out, &header, sizeof(header));
  AppendBytes(out, batch.offsets, 3 * sizeof(float) * n);
  AppendBytes(out, batch.states, sizeof(mjtNum) * state_size * n);
  if (has_status) {
    static_assert(sizeof(int) == sizeof(int32_t));
    AppendBytes(out, batch.status, sizeof(int32_t) * n);
  }
  return out;
}

std::vector<std::byte> PackBatchModelFields(const BatchView& batch,
                                            uint32_t seq) {
  if (batch.nsim <= 0) {
    mju_error("PackBatchModelFields requires batch.nsim > 0, got %d",
              batch.nsim);
  }
  if (batch.model_fields.size() > std::numeric_limits<uint32_t>::max()) {
    mju_error("PackBatchModelFields: too many model fields (%zu)",
              batch.model_fields.size());
  }
  const uint32_t n = static_cast<uint32_t>(batch.nsim);
  BatchModelFieldsHeader header;
  header.seq = seq;
  header.nsim = n;
  header.nfields = static_cast<uint32_t>(batch.model_fields.size());

  size_t total_bytes = sizeof(header);
  for (const BatchedModelField& field : batch.model_fields) {
    if (field.name.size() > std::numeric_limits<uint16_t>::max()) {
      mju_error("PackBatchModelFields: field name too long (%zu)",
                field.name.size());
    }
    if (field.sim_bytes > std::numeric_limits<uint32_t>::max()) {
      mju_error("PackBatchModelFields: field sim_bytes too large (%zu)",
                field.sim_bytes);
    }
    const uint16_t name_len = static_cast<uint16_t>(field.name.size());
    const uint32_t sim_bytes = static_cast<uint32_t>(field.sim_bytes);
    total_bytes += sizeof(name_len) + name_len + sizeof(sim_bytes) +
                   static_cast<size_t>(sim_bytes) * n;
  }

  std::vector<std::byte> out;
  out.reserve(total_bytes);
  AppendBytes(out, &header, sizeof(header));
  for (const BatchedModelField& field : batch.model_fields) {
    const uint16_t name_len = static_cast<uint16_t>(field.name.size());
    const uint32_t sim_bytes = static_cast<uint32_t>(field.sim_bytes);
    AppendBytes(out, &name_len, sizeof(name_len));
    AppendBytes(out, field.name.data(), name_len);
    AppendBytes(out, &sim_bytes, sizeof(sim_bytes));
    AppendBytes(out, field.data, static_cast<size_t>(sim_bytes) * n);
  }
  return out;
}

bool BatchPayload::SetStates(const std::byte* data, size_t size,
                             const mjModel* model) {
  ClearStates();
  BatchStatesView parsed;
  if (!ParseBatchStates(data, size, model, &parsed)) {
    return false;
  }
  const uint32_t n = parsed.header.nsim;
  header_ = parsed.header;
  offsets_.resize(3 * n);
  memcpy(offsets_.data(), parsed.offsets, 3 * n * sizeof(float));
  states_.resize(n * parsed.state_size);
  memcpy(states_.data(), parsed.states, n * parsed.state_size * sizeof(mjtNum));
  static_assert(sizeof(int) == sizeof(int32_t));
  if (parsed.status != nullptr) {
    status_.resize(n);
    memcpy(status_.data(), parsed.status, n * sizeof(int32_t));
  }
  has_states_ = true;
  return true;
}

void BatchPayload::ClearStates() {
  has_states_ = false;
  offsets_.clear();
  states_.clear();
  status_.clear();
}

bool BatchPayload::SetFields(const std::byte* data, size_t size) {
  ClearFields();
  BatchModelFieldsView parsed;
  if (!ParseBatchModelFields(data, size, &parsed)) {
    return false;
  }
  fields_.reserve(parsed.fields.size());
  for (const BatchModelFieldView& f : parsed.fields) {
    Field& field = fields_.emplace_back();
    field.name = std::string(f.name);
    field.sim_bytes = f.sim_bytes;
    field.data.assign(f.data, f.data + f.sim_bytes * parsed.header.nsim);
  }
  field_views_.reserve(fields_.size());
  for (const Field& field : fields_) {
    field_views_.push_back({field.name, field.data.data(), field.sim_bytes});
  }
  fields_seq_ = parsed.header.seq;
  fields_nsim_ = parsed.header.nsim;
  has_fields_ = true;
  return true;
}

void BatchPayload::ClearFields() {
  has_fields_ = false;
  fields_seq_ = 0;
  fields_nsim_ = 0;
  field_views_.clear();
  fields_.clear();
}

const BatchView* BatchPayload::view() {
  if (!has_states_) {
    return nullptr;
  }
  view_.nsim = static_cast<int>(header_.nsim);
  view_.active_sim = static_cast<int>(header_.active_sim);
  view_.others_visibility =
      static_cast<BatchView::OthersVisibility>(header_.others_visibility);
  view_.others_decorated = (header_.flags & kBatchOthersDecorated) != 0;
  view_.offsets = offsets_.data();
  view_.state_sig = header_.state_sig;
  view_.states = states_.data();
  view_.status = status_.empty() ? nullptr : status_.data();
  if (has_fields_ && fields_nsim_ == header_.nsim) {
    view_.model_fields = field_views_;
  } else {
    view_.model_fields = {};
  }
  return &view_;
}

}  // namespace mujoco::studio
