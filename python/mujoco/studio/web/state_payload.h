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

// This file defines the serialization format for the web viewer's browser
// client render payload containing the data needed so that the browser can
// render the scene using the following call:
//
// Render(model, data, perturb, camera, vis_options, width, height, extra_geoms)
//
// The arguments come from the Python process:
//
//   * model       : fetched once over HTTP as /model; its runtime-mutable
//                   parts (opt/vis/stat) are re-sent in the render state block.
//   * data        : streamed as the physics state vector (mjSTATE_INTEGRATION);
//                   the browser recomputes the rest via mj_setState/mj_forward.
//   * width/height: the browser canvas size.
//   * extra_geoms : optional variable-size kTagExtraGeoms block.
//   * ...         : the rest of the arguments are sent as a fixed-size block
//
// The payload (SerializeStatePayload) is a sequence of tagged blocks:
//
//   [StatePayloadHeader][u32 tag][u32 size][payload]...
//
// The payload is serialized by Python, sent over the /state WebSocket, and
// parsed by the browser.
//
// TODO(matijak): Try shrinking the physics block: float32 (or quantized) values
// instead of doubles, and/or delta-encoding against the client's last-acked
// payload. The /state ack (web_server.py) tells the server which snapshot each
// client last applied, which is the baseline that delta compression needs. For
// 100humanoids.xml the payload is ~181 KB of doubles and dominates slow links.

#ifndef MUJOCO_PYTHON_STUDIO_WEB_STATE_PAYLOAD_H_
#define MUJOCO_PYTHON_STUDIO_WEB_STATE_PAYLOAD_H_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"

namespace mujoco::studio {

// "MJWS" as little-endian bytes. This magic constant identifies the
// StateServer WebSocket payload header and helps detect malformed or
// misrouted messages.
constexpr uint32_t kStatePayloadMagic =
    'M' | ('J' << 8) | ('W' << 16) | ('S' << 24);
constexpr uint16_t kStatePayloadVersion = 1;

struct StatePayloadHeader {
  uint32_t magic = kStatePayloadMagic;
  uint16_t version = kStatePayloadVersion;
  uint16_t nblocks = 0;
  // CRC32 of the model's MJB bytes. When this changes, the browser must
  // refetch /model before applying any further state.
  uint32_t model_crc32 = 0;
};
static_assert(sizeof(StatePayloadHeader) == 12);

// Block tags. Readers must skip unknown tags.
enum StateBlockTag : uint32_t {
  kTagPhysicsState = 1,  // [i32 mjtState spec signature][mjtNum values...]
  kTagRenderState = 2,   // fixed-size block of kRenderStateSize bytes
  kTagExtraGeoms = 3,    // n x mjvGeom (n = size / sizeof(mjvGeom))
  kTagViewerInput = 4,   // ViewerInputState
  kTagBatchStates = 5,   // the simulations of a batch; see BatchStatesHeader
};

// What a browser that moves the camera itself (the controller) needs to map
// mouse and keyboard input the way the viewer would.
struct ViewerInputState {
  // Nonzero while the viewer's 3D view, rather than its UI, has the mouse focus
  // (i.e. !io.WantCaptureMouse in the viewer's ImGui context).
  int32_t mouse_focus = 0;
  // The viewer's camera mode: a camera index as in ux/interaction.h, e.g.
  // kFreeCameraIdx for the WASD camera.
  int32_t camera_index = 0;
  // Nonzero while the viewer's 3D view, rather than its UI, has the keyboard
  // focus, e.g. not while a text field is focused (i.e. !io.WantCaptureKeyboard
  // in the viewer's context).
  int32_t keyboard_focus = 0;
  // Bumped whenever the viewer changes the camera itself rather than adopting
  // the one the browser sent (see client_camera.py): the browser adopts the
  // payload camera only when this changes, and tags the cameras it sends with
  // it.
  uint32_t camera_generation = 0;
};
static_assert(sizeof(ViewerInputState) == 16);

// The camera the controlling browser moved itself, sent to the viewer as a
// binary message on the state WebSocket. The viewer adopts its lookat,
// distance, azimuth and elevation only if its mode matches the viewer's own
// camera and it builds on the viewer's current generation (see
// client_camera.py): the browser never switches the camera mode.
constexpr uint32_t kClientCameraMagic =
    'M' | ('J' << 8) | ('C' << 16) | ('C' << 24);

struct ClientCameraMessage {
  uint32_t magic = kClientCameraMagic;
  // The ViewerInputState::camera_generation this camera builds on.
  uint32_t generation = 0;
  // The camera mode, as in mjvCamera.
  int32_t type = 0;
  int32_t fixedcamid = -1;
  int32_t trackbodyid = -1;
  int32_t orthographic = 0;
  // The camera within that mode, as in mjvCamera.
  double lookat[3] = {0, 0, 0};
  double distance = 0;
  double azimuth = 0;
  double elevation = 0;
};
static_assert(sizeof(ClientCameraMessage) == 72);

// Returns the message for `camera`, building on `generation`.
ClientCameraMessage MakeClientCameraMessage(const mjvCamera& camera,
                                            uint32_t generation);

// Parses a message made by MakeClientCameraMessage. Returns false if `size` or
// the magic is wrong.
bool ParseClientCameraMessage(const void* data, size_t size,
                              ClientCameraMessage* out);

struct StateBlockHeader {
  uint32_t tag = 0;
  uint32_t size = 0;
};
static_assert(sizeof(StateBlockHeader) == 8);

// The poses of the simulations of a batch (see batch.py and BatchedModelScene),
// streamed with every frame as the kTagBatchStates block:
//
//   [BatchStatesHeader][f32 offsets[3 * nsim]]
//   [mjtNum states[nsim * state_size]]
//   (when flags & kBatchHasStatus) [i32 status[nsim]]
//
// with state_size = mj_stateSize(model, state_sig). Written by PackBatchStates
// and read by ParseBatchStates; this header is the format's one definition.
constexpr uint8_t kBatchOthersDecorated = 1 << 0;
constexpr uint8_t kBatchHasStatus = 1 << 1;

struct BatchStatesHeader {
  uint32_t nsim = 0;
  int32_t active_sim = 0;  // 0 .. nsim - 1, or -1 if (model, data) is separate
  int32_t state_sig = 0;
  uint8_t flags = 0;  // kBatch* bitmask
  uint8_t others_visibility =
      static_cast<uint8_t>(BatchView::OthersVisibility::kVisible);
  uint8_t reserved[2] = {};
  // Sequence of the per-simulation model fields these simulations go with (see
  // BatchModelFieldsHeader::seq); 0 when there are none. The browser fetches
  // the fields from the server (GET /model?batch_fields) when it changes.
  uint32_t fields_seq = 0;
};
static_assert(sizeof(BatchStatesHeader) == 20);

// The per-sim model fields of a batched simulation, served by the web server
// next to the model rather than streamed with every state payload, since they
// change rarely:
//
//   [BatchModelFieldsHeader] then nfields times
//   [u16 name_len][name][u32 sim_bytes][nsim * sim_bytes]
//
// Written by PackBatchModelFields and read by ParseBatchModelFields.
struct BatchModelFieldsHeader {
  uint32_t seq = 0;  // changes when fields do; equal payloads may be skipped
  uint32_t nsim = 0;
  uint32_t nfields = 0;
  uint32_t reserved = 0;
};
static_assert(sizeof(BatchModelFieldsHeader) == 16);

// An extra tagged block appended to a payload by the serializer.
struct StateBlock {
  uint32_t tag = 0;
  const void* data = nullptr;
  size_t size = 0;
};

// Fixed byte size of the render state block appended after physics state.
// These are plain C structs of int/float/double members whose total size is
// fixed, independent of the model and generally negligible compared to the size
// of the physics state
constexpr size_t kRenderStateSize =
    sizeof(mjvCamera) + sizeof(mjvPerturb) + sizeof(mjvOption) +
    sizeof(mjOption) + sizeof(mjVisual) + sizeof(mjStatistic) +
    sizeof(mjrfRenderOpts) + sizeof(int32_t);

// Maximum number of extra geoms serialized per frame. Bounds the shared
// memory buffer the StateServer allocates; WebViewer truncates longer lists.
constexpr uint32_t kMaxExtraGeoms = 1024;

// Upper bound of a serialized payload, used to size the StateServer's shared
// memory buffer. `physics_bytes` is mj_stateSize(...) * sizeof(mjtNum).
size_t MaxStatePayloadSize(size_t physics_bytes);

// Serialize the complete state payload sent over the state WebSocket.
// `extra_blocks` are appended verbatim after the standard blocks.
std::vector<std::byte> SerializeStatePayload(
    uint32_t model_crc32, int32_t physics_spec, const void* physics,
    size_t physics_bytes, const mjvCamera& camera, const mjvPerturb& perturb,
    const mjvOption& vis_options, const mjOption& opt, const mjVisual& vis,
    const mjStatistic& stat, const mjrfRenderOpts& render_opts,
    int32_t draw_mode, const mjvGeom* extra_geoms, size_t extra_geom_count,
    const ViewerInputState& viewer_input,
    const std::vector<StateBlock>& extra_blocks = {});

// Parsed view into a serialized payload. Pointers alias the input buffer and
// are NOT guaranteed to be aligned; so you must memcpy the data out before use.
struct StatePayloadView {
  uint32_t model_crc32 = 0;
  int32_t physics_spec = 0;
  const std::byte* physics = nullptr;
  size_t physics_bytes = 0;  // Always a multiple of sizeof(mjtNum).
  const std::byte* render_state = nullptr;  // kRenderStateSize bytes when non-null
  const std::byte* extra_geoms = nullptr;   // extra_geom_count * sizeof(mjvGeom)
  size_t extra_geom_count = 0;
  ViewerInputState viewer_input;  // copied out; zeros if the block is missing
  const std::byte* batch_states = nullptr;  // kTagBatchStates block payload
  size_t batch_states_bytes = 0;
};

// Parses a payload produced by SerializeStatePayload. Returns false if the
// buffer is malformed (bad magic/version or out-of-bounds block). Blocks
// with unknown tags are skipped.
bool ParseStatePayload(const void* data, size_t size, StatePayloadView* out);

// A decoded kTagBatchStates block; pointers alias the payload, unaligned.
struct BatchStatesView {
  BatchStatesHeader header;
  const std::byte* offsets = nullptr;  // 3 * nsim floats
  const std::byte* states = nullptr;   // nsim * state_size mjtNum
  const std::byte* status = nullptr;   // nsim int32_t when kBatchHasStatus set
  size_t state_size = 0;               // mjtNum per simulation
};

// Decodes a kTagBatchStates block. Returns false if malformed or if the rows do
// not match `model` (mj_stateSize of the header's state_sig).
bool ParseBatchStates(const std::byte* data, size_t size, const mjModel* model,
                      BatchStatesView* out);

// One field of a decoded simulation model fields payload; aliases the payload.
struct BatchModelFieldView {
  std::string_view name;
  const std::byte* data = nullptr;  // nsim * sim_bytes
  size_t sim_bytes = 0;
};

// A decoded simulation model fields payload.
struct BatchModelFieldsView {
  BatchModelFieldsHeader header;
  std::vector<BatchModelFieldView> fields;
};

// Decodes a simulation model fields payload (GET /model?batch_fields). Returns
// false if malformed.
bool ParseBatchModelFields(const std::byte* data, size_t size,
                           BatchModelFieldsView* out);

// Packs `batch` into a kTagBatchStates block. `state_size` is the number of
// mjtNum per row of batch.states (mj_stateSize(model, batch.state_sig)).
// `fields_seq` goes into the header when the batch has model fields, else 0;
// the status array is written only when a simulation's status is nonzero.
std::vector<std::byte> PackBatchStates(const BatchView& batch,
                                       size_t state_size, uint32_t fields_seq);

// Packs batch.model_fields into a BatchModelFieldsHeader payload with sequence
// `seq`.
std::vector<std::byte> PackBatchModelFields(const BatchView& batch,
                                            uint32_t seq);

// The simulations of a batch, decoded from the wire format into buffers of its
// own (the payloads' pointers are unaligned) and exposed as the BatchView that
// BatchedModelScene draws and PickBatch picks. The poses come with every frame
// (a kTagBatchStates block); the per-sim model fields come on their own when
// their sequence changes and are kept across frames. Used by the browser
// client; the native viewer's Python bindings read the Python BatchView
// directly (batch_view_py.h).
class BatchPayload {
 public:
  // Replaces the poses with a kTagBatchStates block. Returns false, leaving no
  // poses, if `data` is malformed or its rows are not for `model`.
  bool SetStates(const std::byte* data, size_t size, const mjModel* model);
  void ClearStates();

  // Replaces the per-sim model fields with a BatchModelFieldsHeader payload.
  // Returns false, leaving no fields, if `data` is malformed.
  bool SetFields(const std::byte* data, size_t size);
  void ClearFields();

  bool has_states() const { return has_states_; }
  const BatchStatesHeader& header() const { return header_; }
  bool has_fields() const { return has_fields_; }
  uint32_t fields_seq() const { return fields_seq_; }
  uint32_t fields_nsim() const { return fields_nsim_; }

  // Returns the batch to draw, or nullptr without poses. The fields are part of
  // it when they are for the same number of simulations. Valid until the next
  // Set* or Clear* call.
  const BatchView* view();

 private:
  struct Field {
    std::string name;
    size_t sim_bytes = 0;
    std::vector<std::byte> data;
  };

  bool has_states_ = false;
  BatchStatesHeader header_;
  std::vector<float> offsets_;
  std::vector<mjtNum> states_;
  std::vector<int> status_;
  bool has_fields_ = false;
  uint32_t fields_seq_ = 0;
  uint32_t fields_nsim_ = 0;
  std::vector<Field> fields_;
  std::vector<BatchedModelField> field_views_;
  BatchView view_;
};

// A decoded render state block.
struct RenderStateView {
  mjvCamera camera;
  mjvPerturb perturb;
  mjvOption vis_options;
  mjOption opt;
  mjVisual vis;
  mjStatistic stat;
  mjrfRenderOpts render_opts;
  int32_t draw_mode;
};

// Decodes a render state block produced by the serializer. `data` must hold
// kRenderStateSize bytes (e.g. StatePayloadView::render_state).
void ParseRenderState(const std::byte* data, RenderStateView* out);

// ---------------------------------------------------------------------------
// Model bundle: the payload served as /model.
//
// A model compiled with mjPASSTHROUGH_TEXTURES stores no texture pixels; its
// MJB only carries the path of every by-reference texture (tex_adr == -1,
// path at m->paths + tex_pathadr). Those paths point at the server's
// filesystem (or into a .mjz archive), which the browser cannot open. The
// bundle therefore packs the MJB together with the encoded file bytes of every
// such texture, so one download (through the existing chunked, retried
// /model transport) carries everything the browser needs:
//
//   [ModelBundleHeader][mjb bytes]
//   nresources x { [u32 path_size][u64 data_size][path bytes][data bytes] }
//
// Paths are the exact strings found in m->paths, so the browser can match
// them without any out-of-band listing. A model without by-reference textures
// is a bundle with nresources == 0.

// "MJBD" as little-endian bytes.
constexpr uint32_t kModelBundleMagic =
    'M' | ('J' << 8) | ('B' << 16) | ('D' << 24);
constexpr uint32_t kModelBundleVersion = 1;

struct ModelBundleHeader {
  uint32_t magic = kModelBundleMagic;
  uint32_t version = kModelBundleVersion;
  uint64_t mjb_size = 0;
  uint32_t nresources = 0;
  uint32_t reserved = 0;
};
static_assert(sizeof(ModelBundleHeader) == 24);

// Serializes `m` (mj_saveModel) plus the encoded bytes of each by-reference
// texture, read with mju_openResource so local files, .mjz archives and
// registered resource providers all work. Archives are mounted into a VFS
// that lives only for the duration of this call. Textures whose file cannot
// be read are left out of the bundle (the browser then renders them untextured
// with a warning, like the native viewer) and their paths are appended to
// `unreadable`, together with the error from mju_openResource.
std::vector<std::byte> SerializeModelBundle(
    const mjModel* m, std::vector<std::string>* unreadable = nullptr);

// One by-reference texture file in a parsed bundle. Pointers alias the input
// buffer.
struct ModelBundleResource {
  std::string_view path;  // as found in mjModel::paths
  const std::byte* data = nullptr;
  size_t size = 0;
};

// Parsed view into a serialized bundle. Pointers alias the input buffer.
struct ModelBundleView {
  const std::byte* mjb = nullptr;
  size_t mjb_size = 0;
  std::vector<ModelBundleResource> resources;
};

// Parses a bundle produced by SerializeModelBundle. Returns false if the
// buffer is malformed.
bool ParseModelBundle(const void* data, size_t size, ModelBundleView* out);

// Standard CRC-32 (ISO-HDLC, poly 0xEDB88320), matching Python's zlib.crc32 so
// the fetched model bundle's checksum can be compared against the crc32 the
// Python side stamps into each state payload.
uint32_t Crc32(const void* data, size_t size);

// Fixed-capacity FIFO jitter buffer for incoming state payloads.
// Absorbs WebSocket arrival jitter (e.g. 2 packets arriving in one VSync
// interval and 0 in the next) by popping one snapshot per rendered frame,
// keeping physics state, render state (camera, perturbation, options), and
// extra geoms synchronized while dropping the oldest unconsumed snapshot when
// full so latency stays bounded.
class StateQueue {
 public:
  static constexpr size_t kMaxDepth = 3;

  struct Entry {
    std::vector<mjtNum> state;
    int sig = 0;
    bool has_render_state = false;
    RenderStateView render_state{};
    std::vector<mjvGeom> extra_geoms;
    ViewerInputState viewer_input;
    bool has_batch_states = false;
    std::vector<std::byte> batch_states;
  };

  void Push(const StatePayloadView& view) {
    const size_t count = view.physics_bytes / sizeof(mjtNum);
    Entry& slot = slots_[(head_ + size_) % kMaxDepth];
    slot.state.resize(count);
    if (count > 0 && view.physics != nullptr) {
      std::memcpy(slot.state.data(), view.physics, count * sizeof(mjtNum));
    }
    slot.sig = view.physics_spec;
    slot.has_render_state = view.render_state != nullptr;
    if (slot.has_render_state) {
      ParseRenderState(view.render_state, &slot.render_state);
    }
    slot.extra_geoms.resize(view.extra_geom_count);
    if (view.extra_geom_count > 0 && view.extra_geoms != nullptr) {
      std::memcpy(slot.extra_geoms.data(), view.extra_geoms,
                  view.extra_geom_count * sizeof(mjvGeom));
    }
    slot.viewer_input = view.viewer_input;
    slot.has_batch_states = view.batch_states != nullptr;
    slot.batch_states.resize(view.batch_states_bytes);
    if (view.batch_states_bytes > 0 && view.batch_states != nullptr) {
      std::memcpy(slot.batch_states.data(), view.batch_states,
                  view.batch_states_bytes);
    }
    if (size_ == kMaxDepth) {
      head_ = (head_ + 1) % kMaxDepth;
    } else {
      ++size_;
    }
  }

  bool Pop(Entry* out) {
    if (size_ == 0) {
      return false;
    }
    Entry& slot = slots_[head_];
    out->state.swap(slot.state);
    out->sig = slot.sig;
    out->has_render_state = slot.has_render_state;
    if (slot.has_render_state) {
      out->render_state = slot.render_state;
    }
    out->extra_geoms.swap(slot.extra_geoms);
    out->viewer_input = slot.viewer_input;
    out->has_batch_states = slot.has_batch_states;
    out->batch_states.swap(slot.batch_states);
    head_ = (head_ + 1) % kMaxDepth;
    --size_;
    return true;
  }

  void Clear() {
    head_ = 0;
    size_ = 0;
  }

  size_t Size() const { return size_; }
  bool Empty() const { return size_ == 0; }

 private:
  Entry slots_[kMaxDepth];
  size_t head_ = 0;
  size_t size_ = 0;
};

}  // namespace mujoco::studio

#endif  // MUJOCO_PYTHON_STUDIO_WEB_STATE_PAYLOAD_H_
