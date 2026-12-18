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

#include "state_payload.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string_view>
#include <vector>

#include <gtest/gtest.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"

namespace mujoco::studio {
namespace {

constexpr const char* kTwoDofXml = R"xml(
<mujoco>
  <worldbody>
    <body>
      <joint type="slide" axis="1 0 0"/>
      <joint type="hinge" axis="0 0 1"/>
      <geom type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>
)xml";

void AppendRaw(std::vector<std::byte>& buf, const void* src, size_t n) {
  const auto* bytes = static_cast<const std::byte*>(src);
  buf.insert(buf.end(), bytes, bytes + n);
}

std::vector<std::byte> PackFieldEntry(std::string_view name, uint32_t sim_bytes,
                                      const void* data, uint32_t nsim) {
  std::vector<std::byte> out;
  const uint16_t name_len = static_cast<uint16_t>(name.size());
  AppendRaw(out, &name_len, sizeof(name_len));
  AppendRaw(out, name.data(), name_len);
  AppendRaw(out, &sim_bytes, sizeof(sim_bytes));
  AppendRaw(out, data, static_cast<size_t>(sim_bytes) * nsim);
  return out;
}

class StatePayloadTest : public ::testing::Test {
 protected:
  void SetUp() override {
    char error[256] = "";
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(kTwoDofXml, nullptr, error, sizeof(error)),
        mj_deleteSpec);
    ASSERT_NE(spec, nullptr) << error;
    model_.reset(mj_compile(spec.get(), nullptr));
    ASSERT_NE(model_, nullptr);
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr,
                                                             mj_deleteModel};
};

TEST_F(StatePayloadTest, RoundTripsBlocksFromUnalignedBuffer) {
  const int32_t spec_sig = mjSTATE_INTEGRATION;
  const int state_size = mj_stateSize(model_.get(), spec_sig);
  ASSERT_GT(state_size, 0);

  std::vector<mjtNum> physics(state_size);
  for (int i = 0; i < state_size; ++i) {
    physics[i] = 0.25 * (i + 1);
  }

  mjvCamera camera;
  mjv_defaultCamera(&camera);
  camera.distance = 4.5;
  mjvPerturb perturb;
  mjv_defaultPerturb(&perturb);
  perturb.select = 1;
  mjvOption vis_options;
  mjv_defaultOption(&vis_options);
  vis_options.frame = mjFRAME_WORLD;

  mjrfRenderOpts render_opts{};
  render_opts.headlight.enable = true;
  render_opts.headlight.intensity = 1234.5f;
  render_opts.shadow.type = mjSHADOW_TYPE_SOFT;
  const int32_t draw_mode = mjDRAW_MODE_WIREFRAME;
  mjvGeom extra_geom{};
  extra_geom.type = mjGEOM_SPHERE;

  // Build kTagBatchStates for 3 simulations.
  constexpr uint32_t kNumSims = 3;
  BatchStatesHeader ws_hdr;
  ws_hdr.nsim = kNumSims;
  ws_hdr.active_sim = 1;
  ws_hdr.state_sig = mjSTATE_QPOS | mjSTATE_QVEL;
  ws_hdr.others_visibility =
      static_cast<uint8_t>(BatchView::OthersVisibility::kTransparent);
  ws_hdr.fields_seq = 7;

  const int sim_state_size = mj_stateSize(model_.get(), ws_hdr.state_sig);
  ASSERT_EQ(sim_state_size, model_->nq + model_->nv);
  std::vector<float> offsets(3 * kNumSims);
  for (size_t i = 0; i < offsets.size(); ++i) {
    offsets[i] = static_cast<float>(i) * 1.5f;
  }
  std::vector<mjtNum> batch_states(kNumSims * sim_state_size);
  for (size_t i = 0; i < batch_states.size(); ++i) {
    batch_states[i] = -10.0 + static_cast<double>(i);
  }

  std::vector<std::byte> ws_block;
  AppendRaw(ws_block, &ws_hdr, sizeof(ws_hdr));
  AppendRaw(ws_block, offsets.data(), offsets.size() * sizeof(float));
  AppendRaw(ws_block, batch_states.data(),
            batch_states.size() * sizeof(mjtNum));

  // Unknown block tag must be skipped cleanly by ParseStatePayload.
  const uint32_t unknown_payload = 0xDEADBEEFu;
  const std::vector<StateBlock> extra_blocks = {
      {kTagBatchStates, ws_block.data(), ws_block.size()},
      {999u, &unknown_payload, sizeof(unknown_payload)},
  };

  const ViewerInputState viewer_input{
      .mouse_focus = 1,
      .camera_index = 2,
      .keyboard_focus = 1,
      .camera_generation = 42,
  };
  const std::vector<std::byte> full_payload = SerializeStatePayload(
      /*model_crc32=*/0x12345678u, spec_sig, physics.data(),
      physics.size() * sizeof(mjtNum), camera, perturb, vis_options,
      model_->opt, model_->vis, model_->stat, render_opts, draw_mode,
      &extra_geom, 1, viewer_input, extra_blocks);

  // Shift by 1 byte so every multi-byte field in the buffer is unaligned.
  std::vector<std::byte> unaligned(full_payload.size() + 1, std::byte{0xAA});
  std::memcpy(unaligned.data() + 1, full_payload.data(), full_payload.size());

  StatePayloadView view;
  ASSERT_TRUE(
      ParseStatePayload(unaligned.data() + 1, full_payload.size(), &view));
  EXPECT_EQ(view.model_crc32, 0x12345678u);
  EXPECT_EQ(view.physics_spec, spec_sig);
  ASSERT_EQ(view.physics_bytes, physics.size() * sizeof(mjtNum));
  std::vector<mjtNum> decoded_physics(physics.size());
  std::memcpy(decoded_physics.data(), view.physics, view.physics_bytes);
  EXPECT_EQ(decoded_physics, physics);

  ASSERT_NE(view.render_state, nullptr);
  RenderStateView rs;
  ParseRenderState(view.render_state, &rs);
  EXPECT_DOUBLE_EQ(rs.camera.distance, 4.5);
  EXPECT_EQ(rs.perturb.select, 1);
  EXPECT_EQ(rs.vis_options.frame, mjFRAME_WORLD);
  EXPECT_TRUE(rs.render_opts.headlight.enable);
  EXPECT_FLOAT_EQ(rs.render_opts.headlight.intensity, 1234.5f);
  EXPECT_EQ(rs.render_opts.shadow.type, mjSHADOW_TYPE_SOFT);
  EXPECT_EQ(rs.draw_mode, mjDRAW_MODE_WIREFRAME);

  ASSERT_EQ(view.extra_geom_count, 1u);
  mjvGeom decoded_geom{};
  std::memcpy(&decoded_geom, view.extra_geoms, sizeof(mjvGeom));
  EXPECT_EQ(decoded_geom.type, mjGEOM_SPHERE);

  EXPECT_EQ(view.viewer_input.mouse_focus, 1);
  EXPECT_EQ(view.viewer_input.camera_index, 2);
  EXPECT_EQ(view.viewer_input.keyboard_focus, 1);
  EXPECT_EQ(view.viewer_input.camera_generation, 42u);

  ASSERT_NE(view.batch_states, nullptr);
  BatchStatesView ws_view;
  ASSERT_TRUE(ParseBatchStates(view.batch_states, view.batch_states_bytes,
                               model_.get(), &ws_view));
  EXPECT_EQ(ws_view.header.nsim, kNumSims);
  EXPECT_EQ(ws_view.header.active_sim, 1);
  EXPECT_EQ(ws_view.header.others_visibility,
            static_cast<uint8_t>(BatchView::OthersVisibility::kTransparent));
  EXPECT_EQ(ws_view.header.fields_seq, 7u);
  EXPECT_EQ(ws_view.status, nullptr);
  EXPECT_EQ(ws_view.state_size, static_cast<size_t>(sim_state_size));
  std::vector<float> decoded_offsets(offsets.size());
  std::memcpy(decoded_offsets.data(), ws_view.offsets,
              offsets.size() * sizeof(float));
  EXPECT_EQ(decoded_offsets, offsets);
  std::vector<mjtNum> decoded_states(batch_states.size());
  std::memcpy(decoded_states.data(), ws_view.states,
              batch_states.size() * sizeof(mjtNum));
  EXPECT_EQ(decoded_states, batch_states);
}

TEST_F(StatePayloadTest, RoundTripsBatchModelFieldsFromUnalignedBuffer) {
  // The per-sim model fields travel on their own (GET /model?batch_fields), not
  // inside a state payload.
  constexpr uint32_t kNumSims = 3;
  BatchModelFieldsHeader wf_hdr;
  wf_hdr.seq = 7;
  wf_hdr.nsim = kNumSims;
  wf_hdr.nfields = 2;
  const float rgba[kNumSims * 4] = {
      1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 1, 1,
  };
  const double sizes[kNumSims * 3] = {
      0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9,
  };
  std::vector<std::byte> wf_block;
  AppendRaw(wf_block, &wf_hdr, sizeof(wf_hdr));
  const auto entry0 =
      PackFieldEntry("geom_rgba", 4 * sizeof(float), rgba, kNumSims);
  const auto entry1 =
      PackFieldEntry("geom_size", 3 * sizeof(double), sizes, kNumSims);
  wf_block.insert(wf_block.end(), entry0.begin(), entry0.end());
  wf_block.insert(wf_block.end(), entry1.begin(), entry1.end());

  std::vector<std::byte> unaligned(wf_block.size() + 1, std::byte{0xAA});
  std::memcpy(unaligned.data() + 1, wf_block.data(), wf_block.size());

  BatchModelFieldsView wf_view;
  ASSERT_TRUE(
      ParseBatchModelFields(unaligned.data() + 1, wf_block.size(), &wf_view));
  EXPECT_EQ(wf_view.header.seq, 7u);
  EXPECT_EQ(wf_view.header.nsim, kNumSims);
  ASSERT_EQ(wf_view.fields.size(), 2u);
  EXPECT_EQ(wf_view.fields[0].name, "geom_rgba");
  EXPECT_EQ(wf_view.fields[0].sim_bytes, 4 * sizeof(float));
  EXPECT_EQ(std::memcmp(wf_view.fields[0].data, rgba, sizeof(rgba)), 0);
  EXPECT_EQ(wf_view.fields[1].name, "geom_size");
  EXPECT_EQ(wf_view.fields[1].sim_bytes, 3 * sizeof(double));
  EXPECT_EQ(std::memcmp(wf_view.fields[1].data, sizes, sizeof(sizes)), 0);
}

TEST_F(StatePayloadTest, RejectsMalformedAndMismatchedPayloads) {
  mjvCamera camera{};
  mjvPerturb perturb{};
  mjvOption vis_options{};
  const mjtNum physics[1] = {1.0};

  const std::vector<std::byte> valid = SerializeStatePayload(
      1u, mjSTATE_QPOS, physics, sizeof(physics), camera, perturb, vis_options,
      model_->opt, model_->vis, model_->stat, mjrfRenderOpts{},
      mjDRAW_MODE_DEFAULT, nullptr, 0, ViewerInputState{});

  StatePayloadView view;
  // Truncated header and truncated body.
  EXPECT_FALSE(ParseStatePayload(valid.data(), 4, &view));
  EXPECT_FALSE(ParseStatePayload(valid.data(), valid.size() - 1, &view));

  // Bad magic and bad version.
  auto bad_magic = valid;
  bad_magic[0] = std::byte{0};
  EXPECT_FALSE(ParseStatePayload(bad_magic.data(), bad_magic.size(), &view));

  auto bad_version = valid;
  const uint16_t wrong_version = 99;
  std::memcpy(bad_version.data() + sizeof(uint32_t), &wrong_version,
              sizeof(wrong_version));
  EXPECT_FALSE(
      ParseStatePayload(bad_version.data(), bad_version.size(), &view));

  // Physics block not a whole number of mjtNum (appended as an extra block).
  const uint8_t bad_phys[sizeof(int32_t) + 3] = {};
  const auto corrupt_phys = SerializeStatePayload(
      1u, mjSTATE_QPOS, physics, sizeof(physics), camera, perturb, vis_options,
      model_->opt, model_->vis, model_->stat, mjrfRenderOpts{},
      mjDRAW_MODE_DEFAULT, nullptr, 0, ViewerInputState{},
      {{kTagPhysicsState, bad_phys, sizeof(bad_phys)}});
  EXPECT_FALSE(
      ParseStatePayload(corrupt_phys.data(), corrupt_phys.size(), &view));

  // BatchStates validation: null data/model, nsim=0, active>=nsim, bad
  // state_sig (zero, negative, out-of-range), and wrong byte count for model.
  BatchStatesView ws_view;
  EXPECT_FALSE(ParseBatchStates(nullptr, 0, model_.get(), &ws_view));
  BatchStatesHeader ws_hdr{0, 0, mjSTATE_QPOS, 0};
  EXPECT_FALSE(ParseBatchStates(reinterpret_cast<const std::byte*>(&ws_hdr),
                                sizeof(ws_hdr), model_.get(), &ws_view));
  ws_hdr = {2, 2, mjSTATE_QPOS, 0};
  EXPECT_FALSE(ParseBatchStates(reinterpret_cast<const std::byte*>(&ws_hdr),
                                sizeof(ws_hdr), model_.get(), &ws_view));
  ws_hdr = {1, 0, 0, 0};
  EXPECT_FALSE(ParseBatchStates(reinterpret_cast<const std::byte*>(&ws_hdr),
                                sizeof(ws_hdr), model_.get(), &ws_view));
  ws_hdr = {1, 0, -1, 0};
  EXPECT_FALSE(ParseBatchStates(reinterpret_cast<const std::byte*>(&ws_hdr),
                                sizeof(ws_hdr), model_.get(), &ws_view));
  ws_hdr = {1, 0, 1 << mjNSTATE, 0};
  EXPECT_FALSE(ParseBatchStates(reinterpret_cast<const std::byte*>(&ws_hdr),
                                sizeof(ws_hdr), model_.get(), &ws_view));

  ws_hdr = {1, -1, mjSTATE_QPOS, kBatchHasStatus};
  const int32_t status_val = mjWARN_BADQPOS;
  std::vector<std::byte> ws_buf;
  AppendRaw(ws_buf, &ws_hdr, sizeof(ws_hdr));
  ws_buf.resize(sizeof(ws_hdr) + 3 * sizeof(float) +
                model_->nq * sizeof(mjtNum));
  AppendRaw(ws_buf, &status_val, sizeof(status_val));
  EXPECT_FALSE(ParseBatchStates(ws_buf.data(), ws_buf.size(), nullptr,
                                &ws_view));
  EXPECT_TRUE(
      ParseBatchStates(ws_buf.data(), ws_buf.size(), model_.get(), &ws_view));
  EXPECT_EQ(ws_view.header.active_sim, -1);
  ASSERT_NE(ws_view.status, nullptr);
  int32_t decoded_status = 0;
  std::memcpy(&decoded_status, ws_view.status, sizeof(decoded_status));
  EXPECT_EQ(decoded_status, mjWARN_BADQPOS);
  EXPECT_FALSE(ParseBatchStates(ws_buf.data(), ws_buf.size() - 1, model_.get(),
                                &ws_view));
  EXPECT_FALSE(ParseBatchStates(ws_buf.data(), ws_buf.size() + 1, model_.get(),
                                &ws_view));
  ws_hdr.active_sim = -2;
  std::memcpy(ws_buf.data(), &ws_hdr, sizeof(ws_hdr));
  EXPECT_FALSE(
      ParseBatchStates(ws_buf.data(), ws_buf.size(), model_.get(), &ws_view));
  ws_hdr.active_sim = -1;
  ws_hdr.others_visibility = 3;
  std::memcpy(ws_buf.data(), &ws_hdr, sizeof(ws_hdr));
  EXPECT_FALSE(
      ParseBatchStates(ws_buf.data(), ws_buf.size(), model_.get(), &ws_view));

  // BatchModelFields validation: null, nsim=0, and truncated entries.
  BatchModelFieldsView wf_view;
  EXPECT_FALSE(ParseBatchModelFields(nullptr, 0, &wf_view));
  BatchModelFieldsHeader wf_hdr{1, 0, 0, 0};
  EXPECT_FALSE(ParseBatchModelFields(
      reinterpret_cast<const std::byte*>(&wf_hdr), sizeof(wf_hdr), &wf_view));

  wf_hdr = {1, 2, 1, 0};
  const float values[8] = {};
  std::vector<std::byte> wf_buf;
  AppendRaw(wf_buf, &wf_hdr, sizeof(wf_hdr));
  const auto entry = PackFieldEntry("geom_rgba", 4 * sizeof(float), values, 2);
  wf_buf.insert(wf_buf.end(), entry.begin(), entry.end());
  EXPECT_TRUE(ParseBatchModelFields(wf_buf.data(), wf_buf.size(), &wf_view));
  for (size_t cut : {size_t{1}, size_t{20}, entry.size() - 1, entry.size()}) {
    EXPECT_FALSE(
        ParseBatchModelFields(wf_buf.data(), wf_buf.size() - cut, &wf_view));
  }
  // Trailing bytes and overflowing nsim * sim_bytes must be rejected.
  auto with_trailing = wf_buf;
  with_trailing.push_back(std::byte{0});
  EXPECT_FALSE(ParseBatchModelFields(with_trailing.data(), with_trailing.size(),
                                     &wf_view));
  BatchStatesHeader huge_states{0x80000001u, 0, mjSTATE_QPOS, 0};
  EXPECT_FALSE(
      ParseBatchStates(reinterpret_cast<const std::byte*>(&huge_states),
                       sizeof(huge_states), model_.get(), &ws_view));
  std::vector<std::byte> overflow_fields;
  BatchModelFieldsHeader huge_hdr{1, 0x10000u, 1, 0};
  AppendRaw(overflow_fields, &huge_hdr, sizeof(huge_hdr));
  const uint16_t name_len = 1;
  const char name = 'x';
  const uint32_t huge_sim_bytes = 0x10001u;
  AppendRaw(overflow_fields, &name_len, sizeof(name_len));
  AppendRaw(overflow_fields, &name, 1);
  AppendRaw(overflow_fields, &huge_sim_bytes, sizeof(huge_sim_bytes));
  EXPECT_FALSE(ParseBatchModelFields(overflow_fields.data(),
                                     overflow_fields.size(), &wf_view));
}

TEST_F(StatePayloadTest, BatchPayloadDecodesStatesAndFieldsIntoAView) {
  // Two simulations of QPOS rows, with status, and geom_rgba fields.
  constexpr uint32_t kNumSims = 2;
  BatchStatesHeader hdr;
  hdr.nsim = kNumSims;
  hdr.active_sim = 1;
  hdr.state_sig = mjSTATE_QPOS;
  hdr.flags = kBatchHasStatus;
  hdr.others_visibility =
      static_cast<uint8_t>(BatchView::OthersVisibility::kTransparent);
  hdr.fields_seq = 3;
  const float offsets[6] = {0, 0, 0, 2.5f, 0, 0};
  std::vector<mjtNum> rows(kNumSims * model_->nq);
  for (size_t i = 0; i < rows.size(); ++i) {
    rows[i] = 0.5 * static_cast<double>(i);
  }
  const int32_t status[2] = {0, mjWARN_BADQACC};
  std::vector<std::byte> states_buf;
  AppendRaw(states_buf, &hdr, sizeof(hdr));
  AppendRaw(states_buf, offsets, sizeof(offsets));
  AppendRaw(states_buf, rows.data(), rows.size() * sizeof(mjtNum));
  AppendRaw(states_buf, status, sizeof(status));

  BatchModelFieldsHeader fields_hdr{3, kNumSims, 1, 0};
  std::vector<float> rgba(kNumSims * 4 * model_->ngeom, 0.25f);
  std::vector<std::byte> fields_buf;
  AppendRaw(fields_buf, &fields_hdr, sizeof(fields_hdr));
  const auto entry = PackFieldEntry(
      "geom_rgba", 4 * sizeof(float) * model_->ngeom, rgba.data(), kNumSims);
  fields_buf.insert(fields_buf.end(), entry.begin(), entry.end());

  BatchPayload batch;
  EXPECT_EQ(batch.view(), nullptr);
  ASSERT_TRUE(
      batch.SetStates(states_buf.data(), states_buf.size(), model_.get()));
  ASSERT_TRUE(batch.SetFields(fields_buf.data(), fields_buf.size()));
  EXPECT_EQ(batch.fields_seq(), 3u);
  EXPECT_EQ(batch.fields_nsim(), kNumSims);

  const BatchView* view = batch.view();
  ASSERT_NE(view, nullptr);
  EXPECT_EQ(view->nsim, 2);
  EXPECT_EQ(view->active_sim, 1);
  EXPECT_EQ(view->others_visibility, BatchView::OthersVisibility::kTransparent);
  EXPECT_EQ(view->state_sig, mjSTATE_QPOS);
  EXPECT_FLOAT_EQ(view->offsets[3], 2.5f);
  EXPECT_DOUBLE_EQ(view->states[rows.size() - 1], 0.5 * (rows.size() - 1));
  ASSERT_NE(view->status, nullptr);
  EXPECT_EQ(view->status[1], mjWARN_BADQACC);
  ASSERT_EQ(view->model_fields.size(), 1u);
  EXPECT_EQ(view->model_fields[0].name, "geom_rgba");
  EXPECT_EQ(view->model_fields[0].sim_bytes, 4 * sizeof(float) * model_->ngeom);

  // Fields for another number of simulations are left out of the view, and
  // malformed payloads leave nothing behind.
  fields_hdr.nsim = 3;
  std::memcpy(fields_buf.data(), &fields_hdr, sizeof(fields_hdr));
  EXPECT_FALSE(batch.SetFields(fields_buf.data(), fields_buf.size()));
  EXPECT_FALSE(batch.has_fields());
  EXPECT_TRUE(batch.view()->model_fields.empty());
  EXPECT_FALSE(
      batch.SetStates(states_buf.data(), states_buf.size() - 1, model_.get()));
  EXPECT_EQ(batch.view(), nullptr);
  ASSERT_TRUE(
      batch.SetStates(states_buf.data(), states_buf.size(), model_.get()));
  batch.ClearStates();
  EXPECT_EQ(batch.view(), nullptr);
}

TEST_F(StatePayloadTest, PackedBatchRoundTripsThroughBatchPayload) {
  // Three simulations of QPOS rows, one diverged, with a geom_rgba field.
  constexpr int kNumSims = 3;
  const size_t state_size = static_cast<size_t>(model_->nq);
  const float offsets[3 * kNumSims] = {0, 0, 0, 1, 0, 0, 2, 0, 0};
  std::vector<mjtNum> rows(kNumSims * state_size);
  for (size_t i = 0; i < rows.size(); ++i) {
    rows[i] = 0.25 * static_cast<double>(i);
  }
  const int status[kNumSims] = {0, mjWARN_BADQACC, 0};
  std::vector<float> rgba(kNumSims * 4 * model_->ngeom, 0.5f);
  const BatchedModelField fields[1] = {
      {"geom_rgba", rgba.data(), 4 * sizeof(float) * model_->ngeom}};

  BatchView view;
  view.nsim = kNumSims;
  view.active_sim = 2;
  view.others_visibility = BatchView::OthersVisibility::kTransparent;
  view.others_decorated = true;
  view.offsets = offsets;
  view.state_sig = mjSTATE_QPOS;
  view.states = rows.data();
  view.status = status;
  view.model_fields = fields;

  const std::vector<std::byte> states_buf =
      PackBatchStates(view, state_size, /*fields_seq=*/5);
  const std::vector<std::byte> fields_buf =
      PackBatchModelFields(view, /*seq=*/5);
  EXPECT_EQ(states_buf.size(), sizeof(BatchStatesHeader) + sizeof(offsets) +
                                   rows.size() * sizeof(mjtNum) +
                                   sizeof(status));

  BatchPayload batch;
  ASSERT_TRUE(
      batch.SetStates(states_buf.data(), states_buf.size(), model_.get()));
  ASSERT_TRUE(batch.SetFields(fields_buf.data(), fields_buf.size()));
  EXPECT_EQ(batch.header().fields_seq, 5u);
  EXPECT_EQ(batch.fields_seq(), 5u);
  const BatchView* decoded = batch.view();
  ASSERT_NE(decoded, nullptr);
  EXPECT_EQ(decoded->nsim, kNumSims);
  EXPECT_EQ(decoded->active_sim, 2);
  EXPECT_EQ(decoded->others_visibility,
            BatchView::OthersVisibility::kTransparent);
  EXPECT_TRUE(decoded->others_decorated);
  EXPECT_EQ(decoded->state_sig, mjSTATE_QPOS);
  EXPECT_EQ(std::memcmp(decoded->offsets, offsets, sizeof(offsets)), 0);
  EXPECT_EQ(
      std::memcmp(decoded->states, rows.data(), rows.size() * sizeof(mjtNum)),
      0);
  ASSERT_NE(decoded->status, nullptr);
  EXPECT_EQ(decoded->status[1], mjWARN_BADQACC);
  ASSERT_EQ(decoded->model_fields.size(), 1u);
  EXPECT_EQ(decoded->model_fields[0].name, "geom_rgba");
  EXPECT_EQ(decoded->model_fields[0].sim_bytes, fields[0].sim_bytes);
  EXPECT_EQ(std::memcmp(decoded->model_fields[0].data, rgba.data(),
                        rgba.size() * sizeof(float)),
            0);

  // Without model fields the header says so, and an all-zero status is not
  // sent.
  const int zero_status[kNumSims] = {0, 0, 0};
  view.status = zero_status;
  view.model_fields = {};
  const std::vector<std::byte> bare =
      PackBatchStates(view, state_size, /*fields_seq=*/5);
  EXPECT_EQ(bare.size(), states_buf.size() - sizeof(status));
  ASSERT_TRUE(batch.SetStates(bare.data(), bare.size(), model_.get()));
  EXPECT_EQ(batch.header().fields_seq, 0u);
  EXPECT_EQ(batch.header().flags & kBatchHasStatus, 0u);
  EXPECT_EQ(batch.view()->status, nullptr);
}

uint32_t ReferenceBitwiseCrc32(const uint8_t* data, size_t size) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (~(crc & 1u) + 1u));
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

TEST(Crc32Test, MatchesIsoHdlcAndZlibVectors) {
  EXPECT_EQ(Crc32(nullptr, 0), 0x00000000u);
  EXPECT_EQ(Crc32("", 0), 0x00000000u);
  // Standard ISO-HDLC / IEEE 802.3 CRC-32 check value.
  EXPECT_EQ(Crc32("123456789", 9), 0xCBF43926u);
  // Vectors cross-checked against Python's zlib.crc32 across tail and 8-byte
  // slice boundaries.
  const uint8_t single_byte = 0x42;
  EXPECT_EQ(Crc32(&single_byte, 1), 0x4AD0CF31u);
  EXPECT_EQ(Crc32("abcdefg", 7), 0x312A6AA6u);
  EXPECT_EQ(Crc32("abcdefgh", 8), 0xAEEF2A50u);
  EXPECT_EQ(Crc32("0123456789abcde", 15), 0x1629BB92u);

  std::vector<uint8_t> pattern(4099);
  for (size_t i = 0; i < pattern.size(); ++i) {
    pattern[i] = static_cast<uint8_t>((i * 31 + 17) & 0xFFu);
  }
  EXPECT_EQ(Crc32(pattern.data(), pattern.size()), 0xFE68696Au);
}

TEST(Crc32Test, MatchesBitwiseReferenceAcrossLengthsAndAlignments) {
  std::vector<uint8_t> buf(80);
  for (size_t i = 0; i < buf.size(); ++i) {
    buf[i] = static_cast<uint8_t>((i * 73 + 19) & 0xFFu);
  }
  for (size_t offset = 0; offset < 8; ++offset) {
    for (size_t len = 0; len <= 64; ++len) {
      EXPECT_EQ(Crc32(buf.data() + offset, len),
                ReferenceBitwiseCrc32(buf.data() + offset, len))
          << "offset=" << offset << " len=" << len;
    }
  }
}

}  // namespace
}  // namespace mujoco::studio
