// Copyright 2023 DeepMind Technologies Limited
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

// Tests for engine/engine_island.c.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjxmacro.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_memory.h"
#include "src/engine/engine_thread.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::NotNull;
using ThreadTest = MujocoTest;

TEST_F(ThreadTest, SingleAndMultiThreadedMatch) {
  auto model_path = GetModelPath("humanoid/22_humanoids.xml");
  std::array<char, 1024> error;
  mjModel* model =
      mj_loadXML(model_path.c_str(), nullptr, error.data(), error.size());
  ASSERT_THAT(model, NotNull()) << error.data();
  model->opt.solver = mjSOL_CG;  // use CG solver

  mjModel* model_threaded =
      mj_loadXML(model_path.c_str(), nullptr, error.data(), error.size());
  ASSERT_THAT(model_threaded, NotNull()) << error.data();
  model_threaded->opt.solver = mjSOL_CG;  // use CG solver

  mjData* data = mj_makeData(model);
  mjData* data_threaded = mj_makeData(model_threaded);

  // warm-up rollout to get a steady state
  static constexpr int kNumWarmupSteps = 100;
  for (int i = 0; i < kNumWarmupSteps; i++) {
    mj_step(model, data);
  }

  // sync the models and data
  int spec = mjSTATE_INTEGRATION;
  int size = mj_stateSize(model, spec);
  std::vector<mjtNum> initial_state(size);
  mj_getState(model, data, initial_state.data(), spec);
  mj_setState(model_threaded, data_threaded, initial_state.data(), spec);

  // bind a threadpool to the data_threaded
  mju_threadpool(data_threaded, 10);

  for (int i = 0; i < 10; ++i) {
    mj_step(model, data);
    mj_step(model_threaded, data_threaded);
  }

  // compare the mjData's.
  {
#define X(type, name, nr, nc)                               \
  EXPECT_EQ(std::memcmp(data->name, data_threaded->name,    \
                        sizeof(type) * (model->nr) * (nc)), \
            0)                                              \
      << "mjData::" #name " differs";
    MJDATA_POINTERS
#undef X
  }

  mj_deleteData(data);
  mj_deleteModel(model);
  mj_deleteData(data_threaded);
  mj_deleteModel(model_threaded);
}

TEST_F(ThreadTest, IslandSingleAndMultiThreadedMatch) {
  auto model_path = GetModelPath("humanoid/22_humanoids.xml");
  std::array<char, 1024> error;
  mjModel* model =
      mj_loadXML(model_path.c_str(), nullptr, error.data(), error.size());
  ASSERT_THAT(model, NotNull()) << error.data();
  model->opt.solver = mjSOL_CG;               // use CG solver
  model->opt.disableflags &= ~mjDSBL_ISLAND;  // enable islands

  mjModel* model_threaded =
      mj_loadXML(model_path.c_str(), nullptr, error.data(), error.size());
  ASSERT_THAT(model_threaded, NotNull()) << error.data();
  model_threaded->opt.solver = mjSOL_CG;               // use CG solver
  model_threaded->opt.disableflags &= ~mjDSBL_ISLAND;  // enable islands

  mjData* data = mj_makeData(model);
  mjData* data_threaded = mj_makeData(model_threaded);

  // warm-up rollout to get a steady state
  static constexpr int kNumWarmupSteps = 100;
  for (int i = 0; i < kNumWarmupSteps; i++) {
    mj_step(model, data);
  }

  // sync the models and data
  int spec = mjSTATE_INTEGRATION;
  int size = mj_stateSize(model, spec);
  std::vector<mjtNum> initial_state(size);
  mj_getState(model, data, initial_state.data(), spec);
  mj_setState(model_threaded, data_threaded, initial_state.data(), spec);

  // bind a threadpool to the data_threaded
  mju_threadpool(data_threaded, 10);

  for (int i = 0; i < 10; ++i) {
    mj_step(model, data);
    mj_step(model_threaded, data_threaded);
  }

  // compare the mjData's.
  {
#define X(type, name, nr, nc)                               \
  EXPECT_EQ(std::memcmp(data->name, data_threaded->name,    \
                        sizeof(type) * (model->nr) * (nc)), \
            0)                                              \
      << "mjData::" #name " differs";
    MJDATA_POINTERS
#undef X
  }

  mj_deleteData(data);
  mj_deleteModel(model);
  mj_deleteData(data_threaded);
  mj_deleteModel(model_threaded);
}

TEST_F(ThreadTest, ResetAndCopyPreserveThreadPoolAndClearStack) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mjData* src = mj_makeData(m.get());

  mju_threadpool(d, 4);
  ASSERT_NE(d->threadpool, 0u);
  EXPECT_EQ(mju_numThread(d), 5);

  d->pstack = 128;
  mj_resetData(m.get(), d);
  EXPECT_EQ(d->pstack, 0u);
  EXPECT_EQ(mju_numThread(d), 5);

  mj_step(m.get(), src);
  mj_copyData(d, m.get(), src);
  EXPECT_NE(d->threadpool, 0u);
  EXPECT_EQ(mju_numThread(d), 5);

  mj_deleteData(src);
  mj_deleteData(d);
}

struct DispatchVerifyArgs {
  std::vector<std::atomic<int>> counts;
  std::vector<int> owner_thread;
  int heavy_task = -1;

  explicit DispatchVerifyArgs(int n) : counts(n), owner_thread(n, -1) {
    for (int i = 0; i < n; ++i) {
      counts[i].store(0, std::memory_order_relaxed);
    }
  }
};

void VerifyTaskCallback(const mjModel* m, mjData* d, void* arg, int thread_id,
                        int task_id) {
  auto* v = static_cast<DispatchVerifyArgs*>(arg);
  v->counts[task_id].fetch_add(1, std::memory_order_relaxed);
  v->owner_thread[task_id] = thread_id;
  if (task_id == v->heavy_task) {
    volatile double sink = 1.0;
    for (int k = 0; k < 2000; ++k) {
      sink = sink * 1.0001 + 0.0001;
    }
  }
}

TEST_F(ThreadTest, DispatchTaskCountsAndStealing) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody/>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, 4);
  ASSERT_EQ(mju_numThread(d), 5);

  // Test 0, 1, < W, == W, > W, and >> W tasks via mju_dispatch, including
  // skewed task loads to exercise work-stealing.
  for (int ntask : {0, 1, 2, 4, 5, 6, 7, 19, 64, 512}) {
    DispatchVerifyArgs args(ntask > 0 ? ntask : 1);
    args.heavy_task = ntask > 4 ? 0 : -1;
    mju_dispatch(m.get(), d, VerifyTaskCallback, &args, ntask);
    if (ntask == 0) {
      EXPECT_EQ(args.counts[0].load(), 0);
    }
    for (int i = 0; i < ntask; ++i) {
      EXPECT_EQ(args.counts[i].load(), 1) << "ntask=" << ntask << " i=" << i;
      EXPECT_GE(args.owner_thread[i], 0);
      EXPECT_LT(args.owner_thread[i], 5);
    }
  }

  mj_deleteData(d);
}

void MainThreadTaskCallback(const mjModel* m, mjData* d, void* arg,
                            int thread_id, int task_id) {
  auto* main_ran = static_cast<std::atomic<bool>*>(arg);
  if (thread_id == 0) {
    main_ran->store(true, std::memory_order_release);
    return;
  }
  // hold worker tasks until the main thread has run one (bounded wait)
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!main_ran->load(std::memory_order_acquire) &&
         std::chrono::steady_clock::now() < deadline) {
  }
}

TEST_F(ThreadTest, DispatchMainThreadRunsTasks) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody/>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, 4);

  // the main thread works through its own slice instead of only waiting
  std::atomic<bool> main_ran{false};
  mju_dispatchPool(m.get(), d, MainThreadTaskCallback, &main_ran, 64);
  EXPECT_TRUE(main_ran.load());

  mj_deleteData(d);
}

struct HomeSliceArgs {
  static constexpr int kWorkers = 5;
  std::atomic<int> started{0};
  std::array<std::atomic<int>, kWorkers> first_task;
  HomeSliceArgs() {
    for (auto& t : first_task) t.store(-1, std::memory_order_relaxed);
  }
};

void HomeSliceTaskCallback(const mjModel* m, mjData* d, void* arg,
                           int thread_id, int task_id) {
  auto* a = static_cast<HomeSliceArgs*>(arg);
  int expected = -1;
  if (!a->first_task[thread_id].compare_exchange_strong(expected, task_id)) {
    return;
  }
  // barrier: no thread can steal before every thread has claimed a task
  a->started.fetch_add(1, std::memory_order_acq_rel);
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (a->started.load(std::memory_order_acquire) < HomeSliceArgs::kWorkers &&
         std::chrono::steady_clock::now() < deadline) {
  }
}

TEST_F(ThreadTest, DispatchStartsEachThreadOnItsHomeSlice) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody/>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, HomeSliceArgs::kWorkers - 1);

  // 20 tasks over 5 threads: thread t owns tasks [4t, 4t+4)
  HomeSliceArgs args;
  mju_dispatchPool(m.get(), d, HomeSliceTaskCallback, &args, 20);
  for (int t = 0; t < HomeSliceArgs::kWorkers; ++t) {
    EXPECT_EQ(args.first_task[t].load(), 4 * t) << "thread " << t;
  }

  mj_deleteData(d);
}

TEST_F(ThreadTest, DispatchPoolPreservesPreexistingThreadlock) {
  static constexpr char kXml[] = "<mujoco><worldbody/></mujoco>";
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, 1);

  mj_markStack(d);
  d->threadlock = 1;
  auto noop = +[](const mjModel*, mjData*, void*, int, int) {};
  mju_dispatchPool(m.get(), d, noop, nullptr, 2);
  EXPECT_EQ(d->threadlock, 1);

  d->threadlock = 0;
  mj_freeStack(d);
  mj_deleteData(d);
}

// model with n boxes resting on a plane, one constraint island each
std::string RestingBoxes(int n) {
  std::string xml = R"(<mujoco><size memory="64M"/><worldbody>
    <geom type="plane" size="10 10 0.1"/>)";
  for (int i = 0; i < n; ++i) {
    xml += "<body pos=\"" + std::to_string(0.1 * (i % 20)) + " " +
           std::to_string(0.1 * (i / 20)) +
           " 0.0299\"><freejoint/><geom type=\"box\" size=\"0.03 0.03 0.03\"/>"
           "</body>";
  }
  return xml + "</worldbody></mujoco>";
}

TEST_F(ThreadTest, PooledIslandStepReusesStackOfFinishedTasks) {
  static constexpr int kIslands = 64;
  static constexpr int kSteps = 20;
  std::string xml = RestingBoxes(kIslands);
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  m->opt.disableflags &= ~mjDSBL_ISLAND;

  mjData* serial = mj_makeData(m.get());
  for (int i = 0; i < kSteps; ++i) {
    mj_step(m.get(), serial);
  }
  ASSERT_EQ(serial->nisland, kIslands);

  for (int nworker : {1, 3}) {
    mjData* pooled = mj_makeData(m.get());
    mju_threadpool(pooled, nworker);
    for (int i = 0; i < kSteps; ++i) {
      mj_step(m.get(), pooled);
    }

    EXPECT_EQ(std::memcmp(serial->qpos, pooled->qpos, sizeof(mjtNum) * m->nq),
              0)
        << nworker << " workers";
    EXPECT_EQ(std::memcmp(serial->qvel, pooled->qvel, sizeof(mjtNum) * m->nv),
              0)
        << nworker << " workers";

    // each thread reuses the stack of its finished islands: the peak grows with
    // the number of threads, not the number of islands
    EXPECT_LE(pooled->maxuse_stack, (nworker + 1) * serial->maxuse_stack)
        << nworker << " workers";
    mj_deleteData(pooled);
  }

  mj_deleteData(serial);
}

struct FixedStackTaskArgs {
  static constexpr int kTasks = 1000;
  static constexpr int kInts = 1000;
  std::array<int, kTasks> output;
};

void FixedStackTask(const mjModel* m, mjData* d, void* arg, int thread_id,
                    int task_id) {
  auto* a = static_cast<FixedStackTaskArgs*>(arg);
  mj_markStack(d);
  int* ints = mj_stackAllocInt(d, FixedStackTaskArgs::kInts);
  for (int i = 0; i < FixedStackTaskArgs::kInts; ++i) {
    ints[i] = task_id;
  }
  a->output[task_id] = ints[FixedStackTaskArgs::kInts - 1];
  mj_freeStack(d);
}

TEST_F(ThreadTest, DispatchPoolStackPeakBoundedByThreads) {
  static constexpr char kXml[] =
      "<mujoco><size memory=\"8M\"/><worldbody/></mujoco>";
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  static constexpr int kThreads = 4;
  mju_threadpool(d, kThreads - 1);

  FixedStackTaskArgs args;
  mju_dispatchPool(m.get(), d, FixedStackTask, &args,
                   FixedStackTaskArgs::kTasks);
  for (int i = 0; i < FixedStackTaskArgs::kTasks; ++i) {
    EXPECT_EQ(args.output[i], i);
  }

  // at most twice one task's buffer and frame per thread, as a task may be
  // split across two chunks of its thread's stack; without reuse the peak is
  // kTasks buffers
  size_t task_bytes =
      mj_stackBytes(sizeof(int) * FixedStackTaskArgs::kInts, alignof(int)) +
      512;
  EXPECT_LE(d->maxuse_stack, 2 * kThreads * task_bytes);
  EXPECT_EQ(d->pstack, 0);

  mj_deleteData(d);
}

struct UnfreedStackTaskArgs {
  static constexpr int kTasks = 200;
  std::array<int*, kTasks> buffers;
};

void UnfreedStackTask(const mjModel* m, mjData* d, void* arg, int thread_id,
                      int task_id) {
  auto* a = static_cast<UnfreedStackTaskArgs*>(arg);
  int* buffer = mj_stackAllocInt(d, 4);
  for (int i = 0; i < 4; ++i) {
    buffer[i] = task_id;
  }
  a->buffers[task_id] = buffer;
}

TEST_F(ThreadTest, DispatchPoolKeepsUnfreedStackUntilDispatchEnds) {
  static constexpr char kXml[] = "<mujoco><worldbody/></mujoco>";
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, 3);

  // as without a pool, stack that a task does not free is not reused by later
  // tasks
  UnfreedStackTaskArgs args;
  mju_dispatchPool(m.get(), d, UnfreedStackTask, &args,
                   UnfreedStackTaskArgs::kTasks);
  std::vector<int*> sorted(args.buffers.begin(), args.buffers.end());
  std::sort(sorted.begin(), sorted.end());
  for (int i = 1; i < UnfreedStackTaskArgs::kTasks; ++i) {
    EXPECT_GE(sorted[i] - sorted[i - 1], 4) << "overlapping task buffers";
  }
  EXPECT_EQ(d->pstack, 0);

  mj_deleteData(d);
}

void AllocateAvailableStackTask(const mjModel* m, mjData* d, void* arg,
                                int thread_id, int task_id) {
  // allocate twice, so that the second allocation has an existing thread stack
  for (int i = 0; i < 2; ++i) {
    mj_markStack(d);
    size_t padding = mj_stackBytes(1, 1) - 1;
    size_t bytes = mj_stackBytesAvailable(d) - padding;
    char* buffer = static_cast<char*>(mj_stackAllocByte(d, bytes, 1));
    buffer[0] = buffer[bytes - 1] = 1;
    *static_cast<size_t*>(arg) += bytes;
    mj_freeStack(d);
  }
}

TEST_F(ThreadTest, DispatchPoolTaskCanAllocateAvailableStack) {
  static constexpr char kXml[] =
      "<mujoco><size memory=\"1M\"/><worldbody/></mujoco>";
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  mjData* d = mj_makeData(m.get());
  mju_threadpool(d, 3);

  size_t allocated = 0;
  mju_dispatchPool(m.get(), d, AllocateAvailableStackTask, &allocated, 1);
  EXPECT_GT(allocated, 0);
  EXPECT_EQ(d->pstack, 0);

  mj_deleteData(d);
}

TEST_F(ThreadTest, SmallIslandSerialDispatchMatchesSingleThread) {
  // Small multi-island scene: two clusters (one small stack of boxes and one
  // isolated sphere) falling onto a plane, hitting the serial small-island
  // solver path (rem_efc < 128) across PGS, CG, and Newton.
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body pos="0 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
      <body pos="0 0 0.29">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
      <body pos="0 0 0.48">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
      <body pos="2 0 0.09">
        <freejoint/>
        <geom size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024] = "";
  for (int solver : {mjSOL_PGS, mjSOL_CG, mjSOL_NEWTON}) {
    MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    m->opt.solver = solver;
    m->opt.disableflags &= ~mjDSBL_ISLAND;

    MjDataPtr d_seq = MakeData(m);
    MjDataPtr d_mt = MakeData(m);
    mju_threadpool(d_mt.get(), 4);

    for (int i = 0; i < 10; ++i) {
      mj_step(m.get(), d_seq.get());
      mj_step(m.get(), d_mt.get());
    }
    EXPECT_GE(d_seq->nisland, 2) << "solver=" << solver;
    EXPECT_GT(d_seq->nefc, 0) << "solver=" << solver;
    EXPECT_LT(d_seq->nefc, 128) << "solver=" << solver;

    // Peak stack during mj_fwdConstraint matches single-threaded execution
    // when worker dispatch is bypassed (no threadlock stack retention).
    mj_forward(m.get(), d_seq.get());
    mj_forward(m.get(), d_mt.get());
    d_seq->maxuse_stack = 0;
    d_mt->maxuse_stack = 0;
    mj_fwdConstraint(m.get(), d_seq.get());
    mj_fwdConstraint(m.get(), d_mt.get());
    EXPECT_GT(d_seq->maxuse_stack, 0) << "solver=" << solver;
    EXPECT_EQ(d_mt->maxuse_stack, d_seq->maxuse_stack) << "solver=" << solver;
    {
#define X(type, name, nr, nc)                                                 \
  EXPECT_EQ(                                                                  \
      std::memcmp(d_seq->name, d_mt->name, sizeof(type) * (m->nr) * (nc)), 0) \
      << "solver=" << solver << " mjData::" #name " differs";
      MJDATA_POINTERS
#undef X
    }
  }
}

TEST_F(ThreadTest, DominantIslandSkewAndBalancedDispatch) {
  // Multi-box welded compound bodies produce condim=6 box-plane contacts
  // (4 corners x 6 = 24 efc rows per box geom) with only 6 DOFs per body.
  auto make_cluster_xml = [](int n_dom_boxes, int n_small_islands,
                             int boxes_per_small) {
    std::string xml =
        "<mujoco>\n"
        "  <option iterations=\"20\"/>\n"
        "  <worldbody>\n"
        "    <geom type=\"plane\" size=\"20 20 0.1\" condim=\"3\"/>\n"
        "    <body name=\"dom\" pos=\"0 0 0.045\">\n"
        "      <freejoint/>\n";
    for (int i = 0; i < n_dom_boxes; ++i) {
      xml += "      <geom type=\"box\" size=\"0.05 0.05 0.05\" pos=\"" +
             std::to_string(0.2 * i) + " 0 0\" condim=\"6\"/>\n";
    }
    xml += "    </body>\n";
    for (int k = 0; k < n_small_islands; ++k) {
      xml += "    <body name=\"isl" + std::to_string(k) + "\" pos=\"" +
             std::to_string(2.0 * k) +
             " 3 0.045\">\n"
             "      <freejoint/>\n";
      for (int b = 0; b < boxes_per_small; ++b) {
        xml += "      <geom type=\"box\" size=\"0.05 0.05 0.05\" pos=\"0 " +
               std::to_string(0.2 * b) + " 0\" condim=\"6\"/>\n";
      }
      xml += "    </body>\n";
    }
    xml += "  </worldbody>\n</mujoco>\n";
    return xml;
  };

  auto check_case = [](const std::string& xml, bool expect_rem_ge_128,
                       bool expect_balanced, bool expect_parallel) {
    char error[1024] = "";
    for (int solver : {mjSOL_PGS, mjSOL_CG, mjSOL_NEWTON}) {
      SCOPED_TRACE("solver=" + std::to_string(solver) +
                   " expect_parallel=" + std::to_string(expect_parallel));
      MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
      ASSERT_THAT(m.get(), NotNull()) << error;
      m->opt.solver = solver;
      m->opt.disableflags &= ~mjDSBL_ISLAND;

      MjDataPtr d_seq = MakeData(m);
      MjDataPtr d_mt = MakeData(m);
      mju_threadpool(d_mt.get(), 4);

      mj_forward(m.get(), d_seq.get());
      mj_forward(m.get(), d_mt.get());
      ASSERT_GE(d_seq->nisland, 2);
      ASSERT_GE(d_seq->nefc, 128);

      int max_efc = 0;
      for (int i = 0; i < d_seq->nisland; ++i) {
        max_efc = mjMAX(max_efc, d_seq->island_nefc[i]);
      }
      int rem_efc = d_seq->nefc - max_efc;
      if (expect_rem_ge_128) {
        ASSERT_GE(rem_efc, 128);
      } else {
        ASSERT_LT(rem_efc, 128);
      }
      if (expect_balanced) {
        ASSERT_GE(4 * rem_efc, d_seq->nefc);
      } else {
        ASSERT_LT(4 * rem_efc, d_seq->nefc);
      }

      // Reset peak stack so maxuse_stack measures only mj_fwdConstraint:
      // serial island solve frees each island's stack before the next starts,
      // while parallel mju_dispatchPool holds threadlock across all islands.
      d_seq->maxuse_stack = 0;
      d_mt->maxuse_stack = 0;
      mj_fwdConstraint(m.get(), d_seq.get());
      mj_fwdConstraint(m.get(), d_mt.get());
      EXPECT_GT(d_seq->maxuse_stack, 0);
      if (expect_parallel) {
        EXPECT_GT(d_mt->maxuse_stack, d_seq->maxuse_stack);
      } else {
        EXPECT_EQ(d_mt->maxuse_stack, d_seq->maxuse_stack);
      }

      // Bit-exact state parity across all pointers.
#define X(type, name, nr, nc)                                                 \
  EXPECT_EQ(                                                                  \
      std::memcmp(d_seq->name, d_mt->name, sizeof(type) * (m->nr) * (nc)), 0) \
      << "mjData::" #name " differs";
      MJDATA_POINTERS
#undef X
    }
  };

  // Balanced (50/50) with nefc >= 128 but rem_efc < 128: 3 boxes (120 efc) vs
  // 3 boxes (120 efc) under pyramidal condim=6 (4 corners x 10 rows = 40/box).
  // nefc = 240 >= 128 and 4 * 120 = 480 >= 240, yet rem_efc = 120 < 128 ->
  // serial (verifies gate uses rem_efc, not nefc).
  check_case(make_cluster_xml(/*n_dom_boxes=*/3, /*n_small_islands=*/1,
                              /*boxes_per_small=*/3),
             /*expect_rem_ge_128=*/false, /*expect_balanced=*/true,
             /*expect_parallel=*/false);

  // Skewed (>75% dominant island): 21 boxes (504 efc) vs 6 x 1-box islands
  // (144 efc). rem_efc = 144 >= 128, but 4 * 144 = 576 < 648 -> serial.
  check_case(make_cluster_xml(/*n_dom_boxes=*/21, /*n_small_islands=*/6,
                              /*boxes_per_small=*/1),
             /*expect_rem_ge_128=*/true, /*expect_balanced=*/false,
             /*expect_parallel=*/false);

  // Balanced (50/50): 6 boxes (144 efc) vs 6 boxes (144 efc).
  // rem_efc = 144 >= 128 and 4 * 144 = 576 >= 288 -> parallel.
  check_case(make_cluster_xml(/*n_dom_boxes=*/6, /*n_small_islands=*/1,
                              /*boxes_per_small=*/6),
             /*expect_rem_ge_128=*/true, /*expect_balanced=*/true,
             /*expect_parallel=*/true);
}

TEST_F(ThreadTest, DispatchUsesAtMostNTaskThreads) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody/>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mju_threadpool(d.get(), 6);
  ASSERT_EQ(mju_numThread(d.get()), 7);

  for (int ntask : {1, 2, 3, 4, 5, 6}) {
    DispatchVerifyArgs args(ntask);
    mju_dispatch(m.get(), d.get(), VerifyTaskCallback, &args, ntask);
    for (int i = 0; i < ntask; ++i) {
      EXPECT_EQ(args.counts[i].load(), 1);
      EXPECT_GE(args.owner_thread[i], 0);
      EXPECT_LT(args.owner_thread[i], ntask)
          << "excess worker ran for ntask=" << ntask;
    }
  }
}

TEST_F(ThreadTest, DispatchIdleAndWakeTransitions) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody/>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mju_threadpool(d.get(), 4);

  // alternate burst and idle-park transitions across varying task counts
  const int counts[] = {2, 16, 1, 3, 0, 5, 2, 32, 4, 2, 8};
  for (int iter = 0; iter < 4; ++iter) {
    for (int ntask : counts) {
      DispatchVerifyArgs args(ntask > 0 ? ntask : 1);
      mju_dispatch(m.get(), d.get(), VerifyTaskCallback, &args, ntask);
      for (int i = 0; i < ntask; ++i) {
        EXPECT_EQ(args.counts[i].load(), 1)
            << "iter=" << iter << " ntask=" << ntask;
        EXPECT_LT(args.owner_thread[i], ntask < 5 ? ntask : 5);
      }
    }
    // pause long enough for workers to park before next burst
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

TEST_F(ThreadTest, IslandNewtonSingleAndMultiThreadedMatch) {
  auto model_path = GetModelPath("humanoid/22_humanoids.xml");
  std::array<char, 1024> error;
  MjModelPtr model(
      mj_loadXML(model_path.c_str(), nullptr, error.data(), error.size()));
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  model->opt.solver = mjSOL_NEWTON;
  model->opt.disableflags &= ~mjDSBL_ISLAND;

  MjDataPtr data = MakeData(model);
  MjDataPtr data_threaded = MakeData(model);

  for (int i = 0; i < 100; ++i) {
    mj_step(model.get(), data.get());
  }

  int spec = mjSTATE_INTEGRATION;
  int size = mj_stateSize(model.get(), spec);
  std::vector<mjtNum> initial_state(size);
  mj_getState(model.get(), data.get(), initial_state.data(), spec);
  mj_setState(model.get(), data_threaded.get(), initial_state.data(), spec);

  mju_threadpool(data_threaded.get(), 10);

  for (int i = 0; i < 10; ++i) {
    mj_step(model.get(), data.get());
    mj_step(model.get(), data_threaded.get());
    ASSERT_GT(data->nisland, 1);
    ASSERT_GT(data_threaded->nisland, 1);
  }

  {
#define X(type, name, nr, nc)                               \
  EXPECT_EQ(std::memcmp(data->name, data_threaded->name,    \
                        sizeof(type) * (model->nr) * (nc)), \
            0)                                              \
      << "mjData::" #name " differs";
    MJDATA_POINTERS
#undef X
  }
}
}  // namespace
}  // namespace mujoco
