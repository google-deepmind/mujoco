// Copyright 2021 DeepMind Technologies Limited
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

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_util_misc.h"
#include "src/user/user_resource.h"
#include "src/user/user_vfs.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::IsNull;
using ::testing::NotNull;
using UserVfsTest = MujocoTest;

static bool HasFile(const mjVFS* vfs, const std::string& filename) {
  mjResource* resource =
      mju_openResource("", filename.c_str(), vfs, nullptr, 0);
  bool result = resource != nullptr;
  mju_closeResource(resource);
  return result;
}

struct TestProvider : public mjpResourceProvider {
  // The TestProvider will increment the value at `addr` by these amounts when
  // each callback is invoked. This can be used to verity that the correct
  // callbacks are being invoked when expected.
  enum CallbackValues {
    Mounted = 100,
    Unmounted = 200,
    Opened = 300,
    Read = 400,
    Closed = 500,
  };

  explicit TestProvider(int* addr) {
    mjp_defaultProvider(this);
    prefix = "test";
    data = addr;

    mount = [](mjResource* res) {
      *(int*)res->provider->data += Mounted;
      return 1;
    };
    unmount = [](mjResource* res) {
      *(int*)res->provider->data += Unmounted;
      return 1;
    };
    open = [](mjResource* res) {
      *(int*)res->provider->data += Opened;
      return 1;
    };
    read = [](mjResource* res, const void** out) {
      *(int*)res->provider->data += Read;
      *out = res->provider->data;
      return (int)sizeof(int);
    };
    close = [](mjResource* res) { *(int*)res->provider->data += Closed; };
  }
};

TEST_F(UserVfsTest, AddMissingFileDoesNotCreateBuffer) {
  const std::string dir = GetTestDataFilePath("user/testdata/");
  constexpr char filename[] = "missing_vfs_input_file.dat";
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  EXPECT_EQ(mj_addFileVFS(&vfs, dir.c_str(), filename), -1);
  EXPECT_FALSE(mj_containsFileVFS(&vfs, dir.c_str(), filename));
  EXPECT_FALSE(HasFile(&vfs, filename));
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AddEmptyFile) {
  const std::string dir = testing::TempDir();
  constexpr char filename[] = "mujoco_vfs_empty_file.dat";
  const std::string path = dir + filename;
  std::FILE* file = std::fopen(path.c_str(), "wb");
  ASSERT_THAT(file, NotNull());
  ASSERT_EQ(std::fclose(file), 0);

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  EXPECT_EQ(mj_addFileVFS(&vfs, dir.c_str(), filename), 0);
  EXPECT_TRUE(mj_containsFileVFS(&vfs, dir.c_str(), filename));
  mjResource* resource = mju_openResource("", filename, &vfs, nullptr, 0);
  ASSERT_THAT(resource, NotNull());
  const void* buffer = nullptr;
  EXPECT_EQ(mju_readResource(resource, &buffer), 0);
  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
  EXPECT_EQ(std::remove(path.c_str()), 0);
}

TEST_F(UserVfsTest, AddFile) {
  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file1 = "activation.xml";
  std::string file2 = "damper.xml";
  std::string file3 = "refsite.xml";

  std::FILE* fp1 = std::fopen((dir + file1).c_str(), "r");
  ASSERT_THAT(fp1, NotNull()) << "Input file1 missing.";
  std::fclose(fp1);

  std::FILE* fp2 = std::fopen((dir + file2).c_str(), "r");
  ASSERT_THAT(fp2, NotNull()) << "Input file2 missing.";
  std::fclose(fp2);

  std::FILE* fp3 = std::fopen((dir + file3).c_str(), "r");
  ASSERT_THAT(fp3, NotNull()) << "Input file3 missing.";
  std::fclose(fp3);

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  EXPECT_FALSE(HasFile(&vfs, file1));
  EXPECT_THAT(mj_addFileVFS(&vfs, dir.c_str(), file1.c_str()), 0);
  EXPECT_TRUE(HasFile(&vfs, file1));

  EXPECT_THAT(mj_addFileVFS(&vfs, dir.c_str(), file2.c_str()), 0);
  EXPECT_TRUE(HasFile(&vfs, file1));
  EXPECT_TRUE(HasFile(&vfs, file2));

  EXPECT_THAT(mj_addFileVFS(&vfs, dir.c_str(), file3.c_str()), 0);
  EXPECT_TRUE(HasFile(&vfs, file1.c_str()));
  EXPECT_TRUE(HasFile(&vfs, file2.c_str()));
  EXPECT_TRUE(HasFile(&vfs, file3.c_str()));

  mj_deleteFileVFS(&vfs, file1.c_str());
  EXPECT_FALSE(HasFile(&vfs, file1.c_str()));
  EXPECT_TRUE(HasFile(&vfs, file2.c_str()));
  EXPECT_TRUE(HasFile(&vfs, file3.c_str()));

  mj_deleteFileVFS(&vfs, file3.c_str());
  EXPECT_FALSE(HasFile(&vfs, file1.c_str()));
  EXPECT_TRUE(HasFile(&vfs, file2.c_str()));
  EXPECT_FALSE(HasFile(&vfs, file3.c_str()));

  mj_deleteFileVFS(&vfs, file2.c_str());
  EXPECT_FALSE(HasFile(&vfs, file1.c_str()));
  EXPECT_FALSE(HasFile(&vfs, file2.c_str()));
  EXPECT_FALSE(HasFile(&vfs, file3.c_str()));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AddFileStripPath) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file1 = "activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file1.c_str());

  EXPECT_TRUE(HasFile(&vfs, file1));
  EXPECT_TRUE(HasFile(&vfs, dir + file1));
  EXPECT_TRUE(HasFile(&vfs, "some/dir/" + file1));
  EXPECT_TRUE(HasFile(&vfs, "some/dir\\" + file1));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, NullDirectory) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  const std::string file = "engine/testdata/actuation/activation.xml";
  const std::string path = GetTestDataFilePath(file);
  mj_addFileVFS(&vfs, nullptr, path.c_str());

  EXPECT_TRUE(HasFile(&vfs, "activation.xml"));
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AddFileRepeat) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file1 = "activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file1.c_str());

  EXPECT_TRUE(HasFile(&vfs, file1));
  EXPECT_THAT(mj_addFileVFS(&vfs, "dir/", file1.c_str()), 2);

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, DeleteFile) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file1 = "activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file1.c_str());

  EXPECT_TRUE(HasFile(&vfs, file1));
  EXPECT_THAT(mj_deleteFileVFS(&vfs, file1.c_str()), 0);
  EXPECT_FALSE(HasFile(&vfs, file1));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, DeleteFileStripPath) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file = "activation.xml";
  std::string fileUpper = "Activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file.c_str());

  EXPECT_TRUE(HasFile(&vfs, file));
  EXPECT_THAT(mj_deleteFileVFS(&vfs, ("dir\\" + fileUpper).c_str()), 0);
  EXPECT_FALSE(HasFile(&vfs, file));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, DeleteFileRepeat) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file = "activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file.c_str());

  EXPECT_TRUE(HasFile(&vfs, file));
  EXPECT_THAT(mj_deleteFileVFS(&vfs, file.c_str()), 0);
  EXPECT_FALSE(HasFile(&vfs, file));
  EXPECT_THAT(mj_deleteFileVFS(&vfs, file.c_str()), -1);

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, ContainsBuffer) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  std::string buffer = "<mujoco/>";
  const void* ptr = static_cast<const void*>(buffer.c_str());
  mj_addBufferVFS(&vfs, "model", ptr, buffer.size());

  EXPECT_TRUE(mj_containsBufferVFS(&vfs, "model"));
  EXPECT_FALSE(mj_containsBufferVFS(&vfs, "nonexistent"));
  EXPECT_FALSE(mj_containsBufferVFS(&vfs, "Model"));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, ContainsFile) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr char path[] = "engine/testdata/actuation/";
  const std::string dir = GetTestDataFilePath(path);
  std::string file = "activation.xml";
  mj_addFileVFS(&vfs, dir.c_str(), file.c_str());

  EXPECT_TRUE(mj_containsFileVFS(&vfs, dir.c_str(), file.c_str()));
  EXPECT_TRUE(mj_containsFileVFS(&vfs, nullptr, (dir + file).c_str()));
  EXPECT_TRUE(mj_containsFileVFS(&vfs, nullptr, "Activation.xml"));
  EXPECT_TRUE(mj_containsFileVFS(&vfs, "some/dir/", "activation.xml"));
  EXPECT_FALSE(mj_containsFileVFS(&vfs, nullptr, "nonexistent.xml"));

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AddBuffer) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  std::string buffer = "<mujoco/>";
  mj_addBufferVFS(&vfs, "model", static_cast<const void*>(buffer.c_str()),
                  buffer.size());
  std::array<char, 1024> error;
  mjModel* model = mj_loadXML("model", &vfs, error.data(), error.size());
  ASSERT_THAT(model, NotNull()) << error.data();
  mj_deleteModel(model);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AddBufferRepeat) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  std::string buffer = "<mujoco/>";
  const void* ptr = static_cast<const void*>(buffer.c_str());
  mj_addBufferVFS(&vfs, "model", ptr, buffer.size());
  int result = mj_addBufferVFS(&vfs, "model", ptr, buffer.size());
  EXPECT_EQ(result, 2);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, BufferPath) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  std::string buffer = "<mujoco/>";
  const void* ptr = static_cast<const void*>(buffer.c_str());
  mj_addBufferVFS(&vfs, "dir/model", ptr, buffer.size());
  EXPECT_TRUE(HasFile(&vfs, "files/../dir/model"));
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, Timestamps) {
  static constexpr char cube[] = R"(
  v -0.500000 -0.500000  0.500000
  v  0.500000 -0.500000  0.500000
  v -0.500000  0.500000  0.500000
  v  0.500000  0.500000  0.500000
  v -0.500000  0.500000 -0.500000
  v  0.500000  0.500000 -0.500000
  v -0.500000 -0.500000 -0.500000
  v  0.500000 -0.500000 -0.500000)";

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "cube.obj", cube, sizeof(cube));

  mjResource* resource = mju_openResource("", "cube.obj", &vfs, nullptr, 0);

  // same timestamps
  EXPECT_EQ(mju_isModifiedResource(resource, resource->timestamp), 0);

  // different or null timestamps
  EXPECT_EQ(mju_isModifiedResource(resource, "QQ=="), 1);
  EXPECT_EQ(mju_isModifiedResource(resource, nullptr), 1);

  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, MountUnmount) {
  int test = 0;
  int expect = 0;
  TestProvider provider(&test);

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mjResource* res = mju_openResource("", "/some/path/foo", &vfs, nullptr, 0);
  EXPECT_THAT(res, IsNull());
  EXPECT_EQ(test, expect);

  mj_mountVFS(&vfs, "/some/path", &provider);
  expect += TestProvider::Mounted;
  EXPECT_EQ(test, expect);

  res = mju_openResource("", "/some/path/foo", &vfs, nullptr, 0);
  expect += TestProvider::Opened;
  EXPECT_THAT(res, NotNull());
  EXPECT_EQ(test, expect);

  const void* buffer = nullptr;
  const int size = mju_readResource(res, &buffer);
  expect += TestProvider::Read;
  EXPECT_THAT(buffer, NotNull());
  EXPECT_GT(size, 0);
  EXPECT_EQ(test, expect);

  mju_closeResource(res);
  expect += TestProvider::Closed;
  EXPECT_EQ(test, expect);

  mj_unmountVFS(&vfs, "/some/path");
  expect += TestProvider::Unmounted;
  EXPECT_EQ(test, expect);

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, AutoMountProviders) {
  int test = 0;
  int expect = 0;

  TestProvider provider(&test);
  mjp_registerProvider(&provider);

  mjVFS vfs;
  mj_defaultVFS(&vfs);

  mjResource* res = mju_openResource("", "test:foo", &vfs, nullptr, 0);
  expect += TestProvider::Mounted + TestProvider::Opened;
  EXPECT_THAT(res, NotNull());

  mju_closeResource(res);
  expect += TestProvider::Closed;
  EXPECT_EQ(test, expect);

  mj_deleteVFS(&vfs);
  expect += TestProvider::Unmounted;
  EXPECT_EQ(test, expect);
}

TEST_F(UserVfsTest, StackedMounts) {
  int test1 = 0;
  int test2 = 1000;
  int test3 = 1000000;
  int expect1 = test1;
  int expect2 = test2;
  int expect3 = test3;

  TestProvider provider1(&test1);
  TestProvider provider2(&test2);
  TestProvider provider3(&test3);

  mjVFS vfs;
  mj_defaultVFS(&vfs);

  mj_mountVFS(&vfs, "/some/path", &provider1);
  mj_mountVFS(&vfs, "/some/path/further/down/very/deep", &provider2);
  mj_mountVFS(&vfs, "/some/path/further/down", &provider3);
  expect1 += TestProvider::Mounted;
  expect2 += TestProvider::Mounted;
  expect3 += TestProvider::Mounted;
  EXPECT_EQ(test1, expect1);
  EXPECT_EQ(test2, expect2);
  EXPECT_EQ(test3, expect3);

  mjResource* res1 = mju_openResource("", "/some/path/foo", &vfs, nullptr, 0);
  expect1 += TestProvider::Opened;
  EXPECT_EQ(test1, expect1);
  EXPECT_EQ(test2, expect2);
  EXPECT_EQ(test3, expect3);

  mjResource* res2 =
      mju_openResource("", "/some/path/further/down/foo", &vfs, nullptr, 0);
  expect3 += TestProvider::Opened;
  EXPECT_EQ(test1, expect1);
  EXPECT_EQ(test2, expect2);
  EXPECT_EQ(test3, expect3);

  mjResource* res3 = mju_openResource(
      "", "/some/path/further/down/very/deep/foo", &vfs, nullptr, 0);
  expect2 += TestProvider::Opened;
  EXPECT_EQ(test1, expect1);
  EXPECT_EQ(test2, expect2);
  EXPECT_EQ(test3, expect3);

  mju_closeResource(res1);
  mju_closeResource(res2);
  mju_closeResource(res3);
  expect1 += TestProvider::Closed;
  expect2 += TestProvider::Closed;
  expect3 += TestProvider::Closed;

  mj_deleteVFS(&vfs);
  expect1 += TestProvider::Unmounted;
  expect2 += TestProvider::Unmounted;
  expect3 += TestProvider::Unmounted;
  EXPECT_EQ(test1, expect1);
  EXPECT_EQ(test2, expect2);
  EXPECT_EQ(test3, expect3);
}

TEST_F(UserVfsTest, MoveVfs) {
  // Create and move a VFS to another address.
  mjVFS* original = new mjVFS();
  mj_defaultVFS(original);
  mjVFS vfs = *original;
  delete original;

  std::string buffer = "<mujoco/>";
  mj_addBufferVFS(&vfs, "model", static_cast<const void*>(buffer.c_str()),
                  buffer.size());

  mjResource* resource = mju_openResource("", "model", &vfs, nullptr, 0);
  ASSERT_THAT(resource, NotNull());

  const void* out = nullptr;
  const int size = mju_readResource(resource, &out);
  EXPECT_GT(size, 0);
  EXPECT_THAT(out, NotNull());

  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, BufferProviderFnv1aHashAndTimestampSize) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  const std::string content = "test buffer for fnv1a hash verification";
  mj_addBufferVFS(&vfs, "test.txt", content.data(), content.size());

  mjResource* resource = mju_openResource("", "test.txt", &vfs, nullptr, 0);
  ASSERT_THAT(resource, NotNull());

  std::uint64_t actual_hash = 0;
  mju_decodeBase64(reinterpret_cast<std::uint8_t*>(&actual_hash),
                   resource->timestamp);

  std::uint64_t expected_hash = 0xcbf29ce484222325ULL;
  static constexpr std::uint64_t prime = 0x100000001b3ULL;
  for (std::uint8_t b : content) {
    expected_hash ^= b;
    expected_hash *= prime;
  }
  EXPECT_EQ(actual_hash, expected_hash);

  mj_addBufferVFS(&vfs, "empty.txt", "", 0);
  mjResource* empty_res = mju_openResource("", "empty.txt", &vfs, nullptr, 0);
  ASSERT_THAT(empty_res, NotNull());
  EXPECT_EQ(mju_isModifiedResource(empty_res, ""), 1);

  const std::string dir = GetTestDataFilePath("engine/testdata/actuation/");
  ASSERT_EQ(mj_addFileVFS(&vfs, dir.c_str(), "activation.xml"), 0);
  mjResource* file_res =
      mju_openResource("", "activation.xml", &vfs, nullptr, 0);
  ASSERT_THAT(file_res, NotNull());
  const void* file_buf = nullptr;
  int file_sz = mju_readResource(file_res, &file_buf);
  ASSERT_GT(file_sz, 0);
  std::uint64_t actual_file_hash = 0;
  mju_decodeBase64(reinterpret_cast<std::uint8_t*>(&actual_file_hash),
                   file_res->timestamp);
  std::uint64_t expected_file_hash = 0xcbf29ce484222325ULL;
  const auto* file_bytes = static_cast<const std::uint8_t*>(file_buf);
  for (int i = 0; i < file_sz; ++i) {
    expected_file_hash ^= file_bytes[i];
    expected_file_hash *= prime;
  }
  EXPECT_EQ(actual_file_hash, expected_file_hash);

  mju_closeResource(file_res);
  mju_closeResource(empty_res);
  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, MountNullCallbackDoesNotCrash) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mjpResourceProvider provider;
  mjp_defaultProvider(&provider);
  provider.prefix = "nop_mount";
  EXPECT_EQ(provider.mount, nullptr);

  EXPECT_EQ(mj_mountVFS(&vfs, "nop_mount:", &provider), 0);

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, DuplicateAndReentrantMountNoDoubleFree) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  EXPECT_EQ(mj_addBufferVFS(&vfs, "dup.txt", "a", 1), 0);
  EXPECT_EQ(mj_addBufferVFS(&vfs, "dup.txt", "b", 1), 2);

  int inner_state = 0;
  TestProvider inner_provider(&inner_state);

  struct ReentrantState {
    mjVFS* vfs = nullptr;
    mjpResourceProvider* inner = nullptr;
    int sentinel = 42;
  } state{&vfs, &inner_provider};

  mjpResourceProvider outer_provider;
  mjp_defaultProvider(&outer_provider);
  outer_provider.prefix = "outer";
  outer_provider.data = &state;
  outer_provider.mount = [](mjResource* res) {
    auto* s = static_cast<ReentrantState*>(res->provider->data);
    res->data = &s->sentinel;
    EXPECT_EQ(mj_mountVFS(s->vfs, "/dup/path", s->inner), 2);
    EXPECT_EQ(mj_addBufferVFS(s->vfs, "/dup/path", "x", 1), 2);
    return 1;
  };
  outer_provider.unmount = [](mjResource* res) {
    res->data = nullptr;
    return 1;
  };

  EXPECT_EQ(mj_mountVFS(&vfs, "/dup/path", &outer_provider), 0);
  EXPECT_EQ(inner_state, 0);

  mj_deleteVFS(&vfs);
  EXPECT_EQ(inner_state, 0);
}

TEST_F(UserVfsTest, ConcurrentDuplicateBufferMountNoDoubleFree) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  constexpr int kNumThreads = 8;
  std::atomic<bool> start{false};
  std::atomic<int> success_count{0};
  std::atomic<int> repeated_count{0};
  std::vector<std::thread> threads;
  threads.reserve(kNumThreads);

  for (int i = 0; i < kNumThreads; ++i) {
    threads.emplace_back([&]() {
      while (!start.load(std::memory_order_acquire)) {
      }
      int rc = mj_addBufferVFS(&vfs, "race.txt", "data", 4);
      if (rc == 0) {
        success_count.fetch_add(1, std::memory_order_relaxed);
      } else if (rc == 2) {
        repeated_count.fetch_add(1, std::memory_order_relaxed);
      }
    });
  }
  start.store(true, std::memory_order_release);
  for (auto& t : threads) {
    t.join();
  }

  EXPECT_EQ(success_count.load(), 1);
  EXPECT_EQ(repeated_count.load(), kNumThreads - 1);

  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, ConcurrentLazyBufferHash) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  const std::string content = "concurrent lazy fnv1a hash payload";
  ASSERT_EQ(mj_addBufferVFS(&vfs, "shared.txt", content.data(), content.size()),
            0);

  std::uint64_t expected_hash = 0xcbf29ce484222325ULL;
  for (std::uint8_t b : content) {
    expected_hash ^= b;
    expected_hash *= 0x100000001b3ULL;
  }

  constexpr int kNumThreads = 8;
  std::atomic<bool> start{false};
  std::atomic<int> matches{0};
  std::vector<std::thread> threads;
  threads.reserve(kNumThreads);
  for (int i = 0; i < kNumThreads; ++i) {
    threads.emplace_back([&]() {
      while (!start.load(std::memory_order_acquire)) {
      }
      mjResource* res = mju_openResource("", "shared.txt", &vfs, nullptr, 0);
      if (res != nullptr) {
        std::uint64_t actual = 0;
        mju_decodeBase64(reinterpret_cast<std::uint8_t*>(&actual),
                         res->timestamp);
        if (actual == expected_hash &&
            mju_isModifiedResource(res, res->timestamp) == 0) {
          matches.fetch_add(1, std::memory_order_relaxed);
        }
        mju_closeResource(res);
      }
    });
  }
  start.store(true, std::memory_order_release);
  for (auto& t : threads) {
    t.join();
  }

  EXPECT_EQ(matches.load(), kNumThreads);
  mj_deleteVFS(&vfs);
}

TEST_F(UserVfsTest, UnmountDeferredWhileResourceOpen) {
  struct HeapProvider : mjpResourceProvider {
    std::string payload;
    std::atomic<int>* unmounts;
    std::atomic<int>* closes;
    HeapProvider(std::string text, std::atomic<int>* u, std::atomic<int>* c)
        : payload(std::move(text)), unmounts(u), closes(c) {
      mjp_defaultProvider(this);
      open = [](mjResource*) { return 1; };
      read = [](mjResource* res, const void** out) {
        const auto* self = static_cast<const HeapProvider*>(res->provider);
        *out = self->payload.data();
        return static_cast<int>(self->payload.size());
      };
      close = [](mjResource* res) {
        const auto* self = static_cast<const HeapProvider*>(res->provider);
        self->closes->fetch_add(1, std::memory_order_relaxed);
      };
      unmount = [](mjResource* res) {
        const auto* self = static_cast<const HeapProvider*>(res->provider);
        self->unmounts->fetch_add(1, std::memory_order_relaxed);
        delete self;
        return 0;
      };
    }
  };

  std::atomic<int> unmounts1{0};
  std::atomic<int> closes1{0};
  std::atomic<int> unmounts2{0};
  std::atomic<int> closes2{0};

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  ASSERT_EQ(mj_mountVFS(&vfs, "item.txt",
                        new HeapProvider("v1", &unmounts1, &closes1)),
            0);

  mjResource* res1 = mju_openResource("", "item.txt", &vfs, nullptr, 0);
  ASSERT_THAT(res1, NotNull());

  // Unmount removes the path immediately but keeps the provider alive.
  ASSERT_EQ(mj_unmountVFS(&vfs, "item.txt"), 0);
  EXPECT_FALSE(mj_containsBufferVFS(&vfs, "item.txt"));
  EXPECT_EQ(unmounts1.load(), 0);

  const void* buf1 = nullptr;
  ASSERT_EQ(mju_readResource(res1, &buf1), 2);
  EXPECT_EQ(std::memcmp(buf1, "v1", 2), 0);

  // Re-mounting the same name succeeds while the retired mount is still open.
  ASSERT_EQ(mj_mountVFS(&vfs, "item.txt",
                        new HeapProvider("v2", &unmounts2, &closes2)),
            0);
  mjResource* res2 = mju_openResource("", "item.txt", &vfs, nullptr, 0);
  ASSERT_THAT(res2, NotNull());
  const void* buf2 = nullptr;
  ASSERT_EQ(mju_readResource(res2, &buf2), 2);
  EXPECT_EQ(std::memcmp(buf2, "v2", 2), 0);

  // An idle mount unmounts synchronously even while another resource is open.
  std::atomic<int> idle_unmounts{0};
  std::atomic<int> idle_closes{0};
  ASSERT_EQ(mj_mountVFS(&vfs, "idle.txt",
                        new HeapProvider("v0", &idle_unmounts, &idle_closes)),
            0);
  ASSERT_EQ(mj_unmountVFS(&vfs, "idle.txt"), 0);
  EXPECT_EQ(idle_unmounts.load(), 1);

  // Retired unmount runs once its own open resource closes, even with res2
  // open.
  mju_closeResource(res1);
  EXPECT_EQ(closes1.load(), 1);
  EXPECT_EQ(unmounts1.load(), 1);
  EXPECT_EQ(unmounts2.load(), 0);

  mju_closeResource(res2);
  EXPECT_EQ(closes2.load(), 1);
  EXPECT_EQ(unmounts2.load(), 0);

  mj_deleteVFS(&vfs);
  EXPECT_EQ(unmounts2.load(), 1);
}

TEST_F(UserVfsTest, UnmountWhileOpenThenDeleteVfs) {
  struct Counts {
    int closes = 0;
    int unmounts = 0;
  } counts;

  mjpResourceProvider provider;
  mjp_defaultProvider(&provider);
  provider.data = &counts;
  provider.open = [](mjResource*) { return 1; };
  provider.close = [](mjResource* res) {
    auto* c = static_cast<Counts*>(res->provider->data);
    EXPECT_EQ(c->unmounts, 0);
    ++c->closes;
  };
  provider.unmount = [](mjResource* res) {
    auto* c = static_cast<Counts*>(res->provider->data);
    EXPECT_EQ(c->closes, 1);
    ++c->unmounts;
    return 0;
  };

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  ASSERT_EQ(mj_mountVFS(&vfs, "item.txt", &provider), 0);
  mjResource* res = mju_openResource("", "item.txt", &vfs, nullptr, 0);
  ASSERT_THAT(res, NotNull());

  ASSERT_EQ(mj_unmountVFS(&vfs, "item.txt"), 0);
  EXPECT_EQ(counts.unmounts, 0);

  mock_warning_handler.ExpectWarnings("VFS destroyed with 1 open resources");
  mj_deleteVFS(&vfs);
  EXPECT_EQ(counts.closes, 1);
  EXPECT_EQ(counts.unmounts, 1);
}

TEST_F(UserVfsTest, UnmountDeferredWhileOpenInFlight) {
  for (int open_result : {0, 1}) {
    struct Gate {
      std::mutex mu;
      std::condition_variable cv;
      bool entered = false;
      bool proceed = false;
      int result = 0;
      std::atomic<int> unmounts{0};
    } gate;
    gate.result = open_result;

    mjpResourceProvider* provider = new mjpResourceProvider();
    mjp_defaultProvider(provider);
    provider->data = &gate;
    provider->open = [](mjResource* res) {
      auto* g = static_cast<Gate*>(res->provider->data);
      std::unique_lock<std::mutex> lock(g->mu);
      g->entered = true;
      g->cv.notify_one();
      g->cv.wait(lock, [&]() { return g->proceed; });
      return g->result;
    };
    provider->unmount = [](mjResource* res) {
      auto* g = static_cast<Gate*>(res->provider->data);
      g->unmounts.fetch_add(1, std::memory_order_release);
      delete res->provider;
      return 0;
    };

    mjVFS vfs;
    mj_defaultVFS(&vfs);
    ASSERT_EQ(mj_mountVFS(&vfs, "gate.txt", provider), 0);

    mjResource* opened = nullptr;
    std::thread opener(
        [&]() { opened = mju_openResource("", "gate.txt", &vfs, nullptr, 0); });

    {
      std::unique_lock<std::mutex> lock(gate.mu);
      gate.cv.wait(lock, [&]() { return gate.entered; });
    }

    EXPECT_EQ(mj_unmountVFS(&vfs, "gate.txt"), 0);
    EXPECT_EQ(gate.unmounts.load(std::memory_order_acquire), 0);

    {
      std::lock_guard<std::mutex> lock(gate.mu);
      gate.proceed = true;
    }
    gate.cv.notify_one();
    opener.join();

    if (open_result == 0) {
      EXPECT_THAT(opened, IsNull());
      EXPECT_EQ(gate.unmounts.load(std::memory_order_acquire), 1);
    } else {
      ASSERT_THAT(opened, NotNull());
      EXPECT_EQ(gate.unmounts.load(std::memory_order_acquire), 0);
      mju_closeResource(opened);
      EXPECT_EQ(gate.unmounts.load(std::memory_order_acquire), 1);
    }

    mj_deleteVFS(&vfs);
  }
}

TEST_F(UserVfsTest, ConcurrentBufferReadAndDelete) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);

  const std::string payload(1024, 'a');
  std::atomic<bool> done{false};
  std::atomic<int> bad_reads{0};
  std::atomic<int> good_reads{0};
  std::vector<std::thread> readers;
  readers.reserve(4);
  for (int i = 0; i < 4; ++i) {
    readers.emplace_back([&]() {
      while (!done.load(std::memory_order_acquire)) {
        mjResource* res = mju_openResource("", "buf.bin", &vfs, nullptr, 0);
        if (res != nullptr) {
          const void* out = nullptr;
          int n = mju_readResource(res, &out);
          if (n != static_cast<int>(payload.size()) ||
              std::memcmp(out, payload.data(), payload.size()) != 0) {
            bad_reads.fetch_add(1, std::memory_order_relaxed);
          } else {
            good_reads.fetch_add(1, std::memory_order_relaxed);
          }
          mju_closeResource(res);
        }
      }
    });
  }

  for (int i = 0;
       i < 200 || (good_reads.load(std::memory_order_relaxed) == 0 && i < 5000);
       ++i) {
    EXPECT_EQ(mj_addBufferVFS(&vfs, "buf.bin", payload.data(), payload.size()),
              0);
    if (i < 200) {
      std::this_thread::yield();
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(mj_deleteFileVFS(&vfs, "buf.bin"), 0);
  }
  done.store(true, std::memory_order_release);
  for (auto& t : readers) {
    t.join();
  }

  EXPECT_GT(good_reads.load(), 0);
  EXPECT_EQ(bad_reads.load(), 0);
  mj_deleteVFS(&vfs);
}

}  // namespace
}  // namespace mujoco
