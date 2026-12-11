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

// Tests for user/user_cache.cc

#include <cstring>
#include <memory>
#include <string>
#include <optional>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"
#include "src/user/user_cache.h"
#include "src/user/user_vfs.h"
#include "src/user/user_resource.h"

namespace mujoco {

using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::StrEq;

using CacheTest = MujocoTest;

namespace {

constexpr int kMaxSize = 100;  // in bytes
constexpr std::string kText = "Hello World";
constexpr std::string kTestId = "Test";
constexpr std::string kModel = "myModel";
constexpr std::string kFile = "hello.txt";

constexpr char kTextCacheTag = 'x';

void CacheText(mjCCache& cache, const std::string& id, const std::string& model,
               const std::string& name, const std::string& text) {
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, name.c_str(), text.data(), text.size());
  mjResource* resource = mju_openResource("", name.c_str(), &vfs, nullptr, 0);
  std::shared_ptr<const void> data(&text, +[](const void* data) {});
  cache.Insert(model, id, resource, data, text.size(), &kTextCacheTag);
  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
}

std::optional<std::string> GetCachedText(mjCCache& cache, const std::string& id,
                                         const std::string& model,
                                         const std::string& name,
                                         const std::string& text) {
  std::string cached_text;
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, name.c_str(), text.data(), std::strlen(text.c_str()));
  mjResource* resource = mju_openResource("", name.c_str(), &vfs, nullptr, 0);
  bool inserted = cache.PopulateData(
      id, resource,
      [&cached_text](const void* data) {
        cached_text = *(static_cast<const std::string*>(data));
        return true;
      },
      &kTextCacheTag);
  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
  return inserted ? std::optional<std::string>(cached_text) : std::nullopt;
}

TEST(CacheTest, SizeTest) {
  mjCCache cache(kMaxSize);
  EXPECT_EQ(cache.Size(), 0);
}

TEST(CacheTest, InsertSuccess) {
  mjCCache cache(kMaxSize);
  CacheText(cache, kTestId, kModel, kFile, kText);
  auto cached_text = GetCachedText(cache, kTestId, kModel, kFile, kText);

  EXPECT_THAT(cached_text.value(), StrEq(kText));
}

TEST(CacheTest, InsertFailure) {
  mjCCache cache(kMaxSize);
  CacheText(cache, kTestId, kModel, kFile, kText);
  auto cached_text =
      GetCachedText(cache, "WrongId", kModel, "hello2.txt", kText);
  EXPECT_EQ(cached_text, std::nullopt);
}

TEST(CacheTest, InsertReplace) {
  mjCCache cache(kMaxSize);
  const std::string kUpdatedText = "Goodbye World";
  CacheText(cache, kTestId, kModel, kFile, kText);
  CacheText(cache, kTestId, kModel, kFile, kUpdatedText);
  auto cached_text = GetCachedText(cache, kTestId, kModel, kFile, kUpdatedText);

  EXPECT_THAT(cached_text.value(), StrEq(kUpdatedText));
}

TEST(CacheTest, InsertReplaceSameTimestamp) {
  mjCCache cache(kMaxSize);
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, kFile.c_str(), kText.data(), kText.size());
  mjResource* resource = mju_openResource("", kFile.c_str(), &vfs, nullptr, 0);
  ASSERT_THAT(resource, NotNull());

  const std::string first = "first";
  const std::string second = "second_value";
  auto p1 = std::make_shared<std::string>(first);
  auto p2 = std::make_shared<std::string>(second);
  EXPECT_TRUE(cache.Insert(kModel, kTestId, resource, p1, first.size(),
                           &kTextCacheTag));
  EXPECT_EQ(cache.Size(), first.size());

  // Re-inserting under the same id and identical resource timestamp must
  // replace the cached payload and update size accounting.
  EXPECT_TRUE(cache.Insert(kModel, kTestId, resource, p2, second.size(),
                           &kTextCacheTag));
  EXPECT_EQ(cache.Size(), second.size());

  std::string out;
  EXPECT_TRUE(cache.PopulateData(
      kTestId, resource,
      [&out](const void* data) {
        out = *static_cast<const std::string*>(data);
        return true;
      },
      &kTextCacheTag));
  EXPECT_THAT(out, StrEq(second));

  // Replacing with an entry that exceeds capacity fails and preserves old data.
  const std::string huge(kMaxSize + 1, 'x');
  auto p3 = std::make_shared<std::string>(huge);
  EXPECT_FALSE(
      cache.Insert(kModel, kTestId, resource, p3, huge.size(), &kTextCacheTag));
  EXPECT_EQ(cache.Size(), second.size());
  EXPECT_TRUE(cache.PopulateData(
      kTestId, resource,
      [&out](const void* data) {
        out = *static_cast<const std::string*>(data);
        return true;
      },
      &kTextCacheTag));
  EXPECT_THAT(out, StrEq(second));

  mju_closeResource(resource);
  mj_deleteVFS(&vfs);
}

TEST(CacheTest, PopulateDataRejectedDoesNotIncrementAccess) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file.xml", "bar.obj", kText);

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "foo.obj", kText.data(), kText.size());
  mjResource* resource = mju_openResource("", "foo.obj", &vfs, nullptr, 0);
  ASSERT_THAT(resource, NotNull());

  // Rejecting foo twice must not raise its access count above bar.
  EXPECT_FALSE(cache.PopulateData(
      "foo", resource, [](const void*) { return false; }, &kTextCacheTag));
  EXPECT_FALSE(cache.PopulateData(
      "foo", resource, [](const void*) { return false; }, &kTextCacheTag));
  mju_closeResource(resource);
  mj_deleteVFS(&vfs);

  // Give bar one accepted read so foo should be evicted on trim.
  EXPECT_THAT(GetCachedText(cache, "bar", "file.xml", "bar.obj", kText).value(),
              StrEq(kText));
  cache.SetCapacity(kText.size());
  EXPECT_THAT(cache.HasAsset("foo"), IsNull());
  EXPECT_THAT(cache.HasAsset("bar"), NotNull());
}

// Trim cache based off of access count
TEST(CacheTest, Limit1) {
  mjCCache cache(kMaxSize);
  EXPECT_THAT(cache.Capacity(), kMaxSize);

  CacheText(cache, "foo", "fil.xml", "foo.obj", kText);
  CacheText(cache, "bar", "fil.xml", "bar.obj", kText);

  // access asset foo twice, bar one
  GetCachedText(cache, "foo", "file.xml", "foo.obj", kText);
  GetCachedText(cache, "foo", "file.xml", "foo.obj", kText);
  GetCachedText(cache, "bar", "file.xml", "bar.obj", kText);

  // make max size so cache can hold only one asset
  cache.SetCapacity(12);

  // foo should still be in cache
  EXPECT_THAT(cache.HasAsset("foo"), NotNull());

  // bar was accessed less, so is removed
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

// Trim cache based off of insert order
TEST(CacheTest, Limit2) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file.xml", "bar.obj", kText);

  // get each asset once
  GetCachedText(cache, "foo", "file.xml", "foo.obj", kText);
  GetCachedText(cache, "bar", "file.xml", "bar.obj", kText);

  // make max size so cache can hold only one asset
  cache.SetCapacity(12);

  // foo should be gone because it's older
  EXPECT_THAT(cache.HasAsset("foo"), IsNull());

  // bar should still be in cache
  EXPECT_THAT(cache.HasAsset("bar"), NotNull());
}

// stress test with large asset
TEST(CacheTest, Limit3) {
  mjCCache cache(12);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file.xml", "bar.obj", kText);

  // foo should still be in cache
  EXPECT_THAT(cache.HasAsset("foo"), NotNull());

  // bar could not be inserted because it's too large
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, Limit4) {
  mjCCache cache(12);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file.xml", "bar.obj", kText);

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());

  // cache is full, so bar can't be inserted
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, ResetAll) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file1.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file2.xml", "bar.obj", kText);

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());
  EXPECT_THAT(cache.HasAsset("bar"), NotNull());

  cache.Reset();

  EXPECT_THAT(cache.HasAsset("foo"), IsNull());
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, ResetModel1) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file1.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file1.xml", "bar.obj", kText);
  CacheText(cache, "bar", "file2.xml", "bar.obj", kText);

  cache.Reset("file2.xml");

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, ResetModel2) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file1.xml", "foo.obj", kText);
  CacheText(cache, "foo", "file2.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file2.xml", "bar.obj", kText);

  cache.Reset("file2.xml");

  EXPECT_THAT(cache.HasAsset("foo"), IsNull());
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, RemoveModel1) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file1.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file1.xml", "bar.obj", kText);
  CacheText(cache, "bar", "file2.xml", "bar.obj", kText);

  cache.RemoveModel("file2.xml");

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());
  EXPECT_THAT(cache.HasAsset("bar"), NotNull());
}

TEST(CacheTest, RemoveModel2) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file1.xml", "foo.obj", kText);
  CacheText(cache, "bar", "file2.xml", "bar.obj", kText);

  cache.Reset("file2.xml");

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());
  EXPECT_THAT(cache.HasAsset("bar"), IsNull());
}

TEST(CacheTest, DeleteAssetSuccess) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);

  cache.DeleteAsset("foo");

  EXPECT_THAT(cache.HasAsset("foo"), IsNull());
}

TEST(CacheTest, DeleteAssetFailure) {
  mjCCache cache(kMaxSize);
  CacheText(cache, "foo", "file.xml", "foo.obj", kText);

  cache.DeleteAsset("bar");

  EXPECT_THAT(cache.HasAsset("foo"), NotNull());
}

TEST(CacheTest, RejectUncheckableResources) {
  mjCCache cache(kMaxSize);
  auto payload = std::make_shared<std::string>(kText);
  auto noop = [](const void*) { return true; };

  // null resource
  EXPECT_FALSE(mjCCache::HasTimestamp(nullptr));
  EXPECT_FALSE(cache.Insert(kModel, "null", nullptr, payload, kText.size(),
                            &kTextCacheTag));
  EXPECT_FALSE(cache.PopulateData("null", nullptr, noop, &kTextCacheTag));
  EXPECT_EQ(cache.Size(), 0);

  // null provider
  mjResource no_provider{};
  std::strcpy(no_provider.timestamp, "v1");
  EXPECT_FALSE(mjCCache::HasTimestamp(&no_provider));
  EXPECT_FALSE(cache.Insert(kModel, "noprov", &no_provider, payload,
                            kText.size(), &kTextCacheTag));
  EXPECT_EQ(cache.Size(), 0);

  // provider with modified == nullptr (empty and non-empty timestamp)
  mjpResourceProvider prov_nomod{};
  mjResource no_mod{};
  no_mod.provider = &prov_nomod;
  EXPECT_FALSE(mjCCache::HasTimestamp(&no_mod));
  EXPECT_FALSE(cache.Insert(kModel, "nomod", &no_mod, payload, kText.size(),
                            &kTextCacheTag));
  std::strcpy(no_mod.timestamp, "v1");
  EXPECT_FALSE(mjCCache::HasTimestamp(&no_mod));
  EXPECT_FALSE(cache.Insert(kModel, "nomod", &no_mod, payload, kText.size(),
                            &kTextCacheTag));
  EXPECT_EQ(cache.Size(), 0);

  // provider with modified callback that rejects empty timestamps
  mjpResourceProvider prov_match{};
  prov_match.modified = [](const mjResource* res, const char* ts) {
    if (res->timestamp[0] == '\0' || ts[0] == '\0') {
      return 1;
    }
    return std::strcmp(res->timestamp, ts) == 0 ? 0 : 1;
  };
  mjResource empty_ts{};
  empty_ts.provider = &prov_match;
  EXPECT_FALSE(mjCCache::HasTimestamp(&empty_ts));
  EXPECT_FALSE(cache.Insert(kModel, "empty", &empty_ts, payload, kText.size(),
                            &kTextCacheTag));
  EXPECT_EQ(cache.Size(), 0);

  // provider with non-empty timestamp whose modified rejects its own timestamp
  mjpResourceProvider prov_always_mod{};
  prov_always_mod.modified = [](const mjResource*, const char*) { return 1; };
  mjResource dynamic_res{};
  dynamic_res.provider = &prov_always_mod;
  std::strcpy(dynamic_res.timestamp, "v1");
  EXPECT_TRUE(mjCCache::HasTimestamp(&dynamic_res));
  EXPECT_FALSE(cache.Insert(kModel, "dyn", &dynamic_res, payload, kText.size(),
                            &kTextCacheTag));
  EXPECT_EQ(cache.Size(), 0);

  // synthetic content-addressed resource (empty timestamp, modified returns 0,
  // e.g. mjCFlex stiffness/FCM caches) must still cache and hit directly
  mjpResourceProvider prov_immutable{};
  prov_immutable.modified = [](const mjResource*, const char*) { return 0; };
  mjResource synthetic_res{};
  synthetic_res.provider = &prov_immutable;
  EXPECT_FALSE(mjCCache::HasTimestamp(&synthetic_res));
  EXPECT_TRUE(cache.Insert(kModel, "synth", &synthetic_res, payload,
                           kText.size(), &kTextCacheTag));
  EXPECT_EQ(cache.Size(), kText.size());
  EXPECT_TRUE(
      cache.PopulateData("synth", &synthetic_res, noop, &kTextCacheTag));
  cache.DeleteAsset("synth");
  EXPECT_EQ(cache.Size(), 0);

  // valid provider with matching non-empty timestamp is cached and retrievable
  mjResource valid_res{};
  valid_res.provider = &prov_match;
  std::strcpy(valid_res.timestamp, "v1");
  EXPECT_TRUE(mjCCache::HasTimestamp(&valid_res));
  EXPECT_TRUE(cache.Insert(kModel, "ok", &valid_res, payload, kText.size(),
                           &kTextCacheTag));
  EXPECT_EQ(cache.Size(), kText.size());
  EXPECT_THAT(cache.HasAsset("ok"), NotNull());

  // querying with an empty timestamp must miss rather than returning stale data
  EXPECT_FALSE(cache.PopulateData("ok", &empty_ts, noop, &kTextCacheTag));

  std::string out;
  EXPECT_TRUE(cache.PopulateData(
      "ok", &valid_res,
      [&out](const void* data) {
        out = *static_cast<const std::string*>(data);
        return true;
      },
      &kTextCacheTag));
  EXPECT_THAT(out, StrEq(kText));
}

TEST(CacheTest, TypeTagPreventsCrossTypeHitAndOverwrite) {
  static constexpr char kTagA = 'a';
  static constexpr char kTagB = 'b';

  mjCCache cache(kMaxSize);
  const std::string text_a = "type-a-payload";
  const std::string text_b = "different-payload-b";
  const std::string id = "shared:key:#deadbeef";

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "a.txt", text_a.data(), text_a.size());
  mj_addBufferVFS(&vfs, "b.txt", text_b.data(), text_b.size());
  mjResource* res_a = mju_openResource("", "a.txt", &vfs, nullptr, 0);
  mjResource* res_b = mju_openResource("", "b.txt", &vfs, nullptr, 0);

  std::shared_ptr<const void> data_a(&text_a, +[](const void*) {});
  std::shared_ptr<const void> data_b(&text_b, +[](const void*) {});
  EXPECT_TRUE(cache.Insert(kModel, id, res_a, data_a, text_a.size(), &kTagA));
  const std::size_t size_after_a = cache.Size();
  EXPECT_EQ(size_after_a, text_a.size());

  // Mismatched tags (distinct tag or nullptr) must miss without invoking the
  // callback.
  bool invoked = false;
  auto expect_not_called = [&invoked](const void*) {
    invoked = true;
    return true;
  };
  EXPECT_FALSE(cache.PopulateData(id, res_a, expect_not_called, &kTagB));
  EXPECT_FALSE(invoked);
  EXPECT_FALSE(cache.PopulateData(id, res_a, expect_not_called, nullptr));
  EXPECT_FALSE(invoked);

  // Inserting under the same id with a different or null tag must fail without
  // overwriting or changing cache size.
  EXPECT_FALSE(cache.Insert(kModel, id, res_b, data_b, text_b.size(), &kTagB));
  EXPECT_FALSE(cache.Insert(kModel, id, res_b, data_b, text_b.size(), nullptr));
  EXPECT_EQ(cache.Size(), size_after_a);

  // Original tagged entry remains intact and readable with the matching tag.
  std::string got;
  EXPECT_TRUE(cache.PopulateData(
      id, res_a,
      [&got](const void* data) {
        got = *static_cast<const std::string*>(data);
        return true;
      },
      &kTagA));
  EXPECT_EQ(got, text_a);

  // Replacing with the same tag and a changed resource succeeds.
  EXPECT_TRUE(cache.Insert(kModel, id, res_b, data_b, text_b.size(), &kTagA));
  EXPECT_EQ(cache.Size(), text_b.size());

  // Fresh insert and lookup with a null type_tag are rejected unconditionally.
  const std::string null_id = "null:key";
  EXPECT_FALSE(
      cache.Insert(kModel, null_id, res_a, data_a, text_a.size(), nullptr));
  EXPECT_THAT(cache.HasAsset(null_id), IsNull());
  EXPECT_EQ(cache.Size(), text_b.size());
  EXPECT_FALSE(cache.PopulateData(null_id, res_a, expect_not_called, nullptr));
  EXPECT_FALSE(invoked);

  mju_closeResource(res_a);
  mju_closeResource(res_b);
  mj_deleteVFS(&vfs);
}
}  // namespace
}  // namespace mujoco
