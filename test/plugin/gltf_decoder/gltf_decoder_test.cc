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

// Tests for the glTF decoder.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "absl/strings/escaping.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/str_replace.h"
#include <mujoco/mjmodel.h>
#include <mujoco/mjspec.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::ElementsAre;
using ::testing::ElementsAreArray;
using ::testing::FloatNear;
using ::testing::HasSubstr;
using ::testing::IsEmpty;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Pointwise;
using ::testing::SizeIs;

using GltfDecoderTest = MujocoTest;

// buffer of a tetrahedron: 4 positions, 4 normals, 4 texture coordinates, 12
// indices; the byte offsets are 0, 48, 96 and 128
constexpr float kPosition[12] = {0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3};
constexpr float kNormal[12] = {0, 0, -1, 1, 0, 0, 0, 1, 0, 0, 0, 1};
constexpr float kTexcoord[8] = {0, 0, 1, 0, 0, 1, .5, .25};
constexpr std::uint16_t kIndex[12] = {0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3};

template <typename T, std::size_t N>
void Append(std::string& buffer, const T (&values)[N]) {
  buffer.append(reinterpret_cast<const char*>(values), sizeof(values));
}

std::string TetraBuffer() {
  std::string buffer;
  Append(buffer, kPosition);
  Append(buffer, kNormal);
  Append(buffer, kTexcoord);
  Append(buffer, kIndex);
  return buffer;
}

// JSON of the tetrahedron; tests replace parts of it
constexpr std::string_view kTetra = R"({
  "asset": {"version": "2.0"},
  "scene": 0,
  "scenes": [{"nodes": [0]}],
  "nodes": [{"mesh": 0}],
  "meshes": [{"primitives": [{
    "attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2},
    "indices": 3
  }]}],
  "accessors": [
    {"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3"},
    {"bufferView": 1, "componentType": 5126, "count": 4, "type": "VEC3"},
    {"bufferView": 2, "componentType": 5126, "count": 4, "type": "VEC2"},
    {"bufferView": 3, "componentType": 5123, "count": 12, "type": "SCALAR"}
  ],
  "bufferViews": [
    {"buffer": 0, "byteOffset": 0, "byteLength": 48},
    {"buffer": 0, "byteOffset": 48, "byteLength": 48},
    {"buffer": 0, "byteOffset": 96, "byteLength": 32},
    {"buffer": 0, "byteOffset": 128, "byteLength": 24}
  ],
  "buffers": [{"byteLength": 152}]
})";

// the tetrahedron with one part of its JSON replaced
std::string TetraWith(std::string_view from, std::string_view to) {
  EXPECT_THAT(std::string(kTetra), HasSubstr(std::string(from)));
  return absl::StrReplaceAll(kTetra, {{from, to}});
}

// binary glTF file: a header, a chunk of JSON and a chunk of data
std::string MakeGlb(std::string json, std::string buffer = TetraBuffer()) {
  json.resize((json.size() + 3) / 4 * 4, ' ');
  buffer.resize((buffer.size() + 3) / 4 * 4, '\0');
  std::uint32_t json_size = json.size(), buffer_size = buffer.size();
  std::string glb = "glTF";
  Append(glb, {std::uint32_t{2}, 12 + 8 + json_size + 8 + buffer_size});
  Append(glb, {json_size});
  glb += "JSON" + json;
  Append(glb, {buffer_size});
  glb += std::string("BIN\0", 4) + buffer;
  return glb;
}

// decoded file: its only mesh, or the error
class Decoded {
 public:
  explicit Decoded(const std::string& file, const char* name = "mesh.glb") {
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    mj_addBufferVFS(&vfs, name, file.data(), file.size());
    spec_ = mj_parse(name, nullptr, &vfs, error_, sizeof(error_));
    mj_deleteVFS(&vfs);
    if (spec_) mesh_ = mjs_asMesh(mjs_firstElement(spec_, mjOBJ_MESH));
  }
  ~Decoded() {
    if (spec_) mj_deleteSpec(spec_);
  }
  Decoded(const Decoded&) = delete;
  Decoded& operator=(const Decoded&) = delete;

  const mjsMesh* mesh() const { return mesh_; }
  std::string error() const { return error_; }

 private:
  mjSpec* spec_ = nullptr;
  mjsMesh* mesh_ = nullptr;
  char error_[1024] = "";
};

TEST_F(GltfDecoderTest, ReadsBinaryFile) {
  Decoded tetra(MakeGlb(std::string(kTetra)));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert, ElementsAreArray(kPosition));
  EXPECT_THAT(*tetra.mesh()->usernormal, ElementsAreArray(kNormal));
  EXPECT_THAT(*tetra.mesh()->usertexcoord, ElementsAreArray(kTexcoord));
  EXPECT_THAT(*tetra.mesh()->userface, ElementsAreArray(kIndex));
  EXPECT_THAT(*tetra.mesh()->userfacenormal, ElementsAreArray(kIndex));
  EXPECT_THAT(*tetra.mesh()->userfacetexcoord, ElementsAreArray(kIndex));
}

TEST_F(GltfDecoderTest, ReadsJsonFileWithEmbeddedBuffer) {
  std::string uri = absl::StrCat("data:application/octet-stream;base64,",
                                 absl::Base64Escape(TetraBuffer()));
  Decoded tetra(
      TetraWith(R"({"byteLength": 152})",
                absl::StrFormat(R"({"byteLength": 152, "uri": "%s"})", uri)),
      "mesh.gltf");
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert, ElementsAreArray(kPosition));
  EXPECT_THAT(*tetra.mesh()->userface, ElementsAreArray(kIndex));
}

TEST_F(GltfDecoderTest, CompilesInModel) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="by_extension" file="mesh.glb"/>
      <mesh name="by_type" file="mesh" content_type="model/gltf-binary"/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="by_extension"/>
      <geom type="mesh" mesh="by_type"/>
    </worldbody>
  </mujoco>
  )";
  std::string glb = MakeGlb(std::string(kTetra));
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "mesh.glb", glb.data(), glb.size());
  mj_addBufferVFS(&vfs, "mesh", glb.data(), glb.size());
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error), &vfs);
  mj_deleteVFS(&vfs);
  ASSERT_THAT(model.get(), NotNull()) << error;
  for (int i = 0; i < 2; i++) {
    EXPECT_EQ(model->mesh_vertnum[i], 4);
    EXPECT_EQ(model->mesh_facenum[i], 4);
    EXPECT_EQ(model->mesh_texcoordnum[i], 4);
  }
}

TEST_F(GltfDecoderTest, AppliesNodeTransforms) {
  // the parent moves, the child scales and turns a quarter about z
  Decoded tetra(MakeGlb(TetraWith(R"("nodes": [{"mesh": 0}])",
                                  R"("nodes": [
      {"translation": [10, 0, 0], "children": [1]},
      {"mesh": 0, "scale": [2, 1, 1],
       "rotation": [0, 0, 0.70710678, 0.70710678]}
  ])")));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert,
              Pointwise(FloatNear(1e-5), {10.f, 0.f, 0.f, 10.f, 2.f, 0.f,  //
                                          8.f, 0.f, 0.f, 10.f, 0.f, 3.f}));
  EXPECT_THAT(*tetra.mesh()->userface, ElementsAreArray(kIndex));
}

TEST_F(GltfDecoderTest, KeepsNormalsPerpendicularAndMirroredFacesOutward) {
  // x is mirrored and doubled
  Decoded tetra(MakeGlb(
      TetraWith(R"({"mesh": 0})", R"({"mesh": 0, "scale": [-2, 1, 1]})")));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  const std::vector<float>& normal = *tetra.mesh()->usernormal;
  ASSERT_THAT(normal, SizeIs(12));
  EXPECT_LT(normal[3], 0);  // was +x
  EXPECT_GT(normal[7], 0);  // was +y
  EXPECT_LT(normal[2], 0);  // was -z

  // the winding of the first face is reversed
  const std::vector<int>& face = *tetra.mesh()->userface;
  EXPECT_THAT(std::vector<int>(face.begin(), face.begin() + 3),
              ElementsAre(0, 1, 2));
}

TEST_F(GltfDecoderTest, JoinsPrimitivesAndNodes) {
  // two primitives in a mesh, which two nodes use; the second primitive has
  // neither normals nor texture coordinates, so the joined mesh has none
  std::string json = TetraWith(R"("indices": 3
  }])",
                               R"("indices": 3
  }, {"attributes": {"POSITION": 0}, "indices": 3}])");
  json = absl::StrReplaceAll(
      json, {{R"("nodes": [0])", R"("nodes": [0, 1])"},
             {R"([{"mesh": 0}])", R"([{"mesh": 0}, {"mesh": 0}])"}});
  mock_warning_handler.ExpectWarnings("discarding texture coordinates");
  Decoded tetra(MakeGlb(json));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert, SizeIs(4 * 12));
  EXPECT_THAT(*tetra.mesh()->userface, SizeIs(4 * 12));
  EXPECT_EQ(tetra.mesh()->userface->back(), 3 * 4 + 3);
  EXPECT_THAT(*tetra.mesh()->usernormal, IsEmpty());
  EXPECT_THAT(*tetra.mesh()->usertexcoord, IsEmpty());
}

TEST_F(GltfDecoderTest, ReadsOnlyTheDefaultScene) {
  Decoded tetra(MakeGlb(absl::StrReplaceAll(
      kTetra, {{R"("scene": 0)", R"("scene": 1)"},
               {R"([{"nodes": [0]}])", R"([{"nodes": [0]}, {"nodes": [1]}])"},
               {R"([{"mesh": 0}])",
                R"([{"mesh": 0}, {"mesh": 0, "translation": [5, 0, 0]}])"}})));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert, SizeIs(12));
  EXPECT_EQ((*tetra.mesh()->uservert)[0], 5);
}

TEST_F(GltfDecoderTest, ReadsStoredPoseOfSkinnedMesh) {
  // glTF ignores the transform of a node with a skin
  Decoded tetra(MakeGlb(
      TetraWith(R"("nodes": [{"mesh": 0}])", R"("skins": [{"joints": [0]}],
  "nodes": [{"mesh": 0, "skin": 0, "translation": [5, 0, 0]}])")));
  ASSERT_THAT(tetra.mesh(), NotNull()) << tetra.error();
  EXPECT_THAT(*tetra.mesh()->uservert, ElementsAreArray(kPosition));
}

TEST_F(GltfDecoderTest, ReadsFileWithoutIndicesOrScene) {
  std::string json =
      absl::StrReplaceAll(kTetra, {{R"("scene": 0,)", ""},
                                   {R"("scenes": [{"nodes": [0]}],)", ""},
                                   {R"(,
    "indices": 3)",
                                    ""},
                                   {R"("count": 4)", R"("count": 3)"}});
  Decoded triangle(MakeGlb(json));
  ASSERT_THAT(triangle.mesh(), NotNull()) << triangle.error();
  EXPECT_THAT(*triangle.mesh()->uservert, SizeIs(9));
  EXPECT_THAT(*triangle.mesh()->userface, ElementsAre(0, 1, 2));
}

struct Refused {
  std::string name;
  std::string from;
  std::string to;
  std::string error;

  friend void PrintTo(const Refused& refused, std::ostream* os) {
    *os << refused.name;
  }
};

class GltfDecoderErrorTest : public MujocoTest,
                             public ::testing::WithParamInterface<Refused> {};

TEST_P(GltfDecoderErrorTest, IsReported) {
  Decoded refused(MakeGlb(TetraWith(GetParam().from, GetParam().to)));
  EXPECT_THAT(refused.mesh(), IsNull());
  EXPECT_THAT(refused.error(), HasSubstr("mesh.glb"));
  EXPECT_THAT(refused.error(), HasSubstr(GetParam().error));
}

constexpr char kPositionAccessor[] =
    R"({"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3"})";
constexpr char kIndexAccessor[] =
    R"("componentType": 5123, "count": 12, "type": "SCALAR")";

INSTANTIATE_TEST_SUITE_P(
    NotSupported, GltfDecoderErrorTest,
    ::testing::ValuesIn<Refused>({
        {"Draco", R"("indices": 3)",
         R"("indices": 3, "extensions": {"KHR_draco_mesh_compression":
            {"bufferView": 0, "attributes": {"POSITION": 0}}})",
         "Draco"},
        {"Meshopt", R"({"buffer": 0, "byteOffset": 0, "byteLength": 48})",
         R"({"buffer": 0, "byteOffset": 0, "byteLength": 48, "extensions":
            {"EXT_meshopt_compression": {"buffer": 0, "byteLength": 48,
             "byteStride": 12, "count": 4, "mode": "ATTRIBUTES"}}})",
         "meshopt"},
        {"Sparse", kPositionAccessor,
         R"({"bufferView": 0, "componentType": 5126, "count": 4,
             "type": "VEC3", "sparse": {"count": 1,
             "indices": {"bufferView": 3, "componentType": 5123},
             "values": {"bufferView": 1}}})",
         "sparse"},
        {"Points", R"("indices": 3)", R"("indices": 3, "mode": 0)",
         "only triangles"},
        {"Lines", R"("indices": 3)", R"("indices": 3, "mode": 1)",
         "only triangles"},
        {"ExternalBuffer", R"("byteLength": 152)",
         R"("byteLength": 152, "uri": "../secret.bin")", "../secret.bin"},
        {"Instancing", R"([{"mesh": 0}])",
         R"([{"mesh": 0, "extensions": {"EXT_mesh_gpu_instancing":
            {"attributes": {"TRANSLATION": 0}}}}])",
         "EXT_mesh_gpu_instancing"},
    }),
    [](const auto& info) { return info.param.name; });

INSTANTIATE_TEST_SUITE_P(
    Broken, GltfDecoderErrorTest,
    ::testing::ValuesIn<Refused>({
        {"NoMesh", R"([{"mesh": 0}])", "[{}]", "no triangles"},
        {"NotJson", R"("asset":)", R"("asset")", "not a valid"},
        {"MissingAccessor", R"("indices": 3)", R"("indices": 7)",
         "not a valid"},
        {"WrongType", kPositionAccessor,
         R"({"bufferView": 0, "componentType": 5126, "count": 4,
             "type": "VEC2"})",
         "POSITION"},
        {"VertexDoesNotExist", kPositionAccessor,
         R"({"bufferView": 0, "componentType": 5126, "count": 3,
             "type": "VEC3"})",
         "does not exist"},
        {"NotWholeTriangles", kIndexAccessor,
         R"("componentType": 5123, "count": 11, "type": "SCALAR")",
         "multiple of 3"},
        {"FloatIndices", kIndexAccessor,
         R"("componentType": 5126, "count": 6, "type": "SCALAR")", "indices"},
        {"TooManyElements", kPositionAccessor,
         R"({"bufferView": 0, "componentType": 5126, "count": 5,
             "type": "VEC3"})",
         "POSITION"},
        // sizes whose product wraps around to a small number
        {"CountWrapsAround", kIndexAccessor,
         R"("componentType": 5125, "count": 4611686018427387904,
            "type": "SCALAR")",
         "indices"},
        {"StrideWrapsAround",
         R"({"buffer": 0, "byteOffset": 0, "byteLength": 48})",
         R"({"buffer": 0, "byteOffset": 0, "byteLength": 48,
             "byteStride": 6148914691236517206})",
         "POSITION"},
        {"OffsetOutOfRange", kPositionAccessor,
         R"({"bufferView": 0, "byteOffset": 9223372036854775807,
             "componentType": 5126, "count": 4, "type": "VEC3"})",
         "POSITION"},
        {"ViewOutOfRange",
         R"({"buffer": 0, "byteOffset": 0, "byteLength": 48})",
         R"({"buffer": 0, "byteOffset": 9223372036854775807,
             "byteLength": 48})",
         "POSITION"},
        {"Misaligned", R"("byteOffset": 128)", R"("byteOffset": 127)",
         "not aligned"},
        {"BufferTooShort", R"({"byteLength": 152})", R"({"byteLength": 9999})",
         "could not be loaded"},
        {"HugeEmbeddedBuffer", R"({"byteLength": 152})",
         R"({"byteLength": 1099511627776,
             "uri": "data:application/octet-stream;base64,AAAA"})",
         "buffer 0"},
        {"SceneNodeInCycle", R"([{"mesh": 0}])",
         R"([{"mesh": 0, "children": [1]}, {"children": [0]}])", "not a valid"},
    }),
    [](const auto& info) { return info.param.name; });

TEST_F(GltfDecoderTest, RefusesEveryTruncation) {
  std::string glb = MakeGlb(std::string(kTetra));
  for (std::size_t size = 0; size < glb.size(); size += 7) {
    EXPECT_THAT(Decoded(glb.substr(0, size)).mesh(), IsNull()) << size;
  }
}

TEST_F(GltfDecoderTest, RefusesSmallFileOfHugeMesh) {
  // nodes that share a mesh cost a few bytes each: 200 bytes of vertices, a
  // million times
  std::string nodes = R"({"mesh": 0})", scene = "0";
  std::string mesh = R"({"attributes": {"POSITION": 0}, "indices": 3})";
  for (int i = 1; i < 3000; i++) {
    absl::StrAppend(&nodes, R"(,{"mesh": 0})");
    absl::StrAppend(&scene, ",", i);
    absl::StrAppend(&mesh, R"(,{"attributes": {"POSITION": 0}, "indices": 3})");
  }
  std::string json = absl::StrReplaceAll(
      kTetra, {{R"({"mesh": 0})", nodes},
               {R"("nodes": [0])", absl::StrCat(R"("nodes": [)", scene, "]")},
               {R"({
    "attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2},
    "indices": 3
  })",
                mesh}});
  Decoded huge(MakeGlb(json));
  EXPECT_THAT(huge.mesh(), IsNull());
  EXPECT_THAT(huge.error(), HasSubstr("too large"));
}

TEST_F(GltfDecoderTest, RefusesNonFiniteVertices) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset><mesh name="mesh" file="mesh.glb"/></asset>
    <worldbody><geom type="mesh" mesh="mesh"/></worldbody>
  </mujoco>
  )";
  std::string buffer = TetraBuffer();
  float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(buffer.data() + 12, &nan, sizeof(nan));
  std::string glb = MakeGlb(std::string(kTetra), buffer);
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "mesh.glb", glb.data(), glb.size());
  char error[1024] = "";
  EXPECT_THAT(LoadModelFromString(xml, error, sizeof(error), &vfs).get(),
              IsNull());
  EXPECT_THAT(error, HasSubstr("non-finite"));
  mj_deleteVFS(&vfs);
}

}  // namespace
}  // namespace mujoco
