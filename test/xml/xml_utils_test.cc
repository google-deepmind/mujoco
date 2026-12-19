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

#include <filesystem>  // NOLINT
#include <map>
#include <set>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

TEST_F(MujocoTest, GetXMLDependenciesTest) {
  static const std::vector<std::string> kModelPaths = {
      GetTestDataFilePath("xml/testdata/many_dependencies.xml"),
      GetTestDataFilePath("xml/testdata/parent_model.xml"),
      GetTestDataFilePath("xml/testdata/child.xml"),
      GetTestDataFilePath("xml/testdata/meshes/mesh1.obj"),
      GetTestDataFilePath("xml/testdata/meshes/flex.obj"),
      GetTestDataFilePath("xml/testdata/meshes/cube.skn"),
  };

  mjStringVec dependencies;
  mju_getXMLDependencies(kModelPaths[0].c_str(), &dependencies);
  std::set<std::string> dependency_set;
  for (const auto& dep : dependencies) {
    dependency_set.insert(std::filesystem::path(dep).generic_string());
  }
  std::set<std::string> expected_dependency_set;
  for (const auto& path : kModelPaths) {
    expected_dependency_set.insert(
        std::filesystem::path(path).generic_string());
  }
  EXPECT_EQ(dependency_set, expected_dependency_set);
}

// Custom resource provider that serves XML strings from an in-memory map,
// used to exercise the non-filesystem code path.
namespace memxml {
static const std::map<std::string, std::string>* g_files = nullptr;

int Open(mjResource* resource) {
  return g_files && g_files->count(resource->name) ? 1 : 0;
}
int Read(mjResource* resource, const void** buffer) {
  auto it = g_files->find(resource->name);
  if (it == g_files->end()) return -1;
  *buffer = it->second.data();
  return static_cast<int>(it->second.size());
}
void Close(mjResource* resource) {}
}  // namespace memxml

// Verifies mju_getXMLDependencies works against a non-filesystem resource
// provider (the case the WASM/HTTP build relies on).
TEST_F(MujocoTest, GetXMLDependenciesViaProvider) {
  const std::map<std::string, std::string> files = {
      {"memxml:/scene.xml",
       "<mujoco>\n"
       "  <include file=\"child.xml\"/>\n"
       "  <compiler meshdir=\"meshes\"/>\n"
       "  <asset>\n"
       "    <mesh name=\"m\" file=\"m.obj\"/>\n"
       "  </asset>\n"
       "</mujoco>"},
      {"memxml:/child.xml",
       "<mujoco>\n"
       "  <asset>\n"
       "    <texture name=\"t\" type=\"2d\" file=\"t.png\"/>\n"
       "  </asset>\n"
       "</mujoco>"},
  };
  memxml::g_files = &files;

  mjpResourceProvider provider = {
      .prefix = "memxml",
      .open = memxml::Open,
      .read = memxml::Read,
      .close = memxml::Close,
  };
  ASSERT_GT(mjp_registerProvider(&provider), 0);

  mjStringVec dependencies;
  mju_getXMLDependencies("memxml:/scene.xml", &dependencies);
  std::set<std::string> dep_set(dependencies.begin(), dependencies.end());

  EXPECT_THAT(dep_set, testing::UnorderedElementsAre(
                           "memxml:/scene.xml", "memxml:/child.xml",
                           "memxml:/meshes/m.obj", "memxml:/t.png"));

  memxml::g_files = nullptr;
}

// Includes are expanded into the including model, as ExpandIncludeXML in
// xml.cc does, while a <model> asset stays a separate model with its own
// scope. The in-memory files form this tree (the .obj files are not served:
// dependencies are reported by path, not opened):
//
//   scene.xml        meshdir="meshes"; <include file="parts/robot.xml"/>;
//                    <model file="sub/sub.xml"/>
//   meshes/
//     hand.obj       the mesh of parts/hand.xml, through scene.xml's meshdir
//   parts/
//     robot.xml      <include file="parts/arm.xml"/>: relative to scene.xml's
//                    directory
//     arm.xml        <include file="hand.xml"/>: relative to parts/, the
//                    including file's directory
//     hand.xml       <mesh file="hand.obj"/>
//   sub/
//     sub.xml        a separate model: <mesh file="wheel.obj"/> is relative to
//                    sub/ and ignores scene.xml's meshdir
//     wheel.obj
TEST_F(MujocoTest, GetXMLDependenciesExpandsIncludesIntoTheModel) {
  const std::map<std::string, std::string> files = {
      // Root model: sets meshdir, includes a file in parts/, and references a
      // separate <model> in sub/.
      {"incxml:/scene.xml",
       "<mujoco>\n"
       "  <compiler meshdir=\"meshes\"/>\n"
       "  <include file=\"parts/robot.xml\"/>\n"
       "  <asset>\n"
       "    <model name=\"sub\" file=\"sub/sub.xml\"/>\n"
       "  </asset>\n"
       "</mujoco>"},
      // Nested <include> resolved relative to the model directory.
      {"incxml:/parts/robot.xml",
       "<mujoco>\n"
       "  <include file=\"parts/arm.xml\"/>\n"
       "</mujoco>"},
      // Nested <include> resolved relative to the including file's directory.
      {"incxml:/parts/arm.xml",
       "<mujoco>\n"
       "  <include file=\"hand.xml\"/>\n"
       "</mujoco>"},
      // Asset in an included subdirectory file uses the root model's meshdir.
      {"incxml:/parts/hand.xml",
       "<mujoco>\n"
       "  <asset>\n"
       "    <mesh name=\"hand\" file=\"hand.obj\"/>\n"
       "  </asset>\n"
       "</mujoco>"},
      // <model> is a separate model: its asset is relative to sub/, not the
      // root model's meshdir.
      {"incxml:/sub/sub.xml",
       "<mujoco>\n"
       "  <asset>\n"
       "    <mesh name=\"wheel\" file=\"wheel.obj\"/>\n"
       "  </asset>\n"
       "</mujoco>"},
  };
  memxml::g_files = &files;

  mjpResourceProvider provider = {
      .prefix = "incxml",
      .open = memxml::Open,
      .read = memxml::Read,
      .close = memxml::Close,
  };
  ASSERT_GT(mjp_registerProvider(&provider), 0);

  mjStringVec dependencies;
  mju_getXMLDependencies("incxml:/scene.xml", &dependencies);
  std::set<std::string> dep_set(dependencies.begin(), dependencies.end());

  EXPECT_THAT(dep_set, testing::UnorderedElementsAre(
                           "incxml:/scene.xml", "incxml:/parts/robot.xml",
                           "incxml:/parts/arm.xml", "incxml:/parts/hand.xml",
                           "incxml:/meshes/hand.obj", "incxml:/sub/sub.xml",
                           "incxml:/sub/wheel.obj"));

  memxml::g_files = nullptr;
}

// A valid mesh file, for tests that also load the model.
constexpr char kTetrahedronObj[] =
    "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
    "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";

// Serves `files` from memory under the "assetxml" prefix and returns the
// dependencies of assetxml:/model.xml. If `check_load` is true, also checks
// that the model loads, i.e. that the loader finds its assets in `files`.
std::vector<std::string> GetModelDependencies(
    const std::map<std::string, std::string>& files, bool check_load = false) {
  memxml::g_files = &files;
  mjpResourceProvider provider = {
      .prefix = "assetxml",
      .open = memxml::Open,
      .read = memxml::Read,
      .close = memxml::Close,
  };
  EXPECT_GT(mjp_registerProvider(&provider), 0);

  mjStringVec dependencies;
  mju_getXMLDependencies("assetxml:/model.xml", &dependencies);

  if (check_load) {
    char error[1024] = "";
    mjModel* model =
        mj_loadXML("assetxml:/model.xml", nullptr, error, sizeof(error));
    EXPECT_NE(model, nullptr) << error;
    mj_deleteModel(model);
  }

  memxml::g_files = nullptr;
  return {dependencies.begin(), dependencies.end()};
}

// An asset of an included file that is not in the model directory is found in
// the included file's directory, as in the loader.
TEST_F(MujocoTest, GetXMLDependenciesResolvesAssetsRelativeToInclude) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco>\n"
       "  <include file=\"parts/arm.xml\"/>\n"
       "  <worldbody><geom type=\"mesh\" mesh=\"arm\"/></worldbody>\n"
       "</mujoco>"},
      {"assetxml:/parts/arm.xml",
       "<mujoco>\n"
       "  <asset><mesh name=\"arm\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/parts/arm.obj", kTetrahedronObj},
  };
  EXPECT_THAT(GetModelDependencies(files, /*check_load=*/true),
              testing::UnorderedElementsAre("assetxml:/model.xml",
                                            "assetxml:/parts/arm.xml",
                                            "assetxml:/parts/arm.obj"));
}

// The include directory is used for every kind of asset file.
TEST_F(MujocoTest, GetXMLDependenciesResolvesAllAssetTypesRelativeToInclude) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco><include file=\"parts/arm.xml\"/></mujoco>"},
      {"assetxml:/parts/arm.xml",
       "<mujoco>\n"
       "  <asset>\n"
       "    <mesh name=\"m\" file=\"m.obj\"/>\n"
       "    <skin name=\"s\" file=\"s.skn\"/>\n"
       "    <hfield name=\"h\" size=\"1 1 1 1\" file=\"h.png\"/>\n"
       "    <texture name=\"t\" type=\"2d\" file=\"t.png\"/>\n"
       "    <texture name=\"c\" type=\"cube\" fileup=\"up.png\"/>\n"
       "  </asset>\n"
       "  <worldbody>\n"
       "    <flexcomp name=\"f\" type=\"mesh\" file=\"f.obj\"/>\n"
       "  </worldbody>\n"
       "</mujoco>"},
      {"assetxml:/parts/m.obj", "unused"},
      {"assetxml:/parts/s.skn", "unused"},
      {"assetxml:/parts/h.png", "unused"},
      {"assetxml:/parts/t.png", "unused"},
      {"assetxml:/parts/up.png", "unused"},
      {"assetxml:/parts/f.obj", "unused"},
  };
  EXPECT_THAT(
      GetModelDependencies(files),
      testing::UnorderedElementsAre(
          "assetxml:/model.xml", "assetxml:/parts/arm.xml",
          "assetxml:/parts/m.obj", "assetxml:/parts/s.skn",
          "assetxml:/parts/h.png", "assetxml:/parts/t.png",
          "assetxml:/parts/up.png", "assetxml:/parts/f.obj"));
}

// If the file is in both directories, the model directory wins.
TEST_F(MujocoTest, GetXMLDependenciesPrefersModelDirOverIncludeDir) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco><include file=\"parts/arm.xml\"/></mujoco>"},
      {"assetxml:/parts/arm.xml",
       "<mujoco>\n"
       "  <asset><mesh name=\"arm\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/arm.obj", kTetrahedronObj},
      {"assetxml:/parts/arm.obj", kTetrahedronObj},
  };
  EXPECT_THAT(GetModelDependencies(files, /*check_load=*/true),
              testing::UnorderedElementsAre("assetxml:/model.xml",
                                            "assetxml:/parts/arm.xml",
                                            "assetxml:/arm.obj"));
}

// Files with the same name in different include directories are different
// dependencies.
TEST_F(MujocoTest, GetXMLDependenciesSameAssetNameInDifferentIncludes) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco>\n"
       "  <include file=\"left/arm.xml\"/>\n"
       "  <include file=\"right/arm.xml\"/>\n"
       "</mujoco>"},
      {"assetxml:/left/arm.xml",
       "<mujoco>\n"
       "  <asset><mesh name=\"left\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/right/arm.xml",
       "<mujoco>\n"
       "  <asset><mesh name=\"right\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/left/arm.obj", kTetrahedronObj},
      {"assetxml:/right/arm.obj", kTetrahedronObj},
  };
  EXPECT_THAT(GetModelDependencies(files, /*check_load=*/true),
              testing::UnorderedElementsAre(
                  "assetxml:/model.xml", "assetxml:/left/arm.xml",
                  "assetxml:/right/arm.xml", "assetxml:/left/arm.obj",
                  "assetxml:/right/arm.obj"));
}

// With nested includes, only the directory of the innermost included file is
// used, and the compiler's meshdir does not apply to it.
TEST_F(MujocoTest, GetXMLDependenciesNestedIncludeWithMeshdir) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco>\n"
       "  <compiler meshdir=\"meshes\"/>\n"
       "  <include file=\"parts/arm.xml\"/>\n"
       "</mujoco>"},
      {"assetxml:/parts/arm.xml",
       "<mujoco>\n"
       "  <include file=\"hand/hand.xml\"/>\n"
       "  <asset><mesh name=\"arm\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/parts/hand/hand.xml",
       "<mujoco>\n"
       "  <asset><mesh name=\"hand\" file=\"hand.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/meshes/arm.obj", kTetrahedronObj},
      {"assetxml:/parts/hand/hand.obj", kTetrahedronObj},
  };
  EXPECT_THAT(GetModelDependencies(files, /*check_load=*/true),
              testing::UnorderedElementsAre(
                  "assetxml:/model.xml", "assetxml:/parts/arm.xml",
                  "assetxml:/parts/hand/hand.xml", "assetxml:/meshes/arm.obj",
                  "assetxml:/parts/hand/hand.obj"));
}

// Assets of the main file have no include directory: a missing one is reported
// in meshdir, even if the model directory has a file with that name.
TEST_F(MujocoTest, GetXMLDependenciesNoFallbackOutsideIncludes) {
  const std::map<std::string, std::string> files = {
      {"assetxml:/model.xml",
       "<mujoco>\n"
       "  <compiler meshdir=\"meshes\"/>\n"
       "  <asset><mesh name=\"arm\" file=\"arm.obj\"/></asset>\n"
       "</mujoco>"},
      {"assetxml:/arm.obj", kTetrahedronObj},
  };
  EXPECT_THAT(GetModelDependencies(files),
              testing::UnorderedElementsAre("assetxml:/model.xml",
                                            "assetxml:/meshes/arm.obj"));
}

TEST_F(MujocoTest, GetXMLDependenciesHandlesCyclicIncludes) {
  const std::map<std::string, std::string> files = {
      {"cycxml:/a.xml",
       "<mujoco>\n"
       "  <include file=\"b.xml\"/>\n"
       "</mujoco>"},
      {"cycxml:/b.xml",
       "<mujoco>\n"
       "  <include file=\"a.xml\"/>\n"
       "</mujoco>"},
  };
  memxml::g_files = &files;

  mjpResourceProvider provider = {
      .prefix = "cycxml",
      .open = memxml::Open,
      .read = memxml::Read,
      .close = memxml::Close,
  };
  ASSERT_GT(mjp_registerProvider(&provider), 0);

  mjStringVec dependencies;
  mju_getXMLDependencies("cycxml:/a.xml", &dependencies);
  std::set<std::string> dep_set(dependencies.begin(), dependencies.end());

  EXPECT_THAT(dep_set,
              testing::UnorderedElementsAre("cycxml:/a.xml", "cycxml:/b.xml"));

  memxml::g_files = nullptr;
}

// MjuErrorMessageFrom longjmps out of mju_error; AddressSanitizer /
// LeakSanitizer checks that no C++ stack objects leaked on that jump.
TEST_F(MujocoTest, GetXMLDependenciesErrorsDoNotLeakOnLongjmp) {
  const std::map<std::string, std::string> files = {
      {"errxml:/some/deep/path/that/exceeds/sso/buffer/broken.xml",
       "<mujoco><unclosed>"},
      {"errxml:/some/deep/path/that/exceeds/sso/buffer/missing_inc.xml",
       "<mujoco><include file=\"nonexistent.xml\"/></mujoco>"},
  };
  memxml::g_files = &files;

  mjpResourceProvider provider = {
      .prefix = "errxml",
      .open = memxml::Open,
      .read = memxml::Read,
      .close = memxml::Close,
  };
  ASSERT_GT(mjp_registerProvider(&provider), 0);

  mjStringVec dependencies;
  auto call_deps = MjuErrorMessageFrom(mju_getXMLDependencies);

  EXPECT_THAT(
      call_deps("errxml:/some/deep/path/that/exceeds/sso/buffer/broken.xml",
                &dependencies),
      testing::HasSubstr("Problem reading XML file"));
  EXPECT_THAT(
      call_deps(
          "errxml:/some/deep/path/that/exceeds/sso/buffer/missing_inc.xml",
          &dependencies),
      testing::HasSubstr("Could not open"));
  EXPECT_THAT(
      call_deps("errxml:/some/deep/path/that/exceeds/sso/buffer/nope.xml",
                &dependencies),
      testing::HasSubstr("Could not open"));

  memxml::g_files = nullptr;
}
}  // namespace
}  // namespace mujoco
