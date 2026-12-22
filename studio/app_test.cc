// Copyright 2026 DeepMind Technologies Limited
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

#include "studio/app.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <utility>

#ifdef __linux__
  #include <sys/stat.h>
#endif

#include "testing/base/public/gunit.h"
#include <SDL_events.h>
#include <SDL_stdinc.h>
#include <SDL_touch.h>
#include <imgui.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/renderer.h"
#include "studio/hal/graphics_mode.h"
#include "studio/hal/window.h"
#include "studio/render/model_scene.h"
#include "studio/ux/plugin.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {

struct WindowTestPeer {
  static void SetDirectTouchCheck(Window& window, bool (*check)(SDL_TouchID)) {
    window.direct_touch_check_ = check;
  }
};

struct AppTestPeer {
  static mjSpec* spec(App& app) { return app.has_spec() ? app.spec() : nullptr; }
  static mjModel* model(App& app) { return app.has_model() ? app.model() : nullptr; }
  static mjData* data(App& app) { return app.has_data() ? app.data() : nullptr; }
  static mjvCamera* camera(App& app) { return &app.camera_; }
  static mjvOption* vis_options(App& app) { return &app.vis_options_; }
  static mjvPerturb* perturb(App& app) { return &app.perturb_; }
  static Window* window(App& app) { return app.window_.get(); }
  static ModelScene* model_scene(App& app) { return app.model_scene_.get(); }
  static Renderer* renderer(App& app) { return app.renderer_.get(); }
  static std::unique_lock<std::mutex> LockPhysics(App& app) {
    return std::unique_lock<std::mutex>(app.physics_mutex_);
  }
  static Renderer::View GetSceneView(App& app) {
    std::unique_lock<std::mutex> lock(app.physics_mutex_);
    return app.GetSceneView();
  }
  static mjsElement* curr_element(const App& app) { return app.tmp_.curr_element; }
  static void set_curr_element(App& app, mjsElement* element) { app.tmp_.curr_element = element; }
  static void OpenLoadFileDialog(App& app, std::string path) {
    std::unique_lock<std::mutex> lock(app.physics_mutex_);
    app.tmp_.last_path[App::UiTempState::FileDialog_Load] = std::move(path);
    app.tmp_.file_dialog = App::UiTempState::FileDialog_Load;
  }
  static const std::string& file_dialog_filename(const App& app) { return app.tmp_.filename; }
  static GuiTheme theme(const App& app) { return app.ui_.theme; }
  static float font_scale(const App& app) { return app.ui_.font_scale; }
  static int nthread(const App& app) { return app.ui_.nthread; }
  static bool update_threadpool(const App& app) { return app.tmp_.update_threadpool; }
  static void ResetSettings(App& app) { app.ResetSettings(); }
};

namespace {

TEST(AppTest, CurrElementResetOnModelReloadAndEmptyInit) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = std::string(::testing::TempDir()) + "/curr_element_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  static constexpr char kXml1[] = R"(
  <mujoco>
    <worldbody>
      <body name="body1">
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  static constexpr char kXml2[] = R"(
  <mujoco>
    <worldbody>
      <body name="body2">
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  std::span<const std::byte> buf1(reinterpret_cast<const std::byte*>(kXml1), sizeof(kXml1) - 1);
  std::span<const std::byte> buf2(reinterpret_cast<const std::byte*>(kXml2), sizeof(kXml2) - 1);

  app.LoadModelFromBuffer(buf1, "text/xml", "m1.xml");
  ASSERT_NE(AppTestPeer::spec(app), nullptr);
  mjsBody* b1 = mjs_findBody(AppTestPeer::spec(app), "body1");
  ASSERT_NE(b1, nullptr);
  mjsElement* el = b1->element;
  ASSERT_NE(el, nullptr);

  AppTestPeer::set_curr_element(app, el);
  EXPECT_EQ(AppTestPeer::curr_element(app), el);

  app.LoadModelFromBuffer(buf2, "text/xml", "m2.xml");
  EXPECT_EQ(AppTestPeer::curr_element(app), nullptr);

  mjsBody* b2 = mjs_findBody(AppTestPeer::spec(app), "body2");
  ASSERT_NE(b2, nullptr);
  AppTestPeer::set_curr_element(app, b2->element);
  EXPECT_EQ(AppTestPeer::curr_element(app), b2->element);

  app.InitEmptyModel();
  EXPECT_EQ(AppTestPeer::curr_element(app), nullptr);
}

TEST(AppTest, PasteTextPastesOnlyIntoAFocusedTextField) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = std::string(::testing::TempDir()) + "/paste_text_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);
  app.InitEmptyModel();

  // Without a focused text field, PasteText sets the clipboard without queueing Ctrl+V.
  app.PasteText("pasted");
  EXPECT_STREQ(ImGui::GetClipboardText(), "pasted");
  app.Update();
  EXPECT_FALSE(ImGui::IsKeyDown(ImGuiKey_V));
  EXPECT_FALSE(ImGui::GetIO().KeyCtrl);
  ImGui::EndFrame();

  // With a focused text field, PasteText pastes into the field.
  char field[64] = "";
  auto run_field_frame = [&](bool focus = false) {
    app.Update();
    ImGui::Begin("PasteTest");
    if (focus) ImGui::SetKeyboardFocusHere();
    ImGui::InputText("##field", field, sizeof(field));
    ImGui::End();
    ImGui::EndFrame();
  };
  run_field_frame(/*focus=*/true);
  run_field_frame();
  run_field_frame();
  ASSERT_TRUE(ImGui::GetIO().WantTextInput);

  app.PasteText("hello");
  run_field_frame();
  EXPECT_STREQ(field, "hello");
  run_field_frame();
  EXPECT_STREQ(field, "hello");
  EXPECT_FALSE(ImGui::IsKeyDown(ImGuiKey_V));
  EXPECT_FALSE(ImGui::GetIO().KeyCtrl);
}

TEST(AppTest, PrimaryViewportReinterpretsFovyAsFovxOnRealtimeResizeOnly) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 400;
  config.height = 200;
  config.ini_path = std::string(::testing::TempDir()) + "/portrait_fov_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  // Camera at (0, 0, 2) looking along -z with fovy = 90 deg (tan(45 deg) = 1).
  // At z = 0 (distance 2), a 1:1 viewport spans x in [-2, 2], y in [-2, 2].
  // With portrait fovx = 90 deg at 200x400 (aspect 0.5), the primary viewport
  // spans x in [-2, 2] and y in [-4, 4]:
  //   - A red sphere at (1.5, 0, 0) stays visible near x_ndc = +0.75 in the
  //     primary viewport, whereas in an unadjusted 200x400 PiP render
  //     (x in [-1, 1]) it lies completely outside the frustum.
  static constexpr char kXml[] = R"(
  <mujoco>
    <visual>
      <global fovy="90"/>
      <headlight ambient="1 1 1" diffuse="1 1 1"/>
    </visual>
    <worldbody>
      <camera name="main" pos="0 0 2" fovy="90"/>
      <camera name="calibrated" pos="0 0 2" sensorsize="0.04 0.04" focal="0.02 0.02"/>
      <body name="edge_body" pos="1.5 0 0">
        <geom name="edge_sphere" type="sphere" size="0.2" rgba="1 0 0 1"/>
      </body>
      <body name="top_body" pos="0 3.0 0">
        <geom name="top_sphere" type="sphere" size="0.2" rgba="0 1 0 1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::span<const std::byte> buf(reinterpret_cast<const std::byte*>(kXml), sizeof(kXml) - 1);
  app.LoadModelFromBuffer(buf, "text/xml", "portrait.xml");

  mjModel* model = AppTestPeer::model(app);
  mjData* data = AppTestPeer::data(app);
  mjvCamera* camera = AppTestPeer::camera(app);
  Window* window = AppTestPeer::window(app);
  ASSERT_NE(model, nullptr);
  ASSERT_NE(data, nullptr);

  mjv_defaultFreeCamera(model, camera);

  mjrCamera base;
  {
    auto lock = AppTestPeer::LockPhysics(app);
    base = mjv_camera2GLCamera(model, data, camera);
  }
  ASSERT_GT(base.frustum_top, 0.0f);

  const auto step_frame = [&app, window]() {
    app.Update();
    window->EndFrame();
  };

  // Initial 400x200 landscape: fovy is vertical.
  step_frame();
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_top, base.frustum_top);
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_bottom, base.frustum_bottom);

  // Realtime resize to 200x200 (1:1 boundary): continuous, no jump.
  window->Resize(200, 200);
  step_frame();
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_top, base.frustum_top);
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_bottom, base.frustum_bottom);

  // Realtime resize to 200x400 portrait (aspect 0.5): frustum_top doubles so
  // horizontal halfwidth 0.5 * 0.5 * (top - bottom) == base.frustum_top.
  window->Resize(200, 400);
  step_frame();
  const mjrCamera portrait_cam = AppTestPeer::GetSceneView(app).camera;
  EXPECT_FLOAT_EQ(portrait_cam.frustum_top, 2.0f * base.frustum_top);
  EXPECT_FLOAT_EQ(portrait_cam.frustum_bottom, 2.0f * base.frustum_bottom);

  // Tracking camera also expands vertically in portrait.
  camera->type = mjCAMERA_TRACKING;
  camera->trackbodyid = 1;
  step_frame();
  const mjrCamera tracking_cam = AppTestPeer::GetSceneView(app).camera;
  EXPECT_FLOAT_EQ(tracking_cam.frustum_top, 2.0f * base.frustum_top);
  EXPECT_FLOAT_EQ(tracking_cam.frustum_bottom, 2.0f * base.frustum_bottom);

  // Realtime resize back to 400x200 landscape restores standard vertical fovy.
  camera->type = mjCAMERA_FREE;
  window->Resize(400, 200);
  step_frame();
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_top, base.frustum_top);
  EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_bottom, base.frustum_bottom);

  // Fixed model cameras (both fovy-only and intrinsic-calibrated) are left
  // unchanged in portrait so they stay faithful to offscreen rendering.
  camera->type = mjCAMERA_FIXED;
  window->Resize(200, 400);
  for (int cam_id : {0, 1}) {
    camera->fixedcamid = cam_id;
    mjrCamera fixed_base;
    {
      auto lock = AppTestPeer::LockPhysics(app);
      fixed_base = mjv_camera2GLCamera(model, data, camera);
    }
    step_frame();
    EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_top, fixed_base.frustum_top);
    EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_bottom,
                    fixed_base.frustum_bottom);
    EXPECT_FLOAT_EQ(AppTestPeer::GetSceneView(app).camera.frustum_width, fixed_base.frustum_width);
  }
}

TEST(AppTest, ModelSceneSyncProjectsLabelsWithPortraitFov) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 200;
  config.height = 200;
  config.ini_path = std::string(::testing::TempDir()) + "/model_scene_labels_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  static constexpr char kXml[] = R"(
  <mujoco>
    <visual>
      <global fovy="90"/>
    </visual>
    <worldbody>
      <camera name="main" pos="0 0 2" fovy="90"/>
      <body name="origin_body" pos="0 0 0">
        <geom type="sphere" size="0.01"/>
      </body>
      <body name="edge_body" pos="1.5 0 0">
        <geom type="sphere" size="0.1"/>
      </body>
      <body name="top_body" pos="0 3.0 0">
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::span<const std::byte> buf(reinterpret_cast<const std::byte*>(kXml), sizeof(kXml) - 1);
  app.LoadModelFromBuffer(buf, "text/xml", "labels.xml");

  mjModel* model = AppTestPeer::model(app);
  mjData* data = AppTestPeer::data(app);
  Renderer* renderer = AppTestPeer::renderer(app);
  ASSERT_NE(model, nullptr);
  ASSERT_NE(data, nullptr);

  std::map<std::string, std::array<float, 3>> labels;
  mjrfScene* label_scene = renderer->GetScene("label_test");
  ModelScene model_scene(
      renderer->GetContext(), label_scene, model,
      [&labels](const char* label, float x, float y, float z) { labels[label] = {x, y, z}; });

  mjvOption opt;
  mjv_defaultOption(&opt);
  opt.label = mjLABEL_BODY;

  // Free camera at (0, 0, 2) looking along -z with right=+x, up=+y.
  mjvCamera cam;
  mjv_defaultFreeCamera(model, &cam);
  cam.lookat[0] = 0.0;
  cam.lookat[1] = 0.0;
  cam.lookat[2] = 0.0;
  cam.distance = 2.0;
  cam.azimuth = 90.0;
  cam.elevation = -90.0;

  // Square 200x200: edge_body at (1.5, 0, 0) -> x_ndc = 0.75; top_body at
  // (0, 3.0, 0) -> y_ndc = 1.5 (outside [-1, 1]).
  auto lock = AppTestPeer::LockPhysics(app);
  labels.clear();
  model_scene.Sync(model, data, {0, 0, 200, 200}, &opt, nullptr, &cam, {});
  ASSERT_TRUE(labels.contains("edge_body"));
  ASSERT_TRUE(labels.contains("top_body"));
  EXPECT_NEAR(labels["edge_body"][0], 0.75f, 1e-4f);
  EXPECT_NEAR(labels["edge_body"][1], 0.0f, 1e-4f);
  EXPECT_NEAR(labels["top_body"][1], 1.5f, 1e-4f);

  // Portrait 100x200 (aspect 0.5): edge_body stays at x_ndc = 0.75 (fovx = 90)
  // and top_body maps into the expanded vertical view at y_ndc = 0.75.
  labels.clear();
  model_scene.Sync(model, data, {0, 0, 100, 200}, &opt, nullptr, &cam, {});
  ASSERT_TRUE(labels.contains("edge_body"));
  ASSERT_TRUE(labels.contains("top_body"));
  EXPECT_NEAR(labels["edge_body"][0], 0.75f, 1e-4f);
  EXPECT_NEAR(labels["edge_body"][1], 0.0f, 1e-4f);
  EXPECT_NEAR(labels["top_body"][0], 0.0f, 1e-4f);
  EXPECT_NEAR(labels["top_body"][1], 0.75f, 1e-4f);

  // Tracking camera also projects labels with portrait FOV.
  mjvCamera tracking_cam = cam;
  tracking_cam.type = mjCAMERA_TRACKING;
  tracking_cam.trackbodyid = mj_name2id(model, mjOBJ_BODY, "origin_body");
  labels.clear();
  model_scene.Sync(model, data, {0, 0, 100, 200}, &opt, nullptr, &tracking_cam, {});
  ASSERT_TRUE(labels.contains("edge_body"));
  ASSERT_TRUE(labels.contains("top_body"));
  EXPECT_NEAR(labels["edge_body"][0], 0.75f, 1e-4f);
  EXPECT_NEAR(labels["top_body"][1], 0.75f, 1e-4f);

  // Fixed model camera keeps vertical fovy in portrait: edge_body projects to
  // x_ndc = 1.5 (cropped) and top_body stays at y_ndc = 1.5.
  mjvCamera fixed_cam;
  mjv_defaultCamera(&fixed_cam);
  fixed_cam.type = mjCAMERA_FIXED;
  fixed_cam.fixedcamid = 0;
  labels.clear();
  model_scene.Sync(model, data, {0, 0, 100, 200}, &opt, nullptr, &fixed_cam, {});
  ASSERT_TRUE(labels.contains("edge_body"));
  ASSERT_TRUE(labels.contains("top_body"));
  EXPECT_NEAR(labels["edge_body"][0], 1.5f, 1e-4f);
  EXPECT_NEAR(labels["top_body"][1], 1.5f, 1e-4f);
}

TEST(AppTest, SceneLabelsCoverFullViewportAndStayBehindUiAfterPortraitToLandscapeResize) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  const std::string ini_path =
      std::string(::testing::TempDir()) + "/resize_labels_regression_mujoco.ini";
  {
    std::ofstream ini_file(ini_path);
    ini_file << "[Window][labels]\nPos=60,60\nSize=150,400\nCollapsed=0\n\n";
  }

  App::Config config;
  config.width = 200;
  config.height = 600;
  config.ini_path = ini_path;
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="main" pos="0 0 2" fovy="90"/>
      <body name="left_body" pos="-1.5 0 0">
        <geom type="sphere" size="0.1"/>
      </body>
      <body name="right_body" pos="2.2 0 0">
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::span<const std::byte> buf(reinterpret_cast<const std::byte*>(kXml), sizeof(kXml) - 1);
  app.LoadModelFromBuffer(buf, "text/xml", "welcome_labels.xml");

  mjModel* model = AppTestPeer::model(app);
  mjData* data = AppTestPeer::data(app);
  mjvCamera* camera = AppTestPeer::camera(app);
  mjvOption* vis_options = AppTestPeer::vis_options(app);
  Window* window = AppTestPeer::window(app);
  ModelScene* model_scene = AppTestPeer::model_scene(app);
  ASSERT_NE(model, nullptr);
  ASSERT_NE(data, nullptr);
  ASSERT_NE(model_scene, nullptr);

  camera->type = mjCAMERA_FIXED;
  camera->fixedcamid = 0;
  vis_options->label = mjLABEL_BODY;

  const auto run_ui_and_labels_frame = [&]() {
    app.Update();
    app.BuildGui();
    {
      auto lock = AppTestPeer::LockPhysics(app);
      model_scene->Sync(model, data, {0, 0, window->GetWidth(), window->GetHeight()}, vis_options,
                        nullptr, camera, {});
    }
    ImGui::Render();
    window->EndFrame();
  };

  for (int i = 0; i < 3; ++i) {
    run_ui_and_labels_frame();
  }

  // Resize from 200x600 portrait to 900x600 landscape (aspect 1.5, horizontal
  // half-span at z=0 is 3.0, so right_body at x=2.2 projects to x_ndc ≈ +0.733,
  // screen x ≈ 780 >> 200).
  window->Resize(900, 600);
  run_ui_and_labels_frame();

  const ImDrawData* draw_data = ImGui::GetDrawData();
  ASSERT_NE(draw_data, nullptr);

  int labels_idx = -1;
  int options_idx = -1;
  const ImDrawList* labels_list = nullptr;
  for (int i = 0; i < draw_data->CmdLists.Size; ++i) {
    const ImDrawList* list = draw_data->CmdLists[i];
    if (!list->_OwnerName) {
      continue;
    }
    if (std::strncmp(list->_OwnerName, "labels", 6) == 0) {
      labels_idx = i;
      labels_list = list;
    } else if (std::strncmp(list->_OwnerName, "Options", 7) == 0) {
      options_idx = i;
    }
  }

  ASSERT_NE(labels_list, nullptr);
  EXPECT_GE(labels_idx, 0);
  EXPECT_GT(options_idx, labels_idx);
  ASSERT_EQ(labels_list->CmdBuffer.Size, 1);
  EXPECT_FLOAT_EQ(labels_list->CmdBuffer[0].ClipRect.x, 0.0f);
  EXPECT_FLOAT_EQ(labels_list->CmdBuffer[0].ClipRect.y, 0.0f);
  EXPECT_FLOAT_EQ(labels_list->CmdBuffer[0].ClipRect.z, 900.0f);
  EXPECT_FLOAT_EQ(labels_list->CmdBuffer[0].ClipRect.w, 600.0f);

  float max_vtx_x = -std::numeric_limits<float>::infinity();
  for (int i = 0; i < labels_list->VtxBuffer.Size; ++i) {
    max_vtx_x = std::max(max_vtx_x, labels_list->VtxBuffer[i].pos.x);
  }
  EXPECT_GT(max_vtx_x, 750.0f);
}

TEST(AppTest, DirectTouchSupportsOneFingerOrbitTwoFingerPanTwistAndPickTolerance) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 400;
  config.height = 800;
  config.ini_path = std::string(::testing::TempDir()) + "/direct_touch_app_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  static constexpr char kXml[] = R"(
  <mujoco>
    <visual>
      <global fovy="90"/>
    </visual>
    <worldbody>
      <body name="small_near" pos="-1 0 0">
        <geom type="sphere" size="0.02"/>
      </body>
      <body name="far_visible" pos="1 -0.30 0">
        <geom type="box" size="0.05 0.21 0.5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::span<const std::byte> buf(reinterpret_cast<const std::byte*>(kXml), sizeof(kXml) - 1);
  app.LoadModelFromBuffer(buf, "text/xml", "direct_touch.xml");

  mjModel* model = AppTestPeer::model(app);
  mjvCamera* camera = AppTestPeer::camera(app);
  mjvPerturb* perturb = AppTestPeer::perturb(app);
  Window* window = AppTestPeer::window(app);
  ASSERT_NE(model, nullptr);
  ASSERT_NE(window, nullptr);
  const int small_near_body = mj_name2id(model, mjOBJ_BODY, "small_near");
  const int far_visible_body = mj_name2id(model, mjOBJ_BODY, "far_visible");
  ASSERT_GT(small_near_body, 0);
  ASSERT_GT(far_visible_body, 0);

  // Free camera at (-2, 0, 0) looking along +x (lookat = (0, 0, 0),
  // distance = 2, azimuth = 0, elevation = 0).
  camera->type = mjCAMERA_FREE;
  camera->fixedcamid = -1;
  camera->lookat[0] = 0.0;
  camera->lookat[1] = 0.0;
  camera->lookat[2] = 0.0;
  camera->distance = 2.0;
  camera->azimuth = 0.0;
  camera->elevation = 0.0;

  // Settle initial frame without UI windows at center. Disable input trickling
  // so synthetic position + button events in the test process on the same
  // frame.
  ImGui::GetIO().ConfigInputTrickleEventQueue = false;
  const auto step_frame = [&]() {
    app.Update();
    window->EndFrame();
  };
  step_frame();

  // 1. Single-finger drag in the open viewport orbits the camera.
  ImGui::GetIO().AddMousePosEvent(200.0f, 400.0f);
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  step_frame();
  ImGui::GetIO().AddMousePosEvent(260.0f, 450.0f);
  step_frame();
  EXPECT_NE(camera->azimuth, 0.0);
  EXPECT_NE(camera->elevation, 0.0);
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  step_frame();

  // 2. Two-finger parallel drag pans `lookat`, and two-finger twist on a
  // downward-looking camera (`elevation = -60 deg`) spins turntable `azimuth`.
  camera->azimuth = 0.0;
  camera->elevation = -60.0;
  camera->lookat[0] = 0.0;
  camera->lookat[1] = 0.0;
  camera->lookat[2] = 0.0;

  constexpr SDL_TouchID kTouchId = 77;
  WindowTestPeer::SetDirectTouchCheck(*AppTestPeer::window(app),
                                      [](SDL_TouchID id) { return id == kTouchId; });
  const auto push_finger = [](Uint32 type, SDL_FingerID finger_id, float x, float y) {
    SDL_Event ev{};
    ev.type = type;
    ev.tfinger.touchId = kTouchId;
    ev.tfinger.fingerId = finger_id;
    ev.tfinger.x = x;
    ev.tfinger.y = y;
    ASSERT_EQ(SDL_PushEvent(&ev), 1);
  };
  push_finger(SDL_FINGERDOWN, 1, 150.0f / 400.0f, 400.0f / 800.0f);
  push_finger(SDL_FINGERDOWN, 2, 250.0f / 400.0f, 400.0f / 800.0f);
  step_frame();

  // Parallel translation: pans lookat without changing azimuth or elevation.
  push_finger(SDL_FINGERMOTION, 1, 190.0f / 400.0f, 430.0f / 800.0f);
  push_finger(SDL_FINGERMOTION, 2, 290.0f / 400.0f, 430.0f / 800.0f);
  step_frame();
  EXPECT_DOUBLE_EQ(camera->azimuth, 0.0);
  EXPECT_DOUBLE_EQ(camera->elevation, -60.0);
  EXPECT_NE(camera->lookat[1], 0.0);

  // Pure clockwise 90-degree twist around midpoint (240, 430) with 50 px
  // radius: increases azimuth by -sin(-60 deg) * 90 deg > 0.
  push_finger(SDL_FINGERMOTION, 1, 240.0f / 400.0f, 380.0f / 800.0f);
  push_finger(SDL_FINGERMOTION, 2, 240.0f / 400.0f, 480.0f / 800.0f);
  step_frame();
  EXPECT_NEAR(static_cast<double>(camera->azimuth), 90.0 * std::sin(60.0 * mjPI / 180.0), 1e-3);
  EXPECT_DOUBLE_EQ(camera->elevation, -60.0);

  push_finger(SDL_FINGERUP, 1, 240.0f / 400.0f, 380.0f / 800.0f);
  push_finger(SDL_FINGERUP, 2, 240.0f / 400.0f, 480.0f / 800.0f);
  step_frame();
  step_frame();

  // Restore camera pose for pick assertions.
  camera->azimuth = 0.0;
  camera->elevation = 0.0;
  camera->lookat[0] = 0.0;
  camera->lookat[1] = 0.0;
  camera->lookat[2] = 0.0;

  const auto double_tap_at = [&](ImGuiMouseSource source, float x, float y) {
    ImGui::GetIO().DeltaTime = 0.05f;
    ImGui::GetIO().AddMouseSourceEvent(source);
    ImGui::GetIO().AddMousePosEvent(x, y);
    ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    step_frame();
    ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    step_frame();
    ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    step_frame();
    ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    step_frame();
  };

  // 3. Mouse double-click 14 px left of small_near (px = 186, outside its 4 px
  // radius) uses exact picking and misses.
  double_tap_at(ImGuiMouseSource_Mouse, 186.0f, 400.0f);
  EXPECT_EQ(perturb->select, 0);

  // Break click streak away from target, then direct-touch double-tap at the
  // same pixel (px = 186): selects small_near via touch pick tolerance.
  ImGui::GetIO().AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  ImGui::GetIO().AddMousePosEvent(50.0f, 50.0f);
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  step_frame();
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  step_frame();
  double_tap_at(ImGuiMouseSource_TouchScreen, 186.0f, 400.0f);
  EXPECT_EQ(perturb->select, small_near_body);

  // 4. Click far away (> MouseDoubleClickMaxDist = 32 px) to break the previous
  // click streak without wall-clock sleeps, then double-tap at px = 210
  // (strictly inside far_visible, while only 6 px outside closer small_near):
  // must prioritize far_visible.
  ImGui::GetIO().AddMouseSourceEvent(ImGuiMouseSource_TouchScreen);
  ImGui::GetIO().AddMousePosEvent(50.0f, 50.0f);
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, true);
  step_frame();
  ImGui::GetIO().AddMouseButtonEvent(ImGuiMouseButton_Left, false);
  step_frame();
  double_tap_at(ImGuiMouseSource_TouchScreen, 210.0f, 400.0f);
  EXPECT_EQ(perturb->select, far_visible_body);
}

TEST(AppTest, FileDialogHandlesPathsLongerThan1000Bytes) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = std::string(::testing::TempDir()) + "/file_dialog_long_path_mujoco.ini";
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);
  app.InitEmptyModel();

  Window* window = AppTestPeer::window(app);
  ASSERT_NE(window, nullptr);

  // Path exceeding the legacy 1000-byte fixed buffer size.
  const std::string long_initial_path = "/tmp/" + std::string(1500, 'x') + "/model.xml";
  AppTestPeer::OpenLoadFileDialog(app, long_initial_path);

  const auto step_gui_frame = [&]() {
    app.Update();
    app.BuildGui();
    ImGui::Render();
    window->EndFrame();
  };

  // Frame 1 opens the FileDialog popup and copies `last_path` into `tmp_.filename`.
  step_gui_frame();
  EXPECT_EQ(AppTestPeer::file_dialog_filename(app), long_initial_path);

#ifdef __linux__
  // Frame 2 invokes OpenFileDialog (zenity on Linux) and copies `res.path` into `tmp_.filename`.
  const std::filesystem::path bin_dir =
      std::filesystem::path(::testing::TempDir()) / "app_test_fake_zenity";
  std::filesystem::remove_all(bin_dir);
  std::filesystem::create_directories(bin_dir);

  const std::string long_selected_path = "/tmp/" + std::string(1010, 'y') + ".xml";
  const std::filesystem::path script = bin_dir / "zenity";
  {
    std::ofstream out(script);
    out << "#!/bin/sh\n"
        << "printf '%s\\n' '" << long_selected_path << "'\n";
  }
  chmod(script.c_str(), 0755);

  const char* old_path = std::getenv("PATH");
  std::optional<std::string> saved_path =
      old_path ? std::optional<std::string>(old_path) : std::nullopt;
  const std::string new_path = bin_dir.string() + (old_path ? ":" + std::string(old_path) : "");
  setenv("PATH", new_path.c_str(), 1);

  step_gui_frame();

  if (saved_path.has_value()) {
    setenv("PATH", saved_path->c_str(), 1);
  } else {
    unsetenv("PATH");
  }

  EXPECT_EQ(AppTestPeer::file_dialog_filename(app), long_selected_path);
#endif  // __linux__
}

TEST(AppTest, DefaultIniPathFallbackAndPreservesCrossAppPluginEntries) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  const std::string team_ini = std::string(::testing::TempDir()) + "/app_test_team_default.ini";
  const std::string user_ini = std::string(::testing::TempDir()) + "/app_test_user.ini";
  std::error_code ec;
  std::filesystem::remove(team_ini, ec);
  std::filesystem::remove(user_ini, ec);

  const std::string team_contents =
      "[Studio][UX]\n"
      "theme=1\n"
      "nthread=3\n"
      "\n"
      "[Studio][Plugins]\n"
      "PyHostedPanel=0\n";
  {
    std::ofstream out(team_ini);
    out << team_contents;
  }

  // Fresh C++ App with missing user_ini loads theme/nthread from team_ini, and
  // ~App() writes user_ini while preserving team_ini's Python plugin entry
  // without modifying team_ini.
  {
    App::Config config;
    config.width = 640;
    config.height = 480;
    config.ini_path = user_ini;
    config.default_ini_path = team_ini;
    config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
    App app(config);
    EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kDark);
    EXPECT_EQ(AppTestPeer::nthread(app), 3);
  }

  {
    std::ifstream in_team(team_ini);
    const std::string after_team((std::istreambuf_iterator<char>(in_team)),
                                 std::istreambuf_iterator<char>());
    EXPECT_EQ(after_team, team_contents);
  }
  {
    std::ifstream in_user(user_ini);
    const std::string saved_user((std::istreambuf_iterator<char>(in_user)),
                                 std::istreambuf_iterator<char>());
    EXPECT_NE(saved_user.find("PyHostedPanel=0"), std::string::npos);
    EXPECT_NE(saved_user.find("theme=1"), std::string::npos);
    EXPECT_NE(saved_user.find("nthread=3"), std::string::npos);
    EXPECT_NE(saved_user.find("window_width=640"), std::string::npos);
    EXPECT_NE(saved_user.find("window_height=480"), std::string::npos);
  }
}

TEST(AppTest, LoadSettingsPreservesInitialThemeWhenIniOmitsTheme) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  const std::string ini_path = std::string(::testing::TempDir()) + "/app_test_no_theme.ini";
  {
    std::ofstream out(ini_path);
    out << "[Studio][UX]\nnthread=2\n";
  }

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = "";
  config.default_ini_path = ini_path;
  config.initial_theme = GuiTheme::kLight;
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kLight);
  EXPECT_EQ(AppTestPeer::nthread(app), 2);
}

TEST(AppTest, LoadSettingsClampsOutOfRangeFontScaleAndNthread) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  const std::string low_ini = std::string(::testing::TempDir()) + "/app_test_low_clamp.ini";
  {
    std::ofstream out(low_ini);
    out << "[Studio][UX]\nfont_scale=0\nnthread=-4\n";
  }
  {
    App::Config config;
    config.width = 640;
    config.height = 480;
    config.ini_path = "";
    config.default_ini_path = low_ini;
    config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
    App app(config);
    EXPECT_FLOAT_EQ(AppTestPeer::font_scale(app), 0.5f);
    EXPECT_EQ(AppTestPeer::nthread(app), 0);
  }

  const std::string high_ini = std::string(::testing::TempDir()) + "/app_test_high_clamp.ini";
  {
    std::ofstream out(high_ini);
    out << "[Studio][UX]\nfont_scale=10\n";
  }
  {
    App::Config config;
    config.width = 640;
    config.height = 480;
    config.ini_path = "";
    config.default_ini_path = high_ini;
    config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
    App app(config);
    EXPECT_FLOAT_EQ(AppTestPeer::font_scale(app), 3.0f);
  }
}

TEST(AppTest, ResetSettingsRestoresInitialPluginActiveAndMarksThreadpoolDirty) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  // Leave update null so BuildGui() in other tests ignores these test plugins.
  constexpr const char* kOpenName = "AppTestDefaultOpenPlugin";
  constexpr const char* kClosedName = "AppTestDefaultClosedPlugin";
  RegisterPlugin(GuiPlugin{.active = true, .name = kOpenName});
  RegisterPlugin(GuiPlugin{.active = false, .name = kClosedName});
  auto find_plugin = [](const char* name) -> GuiPlugin* {
    GuiPlugin* found = nullptr;
    ForEachPlugin<GuiPlugin>([&](GuiPlugin* plugin) {
      if (std::strcmp(plugin->name, name) == 0) found = plugin;
    });
    return found;
  };
  GuiPlugin* open_plugin = find_plugin(kOpenName);
  GuiPlugin* closed_plugin = find_plugin(kClosedName);
  ASSERT_NE(open_plugin, nullptr);
  ASSERT_NE(closed_plugin, nullptr);
  open_plugin->active = true;
  closed_plugin->active = false;

  const std::string user_ini = std::string(::testing::TempDir()) + "/app_test_reset_user.ini";
  {
    std::ofstream out(user_ini);
    out << "[Studio][UX]\ntheme=0\nnthread=4\n"
        << "[Studio][Plugins]\n"
        << kOpenName << "=0\n"
        << kClosedName << "=1\n";
  }

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = user_ini;
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);

  EXPECT_FALSE(open_plugin->active);
  EXPECT_TRUE(closed_plugin->active);
  EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kLight);
  EXPECT_EQ(AppTestPeer::nthread(app), 4);

  {
    auto lock = AppTestPeer::LockPhysics(app);
    AppTestPeer::ResetSettings(app);
    EXPECT_TRUE(AppTestPeer::update_threadpool(app));
    EXPECT_EQ(AppTestPeer::nthread(app), 0);
    EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kDark);
  }
  EXPECT_TRUE(open_plugin->active);
  EXPECT_FALSE(closed_plugin->active);
  EXPECT_FALSE(std::filesystem::exists(user_ini));
}

TEST(AppTest, ResetSettingsPreservesConfiguredInitialTheme) {
  setenv("SDL_VIDEODRIVER", "dummy", 1);

  const std::string user_ini = std::string(::testing::TempDir()) + "/app_test_reset_theme.ini";
  {
    std::ofstream out(user_ini);
    out << "[Studio][UX]\ntheme=2\n";
  }

  App::Config config;
  config.width = 640;
  config.height = 480;
  config.ini_path = user_ini;
  config.initial_theme = GuiTheme::kLight;
  config.gfx_mode = GraphicsMode::FilamentOpenGlSoftware;
  App app(config);
  EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kClassic);

  {
    auto lock = AppTestPeer::LockPhysics(app);
    AppTestPeer::ResetSettings(app);
    EXPECT_EQ(AppTestPeer::theme(app), GuiTheme::kLight);
  }
}

}  // namespace
}  // namespace mujoco::studio
