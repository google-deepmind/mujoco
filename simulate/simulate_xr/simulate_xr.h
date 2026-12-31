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

#ifndef SIMULATE_XR_H_
#define SIMULATE_XR_H_

#include "simulate_xr_controllers.h"

#include <vector>
#include <unordered_map>
#include <algorithm>


// user-friendly struct with extracted information from XR
struct SimulateXrController_ {
  bool is_active = false;
  mjtNum pos[3] = {0};
  mjtNum quat[4] = {0};

  mjtNum pos0[3] = {0};
  mjtNum quat0[4] = {0};

  bool grab = false;

  // set in SimulateXr::init()
  float rgba[4];         // controller color
  float rgba_select[4];  // controller select color

  mjvGeom *g = nullptr;   // box
  mjvGeom *g2 = nullptr;  // arrow

  mjtNum ray[3];
  mjtNum ray_pos[3];

  int target_body = -1;
  mjtNum target_rel_pos[3] = {0};
  mjtNum target_rel_quat[4] = {0};
  mjtNum target_pos[3] = {0};
  mjtNum target_quat[4] = {0};

  mjtNum target_pos0[3] = {0};
  mjtNum target_quat0[4] = {0};
  
  mjtNum localpos[3] = {0};
  mjtNum refselpos[3] = {0};

  int weld_id = -1;  // weld between controller mocap body and target body
};
typedef struct SimulateXrController_ SimulateXrController;

struct SimulateXrControlState_ {
  SIMXR_CONTROLLER_GRAB_ACTIONS grab_state =
      SIMXR_CONTROLLER_GRAB_ACTIONS::TRANSLATE;
};
typedef struct SimulateXrControlState_ SimulateXrControlState;


class SimulateXr {
 public:
  SimulateXr();
  ~SimulateXr();

  int32_t width = 0;
  int32_t height = 0;
  int32_t width_render = 0;

  // 0 no text except warnings and errors
  // 1 some success messages
  // 2 more information
  // 4 frame-by-frame info
  int verbose = 2;

  // move grabbed bodies with a mocap weld instead of perturbation forces
  int mocap_weld = 0;

  void init();
  void deinit();

  void set_scn_params(mjvScene *scn);
  void set_vis_params(mjModel *m);

  // add a mocap body and an inactive weld for each controller
  static void add_mocap_welds(mjSpec *s);

  // release grabbed bodies and find controller welds in the new model
  void reset_controllers(const mjModel *m);

  bool before_render(mjvScene *scn, mjModel *m);

  void after_render(mjrContext *con, int window_width, int window_height);

  bool is_initialized();
  bool is_controllers_initialized();

  // user-friendly struct with extracted information from XR
  SimulateXrController simxr_controllers[2];
  // common state values
  SimulateXrControlState simxr_control_state;

  void add_controller_geoms(mjvScene *scn);

  // visualize perturbations from all controllers
  void add_perturb_geoms(const mjModel *m, mjData *d, const mjvOption *vopt,
                         mjvScene *scn);

  // within rendering
  void perform_controller_actions(mjModel *m, mjData *d, const mjvOption *vopt,
                                  mjvScene *scn);

  // within physical sim, adds to existing d->xfrc_applied
  void enact_controller_effects(mjModel *m, mjData *d, mjvScene *scn);

 private:
  bool m_initialized = false;
  bool m_controllers_initialized = false;

  const float nearZ = 0.05f;
  const float farZ = 50.0f;  // 100 is optional

  mjtNum scene_rotate[4];
  mjtNum scene_translate[3];

  std::vector<XrView> m_views;

  SimulateXrControllers _sim_xr_controllers;

  XrInstance m_xrInstance = XR_NULL_HANDLE;
  std::vector<const char *> m_activeAPILayers = {};
  std::vector<const char *> m_activeInstanceExtensions = {};
  std::vector<std::string> m_apiLayers = {};
  std::vector<std::string> m_instanceExtensions = {};

  XrFormFactor m_formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
  XrSystemId m_systemID = {};
  XrSystemProperties m_systemProperties = {XR_TYPE_SYSTEM_PROPERTIES};
  std::vector<XrViewConfigurationType> m_applicationViewConfigurations = {
      XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
      XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO};
  std::vector<XrViewConfigurationType> m_viewConfigurations;
  std::vector<XrViewConfigurationView> m_viewConfigurationViews;
  XrViewConfigurationType m_viewConfiguration =
      XR_VIEW_CONFIGURATION_TYPE_MAX_ENUM;

  std::vector<XrEnvironmentBlendMode> m_applicationEnvironmentBlendModes = {
      XR_ENVIRONMENT_BLEND_MODE_OPAQUE, XR_ENVIRONMENT_BLEND_MODE_ADDITIVE};
  std::vector<XrEnvironmentBlendMode> m_environmentBlendModes = {};
  XrEnvironmentBlendMode m_environmentBlendMode =
      XR_ENVIRONMENT_BLEND_MODE_MAX_ENUM;

  XrSpace m_localSpace = XR_NULL_HANDLE;
  struct RenderLayerInfo {
    XrTime predictedDisplayTime = 0;
    std::vector<XrCompositionLayerBaseHeader *> layers;
    XrCompositionLayerProjection layerProjection = {
        XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    std::vector<XrCompositionLayerProjectionView> layerProjectionViews;
  };

  struct SwapchainInfo {
    XrSwapchain swapchain = XR_NULL_HANDLE;
    int64_t swapchainFormat = 0;
    std::vector<void *> imageViews;
  };
  std::vector<SwapchainInfo> m_colorSwapchainInfos = {};
  SwapchainInfo m_colorSwapchainInfo;
  enum class SwapchainType : uint8_t { COLOR, DEPTH };  // only using color
  std::unordered_map<
      XrSwapchain,
      std::pair<SwapchainType, std::vector<XrSwapchainImageOpenGLKHR>>>
      swapchainImagesMap{};
  // from m_graphicsAPI
  XrSwapchainImageBaseHeader* AllocateSwapchainImageData(XrSwapchain swapchain,
                                                        SwapchainType type,
                                                         uint32_t count);
  void* GetSwapchainImage(XrSwapchain swapchain, uint32_t index) {
    return (void*)(uint64_t)swapchainImagesMap[swapchain].second[index].image;
  }
  struct ImageViewCreateInfo {
    void* image;
    // Render Target View, Depth Stencil View
    // Shader resource view, Unordered access view
    // only RTV is used
    enum class Type : uint8_t { RTV, DSV, SRV, UAV } type;
    enum class View : uint8_t {
      TYPE_1D,
      TYPE_2D,
      TYPE_3D,
      TYPE_CUBE,
      TYPE_1D_ARRAY,
      TYPE_2D_ARRAY,
      TYPE_CUBE_ARRAY,
    } view;
    int64_t format;
    enum class Aspect : uint8_t {
      COLOR_BIT = 0x01,
      DEPTH_BIT = 0x02,
      STENCIL_BIT = 0x04
    } aspect;
    uint32_t baseMipLevel;
    uint32_t levelCount;
    uint32_t baseArrayLayer;
    uint32_t layerCount;
  };
  // should be GLuint, hack
  std::unordered_map<unsigned int, ImageViewCreateInfo> imageViews{};
  void *CreateImageView(const ImageViewCreateInfo &imageViewCI);
  int64_t SelectColorSwapchainFormat(const std::vector<int64_t> &formats);

  PFN_xrGetOpenGLGraphicsRequirementsKHR xrGetOpenGLGraphicsRequirementsKHR =
      nullptr;
  XrGraphicsBindingOpenGLWin32KHR graphicsBinding{};

  XrSession m_session = XR_NULL_HANDLE;
  XrSessionState m_sessionState = XR_SESSION_STATE_UNKNOWN;

  void _view_to_cam(mjvGLCamera &cam, const XrView &view);

  void _fill_layer_proj_views(XrCompositionLayerProjectionView &xr_lpv,
                              const XrView &view, const int32_t offset);

  int _create_instance();
  void _destroy_instance();

  void _get_instance_properties();

  int _get_system_id();

  int _get_view_configuration_views();

  int _get_environment_blend_modes();

  int _create_session();
  void _destroy_session();

  int _create_reference_space();
  void _destroy_reference_space();

  int _create_swapchain();
  void _destroy_swapchain();

  bool m_sessionRunning = false;
  void _poll_events();

  // carried b/w calls before and after render
  // see before_render and after_render functions
  XrFrameState frameState{XR_TYPE_FRAME_STATE};
  RenderLayerInfo renderLayerInfo;
  bool rendered = false;

  void _blit_to_mujoco(int dst_width, int dst_height);

  void _before_render_controllers();

  void _hand_to_mujoco_controller(XrPosef &m_handPose,
                                  SimulateXrController &simxr_controllers);

  void _add_controller_geom(mjvScene *scn, SimulateXrController &ctl);

  void _update_controller_pose(mjvScene *scn, SimulateXrController &ctl);

  void _perform_controller_action(mjModel *m, mjData *d, const mjvOption *vopt,
                                  mjvScene *scn, SimulateXrController &ctl);

  // perturbation of the grabbed body, inactive if nothing is grabbed
  mjvPerturb _get_controller_perturb(const SimulateXrController &ctl);

  void _enact_controller_effects(mjModel *m, mjData *d, mjvScene *scn,
                                 SimulateXrController &ctl);

  void _apply_force(mjModel *m, mjData *d, mjvScene *scn, mjvPerturb &pert);

  void _apply_mocap_weld(mjModel *m, mjData *d, const mjvPerturb &pert,
                         const SimulateXrController &ctl);
};

#endif  // SIMULATE_XR_H_
