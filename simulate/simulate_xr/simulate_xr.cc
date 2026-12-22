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

// include order is VERY important:
// header, glad, glfw3, glfw3native
// autoformat will try to screw with this
#include "simulate_xr.h"
#include "glad/glad.h"

#include <GLFW/glfw3.h>

#define GLFW_EXPOSE_NATIVE_WIN32
#define GLFW_EXPOSE_NATIVE_WGL
#define GLFW_NATIVE_INCLUDE_NONE
#include <GLFW/glfw3native.h>


// names of the mocap bodies and welds, in the order of simxr_controllers
static const char *kMocapNames[2] = {"mocap:xr_left", "mocap:xr_right"};

// res = vec
void _mju_copy3_f(float res[3], const float data[3]) {
  res[0] = data[0];
  res[1] = data[1];
  res[2] = data[2];
}

// res = vec
void _mju_copy4_f(float res[4], const float data[4]) {
  res[0] = data[0];
  res[1] = data[1];
  res[2] = data[2];
  res[3] = data[3];
}

SimulateXr::SimulateXr() {
  // default controller colors
  simxr_controllers[0].rgba[0] = 0.8f;
  simxr_controllers[0].rgba[1] = 0.2f;
  simxr_controllers[0].rgba[2] = 0.2f;
  simxr_controllers[0].rgba[3] = 0.6f;

  simxr_controllers[1].rgba[0] = 0.2f;
  simxr_controllers[1].rgba[1] = 0.8f;
  simxr_controllers[1].rgba[2] = 0.2f;
  simxr_controllers[1].rgba[3] = 0.6f;

  // default controller select colors
  simxr_controllers[0].rgba_select[0] = 0.4f;
  simxr_controllers[0].rgba_select[1] = 0.1f;
  simxr_controllers[0].rgba_select[2] = 0.1f;
  simxr_controllers[0].rgba_select[3] = 0.6f;

  simxr_controllers[1].rgba_select[0] = 0.1f;
  simxr_controllers[1].rgba_select[1] = 0.4f;
  simxr_controllers[1].rgba_select[2] = 0.1f;
  simxr_controllers[1].rgba_select[3] = 0.6f;

  // default scene rotate and translate
  // TODO load from model files?
  scene_rotate[0] = cos(0.25 * mjPI);
  scene_rotate[1] = sin(-0.25 * mjPI);
  scene_rotate[2] = 0;
  scene_rotate[3] = 0;

  scene_translate[0] = 0;
  scene_translate[1] = -.5;
  scene_translate[2] = -.5;
}

SimulateXr::~SimulateXr() {}

void SimulateXr::init() {
  // Needed for textures
  if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
    mju_error("Failed to initialize OpenGL context for OpenXR.");
    return;
  } else if (verbose > 0)
    std::printf("Initialized OpenGL context for OpenXR.\n");

  if (_create_instance() < 0) {
    mju_warning("Failed to create OpenXr instance.");
    return;
  } else if (verbose > 0)
    std::printf("Created OpenXr instance.\n");

  _get_instance_properties();

  if (_get_system_id() < 0) {
    mju_warning("Failed to get XR System ID.");
    return;
  } else if (verbose > 1)
    std::printf("Got XR System ID.\n");

  if (this->_sim_xr_controllers.init(m_xrInstance) < 0) {
    mju_warning("Failed to initialize XR controllers.");
  } else {
    m_controllers_initialized = true;
  }

  if (_get_view_configuration_views() < 0) {
    mju_warning("Failed to get XR view configuration.");
    return;
  } else if (verbose > 1)
    std::printf("Got XR view configuration.\n");

  if (_get_environment_blend_modes() < 0) {
    mju_warning("Failed to get XR blend modes.");
    return;
  } else if (verbose > 1)
    std::printf("Got XR blend modes.\n");

  if (_create_session() < 0) {
    mju_warning("Failed to create XR session.");
    return;
  } else if (verbose > 0)
    std::printf("Created XR session.\n");

  if (this->_sim_xr_controllers.init_session(m_xrInstance, m_session) < 0) {
    mju_warning("Failed to bind XR controllers.");
    return;
  }

  if (_create_reference_space() < 0) {
    mju_warning("Failed to create XR reference space.");
    return;
  } else if (verbose > 1)
    std::printf("Created reference space.\n");

  if (_create_swapchain() < 0) {
    mju_warning("Failed to create XR swapchain.");
    return;
  } else if (verbose > 1)
    std::printf("Created swapchain.\n");

  m_initialized = true;
  if (verbose > 0) std::printf("Initialized XR.\n");
}

void SimulateXr::deinit() {
  m_initialized = false;

  _destroy_swapchain();

  _destroy_reference_space();

  _destroy_session();

  _destroy_instance();
}


void SimulateXr::set_scn_params(mjvScene *scn) {
  if (scn) scn->stereo = mjSTEREO_SIDEBYSIDE;
}


void SimulateXr::set_vis_params(mjModel *m) {
  if (m) {
    m->vis.global.offwidth = width_render;
    m->vis.global.offheight = height;
    m->vis.quality.offsamples = 0;
  }
}


void SimulateXr::add_mocap_welds(mjSpec *s) {
  for (const char *name : kMocapNames) {
    mjsBody *body = mjs_addBody(mjs_findBody(s, "world"), nullptr);
    mjs_setString(body->name, name);
    body->mocap = 1;

    // second body is set when grabbing
    mjsEquality *weld = mjs_addEquality(s, nullptr);
    mjs_setString(weld->name, name);
    mjs_setString(weld->name1, name);
    weld->type = mjEQ_WELD;
    weld->objtype = mjOBJ_BODY;
    weld->active = 0;
    weld->solref[0] = 0.01;
    weld->solimp[0] = weld->solimp[1] = 0.9999;
    weld->solimp[2] = 0.0001;
  }

  // keyframes with mocap poses have to include the new bodies
  for (mjsElement *el = mjs_firstElement(s, mjOBJ_KEY); el;
       el = mjs_nextElement(s, el)) {
    mjsKey *key = mjs_asKey(el);
    int n;
    const double *data = mjs_getDouble(key->mpos, &n);
    if (n) {
      std::vector<double> mpos(data, data + n);
      mpos.resize(n + 6, 0);
      mjs_setDouble(key->mpos, mpos.data(), n + 6);
    }
    data = mjs_getDouble(key->mquat, &n);
    if (n) {
      std::vector<double> mquat(data, data + n);
      mquat.insert(mquat.end(), {1, 0, 0, 0, 1, 0, 0, 0});
      mjs_setDouble(key->mquat, mquat.data(), n + 8);
    }
  }
}


void SimulateXr::reset_controllers(const mjModel *m) {
  for (int i = 0; i < 2; i++) {
    simxr_controllers[i].target_body = -1;
    simxr_controllers[i].weld_id =
        mj_name2id(m, mjOBJ_EQUALITY, kMocapNames[i]);
  }
}


bool SimulateXr::before_render(mjvScene *scn, mjModel *m) {
  rendered = false;

  // poll events
  _poll_events();
  if (!m_sessionRunning) return false;

  // Essentially, _render_frame_start()
  // Get the XrFrameState for timing and rendering info.
  XrFrameWaitInfo frameWaitInfo{XR_TYPE_FRAME_WAIT_INFO};
  if (xrWaitFrame(m_session, &frameWaitInfo, &frameState) < 0)
    mju_warning("Failed to wait for XR Frame.");

  // Tell the OpenXR compositor that the application is beginning the frame.
  XrFrameBeginInfo frameBeginInfo{XR_TYPE_FRAME_BEGIN_INFO};
  if (xrBeginFrame(m_session, &frameBeginInfo) < 0)
    mju_warning("Failed to begin the XR Frame.");

  // Variables for rendering and layer composition.
  renderLayerInfo.predictedDisplayTime = frameState.predictedDisplayTime;
  // has to be cleaned
  renderLayerInfo.layers.clear();
  renderLayerInfo.layerProjectionViews.clear();

  // Check that the session is active and that we should render.
  bool sessionActive = (m_sessionState == XR_SESSION_STATE_SYNCHRONIZED ||
                        m_sessionState == XR_SESSION_STATE_VISIBLE ||
                        m_sessionState == XR_SESSION_STATE_FOCUSED);

  if (!(sessionActive && frameState.shouldRender)) return false;

  // Controller binds
  if (this->is_controllers_initialized()) {
    _sim_xr_controllers.poll_actions(frameState.predictedDisplayTime, m_session,
                                     m_localSpace);
    // pull information
    _before_render_controllers();
  }

  // essentially, first part of RenderLayer

  // Locate the views from the view configuration within the (reference) space
  // at the display time.
  std::vector<XrView> views(m_viewConfigurationViews.size(), {XR_TYPE_VIEW});

  XrViewState viewState{XR_TYPE_VIEW_STATE};
  // Will contain information on whether the position
  // and/or orientation is valid and/or tracked.
  XrViewLocateInfo viewLocateInfo{XR_TYPE_VIEW_LOCATE_INFO};
  viewLocateInfo.viewConfigurationType = m_viewConfiguration;
  viewLocateInfo.displayTime = renderLayerInfo.predictedDisplayTime;
  viewLocateInfo.space = m_localSpace;
  uint32_t viewCount = 0;
  XrResult result = xrLocateViews(m_session, &viewLocateInfo, &viewState,
                                  static_cast<uint32_t>(views.size()),
                                  &viewCount, views.data());
  if (result != XR_SUCCESS) {
    mju_warning("Failed to locate Views.");
    return false;
  }

  // Resize the layer projection views to match the view count. The layer
  // projection views are used in the layer projection.
  renderLayerInfo.layerProjectionViews.resize(
      viewCount, {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW});

  // Acquire and wait for an image from the swapchains.
  // Get the image index of an image in the swapchains.
  // The timeout is infinite.
  uint32_t colorImageIndex = 0;
  XrSwapchainImageAcquireInfo acquireInfo{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
  if (xrAcquireSwapchainImage(m_colorSwapchainInfo.swapchain, &acquireInfo,
                              &colorImageIndex) < 0)
    mju_warning("Failed to acquire Image from the Color Swapchian.");

  XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
  waitInfo.timeout = XR_INFINITE_DURATION;
  if (xrWaitSwapchainImage(m_colorSwapchainInfo.swapchain, &waitInfo) < 0)
    mju_warning("Failed to wait for Image from the Color Swapchain.");

  // Per view in the view configuration:
  for (uint32_t i = 0; i < viewCount; i++) {
    _view_to_cam(scn->camera[i], views[i]);

    _fill_layer_proj_views(renderLayerInfo.layerProjectionViews[i], views[i],
                           static_cast<int32_t>(i * width));
  }

  scn->enabletransform = true;
  mju_n2f(scn->rotate, this->scene_rotate, 4);
  mju_n2f(scn->translate, this->scene_translate, 3);

  // Controller render
  if (this->is_controllers_initialized()) {
    // need to add them every time to render
    add_controller_geoms(scn);
  }

  // RENDER
  // BeginRendering
  glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)m_colorSwapchainInfo.imageViews[0]);
  glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
      (GLuint)GetSwapchainImage(m_colorSwapchainInfo.swapchain, 0), 0);

  rendered = true;

  return true;
}

bool SimulateXr::is_initialized() { return m_initialized; }

bool SimulateXr::is_controllers_initialized() {
  return m_controllers_initialized;
}

void SimulateXr::add_controller_geoms(mjvScene *scn) {
  if (this->is_controllers_initialized()) {
    this->_add_controller_geom(scn, simxr_controllers[0]);
    this->_add_controller_geom(scn, simxr_controllers[1]);
  }
}

void SimulateXr::add_perturb_geoms(const mjModel *m, mjData *d,
                                   const mjvOption *vopt, mjvScene *scn) {
  // disable everything except perturbation objects
  mjvOption opt;
  mjv_defaultOption(&opt);
  memset(opt.flags, 0, sizeof(opt.flags));
  opt.flags[mjVIS_PERTOBJ] = vopt->flags[mjVIS_PERTOBJ];

  for (const SimulateXrController &ctl : simxr_controllers) {
    mjvPerturb pert = _get_controller_perturb(ctl);
    mjv_addGeoms(m, d, &opt, &pert, mjCAT_DECOR, scn);
  }
}

void SimulateXr::perform_controller_actions(mjModel *m, mjData *d,
                                            const mjvOption *vopt,
                                            mjvScene *scn) {
  if (this->is_controllers_initialized()) {
    for (int i_controller = 0; i_controller < 2; i_controller++) {
      if (simxr_controllers[i_controller].is_active)
        this->_perform_controller_action(m, d, vopt, scn,
                                         simxr_controllers[i_controller]);
    }
  }
}

void SimulateXr::enact_controller_effects(mjModel *m, mjData *d,
                                          mjvScene *scn) {
  if (this->is_controllers_initialized()) {
    // inactive controllers are included to release their welds
    for (int i_controller = 0; i_controller < 2; i_controller++) {
      this->_enact_controller_effects(m, d, scn,
                                      simxr_controllers[i_controller]);
    }
  }
}

void SimulateXr::after_render(mjrContext *con, int window_width,
                              int window_height) {
  if (!m_sessionRunning) return;

  int answ;

  // We copy what MuJoCo rendered on our framebuffer object
  // for each imageview
  glBindFramebuffer(GL_READ_FRAMEBUFFER, con->offFBO);
  for (size_t i_imageview = 0;
       i_imageview < m_colorSwapchainInfo.imageViews.size(); i_imageview++) {
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER,
                      (GLuint)m_colorSwapchainInfo.imageViews[i_imageview]);
    glBlitFramebuffer(0, 0, width_render, height, 0, 0, width_render, height,
                      GL_COLOR_BUFFER_BIT, GL_NEAREST);
  }

  // mirror to mujoco window
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, mjFB_WINDOW);
  // pull window size from the system
  _blit_to_mujoco(window_width, window_height);

  // here be other things
  //// EndRendering
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  // glDeleteFramebuffers(1, 0);

  // Give the swapchain image back to OpenXR, allowing the compositor to use
  // the image.
  XrSwapchainImageReleaseInfo releaseInfo{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
  answ = xrReleaseSwapchainImage(m_colorSwapchainInfo.swapchain, &releaseInfo);
  if (answ < 0) {
    // OpenXR throws one XR_ERROR_CALL_ORDER_INVALID at the end
    if (answ != XR_ERROR_CALL_ORDER_INVALID || verbose > 2)
      mju_warning("Failed to release Image back to the Color Swapchain. Code: %d.", answ);
  }

  // Fill out the XrCompositionLayerProjection structure for usage with
  // xrEndFrame().
  renderLayerInfo.layerProjection.layerFlags =
      XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT |
      XR_COMPOSITION_LAYER_CORRECT_CHROMATIC_ABERRATION_BIT;
  renderLayerInfo.layerProjection.space = m_localSpace;
  renderLayerInfo.layerProjection.viewCount =
      static_cast<uint32_t>(renderLayerInfo.layerProjectionViews.size());
  renderLayerInfo.layerProjection.views =
      renderLayerInfo.layerProjectionViews.data();

  if (rendered) {
    renderLayerInfo.layers.push_back(
        reinterpret_cast<XrCompositionLayerBaseHeader *>(
            &renderLayerInfo.layerProjection));
  }

  // Tell OpenXR that we are finished with this frame; specifying its display
  // time, environment blending and layers.
  XrFrameEndInfo frameEndInfo{XR_TYPE_FRAME_END_INFO};
  frameEndInfo.displayTime = frameState.predictedDisplayTime;
  frameEndInfo.environmentBlendMode = m_environmentBlendMode;
  frameEndInfo.layerCount =
      static_cast<uint32_t>(renderLayerInfo.layers.size());
  frameEndInfo.layers = renderLayerInfo.layers.data();
  answ = xrEndFrame(m_session, &frameEndInfo);
  if (answ < 0) {
    mju_warning("Failed to end the XR Frame. Code: %d.", answ);
    mju_warning("Layer count: %d.", frameEndInfo.layerCount);
  }
}

int SimulateXr::_create_instance() {
  // Fill out an XrApplicationInfo structure detailing the names and OpenXR
  // version. The application/engine name and version are user-definied. These
  // may help IHVs or runtimes.
  // AS change
  XrApplicationInfo AI;
  strncpy(AI.applicationName, "OpenXR MuJoCo", XR_MAX_APPLICATION_NAME_SIZE);
  AI.applicationVersion = 1;
  strncpy(AI.engineName, "OpenXR Engine", XR_MAX_ENGINE_NAME_SIZE);
  AI.engineVersion = 1;
  AI.apiVersion = XR_CURRENT_API_VERSION;

  // AS change Cannot get the debug extension, so only opengl
  m_instanceExtensions.push_back(XR_KHR_OPENGL_ENABLE_EXTENSION_NAME);

  // Get all the API Layers from the OpenXR runtime.
  uint32_t apiLayerCount = 0;
  std::vector<XrApiLayerProperties> apiLayerProperties;
  if (xrEnumerateApiLayerProperties(0, &apiLayerCount, nullptr) < 0) {
    mju_warning("Failed to enumerate ApiLayerProperties.");
    return -1;
  }
  apiLayerProperties.resize(apiLayerCount, {XR_TYPE_API_LAYER_PROPERTIES});
  if (xrEnumerateApiLayerProperties(apiLayerCount, &apiLayerCount,
                                    apiLayerProperties.data()) < 0) {
    mju_warning("Failed to enumerate ApiLayerProperties.");
    return -1;
  }
  // Check the requested API layers against the ones from the OpenXR. If found
  // add it to the Active API Layers.
  for (auto &requestLayer : m_apiLayers) {
    for (auto &layerProperty : apiLayerProperties) {
      // strcmp returns 0 if the strings match.
      if (strcmp(requestLayer.c_str(), layerProperty.layerName) != 0) {
        continue;
      } else {
        m_activeAPILayers.push_back(requestLayer.c_str());
        break;
      }
    }
  }

  // Get all the Instance Extensions from the OpenXR instance.
  uint32_t extensionCount = 0;
  std::vector<XrExtensionProperties> extensionProperties;
  if (xrEnumerateInstanceExtensionProperties(nullptr, 0, &extensionCount,
                                             nullptr) < 0) {
    mju_warning("Failed to enumerate InstanceExtensionProperties.");
    return -2;
  }
  extensionProperties.resize(extensionCount, {XR_TYPE_EXTENSION_PROPERTIES});
  if (xrEnumerateInstanceExtensionProperties(nullptr, extensionCount,
                                             &extensionCount,
                                             extensionProperties.data()) < 0) {
    mju_warning("Failed to enumerate InstanceExtensionProperties.");
    return -2;
  }
  // Check the requested Instance Extensions against the ones from the OpenXR
  // runtime. If an extension is found add it to Active Instance Extensions. Log
  // error if the Instance Extension is not found.
  for (auto &requestedInstanceExtension : m_instanceExtensions) {
    bool found = false;
    for (auto &extensionProperty : extensionProperties) {
      // strcmp returns 0 if the strings match.
      if (strcmp(requestedInstanceExtension.c_str(),
                 extensionProperty.extensionName) != 0) {
        continue;
      } else {
        m_activeInstanceExtensions.push_back(
            requestedInstanceExtension.c_str());
        found = true;
        break;
      }
    }
    if (!found) {
      mju_warning("Failed to find OpenXR instance extension: %s.", requestedInstanceExtension.c_str());
    }
  }

  // Fill out an XrInstanceCreateInfo structure and create an XrInstance.
  XrInstanceCreateInfo instanceCI{XR_TYPE_INSTANCE_CREATE_INFO};
  instanceCI.createFlags = 0;
  instanceCI.applicationInfo = AI;
  instanceCI.enabledApiLayerCount =
      static_cast<uint32_t>(m_activeAPILayers.size());
  instanceCI.enabledApiLayerNames = m_activeAPILayers.data();
  instanceCI.enabledExtensionCount =
      static_cast<uint32_t>(m_activeInstanceExtensions.size());
  instanceCI.enabledExtensionNames = m_activeInstanceExtensions.data();

  if (xrCreateInstance(&instanceCI, &m_xrInstance) < 0)
    return -3;

  return 0;
}

void SimulateXr::_destroy_instance() {
  // Destroy the XrInstance.
  if (xrDestroyInstance(m_xrInstance) < 0)
    mju_warning("Failed to destroy Instance.");
}

void SimulateXr::_view_to_cam(mjvGLCamera &cam, const XrView &view) {
  cam.pos[0] = view.pose.position.x;
  cam.pos[1] = view.pose.position.y;
  cam.pos[2] = view.pose.position.z;
  cam.frustum_near = nearZ;
  cam.frustum_far = farZ;
  cam.frustum_bottom = tan(view.fov.angleDown) * nearZ;
  cam.frustum_top = tan(view.fov.angleUp) * nearZ;
  cam.frustum_center =
      0.5 * (tan(view.fov.angleLeft) + tan(view.fov.angleRight)) * nearZ;

  mjtNum quat[4] = {view.pose.orientation.w, view.pose.orientation.x,
                        view.pose.orientation.y, view.pose.orientation.z};

  mjtNum forward[3] = {0, 0, 0};
  const mjtNum forward_vec[3] = {0, 0, -1};
  mju_rotVecQuat(forward, forward_vec, quat);
  cam.forward[0] = forward[0];
  cam.forward[1] = forward[1];
  cam.forward[2] = forward[2];

  mjtNum up[3] = {0, 0, 0};
  const mjtNum up_vec[3] = {0, 1, 0};
  mju_rotVecQuat(up, up_vec, quat);
  cam.up[0] = up[0];
  cam.up[1] = up[1];
  cam.up[2] = up[2];
}

void SimulateXr::_fill_layer_proj_views(
    XrCompositionLayerProjectionView &xr_lpv, const XrView &view,
    const int32_t offset) {
  // Fill out the XrCompositionLayerProjectionView structure specifying
  // the pose and fov from the view. This also associates the swapchain
  // image with this layer projection view.
  xr_lpv = {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
  xr_lpv.pose = view.pose;
  xr_lpv.fov = view.fov;
  xr_lpv.subImage.swapchain = m_colorSwapchainInfo.swapchain;
  xr_lpv.subImage.imageRect.offset.x = offset;
  xr_lpv.subImage.imageRect.offset.y = 0;
  xr_lpv.subImage.imageRect.extent.width = static_cast<int32_t>(width);
  xr_lpv.subImage.imageRect.extent.height = static_cast<int32_t>(height);
  xr_lpv.subImage.imageArrayIndex = 0;
  // Useful for multiview rendering.
}

void SimulateXr::_get_instance_properties() {
  // Get the instance's properties and log the runtime name and version.
  XrInstanceProperties instanceProperties{XR_TYPE_INSTANCE_PROPERTIES};
  if (xrGetInstanceProperties(m_xrInstance, &instanceProperties) < 0)
    mju_warning("Failed to get InstanceProperties.");

  if (verbose > 0)
    std::printf("OpenXR Runtime: %s - %d.%d.%d\n",
                instanceProperties.runtimeName,
                XR_VERSION_MAJOR(instanceProperties.runtimeVersion),
                XR_VERSION_MINOR(instanceProperties.runtimeVersion),
                XR_VERSION_PATCH(instanceProperties.runtimeVersion));
}

int SimulateXr::_get_system_id() {
  // Get the XrSystemId from the instance and the supplied XrFormFactor.
  XrSystemGetInfo systemGI{XR_TYPE_SYSTEM_GET_INFO};
  systemGI.formFactor = m_formFactor;
  if (xrGetSystem(m_xrInstance, &systemGI, &m_systemID) < 0) {
    mju_warning("Failed to get SystemID.");
    return -1;
  }

  // Get the System's properties for some general information about the hardware
  // and the vendor.
  if (xrGetSystemProperties(m_xrInstance, m_systemID, &m_systemProperties) <
      0) {
    mju_warning("Failed to get SystemProperties.");
    return -2;
  }

  return 0;
}

int SimulateXr::_get_view_configuration_views() {
  // Gets the View Configuration Types. The first call gets the count of the
  // array that will be returned. The next call fills out the array.
  uint32_t viewConfigurationCount = 0;
  if (xrEnumerateViewConfigurations(m_xrInstance, m_systemID, 0,
                                    &viewConfigurationCount, nullptr) < 0) {
    mju_warning("Failed to enumerate View Configurations.");
    return -1;
  }
  m_viewConfigurations.resize(viewConfigurationCount);
  if (xrEnumerateViewConfigurations(
          m_xrInstance, m_systemID, viewConfigurationCount,
          &viewConfigurationCount, m_viewConfigurations.data()) < 0) {
    mju_warning("Failed to enumerate View Configurations.");
    return -1;
  }

  // Pick the first application supported View Configuration Type supported
  // by the hardware.
  for (const XrViewConfigurationType &viewConfiguration :
       m_applicationViewConfigurations) {
    if (std::find(m_viewConfigurations.begin(), m_viewConfigurations.end(),
                  viewConfiguration) != m_viewConfigurations.end()) {
      m_viewConfiguration = viewConfiguration;
      break;
    }
  }
  if (m_viewConfiguration == XR_VIEW_CONFIGURATION_TYPE_MAX_ENUM) {
    mju_warning("Failed to find a view configuration type. Defaulting to "
                 "XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO.");
    m_viewConfiguration = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
  }

  // Gets the View Configuration Views. The first call gets the count of the
  // array that will be returned. The next call fills out the array.
  uint32_t viewConfigurationViewCount = 0;
  if (xrEnumerateViewConfigurationViews(
          m_xrInstance, m_systemID, m_viewConfiguration, 0,
          &viewConfigurationViewCount, nullptr) < 0) {
    mju_warning("Failed to enumerate ViewConfiguration Views.");
    return -2;
  }

  m_viewConfigurationViews.resize(viewConfigurationViewCount,
                                  {XR_TYPE_VIEW_CONFIGURATION_VIEW});
  if (xrEnumerateViewConfigurationViews(
          m_xrInstance, m_systemID, m_viewConfiguration,
          viewConfigurationViewCount, &viewConfigurationViewCount,
          m_viewConfigurationViews.data()) < 0) {
    mju_warning("Failed to enumerate ViewConfiguration Views.");
    return -2;
  }

  // set externally usable variables for rendering
  width = m_viewConfigurationViews[0].recommendedImageRectWidth;
  height = m_viewConfigurationViews[0].recommendedImageRectHeight;

  width_render = width * 2;

  return 0;
}

int SimulateXr::_get_environment_blend_modes() {
  // Retrieves the available blend modes. The first call gets the count of the
  // array that will be returned. The next call fills out the array.
  uint32_t environmentBlendModeCount = 0;
  if (xrEnumerateEnvironmentBlendModes(
          m_xrInstance, m_systemID, m_viewConfiguration, 0,
          &environmentBlendModeCount, nullptr) < 0) {
    mju_warning("Failed to enumerate EnvironmentBlend Modes.");
    return -1;
  }
  m_environmentBlendModes.resize(environmentBlendModeCount);
  if (xrEnumerateEnvironmentBlendModes(
          m_xrInstance, m_systemID, m_viewConfiguration,
          environmentBlendModeCount, &environmentBlendModeCount,
          m_environmentBlendModes.data()) < 0) {
    mju_warning("Failed to enumerate EnvironmentBlend Modes.");
    return -1;
  }
  // Pick the first application supported blend mode supported by the hardware.
  for (const XrEnvironmentBlendMode &environmentBlendMode :
       m_applicationEnvironmentBlendModes) {
    if (std::find(m_environmentBlendModes.begin(),
                  m_environmentBlendModes.end(),
                  environmentBlendMode) != m_environmentBlendModes.end()) {
      m_environmentBlendMode = environmentBlendMode;
      break;
    }
  }
  if (m_environmentBlendMode == XR_ENVIRONMENT_BLEND_MODE_MAX_ENUM) {
    mju_warning("Failed to find a compatible blend mode. Defaulting to "
                 "XR_ENVIRONMENT_BLEND_MODE_OPAQUE.");
    m_environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    return 1;
  }
  return 0;
}

int SimulateXr::_create_session() {
  // Create an XrSessionCreateInfo structure.
  XrSessionCreateInfo sessionCI{XR_TYPE_SESSION_CREATE_INFO};

  if (xrGetInstanceProcAddr(
          m_xrInstance, "xrGetOpenGLGraphicsRequirementsKHR",
          (PFN_xrVoidFunction *)&xrGetOpenGLGraphicsRequirementsKHR) < 0) {
    mju_warning("Failed to get xrGetOpenGLGraphicsRequirementsKHR.");
    return -1;
  }

  XrGraphicsRequirementsOpenGLKHR graphicsRequirements{
      XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_KHR};
  if (xrGetOpenGLGraphicsRequirementsKHR(m_xrInstance, m_systemID,
                                         &graphicsRequirements) < 0) {
    mju_warning("Failed to get Graphics Requirements for OpenGL.");
    return -2;
  }

  // get graphics binding
  graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_OPENGL_WIN32_KHR};
  // get the DC and context from the window
  // TODO this also feels dirty
  GLFWwindow *window_ = glfwGetCurrentContext();
  graphicsBinding.hDC = GetDC(glfwGetWin32Window(window_));
  graphicsBinding.hGLRC = glfwGetWGLContext(window_);

  sessionCI.next = &graphicsBinding;
  sessionCI.createFlags = 0;
  sessionCI.systemId = m_systemID;

  if (xrCreateSession(m_xrInstance, &sessionCI, &m_session) < 0) return -3;

  return 0;
}

void SimulateXr::_destroy_session() {
  if (xrDestroySession(m_session) < 0)
    mju_warning("Failed to destroy Session.");
}

int SimulateXr::_create_reference_space() {
  // TODO Fill it here from the model file?

  // Fill out an XrReferenceSpaceCreateInfo structure and create a reference
  // XrSpace, specifying a Local space with an identity pose as the origin.
  XrReferenceSpaceCreateInfo referenceSpaceCI{
      XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
  referenceSpaceCI.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
  referenceSpaceCI.poseInReferenceSpace = {{0.0f, 0.0f, 0.0f, 1.0f},
                                           {0.0f, 0.0f, 0.0f}};
  if (xrCreateReferenceSpace(m_session, &referenceSpaceCI, &m_localSpace) < 0)
    return -1;

  return 0;
}

void SimulateXr::_destroy_reference_space() {
  // Destroy the reference XrSpace.
  if (xrDestroySpace(m_localSpace) < 0)
    mju_warning("Failed to destroy Space.");
}

int SimulateXr::_create_swapchain() {
  // create swapchain and swapchain_images
  // only a single one, color

  // Get the supported swapchain formats as an array of int64_t and ordered by
  // runtime preference.
  uint32_t formatCount = 0;
  if (xrEnumerateSwapchainFormats(m_session, 0, &formatCount, nullptr) < 0) {
    mju_warning("Failed to enumerate Swapchain Formats");
    return -1;
  }
  std::vector<int64_t> formats(formatCount);
  if (xrEnumerateSwapchainFormats(m_session, formatCount, &formatCount,
                                  formats.data()) < 0) {
    mju_warning("Failed to enumerate Swapchain Formats");
    return -1;
  }

  if (this->verbose > 1) {
    std::printf("Found Swapchain Formats:");
    for (size_t i = 0; i < formatCount; i++) {
      std::printf(" %0Ix", formats[i]);
    }
    std::printf(". Compatible format: %0Ix.\n",
                SelectColorSwapchainFormat(formats));
    // GL_RGBA16F is 0x881A or 34842
    // GL_RGBA8 is 0x8058 (unsupported)
    // GL_RGBA16 is 0x805b
  }

  // Making only 1 swapchain
  // Fill out an XrSwapchainCreateInfo structure and create an XrSwapchain.
  // Color.
  XrSwapchainCreateInfo swapchainCI{XR_TYPE_SWAPCHAIN_CREATE_INFO};
  swapchainCI.createFlags = 0;
  swapchainCI.usageFlags = XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                           XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
                           XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
  swapchainCI.format = SelectColorSwapchainFormat(formats);
  swapchainCI.sampleCount = 1;
  swapchainCI.width = width_render;
  swapchainCI.height = height;
  swapchainCI.faceCount = 1;
  swapchainCI.arraySize = 1;
  swapchainCI.mipCount = 1;
  int ret = xrCreateSwapchain(m_session, &swapchainCI,
                              &m_colorSwapchainInfo.swapchain);
  if (ret < 0) {
    mju_warning("Failed to create Color Swapchain: %d.", ret);
    return -2;
  } else if (this->verbose > 0)
    std::printf("Created Color Swapchain.\n");

  // Save the swapchain format for later use.
  m_colorSwapchainInfo.swapchainFormat = swapchainCI.format;

  // Get the number of images in the color/depth swapchain and allocate
  // Swapchain image data (buffer) to store the returned array.
  uint32_t colorSwapchainImageCount = 0;
  if (xrEnumerateSwapchainImages(m_colorSwapchainInfo.swapchain, 0,
                                 &colorSwapchainImageCount, nullptr) < 0) {
    mju_warning("Failed to enumerate Color Swapchain Images.");
    return -3;
  }
  XrSwapchainImageBaseHeader *colorSwapchainImages = AllocateSwapchainImageData(
      m_colorSwapchainInfo.swapchain, SwapchainType::COLOR,
      colorSwapchainImageCount);
  if (xrEnumerateSwapchainImages(
          m_colorSwapchainInfo.swapchain, colorSwapchainImageCount,
          &colorSwapchainImageCount, colorSwapchainImages) < 0) {
    mju_warning("Failed to enumerate Color Swapchain Images.");
    return -3;
  } else if (this->verbose > 1)
    std::printf("Enumerated Color Swapchain Images: %d.\n",
                colorSwapchainImageCount);

  // Per image in the swapchains, fill out a GraphicsAPI::ImageViewCreateInfo
  // structure and create a color/depth image view.
  for (uint32_t j = 0; j < colorSwapchainImageCount; j++) {
    ImageViewCreateInfo imageViewCI;
    imageViewCI.image = GetSwapchainImage(m_colorSwapchainInfo.swapchain, j);
    imageViewCI.type = ImageViewCreateInfo::Type::RTV;
    imageViewCI.view = ImageViewCreateInfo::View::TYPE_2D;
    imageViewCI.format = m_colorSwapchainInfo.swapchainFormat;
    imageViewCI.aspect = ImageViewCreateInfo::Aspect::COLOR_BIT;
    imageViewCI.baseMipLevel = 0;
    imageViewCI.levelCount = 1;
    imageViewCI.baseArrayLayer = 0;
    imageViewCI.layerCount = 1;
    m_colorSwapchainInfo.imageViews.push_back(CreateImageView(imageViewCI));
  }

  return 0;
}

void SimulateXr::_destroy_swapchain() {
  // Destroy the color image view from GraphicsAPI.
  for (void *&imageView : m_colorSwapchainInfo.imageViews) {
    GLuint framebuffer = (GLuint)(uint64_t)imageView;
    imageViews.erase(framebuffer);
    glDeleteFramebuffers(1, &framebuffer);
  }

  // Free the Swapchain Image Data.
  swapchainImagesMap[m_colorSwapchainInfo.swapchain].second.clear();
  swapchainImagesMap.erase(m_colorSwapchainInfo.swapchain);

  // Destroy the swapchains.
  if (xrDestroySwapchain(m_colorSwapchainInfo.swapchain) < 0)
    mju_warning("Failed to destroy Color Swapchain.");
}

void SimulateXr::_poll_events() {
  // Poll OpenXR for a new event.
  XrEventDataBuffer eventData{XR_TYPE_EVENT_DATA_BUFFER};
  auto XrPollEvents = [&]() -> bool {
    eventData = {XR_TYPE_EVENT_DATA_BUFFER};
    return xrPollEvent(m_xrInstance, &eventData) == XR_SUCCESS;
  };

  while (XrPollEvents()) {
    switch (eventData.type) {
      // Log the number of lost events from the runtime.
      case XR_TYPE_EVENT_DATA_EVENTS_LOST: {
        XrEventDataEventsLost *eventsLost =
            reinterpret_cast<XrEventDataEventsLost *>(&eventData);
        mju_warning("OPENXR: Events Lost: %d.", eventsLost->lostEventCount);
        break;
      }
      // Log that an instance loss is pending and shutdown the application.
      case XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING: {
        XrEventDataInstanceLossPending *instanceLossPending =
            reinterpret_cast<XrEventDataInstanceLossPending *>(&eventData);
        std::printf("OPENXR: Instance Loss Pending at: %lld.\n",
                    instanceLossPending->lossTime);
        m_sessionRunning = false;
        break;
      }
      // Log that the interaction profile has changed.
      case XR_TYPE_EVENT_DATA_INTERACTION_PROFILE_CHANGED: {
        XrEventDataInteractionProfileChanged *interactionProfileChanged =
            reinterpret_cast<XrEventDataInteractionProfileChanged *>(
                &eventData);
        // does not seem useful - spam
        //std::printf("OPENXR: Interaction Profile changed for Session: %lld.\n",
        //            (uint64_t)interactionProfileChanged->session);
        if (interactionProfileChanged->session != m_session) {
          std::printf(
              "XrEventDataInteractionProfileChanged for unknown Session");
          break;
        }
        break;
      }
      // Log that there's a reference space change pending.
      case XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING: {
        XrEventDataReferenceSpaceChangePending *referenceSpaceChangePending =
            reinterpret_cast<XrEventDataReferenceSpaceChangePending *>(
                &eventData);
        std::printf(
            "OPENXR: Reference Space Change pending for Session: %lld\n",
            (uint64_t)referenceSpaceChangePending->session);
        if (referenceSpaceChangePending->session != m_session) {
          std::printf(
              "XrEventDataReferenceSpaceChangePending for unknown Session\n");
          break;
        }
        break;
      }
      // Session State changes:
      case XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED: {
        XrEventDataSessionStateChanged *sessionStateChanged =
            reinterpret_cast<XrEventDataSessionStateChanged *>(&eventData);
        if (sessionStateChanged->session != m_session) {
          std::printf("XrEventDataSessionStateChanged for unknown Session\n");
          break;
        }

        if (sessionStateChanged->state == XR_SESSION_STATE_READY) {
          // SessionState is ready. Begin the XrSession using the
          // XrViewConfigurationType.
          XrSessionBeginInfo sessionBeginInfo{XR_TYPE_SESSION_BEGIN_INFO};
          sessionBeginInfo.primaryViewConfigurationType = m_viewConfiguration;
          if (xrBeginSession(m_session, &sessionBeginInfo) < 0)
            mju_warning("Failed to begin Session.");
          m_sessionRunning = true;
        }
        if (sessionStateChanged->state == XR_SESSION_STATE_STOPPING) {
          // SessionState is stopping. End the XrSession.
          if (xrEndSession(m_session) < 0)
            mju_warning("Failed to end Session.");
          m_sessionRunning = false;
        }
        if (sessionStateChanged->state == XR_SESSION_STATE_EXITING) {
          // SessionState is exiting. Exit the application.
          m_sessionRunning = false;
        }
        if (sessionStateChanged->state == XR_SESSION_STATE_LOSS_PENDING) {
          // SessionState is loss pending. Exit the application.
          // It's possible to try a reestablish an XrInstance and XrSession, but
          // we will simply exit here.
          m_sessionRunning = false;
        }
        // Store state for reference across the application.
        m_sessionState = sessionStateChanged->state;
        break;
      }
      default: {
        break;
      }
    }
  }
}

XrSwapchainImageBaseHeader *SimulateXr::AllocateSwapchainImageData(
    XrSwapchain swapchain, SwapchainType type, uint32_t count) {
  swapchainImagesMap[swapchain].first = type;
  swapchainImagesMap[swapchain].second.resize(
      count, {XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_KHR});
  return reinterpret_cast<XrSwapchainImageBaseHeader *>(
      swapchainImagesMap[swapchain].second.data());
}

void *SimulateXr::CreateImageView(const ImageViewCreateInfo &imageViewCI) {
  GLuint framebuffer = 0;
  glGenFramebuffers(1, &framebuffer);

  GLenum attachment =
      imageViewCI.aspect == ImageViewCreateInfo::Aspect::COLOR_BIT
          ? GL_COLOR_ATTACHMENT0
          : GL_DEPTH_ATTACHMENT;

  glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
  if (imageViewCI.view == ImageViewCreateInfo::View::TYPE_2D_ARRAY) {
    glFramebufferTextureMultiviewOVR(
        GL_DRAW_FRAMEBUFFER, attachment, (GLuint)(uint64_t)imageViewCI.image,
        imageViewCI.baseMipLevel, imageViewCI.baseArrayLayer,
        imageViewCI.layerCount);
  } else if (imageViewCI.view == ImageViewCreateInfo::View::TYPE_2D) {
    glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, attachment, GL_TEXTURE_2D,
                           (GLuint)(uint64_t)imageViewCI.image,
                           imageViewCI.baseMipLevel);
  } else {
    mju_warning("ERROR: OPENGL: Unknown ImageView View type.");
  }

  GLenum result = glCheckFramebufferStatus(GL_DRAW_FRAMEBUFFER);
  if (result != GL_FRAMEBUFFER_COMPLETE) {
    mju_warning("ERROR: OPENGL: Framebuffer is not complete.");
  }
  glBindFramebuffer(GL_FRAMEBUFFER, 0);

  imageViews[framebuffer] = imageViewCI;
  return (void *)(uint64_t)framebuffer;
}

int64_t SimulateXr::SelectColorSwapchainFormat(
    const std::vector<int64_t> &formats) {
  const std::vector<int64_t> supportSwapchainFormats = {
      GL_RGB10_A2,
      GL_RGBA16F,
      // The two below should only be used as a fallback, as they are linear
      // color formats without enough bits for color depth, thus leading to
      // banding.
      GL_RGBA8,
      GL_RGBA8_SNORM,
  };

  const std::vector<int64_t>::const_iterator &swapchainFormatIt =
      std::find_first_of(formats.begin(), formats.end(),
                         std::begin(supportSwapchainFormats),
                         std::end(supportSwapchainFormats));
  if (swapchainFormatIt == formats.end()) {
    mju_warning("ERROR: Unable to find supported Color Swapchain Format");
    return 0;
  }

  return *swapchainFormatIt;
}

void SimulateXr::_blit_to_mujoco(int dst_width, int dst_height) {
  // make the background black
  glClearColor(0, 0, 0, 1);

  // displacement within window
  int dst_x = 0, dst_y = 0;

  int src_width = width;
  int src_height = width;  // height / 2;
  int src_x = 0;
  int src_y = (height - src_height) / 2;

  // aspect ratio
  float dst_ar = ((float)dst_width) / dst_height;
  float src_ar = ((float)src_width) / src_height;

  // bound dst_ar to 2.5:1 and 1:2.5, bc otherwise weird visual stuff happens
  if (dst_ar < 0.4) dst_ar = 0.4;
  if (dst_ar > 2.5) dst_ar = 2.5;

  // adjust the widths and height to preserve proportions
  if (src_ar > dst_ar) {
    // source is wider than destination, take the middle subsection of src
    // proportional to the dst
    src_width = dst_ar * src_height;
    src_x = 0.5 * ((src_ar * src_height) - src_width);
  } else {
    //// source is narrower than destination, blit to the middle part of the dst
    // does not perform properly
    // dst_width = src_ar * dst_height;
    // dst_x = 0.5 * ((dst_ar * dst_height) - dst_width);

    // the other way around
    src_height = ((float)src_width) / dst_ar;
    src_y += 0.5 * ((((float)src_width) / src_ar) - src_height);
  }
  if (verbose > 3) {
    std::printf("Blit to window information:\n");
    std::printf("\tSrc: %d %d %f\n", width, height, src_ar);
    std::printf("\tDst: %d %d %f\n", dst_width, dst_height, dst_ar);
    std::printf("\tChg: %d %d %d %d\n", src_x, src_y, src_width, src_height);
  }

  glBlitFramebuffer(src_x, src_y, src_width, src_height, dst_x, dst_y,
                    dst_width, dst_height, GL_COLOR_BUFFER_BIT, GL_LINEAR);
}

void SimulateXr::_before_render_controllers() { 
  XrPosef handPose;

  // click and pose
  if (_sim_xr_controllers.get_controller_position_left(handPose) == 0) {
    _hand_to_mujoco_controller(handPose, simxr_controllers[0]);
    simxr_controllers[0].is_active = true;
    // check button presses/actions
    simxr_controllers[0].grab =
        _sim_xr_controllers.is_left_controller_grabbing();
  } else
    simxr_controllers[0].is_active = false;

  if (_sim_xr_controllers.get_controller_position_right(handPose) == 0) {
    _hand_to_mujoco_controller(handPose, simxr_controllers[1]);
    simxr_controllers[1].is_active = true;
    // check button presses/actions
    simxr_controllers[1].grab =
        _sim_xr_controllers.is_right_controller_grabbing();
  } else
    simxr_controllers[1].is_active = false;

  // common state
  // no needs for check - logic is handled in the actions
  simxr_control_state.grab_state =
      _sim_xr_controllers.get_controller_grab_action();
}

void SimulateXr::_hand_to_mujoco_controller(
    XrPosef &handPose, SimulateXrController &simxr_controllers) {
  simxr_controllers.pos[0] = handPose.position.x;
  simxr_controllers.pos[1] = handPose.position.y;
  simxr_controllers.pos[2] = handPose.position.z;

  simxr_controllers.quat[0] = handPose.orientation.w;
  simxr_controllers.quat[1] = handPose.orientation.x;
  simxr_controllers.quat[2] = handPose.orientation.y;
  simxr_controllers.quat[3] = handPose.orientation.z;
}

void SimulateXr::_add_controller_geom(mjvScene *scn,
                                      SimulateXrController &ctl) {
  // if (!simxr_controller.is_active) return;
  if (scn->ngeom + 1 >= scn->maxgeom) {
    mju_warning("Geom buffer not big enough to add controllers.");
    return;
  }

  mjvGeom *g = scn->geoms + scn->ngeom;

  // Add BOX
  // default geom
  g->type = mjGEOM_BOX;
  g->dataid = -1;
  g->objtype = mjOBJ_UNKNOWN;
  g->objid = -1;
  g->category = mjCAT_DECOR;
  //g->texid = -1;
  //g->texuniform = 0;
  //g->texrepeat[0] = 1;
  //g->texrepeat[1] = 1;
  g->emission = 0;
  g->specular = 0.5;
  g->shininess = 0.5;
  g->reflectance = 0;
  g->label[0] = 0;

  // size
  g->size[0] = 0.02f / scn->scale;
  g->size[1] = 0.03f / scn->scale;
  g->size[2] = 0.04f / scn->scale;

  // color
  _mju_copy4_f(g->rgba, ctl.rgba);

  // save
  ctl.g = g;

  // counter
  scn->ngeom++;

  // Add Line
  g++;
  // default geom
  g->type = mjGEOM_LINE;
  g->dataid = -1;
  g->objtype = mjOBJ_UNKNOWN;
  g->objid = -1;
  g->category = mjCAT_DECOR;
  g->emission = 0;
  g->specular = 0.5;
  g->shininess = 0.5;
  g->reflectance = 0;
  g->label[0] = 0;

  // size
  g->size[0] = 3;  // linewidth
  g->size[1] = 0;  // nothing?
  g->size[2] = -10 / scn->scale;  // line length

  // color
  _mju_copy4_f(g->rgba, ctl.rgba);

  // save
  ctl.g2 = g;

  // counter
  scn->ngeom++;

  // Update all geoms pose
  this->_update_controller_pose(scn, ctl);
}

void SimulateXr::_update_controller_pose(mjvScene *scn,
                                         SimulateXrController &ctl) {
  // data is in ctl.pos[3] and ctl.quat[4]
  // needs to be transformed in accordance with the scene
  mjtNum mjpos[3], mjquat[4];
  mjv_room2model(mjpos, mjquat, ctl.pos, ctl.quat, scn);

  // position
  mju_n2f(ctl.g->pos, mjpos, 3);

  // orientation
  mjtNum mat[9];
  mju_quat2Mat(mat, mjquat);
  mju_n2f(ctl.g->mat, mat, 9);

  // the ray seems to be aligned naturally with index finger of HAND 
  // the actual controller is perpendicular to the direction (up)
  // TODO set up direction based on the type of controller.
  const mjtNum axis[4] = {0, 0, 0.7071068, 0.7071068};
  mju_mulQuat(mjquat, ctl.quat, axis);
  mjv_room2model(mjpos, mjquat, ctl.pos, mjquat, scn);

  mju_n2f(ctl.g2->pos, mjpos, 3);

  mju_quat2Mat(mat, mjquat);
  mju_n2f(ctl.g2->mat, mat, 9);

  // save the ray direction
  const mjtNum axis_zero[3] = {0, 0, -1};
  mju_rotVecQuat(ctl.ray, axis_zero, mjquat);
  mju_copy3(ctl.ray_pos, mjpos);
}

void SimulateXr::_perform_controller_action(mjModel *m, mjData *d,
                                            const mjvOption *vopt, mjvScene *scn,
                                            SimulateXrController &ctl) {
  // If the controller is grabbing, record its target body and track the body
  // so that it follows the controller's change in position and/or orientation.
  //
  // All bookkeeping below is done in MODEL coordinates. The controller pose
  // arrives in OpenXR "room" coordinates, so it is converted with
  // mjv_room2model() - the same scene transform used to place the controller
  // geoms and the selection ray. This is what makes the motion track correctly
  // for every scene transform, and removes the need for the previous hardcoded
  // 90-degree "fix-up" rotations.
  //
  // The references are stored in the body's INERTIAL frame (COM position
  // d->xipos and orientation d->xquat * body_iquat), because that is exactly
  // the frame driven by mjv_applyPerturbForce() in enact_controller_effects().
  // The old code used the body frame (d->xquat) instead, which is offset by
  // body_iquat. That offset is zero for many models but a 90-degree rotation
  // for others, which is why some models flipped by 90 degrees on grab.
  if (ctl.grab) {
    // if no object was selected before, find it and record the reference state
    if (ctl.target_body < 0) {
      int geomid[1] = {-1};

      // ray_pos and ray are already expressed in model coordinates
      mjtNum geomdist = mj_ray(m, d, ctl.ray_pos, ctl.ray, vopt->geomgroup,
                               vopt->flags[mjVIS_STATIC], -1, geomid);

      // TODO add skins and flexes? see mjv_select source

      if (geomdist < 0) {
        return;
      }
      // printf("Touching geomid %d.\n", *geomid);

      // get the body
      ctl.target_body = m->geom_bodyid[*geomid];

      // color controller
      _mju_copy4_f(ctl.g->rgba, ctl.rgba_select);

      // reference controller pose at grab time, in model coordinates
      mjv_room2model(ctl.pos0, ctl.quat0, ctl.pos, ctl.quat, scn);

      // reference target pose at grab time, in the body's inertial frame
      mju_copy3(ctl.target_pos0, d->xipos + 3 * ctl.target_body);
      mju_mulQuat(ctl.target_quat0, d->xquat + 4 * ctl.target_body,
                  m->body_iquat + 4 * ctl.target_body);

      // start from a zero perturbation (target == current) on the grab frame
      mju_copy3(ctl.localpos, m->body_ipos + 3 * ctl.target_body);
      mju_copy3(ctl.refselpos, ctl.target_pos0);
      mju_copy4(ctl.target_quat, ctl.target_quat0);
    } else {
      // current controller pose in model coordinates
      mjtNum cpos[3], cquat[4];
      mjv_room2model(cpos, cquat, ctl.pos, ctl.quat, scn);

      // ORIENTATION
      // delta rotation of the controller since grab, in the model frame:
      //   dA = cquat * conj(cquat0)
      mjtNum quat0_conj[4];
      mju_negQuat(quat0_conj, ctl.quat0);
      mjtNum dA[4];
      mju_mulQuat(dA, cquat, quat0_conj);
      mju_normalize4(dA);

      // apply the same world-frame rotation to the body's inertial frame:
      //   target_quat = dA * target_quat0
      mju_mulQuat(ctl.target_quat, dA, ctl.target_quat0);
      mju_normalize4(ctl.target_quat);
      // end ORIENTATION

      // POSITION
      // delta translation of the controller since grab, in the model frame
      mjtNum dp[3];
      mju_sub3(dp, cpos, ctl.pos0);

      // selection point is the body COM (inertial-frame origin)
      mju_copy3(ctl.localpos, m->body_ipos + 3 * ctl.target_body);
      // desired COM world position: follows the controller translation
      mju_add3(ctl.refselpos, ctl.target_pos0, dp);
      // end POSITION

      // color controller
      _mju_copy4_f(ctl.g->rgba, ctl.rgba_select);
    }
  } else {
    // deselect
    ctl.target_body = -1;
    _mju_copy4_f(ctl.g->rgba, ctl.rgba);
  }
}

mjvPerturb SimulateXr::_get_controller_perturb(
    const SimulateXrController &ctl) {
  mjvPerturb pert;
  mjv_defaultPerturb(&pert);
  if (!ctl.is_active || !ctl.grab || ctl.target_body <= 0) return pert;

  switch (simxr_control_state.grab_state) {
    case SIMXR_CONTROLLER_GRAB_ACTIONS::TRANSLATE:
      pert.active = mjPERT_TRANSLATE;
      break;
    case SIMXR_CONTROLLER_GRAB_ACTIONS::ROTATE:
      pert.active = mjPERT_ROTATE;
      break;
    case SIMXR_CONTROLLER_GRAB_ACTIONS::BOTH:
      pert.active = mjPERT_TRANSLATE | mjPERT_ROTATE;
      break;
    default:
      mju_error("Wrong simxr controller grab action detected.");
      break;
  }
  pert.select = ctl.target_body;
  mju_copy3(pert.localpos, ctl.localpos);
  mju_copy3(pert.refselpos, ctl.refselpos);
  mju_copy4(pert.refquat, ctl.target_quat);
  return pert;
}

void SimulateXr::_enact_controller_effects(mjModel *m, mjData *d, mjvScene *scn,
                                           SimulateXrController &ctl) {
  mjvPerturb pert = _get_controller_perturb(ctl);
  bool weld = mocap_weld && ctl.weld_id >= 0;

  // release the weld
  if (ctl.weld_id >= 0 && !(weld && pert.active)) {
    d->eq_active[ctl.weld_id] = 0;
  }

  if (!pert.active) return;

  if (weld) {
    _apply_mocap_weld(m, d, pert, ctl);
  } else {
    _apply_force(m, d, scn, pert);
  }
}

void SimulateXr::_apply_force(mjModel *m, mjData *d, mjvScene *scn,
                              mjvPerturb &pert) {
  // mjv_initPerturb computes localmass, but overwrites the references
  mjvPerturb init = pert;
  mjv_initPerturb(m, d, scn, &init);
  pert.localmass = init.localmass;

  // mjv_applyPerturbForce overwrites xfrc_applied: add the previous value back,
  // so that multiple controllers can act on the same body
  mjtNum *xfrc = d->xfrc_applied + 6 * pert.select;
  mjtNum xfrc_prev[6];
  mju_copy(xfrc_prev, xfrc, 6);
  mju_zero(xfrc, 6);
  mjv_applyPerturbForce(m, d, &pert);
  mju_addTo(xfrc, xfrc_prev, 6);
}

void SimulateXr::_apply_mocap_weld(mjModel *m, mjData *d,
                                   const mjvPerturb &pert,
                                   const SimulateXrController &ctl) {
  int mocapid = m->body_mocapid[m->eq_obj1id[ctl.weld_id]];
  mjtNum *mocap_pos = d->mocap_pos + 3 * mocapid;
  mjtNum *mocap_quat = d->mocap_quat + 4 * mocapid;

  // new grab: weld mocap body to the inertial frame of the target
  if (!d->eq_active[ctl.weld_id] ||
      m->eq_obj2id[ctl.weld_id] != pert.select) {
    mju_copy3(mocap_pos, ctl.target_pos0);
    mju_copy4(mocap_quat, ctl.target_quat0);

    // anchor in target frame, anchor in mocap frame, relative orientation
    mjtNum *eq_data = m->eq_data + mjNEQDATA * ctl.weld_id;
    mju_copy3(eq_data, m->body_ipos + 3 * pert.select);
    mju_zero3(eq_data + 3);
    mju_negQuat(eq_data + 6, m->body_iquat + 4 * pert.select);

    m->eq_obj2id[ctl.weld_id] = pert.select;
    d->eq_active[ctl.weld_id] = 1;
  }

  // the component that is not controlled is held in place
  if (pert.active & mjPERT_TRANSLATE) mju_copy3(mocap_pos, pert.refselpos);
  if (pert.active & mjPERT_ROTATE) mju_copy4(mocap_quat, pert.refquat);
}
