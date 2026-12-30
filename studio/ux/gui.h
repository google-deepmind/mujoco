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

#ifndef MUJOCO_STUDIO_UX_GUI_H_
#define MUJOCO_STUDIO_UX_GUI_H_

// A collection of functions for building ImGui panels for common MuJoCo
// visualization and manipulation UX. These functions are primarily used by
// Studio, but are available for other applications.
//
// Like most ImGui functions, the actual "storage" for the GUI state is managed
// by the caller. In most cases, this is already stored in mjModel, mjData,
// mjvOption, etc. But, some functions take additional arguments as needed.

#include <array>
#include <functional>
#include <string>
#include <vector>

#include <imgui.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/sim_history.h"
#include "studio/sim/sim_profiler.h"
#include "studio/sim/step_control.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {

// Render a section header with custom, visually-balanced smaller
// expand/collapse arrow.
bool SectionHeader(const char* label, ImGuiTreeNodeFlags flags = 0, float arrow_scale = 0.55f);

// Rescales all dock node widths by the given ratio.
void RescaleDock(float ratio);

// Configures the ImGui docking module to the standard layout used by Studio.
// This includes the following named sections:
//   "PlayBar": fixed size bar spanning the bottom of the window, above the
//       status bar; for the simulation transport controls (PlaybarGui).
//   "StatusBar": fixed size bar spanning the bottom of the window; for
//       placing information and controls that are always needed.
//   "Options": resizable section of the left; designed for GUI elements that
//       are used to configure the simulation (e.g. PhysicsGui).
//   "Inspector": resizable section of the right; designed for inspecting
//       or manipulating mjData elements (e.g. ControlsGui).
//   "Explorer": secondary tab connected to the Inspector; designed for
//       displaying the tree of mjSpec elements.
//   "Properties": resizable section below the explorer; designed for displaying
//       properties of mjSpec elements (e.g. BodyPropertiesGui); hidden by
//       default.
//
// Returns the size and position of the remaining workspace area which can then
// be used to place additional elements (e.g. floating charts).
// Reserves `status_bar_height` logical pixels below the dockspace (0 when no
// status bar is shown). Creating and positioning the "StatusBar" window is
// owned by BeginStatusBarWindow(). When `show_playbar` is true, also creates
// and positions the "PlayBar" window above the status bar.
ImVec4 ConfigureDockingLayout(bool show_playbar = false, float status_bar_height = 0.0f);

// Dock node IDs created by ConfigureDockingLayout(). Fields are 0 when no
// corresponding dock node exists in the current ImGui context.
struct DockNodes {
  ImGuiID root = 0;
  ImGuiID main = 0;
  ImGuiID options = 0;
  ImGuiID inspector = 0;
  ImGuiID properties = 0;
  ImGuiID console = 0;
  ImGuiID profiler = 0;
};

// Returns the dock node IDs from the standard Studio docking layout.
DockNodes GetDockNodes();

// Cycles wireframe rendering: disabled -> exclusive -> overlay -> disabled.
// Legacy mjDRAW_MODE_WIREFRAME counts as exclusive and resets to default when
// advancing; non-shaded draw modes (depth, segmentation) switch to default so
// entering wireframe is visible.
void CycleWireframeMode(int& wireframe_mode, mjrDrawMode& draw_mode);

// Draws the viewport overlay in the top-left corner of `workspace_rect`
// (x, y, w, h from ConfigureDockingLayout): a camera selector and Align split
// pill (muted reticle when already aligned, bright once moved) plus quick
// toggles for common visualization flags (contact points/forces, joints,
// convex hull, transparency, wireframe, center of mass). Null `vis_options`, or
// null `render_opts`/`draw_mode`, omit their toggles. Returns the height taken
// from the top of the view so other overlays can sit below it (0 if `model` is
// null).
float ViewportOverlayGui(const mjModel* model, mjvCamera& camera, int& camera_index,
                         mjvOption* vis_options, mjrfRenderOpts* render_opts,
                         mjrDrawMode* draw_mode, const ImVec4& workspace_rect);

// logarithmically spaced real-time slow-down coefficients (percent)
// clang-format off
static constexpr std::array<const char*, 31> kPercentRealTime = {
"100.0 ", " 80.0 ", " 63.0 ", " 50.0 ", " 40.0 ", " 32.0 ", " 25.0 ", " 20.0 ", " 16.0 ", " 13.0 ",
" 10.0 ", "  8.0 ", "  6.3 ", "  5.0 ", "  4.0 ", "  3.2 ", "  2.5 ", "  2.0 ", "  1.6 ", "  1.3 ",
"  1.0 ", "  0.8 ", "  0.63", "  0.5 ", "  0.4 ", "  0.32", "  0.25", "  0.2 ", "  0.16", "  0.13",
"  0.1 ",
};
// clang-format on

// Sets the simulation speed index and updates the StepControl object.
// `speed_index` is an index into kPercentRealTime, an array of available speeds
// (indices in range [0, 30] map to real-time percentages in range [100%,
// 0.1%]).
void SetSpeedIndex(StepControl* step_control, int& speed_index, int request_idx);

// Loads history frame `index` into `data`. A no-op if the requested frame is
// empty.
void LoadHistoryFrame(SimHistory& history, const mjModel* model, mjData* data, int index);

// Per-session state for the timeline scrubber widget: the simulation time at
// the head of the history buffer, the history buffer size and current offset,
// the (monotonically-growing) label box widths, and the current drag.
struct SimulationTimelineState {
  double sim_head_time = 0.0;
  int history_size = 0;
  int history_index = 0;
  float lh_width = 0.0f;
  float rh_width = 0.0f;
  bool scrubber_active = false;
  float scrubber_grab_offset = 0.0f;

  void SetHistorySize(int size) {
    history_size = std::max(0, size);
    history_index = history_size > 0 ? std::clamp(history_index, 1 - history_size, 0) : 0;
  }

  void SetHistoryIndex(int index) {
    history_index = history_size > 0 ? std::clamp(index, 1 - history_size, 0) : 0;
  }
};

// Appends the state in `data` to `history` and moves the head of the timeline
// to that state. Call whenever the simulation has advanced.
void RecordHistoryFrame(SimHistory& history, SimulationTimelineState& timeline,
                        const mjModel* model, const mjData* data);

// Clears `history`, sizes it for `model`, resets the scrubber and records the
// state in `data` as the first frame. Call on model load and after a reset.
void ResetHistory(SimHistory& history, SimulationTimelineState& timeline, const mjModel* model,
                  const mjData* data);

// The timeline scrubber row: a spine with a draggable knob that scrubs through
// the simulation history. Used by the playbar.
void TimelineScrubberGui(const mjModel* model, mjData* data, StepControl& step_control,
                         SimulationTimelineState& timeline);

// Height (in pixels) of the PlayBar window for the given viewport width and
// DPI scale (one row when wide, two rows when narrow).
float PlaybarHeight(float viewport_width, float dpi_scale);

// The playbar: reset and reload, the transport controls (jump to the oldest
// frame, step back, play/pause, step forward, jump to the latest frame), the
// speed selector and the timeline scrubber, like the timeline bar of a DCC
// tool. Laid out on one row, or stacked into two rows (scrubber above controls)
// below 720 dp. Meant for the "PlayBar" window of ConfigureDockingLayout. Edits
// `step_control`, `timeline.history_index` and `speed_index`; the caller loads
// the selected history frame, as for TimelineScrubberGui. `reset` and `reload`
// are called for their buttons.
void PlaybarGui(const mjModel* model, mjData* data, StepControl& step_control,
                SimulationTimelineState& timeline, int& speed_index,
                const std::function<void()>& reset, const std::function<void()>& reload);

// Everything the Simulation panel reads or drives. All pointers are owned by
// the caller and edited in place; the callbacks perform application actions the
// panel cannot do on its own.
struct SimulationGuiContext {
  const mjModel* model = nullptr;
  mjData* data = nullptr;
  int* key_idx = nullptr;
  int* nthread = nullptr;
  bool* update_threadpool = nullptr;
  std::function<void()> reset;          // reset the physics state
  std::function<void()> save_keyframe;  // save active state to key_idx
};

// The Simulation panel: keyframe controls and the thread count (reset, reload
// and the transport controls live in the playbar, PlaybarGui). This is a
// reusable view over the platform simulation objects; it holds no application
// state of its own.
void SimulationGui(const SimulationGuiContext& ctx);

// UX for selecting the GUI theme.
bool ThemeSelectGui(GuiTheme* theme, const ImVec2& size = ImVec2(0, 0));

// UX for selecting the GUI theme from a menu item.
bool ThemeMenuGui(GuiTheme* theme);

// UX for selecting the visualization label option.
bool LabelSelectionGui(mjvOption* opts);

// UX for selecting the visualization frame option.
bool FrameSelectionGui(mjvOption* opts);

// Get the display name for a keyframe given its index.
std::string GetKeyframeName(const mjModel* model, int index);

// Get the display name for a camera given its index.
std::string GetCameraName(const mjModel* model, const mjvCamera& camera, int index);

// UX for selecting the camera.
bool CameraSelectionGui(const mjModel* model, mjData* data, mjvCamera& camera, int& index);

// Transient camera animation state of ViewGizmoGui, owned by the caller.
struct ViewGizmoAnimation {
  double start_time = -1.0;  // negative when idle
  double start_azimuth = 0;
  double start_elevation = 0;
  double target_azimuth = 0;
  double target_elevation = 0;
};

// XYZ axes in the top-right corner of the 3D view (`workspace_rect`, from
// ConfigureDockingLayout) that turn with the camera. Clicking an axis animates
// the camera to look along it, or from the other side if it already does;
// dragging orbits the camera. A fixed camera is first swapped for the tumble
// camera, updating `camera_index`. The animation progress is kept in
// `animation`. Returns true if the camera changed.
bool ViewGizmoGui(const mjModel* model, const mjData* data, mjvCamera& camera, int& camera_index,
                  ViewGizmoAnimation& animation, const ImVec4& workspace_rect);

// UX for controlling the physics simulation parameters (e.g. integrator,
// solver, etc.) in mjOption.
void PhysicsGui(mjModel* model, mjSpec* spec = nullptr, float min_width = 150.0f);

// UX for enabling/disabling visualization groups in mjvOption.
void GroupsGui(const mjModel* model, mjvOption* vis_options, float min_width);

// UX for enabling/disabling rendering (mjtRndFlag) and visualization
// (mjtVisFlag) flags. We combine these into a single function because the sets
// of flags are closely related.
void RenderingGui(const mjModel* model, mjvOption* vis_options, mjtByte* render_flags,
                  float min_width);

// UX for the mjrfRenderOpts struct and the draw mode.
void RenderOptsGui(mjrfRenderOpts* render_opts, mjrDrawMode* draw_mode);

// UX for controlling the mjvOption and mjvCamera settings used for visualizing
// scenes (mjvScene).
void VisualizationGui(mjModel* model, mjvOption* vis_options, mjvCamera* camera, float min_width);

// UX for visualizing actuator controls data in mjData.
void ControlsGui(const mjModel* model, mjData* data, const mjvOption* vis_options);

// UX for visualizing joint data in mjData.
void JointsGui(const mjModel* model, const mjData* data, const mjvOption* vis_options);

// UX for visualizing sensor data in mjData.
void SensorGui(const mjModel* model, const mjData* data);

// UX for visualizing the data as returned from mj_getState(). We use a
// user-supplied vector here to avoid allocating memory every frame.
void StateGui(const mjModel* model, mjData* data, std::vector<mjtNum>& state, int& state_sig,
              float min_width);

// UX for visualizing a named field from mjData. `field_name` and `field_index`
// are used to index into the data buffer.
void WatchGui(const mjModel* model, const mjData* data, char* field_name, int field_len,
              int& field_index);

// UX for controlling noise parameters which can then be applied to the
// simulation via StepControl::SetNoiseParameters / StepControl::InjectNoise.
void NoiseGui(StepControl* step_control);

// UX for the solver convergence chart.
void ConvergenceGui(const mjModel* model, mjData* data, ImVec2 plot_size = ImVec2(-1, 0));

// UX for the solver counts chart.
void CountsGui(const mjModel* model, mjData* data, ImVec2 plot_size = ImVec2(-1, 0));

// UX for Profiler panel combining Solver and Performance metrics.
void ProfilerGui(const mjModel* model, mjData* data, SimProfiler* profiler, bool show_iter);

// UX for displaying basic simulation information. Note that the pause state and
// FPS and GPU frame time need to be tracked by the caller and passed here to be
// displayed.
void InfoGui(const mjModel* model, const mjData* data, bool paused, float fps, float gpu_ms,
             const mjTimerStat* timer_prev = nullptr);

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_GUI_H_
