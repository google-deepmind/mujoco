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

#ifndef MUJOCO_STUDIO_UX_ICONS_H_
#define MUJOCO_STUDIO_UX_ICONS_H_

#include <imgui.h>

namespace mujoco::studio {

// Built-in Studio UI icons drawn as ImDrawList geometry in a 24x24 box.
enum class Icon {
  kAlign,             // A target: recenter the camera.
  kContactPoints,     // A ball touching the ground.
  kContactForces,     // A force arrow from the ground.
  kJoints,            // Two links and their hinge.
  kConvexHull,        // A faceted hull around a core.
  kCenterOfMass,      // The center of mass symbol.
  kTransparent,       // Two see-through discs.
  kWireframe,         // A wireframe cube.
  kWireframeOverlay,  // A shaded cube with wireframe edges.
  kChevronDown,       // Closed dropdown indicator.
  kChevronUp,         // Open dropdown indicator.
};

// Draws `icon` into `draw_list`, `size` pixels square at `pos`, tinted by
// `color`.
void DrawIcon(ImDrawList* draw_list, Icon icon, const ImVec2& pos, float size, ImU32 color);

// A square icon button toggling `*on`, `size` pixels wide (the frame height if
// 0), with `id` as its ImGui ID: filled with the accent color while on, with a
// dimmed icon while off. Returns true if clicked.
bool IconToggle(const char* id, Icon icon, bool* on, float size = 0.0f);

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_ICONS_H_
