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

#ifndef MUJOCO_SRC_RENDER_FILAMENT_CORE_IMGUI_EDITOR_H_
#define MUJOCO_SRC_RENDER_FILAMENT_CORE_IMGUI_EDITOR_H_

#include <imgui.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjrfilament.h>

namespace mujoco {

// Draws an ImGui editor for the given scene, exposing filament-specific
// settings. A debugging aid for MuJoCo Studio; not part of the public API.
// Because Dear ImGui keeps GImGui and allocator callbacks per DSO, callers
// outside libmujoco_filament must pass their active context and allocators.
MJRFAPI void DrawSceneEditor(mjrfScene* scene, ImGuiContext* imgui_context,
                             ImGuiMemAllocFunc alloc_fn,
                             ImGuiMemFreeFunc free_fn,
                             void* alloc_user_data = nullptr);

}  // namespace mujoco

#endif  // MUJOCO_SRC_RENDER_FILAMENT_CORE_IMGUI_EDITOR_H_
