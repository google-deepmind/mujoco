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

#ifndef MUJOCO_STUDIO_RENDER_SDF_SECTION_H_
#define MUJOCO_STUDIO_RENDER_SDF_SECTION_H_

#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/mjrf_ptr.h"

namespace mujoco::studio {

// Renders textured cross-section slice planes for SDF geoms in an mjrfScene.
// Each SDF geom gets one double-sided quad renderable and one 2D texture;
// textures are only re-evaluated and uploaded when the slice axis or position
// changes, while body motion updates only the renderable pose.
class SdfSection {
 public:
  static constexpr int kResolution = 128;

  SdfSection(mjrfContext* ctx, mjrfScene* scene, const mjModel* model);
  ~SdfSection() = default;

  // Synchronizes slice renderables with current mjData poses and vis_options.
  void Update(const mjData* data, const mjvOption* vis_options);

  // Number of texture uploads performed so far (exposed for testing).
  int upload_count() const { return upload_count_; }

 private:
  struct Slice {
    int geom_id = -1;
    // texture is declared before renderable so renderable is destroyed first.
    UniquePtr<mjrfTexture> texture{nullptr, nullptr};
    UniquePtr<mjrfRenderable> renderable{nullptr, nullptr};
    bool in_scene = false;
    mjtNum local_center[3] = {0, 0, 0};
    float size[3] = {1, 1, 1};
    mjtNum local_rot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  };

  void EnsureInitialized();
  void UploadSliceTexture(Slice& slice, const mjData* data, int axis, float position);
  void SetSliceVisible(Slice& slice, bool visible);
  void HideAll();

  mjrfContext* ctx_;
  mjrfScene* scene_;
  const mjModel* model_;

  // quad_mesh_ is declared before slices_ so slice renderables are destroyed first.
  UniquePtr<mjrfMesh> quad_mesh_{nullptr, nullptr};
  std::vector<Slice> slices_;

  bool initialized_ = false;
  int cached_axis_ = -1;
  float cached_position_ = -1.0f;
  float cached_opacity_ = -1.0f;
  int upload_count_ = 0;
};

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_RENDER_SDF_SECTION_H_
