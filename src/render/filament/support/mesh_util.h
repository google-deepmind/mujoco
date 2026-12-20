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

#ifndef MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MESH_UTIL_H_
#define MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MESH_UTIL_H_

#include <vector>
#include <math/vec4.h>
#include <mujoco/mjexport.h>
#include <mujoco/mujoco.h>
#include <mujoco/mjrfilament.h>
#include "render/filament/support/mjrf_ptr.h"

namespace mujoco {

struct FlexMeshSlice {
  int matid;
  int elem_offset;
  int elem_count;
};

// Calculates the per-material vertex buffer slices for a flex mesh.
MJRFAPI std::vector<FlexMeshSlice> CalculateFlexMeshSlices(const mjModel* model,
                                                           int flex_id);

// Creates a mjrfMesh for the given flex object.
MJRFAPI UniquePtr<mjrfMesh> CreateFlexMesh(mjrfContext* ctx,
                                           const mjModel* model,
                                           const mjData* data, int flex_id);

// Creates a mjrfMesh for the given skin object.
MJRFAPI UniquePtr<mjrfMesh> CreateSkinMesh(mjrfContext* ctx,
                                           const mjModel* model,
                                           const mjData* data, int skin_id);

// Creates a two-sided mjrfMesh for a flat annulus in the z = 0 plane, facing
// both +z and -z, with an outer radius of 1 and the given inner radius in
// [0, 1); an inner radius of 0 gives a solid disc.
MJRFAPI UniquePtr<mjrfMesh> CreateDiscMesh(mjrfContext* ctx, float inner_radius,
                                           int nslice, int nquad);

// Creates a double-sided unit quad in [-1, 1]^2 on z = 0 with symmetric +/-z
// normals and half-texel inset UVs so REPEAT wrap mode never bleeds across
// opposite edges.
MJRFAPI UniquePtr<mjrfMesh> CreateDoubleSidedQuad(mjrfContext* ctx,
                                                  int resolution);

// Populates the set of points that define the given tendon. Points are
// added in pairs, representing the start and end of a segment of the tendon.
// The w-component of the point stores the width/radius of the tendon. If
// tensions is non-null and the tendon has active capstan friction, fills it
// with one tension per segment; otherwise leaves it empty.
MJRFAPI void GatherSpatialTendonPoints(
    const mjModel* model, const mjData* data, int tendon_id,
    std::vector<filament::math::float4>& points,
    std::vector<mjtNum>* tensions = nullptr);

}  // namespace mujoco

#endif  // MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MESH_UTIL_H_
