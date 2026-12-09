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

#include "studio/ux/interaction.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_vis_interact.h"
#include "engine/engine_vis_visualize.h"
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"

namespace mujoco::studio {

float PortraitFovScale(const mjvCamera* camera, float aspect_ratio) {
  if (camera != nullptr && (camera->type == mjCAMERA_FREE || camera->type == mjCAMERA_TRACKING) &&
      aspect_ratio > 0.0f && aspect_ratio < 1.0f) {
    return 1.0f / aspect_ratio;
  }
  return 1.0f;
}

void DragToFrustumUnits(const mjModel* m, const mjvCamera* camera, float aspect_ratio, mjtNum* dx,
                        mjtNum* dy) {
  // Rendered frustum height relative to the unscaled vertical span.
  const mjtNum height = PortraitFovScale(camera, aspect_ratio);

  // Rendered frustum width: explicit for calibrated fixed cameras (as in
  // MakePickRay), and otherwise following the viewport aspect ratio.
  mjtNum width = height * (aspect_ratio > 0.0f ? aspect_ratio : 1.0f);
  if (m != nullptr && camera != nullptr && camera->type == mjCAMERA_FIXED &&
      camera->fixedcamid >= 0 && camera->fixedcamid < m->ncam) {
    float zver[2] = {0, 0}, zhor[2] = {0, 0};
    mjv_cameraFrustum(zver, zhor, nullptr, m, camera);
    const float zver_sum = zver[0] + zver[1];
    const float zhor_sum = zhor[0] + zhor[1];
    if (zhor_sum > 0.0f && zver_sum > 0.0f) {
      width = zhor_sum / zver_sum;
    }
  }

  *dx *= width;
  *dy *= height;
}

mjrCamera ViewCamera(const mjModel* m, const mjData* d, const mjvCamera* camera,
                     float aspect_ratio) {
  mjrCamera gl_camera = mjv_camera2GLCamera(m, d, camera);
  const float scale = PortraitFovScale(camera, aspect_ratio);
  if (scale != 1.0f && gl_camera.frustum_width == 0.0f) {
    gl_camera.frustum_top *= scale;
    gl_camera.frustum_bottom *= scale;
  }
  return gl_camera;
}

// Returns the height of the visible area, in world units, at the given depth
// along the camera's forward axis.
static mjtNum FrustumHeightAtDepth(const mjModel* m, const mjvCamera* cam, mjtNum depth) {
  float zclip[2] = {0, 0}, zver[2] = {0, 0};
  mjv_cameraFrustum(zver, nullptr, zclip, m, cam);
  bool orthographic = cam->orthographic;
  if (cam->type == mjCAMERA_FIXED && cam->fixedcamid >= 0 && cam->fixedcamid < m->ncam) {
    orthographic = m->cam_projection[cam->fixedcamid] == mjPROJ_ORTHOGRAPHIC;
  }
  if (orthographic) {
    // The orthographic frustum is already in world units at any depth.
    return zver[1] + zver[0];
  } else if (zclip[0] >= mjMINVAL) {
    return (zver[1] + zver[0]) / zclip[0] * depth;
  } else {
    mjERROR("mjvScene frustum_near too small");
    return 0;
  }
}

static void AlignToCamera(mjtNum res[3], mjtMouse action, mjtNum dx, mjtNum dy,
                          const mjtNum forward[3]) {
  mjtNum vec[3];
  switch (action) {
    case mjMOUSE_ROTATE_V:
      vec[0] = dy;
      vec[1] = 0;
      vec[2] = dx;
      break;
    case mjMOUSE_ROTATE_H:
      vec[0] = dy;
      vec[1] = dx;
      vec[2] = 0;
      break;
    case mjMOUSE_MOVE_V:
    case mjMOUSE_MOVE_V_REL:
      vec[0] = dx;
      vec[1] = 0;
      vec[2] = -dy;
      break;
    case mjMOUSE_MOVE_H:
    case mjMOUSE_MOVE_H_REL:
      vec[0] = dx;
      vec[1] = -dy;
      vec[2] = 0;
      break;
    case mjMOUSE_ZOOM:
      break;
    default:
      mjERROR("unexpected mouse action %d in AlignToCamera", action);
  }

  // call 3D converter
  mjv_alignToCamera(res, vec, forward);
}

void InitPerturb(const mjModel* m, const mjData* d, const mjvCamera* cam, mjvPerturb* pert,
                 mjtPertBit active) {
  // compute selection point in world coordinates
  const int sel = pert->select;
  mjtNum selpos[3];
  mju_mulMatVec3(selpos, d->xmat + 9 * sel, pert->localpos);
  mju_addTo3(selpos, d->xpos + 3 * sel);

  // compute average spatial inertia at selection point
  const int nv = m->nv;
  std::vector<mjtNum> sqrtInvD(nv);
  for (int i = 0; i < nv; i++) {
    sqrtInvD[i] = mju_sqrt(d->qLDiagInv[i]);
  }

  std::vector<mjtNum> jac(3 * nv);
  mj_jac(m, d, jac.data(), nullptr, selpos, sel);

  std::vector<mjtNum> jacM2(3 * nv);
  mj_solveM2(m, const_cast<mjData*>(d), jacM2.data(), jac.data(), sqrtInvD.data(), 3);
  mjtNum invmass = mju_dot(jacM2.data() + 0 * nv, jacM2.data() + 0 * nv, nv) +
                   mju_dot(jacM2.data() + 1 * nv, jacM2.data() + 1 * nv, nv) +
                   mju_dot(jacM2.data() + 2 * nv, jacM2.data() + 2 * nv, nv);
  pert->localmass = (invmass == 0) ? 1 : 3 / mju_max(invmass, mjMINVAL);

  // scale localmass with flex average number of edges per vertex
  if (pert->flexselect >= 0 && !m->flex_rigid[pert->flexselect]) {
    pert->localmass *=
        (2.0 * m->flex_edgenum[pert->flexselect]) / (mjtNum)m->flex_vertnum[pert->flexselect];
  }

  // copy
  mju_copy3(pert->refpos, d->xipos + 3 * sel);
  mju_mulQuat(pert->refquat, d->xquat + 4 * sel, m->body_iquat + 4 * sel);
  mju_copy3(pert->refselpos, selpos);

  // get camera info
  mjtNum headpos[3], forward[3];
  mjv_cameraFrame(headpos, forward, nullptr, nullptr, d, cam);

  // compute scaling: rendered pert->refselpos displacement = mouse displacement
  mjtNum dif[3];
  mju_sub3(dif, pert->refselpos, headpos);
  pert->scale = FrustumHeightAtDepth(m, cam, mju_dot3(dif, forward));
  pert->active = active;
}

void MovePerturb(const mjModel* m, const mjData* d, const mjvCamera* cam, mjvPerturb* pert,
                 mjtMouse action, mjtNum reldx, mjtNum reldy, float aspect_ratio) {
  // Express both deltas in the unit of pert->scale, the vertical frustum span.
  DragToFrustumUnits(m, cam, aspect_ratio, &reldx, &reldy);
  const mjtNum xaxis[3] = {1, 0, 0};
  const mjtNum yaxis[3] = {0, 1, 0};
  const mjtNum zaxis[3] = {0, 0, 1};

  int sel = pert->select;
  const mjtNum* xmat = d->xmat + 9 * sel;
  mjtNum forward[3], vec[3], scl, q1[4], xiquat[4];

  // get camera info and align
  mjv_cameraFrame(nullptr, forward, nullptr, nullptr, d, cam);
  AlignToCamera(vec, action, reldx, reldy, forward);

  // process action
  switch ((mjtMouse)action) {
    case mjMOUSE_MOVE_V:
    case mjMOUSE_MOVE_H:
      // move along world-space horizontal/vertical planes relative to camera
      mju_addToScl3(pert->refpos, vec, pert->scale);
      mju_addToScl3(pert->refselpos, vec, pert->scale);
      break;

    case mjMOUSE_MOVE_V_REL:
    case mjMOUSE_MOVE_H_REL:
      // move along object's local coordinate frame
      if (action == mjMOUSE_MOVE_H_REL) {
        mju_mulMatVec3(vec, xmat, xaxis);
        mju_addToScl3(pert->refpos, vec, pert->scale * reldy);
        mju_addToScl3(pert->refselpos, vec, pert->scale * reldy);
      } else {
        mju_mulMatVec3(vec, xmat, zaxis);
        mju_addToScl3(pert->refpos, vec, pert->scale * reldy);
        mju_addToScl3(pert->refselpos, vec, pert->scale * reldy);
      }

      mju_mulMatVec3(vec, xmat, yaxis);
      mju_addToScl3(pert->refpos, vec, pert->scale * reldx);
      mju_addToScl3(pert->refselpos, vec, pert->scale * reldx);
      break;

    case mjMOUSE_ROTATE_V:
    case mjMOUSE_ROTATE_H:
      // normalize vector, get length
      scl = mju_normalize3(vec);

      // make quaternion and apply
      mju_axisAngle2Quat(q1, vec, scl * mjPI * 2);
      mju_mulQuat(pert->refquat, q1, pert->refquat);
      mju_normalize4(pert->refquat);

      // compute xiquat
      mju_mulQuat(xiquat, d->xquat + 4 * sel, m->body_iquat + 4 * sel);

      // limit rotation relative to selected body
      if (sel > 0 && sel < m->nbody) {
        // q2 = neg(selbody) * refquat
        mjtNum q2[4];
        mju_negQuat(q1, xiquat);
        mju_mulQuat(q2, q1, pert->refquat);

        // convert q2 to axis-angle
        mjtNum dif[3];
        mju_quat2Vel(dif, q2, 1);
        scl = mju_normalize3(dif);

        // check limit: +/- 90 deg allowed
        if (scl < -mjPI * 0.5 || scl > mjPI * 0.5) {
          // clamp angle
          scl = mju_max(-mjPI * 0.5, mju_min(mjPI * 0.5, scl));

          // reconstruct q2
          mju_axisAngle2Quat(q2, dif, scl);

          // set refquat = selbody * q2_new
          mju_mulQuat(pert->refquat, xiquat, q2);
        }
      }
      break;

    case mjMOUSE_ZOOM:
      break;

    default:
      mjERROR("unexpected mouse action %d", action);
  }
}

void MoveCamera(const mjModel* m, const mjData* d, mjvCamera* cam, CameraMotion motion, mjtNum dx,
                mjtNum dy, float aspect_ratio) {
  mjtNum pan_dx = dx;
  mjtNum pan_dy = dy;
  DragToFrustumUnits(m, cam, aspect_ratio, &pan_dx, &pan_dy);
  switch (motion) {
    case CameraMotion::ZOOM:
      mjv_moveCamera(m, mjMOUSE_ZOOM, 0, dy, cam);
      break;
    case CameraMotion::ORBIT:
      mjv_moveCamera(m, mjMOUSE_ROTATE_H, dx, 0, cam);
      mjv_moveCamera(m, mjMOUSE_ROTATE_V, 0, dy, cam);
      break;
    case CameraMotion::TRUCK_PEDESTAL:
      mjv_moveCamera(m, mjMOUSE_MOVE_V_REL, dx, dy, cam);
      break;
    case CameraMotion::TRUCK_DOLLY:
      mjv_moveCamera(m, mjMOUSE_MOVE_H_REL, dx, dy, cam);
      break;
    case CameraMotion::PAN_TILT:
      mjv_moveCamera(m, mjMOUSE_TURN_H, dx, 0, cam);
      mjv_moveCamera(m, mjMOUSE_TURN_V, 0, dy, cam);
      break;
    case CameraMotion::PLANAR_MOVE_V:
      mjv_moveCamera(m, mjMOUSE_MOVE_V, pan_dx, pan_dy, cam);
      break;
    case CameraMotion::PLANAR_MOVE_H:
      mjv_moveCamera(m, mjMOUSE_MOVE_H, pan_dx, pan_dy, cam);
      break;
  }
}

static void MakePickRay(mjtNum pos[3], mjtNum ray[3], const mjrCamera& camera, float relx,
                        float rely, float aspect_ratio) {
  pos[0] = camera.pos[0];
  pos[1] = camera.pos[1];
  pos[2] = camera.pos[2];
  const mjtNum forward[3] = {camera.forward[0], camera.forward[1], camera.forward[2]};
  const mjtNum up[3] = {camera.up[0], camera.up[1], camera.up[2]};
  mjtNum right[3];
  mju_cross(right, forward, up);

  // Compute frustum halfwidth to match viewport aspect ratio when unset.
  const mjtNum frustum_height =
      static_cast<mjtNum>(camera.frustum_top) - static_cast<mjtNum>(camera.frustum_bottom);
  const mjtNum half_width = camera.frustum_width ? static_cast<mjtNum>(camera.frustum_width)
                                                 : 0.5 * aspect_ratio * frustum_height;

  // Compute up and right offsets from normalized cursor.
  const mjtNum d_up = static_cast<mjtNum>(camera.frustum_bottom) + rely * frustum_height;
  const mjtNum d_right = static_cast<mjtNum>(camera.frustum_center) + (2 * relx - 1) * half_width;

  if (camera.orthographic) {
    mju_copy3(ray, forward);
    mju_addToScl3(pos, up, d_up);
    mju_addToScl3(pos, right, d_right);
  } else {
    mju_scl3(ray, forward, camera.frustum_near);
    mju_addToScl3(ray, up, d_up);
    mju_addToScl3(ray, right, d_right);
    mju_normalize3(ray);
  }
}

static PickResult PickGeom(const mjModel* m, const mjData* d, const mjtNum ray_pos[3],
                           const mjtNum ray_dir[3], const mjvOption* vis_options) {
  PickResult result;
  result.dist = mj_ray(m, d, ray_pos, ray_dir, vis_options->geomgroup,
                       vis_options->flags[mjVIS_STATIC], -1, &result.geom, nullptr);
  if (result.dist >= 0 && result.geom >= 0) {
    mju_addScl3(result.point, ray_pos, ray_dir, result.dist);
    result.body = m->geom_bodyid[result.geom];
  }
  return result;
}

static PickResult PickFlex(const mjModel* m, const mjData* d, const mjtNum ray_pos[3],
                           const mjtNum ray_dir[3], const mjvOption* vis_options) {
  const mjtByte flag_vert = vis_options->flags[mjVIS_FLEXVERT];
  const mjtByte flag_edge = vis_options->flags[mjVIS_FLEXEDGE];
  const mjtByte flag_face = vis_options->flags[mjVIS_FLEXFACE];
  const mjtByte flag_skin = vis_options->flags[mjVIS_FLEXSKIN];

  PickResult result;
  if (!flag_vert && !flag_edge && !flag_face && !flag_skin) {
    return result;
  }

  for (int i = 0; i < m->nflex; i++) {
    int vertid;
    const mjtNum test_dist =
        mj_rayFlex(m, d, vis_options->flex_layer, flag_vert, flag_edge, flag_face, flag_skin, i,
                   ray_pos, ray_dir, &vertid, nullptr);

    if (test_dist < 0) {
      continue;
    } else if (result.dist >= 0 && test_dist >= result.dist) {
      continue;
    }

    result.dist = test_dist;
    result.flex = i;
    result.body = mjv_flexBodyId(m, d, i, vertid, result.point);
  }
  return result;
}

static void MakeSkin(const mjModel* m, const mjData* d, const mjvOption* opt, int i,
                     float* skinnormal, float* skinvert) {
  int vertadr = m->skin_vertadr[i];
  int vertnum = m->skin_vertnum[i];
  int faceadr = m->skin_faceadr[i];
  int facenum = m->skin_facenum[i];

  // accumulate positions from all bones
  for (int j = m->skin_boneadr[i]; j < m->skin_boneadr[i] + m->skin_bonenum[i]; j++) {
    // get bind pose
    mjtNum bindpos[3] = {(mjtNum)m->skin_bonebindpos[3 * j + 0],
                         (mjtNum)m->skin_bonebindpos[3 * j + 1],
                         (mjtNum)m->skin_bonebindpos[3 * j + 2]};
    mjtNum bindquat[4] = {
        (mjtNum)m->skin_bonebindquat[4 * j + 0], (mjtNum)m->skin_bonebindquat[4 * j + 1],
        (mjtNum)m->skin_bonebindquat[4 * j + 2], (mjtNum)m->skin_bonebindquat[4 * j + 3]};

    // compute rotation
    int bodyid = m->skin_bonebodyid[j];
    mjtNum quat[4], quatneg[4], rotate[9];
    mju_negQuat(quatneg, bindquat);
    mju_mulQuat(quat, d->xquat + 4 * bodyid, quatneg);
    mju_quat2Mat(rotate, quat);

    // compute translation
    mjtNum translate[3];
    mju_mulMatVec3(translate, rotate, bindpos);
    mju_sub3(translate, d->xpos + 3 * bodyid, translate);

    // process all bone vertices
    for (int k = m->skin_bonevertadr[j]; k < m->skin_bonevertadr[j] + m->skin_bonevertnum[j]; k++) {
      // vertex id and weight
      int vid = m->skin_bonevertid[k];
      float vweight = m->skin_bonevertweight[k];

      // get original position
      mjtNum pos[3] = {
          (mjtNum)m->skin_vert[3 * (vertadr + vid)],
          (mjtNum)m->skin_vert[3 * (vertadr + vid) + 1],
          (mjtNum)m->skin_vert[3 * (vertadr + vid) + 2],
      };

      // transform
      mjtNum pos1[3];
      mju_mulMatVec3(pos1, rotate, pos);
      mju_addTo3(pos1, translate);

      // accumulate position
      skinvert[(3 * vid)] += vweight * (float)pos1[0];
      skinvert[(3 * vid) + 1] += vweight * (float)pos1[1];
      skinvert[(3 * vid) + 2] += vweight * (float)pos1[2];
    }
  }

  // inflate
  if (m->skin_inflate[i] && skinnormal != nullptr) {
    // compute vertex normals from face normals
    for (int k = faceadr; k < faceadr + facenum; k++) {
      // get face vertex indices
      int vid[3] = {m->skin_face[3 * k], m->skin_face[3 * k + 1], m->skin_face[3 * k + 2]};

      // get triangle edges
      mjtNum vec01[3], vec02[3];
      for (int r = 0; r < 3; r++) {
        vec01[r] = skinvert[3 * (vid[1]) + r] - skinvert[3 * (vid[0]) + r];
        vec02[r] = skinvert[3 * (vid[2]) + r] - skinvert[3 * (vid[0]) + r];
      }

      // compute face normal
      mjtNum nrm[3];
      mju_cross(nrm, vec01, vec02);

      // add normal to each vertex with weight = area
      for (int r = 0; r < 3; r++) {
        for (int t = 0; t < 3; t++) {
          skinnormal[3 * (vid[r]) + t] += nrm[t];
        }
      }
    }

    // normalize normals
    for (int k = 0; k < vertnum; k++) {
      float s = sqrtf(skinnormal[3 * (k) + 0] * skinnormal[3 * k + 0] +
                      skinnormal[3 * (k) + 1] * skinnormal[3 * k + 1] +
                      skinnormal[3 * (k) + 2] * skinnormal[3 * k + 2]);

      float scl = 1 / mjMAX(mjMINVAL, s);
      skinnormal[3 * k] *= scl;
      skinnormal[3 * k + 1] *= scl;
      skinnormal[3 * k + 2] *= scl;
    }

    float inflate = m->skin_inflate[i];
    for (int k = 0; k < vertnum; k++) {
      skinvert[3 * k] += inflate * skinnormal[3 * k];
      skinvert[3 * k + 1] += inflate * skinnormal[3 * k + 1];
      skinvert[3 * k + 2] += inflate * skinnormal[3 * k + 2];
    }
  }
}

struct PreparedSkin {
  int skin_id = -1;
  std::vector<float> vertices;
};

static std::vector<PreparedSkin> PrepareSkins(const mjModel* m, const mjData* d,
                                              const mjvOption* vis_options) {
  std::vector<PreparedSkin> skins;
  if (!vis_options->flags[mjVIS_SKIN] || m->nskin <= 0) {
    return skins;
  }

  std::vector<float> normal_buffer;
  skins.reserve(m->nskin);
  for (int i = 0; i < m->nskin; i++) {
    const int skin_group = mjMAX(0, mjMIN(mjNGROUP - 1, m->skin_group[i]));
    if (!vis_options->skingroup[skin_group]) {
      continue;
    }

    PreparedSkin prepared;
    prepared.skin_id = i;
    prepared.vertices.resize(3 * m->skin_vertnum[i]);
    float* skinnormal = nullptr;
    if (m->skin_inflate[i]) {
      normal_buffer.resize(3 * m->skin_vertnum[i]);
      skinnormal = normal_buffer.data();
    }
    MakeSkin(m, d, vis_options, i, skinnormal, prepared.vertices.data());
    skins.push_back(std::move(prepared));
  }
  return skins;
}

static PickResult PickSkin(const mjModel* m, const mjtNum ray_pos[3], const mjtNum ray_dir[3],
                           const std::vector<PreparedSkin>& prepared_skins) {
  PickResult result;
  for (const PreparedSkin& prepared : prepared_skins) {
    const int i = prepared.skin_id;
    const float* skinvert = prepared.vertices.data();

    int vertid;
    mjtNum test_dist =
        mju_raySkin(m->skin_facenum[i], m->skin_vertnum[i], m->skin_face + 3 * m->skin_faceadr[i],
                    skinvert, ray_pos, ray_dir, &vertid);
    if (test_dist < 0) {
      continue;
    } else if (result.dist >= 0 && test_dist >= result.dist) {
      continue;
    }

    result.dist = test_dist;

    // find body with largest weight for this vertex
    float best_weight = -1;
    for (int j = m->skin_boneadr[i]; j < m->skin_boneadr[i] + m->skin_bonenum[i]; j++) {
      for (int k = m->skin_bonevertadr[j]; k < m->skin_bonevertadr[j] + m->skin_bonevertnum[j];
           k++) {
        // get vertex id and weight
        const int vertex_id = m->skin_bonevertid[k];
        const float vertex_weight = m->skin_bonevertweight[k];

        // update if matching id and bigger weight
        if (vertex_id == vertid && vertex_weight > best_weight) {
          best_weight = vertex_weight;
          result.body = m->skin_bonebodyid[j];
          result.skin = i;
          mju_f2n(result.point, skinvert + 3 * vertid, 3);
        }
      }
    }
  }

  return result;
}

static void FwdKinematicsAll(mjModel* m, mjData* d) {
  const int enableflags = m->opt.enableflags;
  m->opt.enableflags &= ~mjENBL_SLEEP;
  mj_fwdKinematics(m, d);
  m->opt.enableflags = enableflags;
}

static PickResult PickRay(const mjModel* m, const mjData* d, const mjtNum ray_pos[3],
                          const mjtNum ray_dir[3], const mjvOption* vis_options,
                          const std::vector<PreparedSkin>& prepared_skins) {
  PickResult results[3];
  results[0] = PickGeom(m, d, ray_pos, ray_dir, vis_options);
  results[1] = PickFlex(m, d, ray_pos, ray_dir, vis_options);
  results[2] = PickSkin(m, ray_pos, ray_dir, prepared_skins);

  PickResult best_result;
  for (int i = 0; i < 3; i++) {
    if (results[i].dist < 0) {
      continue;
    }
    if (best_result.dist < 0 || results[i].dist < best_result.dist) {
      best_result = results[i];
    }
  }
  return best_result;
}

static PickResult PickSingleRay(const mjModel* m, const mjData* d, const mjrCamera& camera, float x,
                                float y, float aspect_ratio, const mjvOption* vis_options,
                                const std::vector<PreparedSkin>& prepared_skins) {
  mjtNum ray_pos[3];
  mjtNum ray_dir[3];
  MakePickRay(ray_pos, ray_dir, camera, x, 1.0f - y, aspect_ratio);
  return PickRay(m, d, ray_pos, ray_dir, vis_options, prepared_skins);
}

static bool IsNonPlaneHit(const mjModel* m, const PickResult& hit) {
  if (hit.dist < 0) {
    return false;
  }
  if (hit.geom >= 0 && hit.geom < m->ngeom && m->geom_type[hit.geom] == mjGEOM_PLANE) {
    return false;
  }
  return true;
}

PickResult Pick(const mjModel* m, const mjData* d, const mjrCamera& camera, float x, float y,
                float aspect_ratio, const mjvOption* vis_options, float tolerance) {
  const std::vector<PreparedSkin> prepared_skins = PrepareSkins(m, d, vis_options);
  const PickResult center =
      PickSingleRay(m, d, camera, x, y, aspect_ratio, vis_options, prepared_skins);
  if (!(tolerance > 0.0f) || !(aspect_ratio > 0.0f) || IsNonPlaneHit(m, center)) {
    return center;
  }

  const float tolerance_x = tolerance / aspect_ratio;
  const float tolerance_y = tolerance;

  // Concentric screen-space ring sampling: 4 rings with 6 * ring samples
  // (60 extra rays max on a miss, ~5.5 CSS px radial / ~5.8 CSS px arc spacing
  // at 22 px radius — ~1 mm on a phone screen). Keeps miss-tap cost 2.8x lower
  // than 7 rings (168 rays), which matters on dense flex scenes where
  // mj_rayFlex has no BVH. Each sample casts a true 3D camera ray so occluded
  // portions of geoms cannot be hit through foreground geometry.
  constexpr int kNumRings = 4;
  constexpr int kSamplesPerRing = 6;
  PickResult fallback_static;
  int fallback_static_ring = 0;

  for (int ring = 1; ring <= kNumRings; ++ring) {
    const float radius_frac = static_cast<float>(ring) / static_cast<float>(kNumRings);
    const int num_samples = kSamplesPerRing * ring;
    PickResult best_dynamic;

    for (int s = 0; s < num_samples; ++s) {
      const double angle = (2.0 * mjPI * static_cast<double>(s)) / static_cast<double>(num_samples);
      const float sx = x + tolerance_x * radius_frac * static_cast<float>(std::cos(angle));
      const float sy = y + tolerance_y * radius_frac * static_cast<float>(std::sin(angle));
      if (sx < 0.0f || sx > 1.0f || sy < 0.0f || sy > 1.0f) {
        continue;
      }

      const PickResult candidate =
          PickSingleRay(m, d, camera, sx, sy, aspect_ratio, vis_options, prepared_skins);
      if (!IsNonPlaneHit(m, candidate)) {
        continue;
      }
      if (candidate.body > 0) {
        if (best_dynamic.dist < 0 || candidate.dist < best_dynamic.dist) {
          best_dynamic = candidate;
        }
      } else if (fallback_static.dist < 0 ||
                 (ring == fallback_static_ring && candidate.dist < fallback_static.dist)) {
        fallback_static = candidate;
        fallback_static_ring = ring;
      }
    }

    if (best_dynamic.dist >= 0) {
      return best_dynamic;
    }
  }

  if (fallback_static.dist >= 0) {
    return fallback_static;
  }
  return center;
}
PickResult Pick(const mjModel* m, const mjData* d, const mjvCamera* camera, float x, float y,
                float aspect_ratio, const mjvOption* vis_options, float tolerance) {
  return Pick(m, d, mjv_camera2GLCamera(m, d, camera), x, y, aspect_ratio, vis_options, tolerance);
}

static void ToSimLocalRay(const mjtNum ray_pos[3], const mjtNum ray_dir[3], const BatchView& batch,
                          int sim_idx, mjtNum local_pos[3], mjtNum local_dir[3]) {
  local_pos[0] = ray_pos[0] - batch.offsets[3 * sim_idx + 0];
  local_pos[1] = ray_pos[1] - batch.offsets[3 * sim_idx + 1];
  local_pos[2] = ray_pos[2] - batch.offsets[3 * sim_idx + 2];
  mju_copy3(local_dir, ray_dir);
}

// Uses `scratch_data` to pose the other simulations and the ViewCamera
// projection for `camera`. On a hit, `*sim` receives the hit simulation's index
// (or `batch.active_sim` when `(m, d)` is hit) and `PickResult::point` is
// returned in the hit simulation's local (un-offset) frame rather than scene
// world coordinates.
PickResult PickBatch(mjModel* m, const mjData* d, mjData* scratch_data, const BatchView& batch,
                     const mjvCamera* camera, float x, float y, float aspect_ratio,
                     const mjvOption* vis_options, int* sim) {
  mjtNum ray_pos[3];
  mjtNum ray_dir[3];
  MakePickRay(ray_pos, ray_dir, ViewCamera(m, d, camera, aspect_ratio), x, 1.0f - y, aspect_ratio);

  const bool has_active = batch.active_sim >= 0 && batch.active_sim < batch.nsim;
  const bool active_posed = has_active && batch.offsets != nullptr;

  // Fixed and tracking cameras are defined in the active simulation's local
  // frame; lift their pick ray into scene world space so all sims share one
  // ray frame.
  if (active_posed && camera->type != mjCAMERA_FREE) {
    ray_pos[0] += batch.offsets[3 * batch.active_sim + 0];
    ray_pos[1] += batch.offsets[3 * batch.active_sim + 1];
    ray_pos[2] += batch.offsets[3 * batch.active_sim + 2];
  }

  mjtNum active_ray_pos[3] = {ray_pos[0], ray_pos[1], ray_pos[2]};
  mjtNum active_ray_dir[3] = {ray_dir[0], ray_dir[1], ray_dir[2]};
  if (active_posed) {
    ToSimLocalRay(ray_pos, ray_dir, batch, batch.active_sim, active_ray_pos, active_ray_dir);
  }

  PickResult best =
      PickRay(m, d, active_ray_pos, active_ray_dir, vis_options, PrepareSkins(m, d, vis_options));
  int hit_sim = (best.dist >= 0) ? (has_active ? batch.active_sim : -1) : -1;
  if (batch.nsim <= (has_active ? 1 : 0) ||
      batch.others_visibility == BatchView::OthersVisibility::kHidden || batch.states == nullptr ||
      batch.offsets == nullptr || scratch_data == nullptr) {
    if (sim != nullptr) {
      *sim = hit_sim;
    }
    return best;
  }
  const int state_size = mj_stateSize(m, batch.state_sig);
  if (state_size <= 0) {
    if (sim != nullptr) {
      *sim = hit_sim;
    }
    return best;
  }

  // The other simulations are drawn without their static geometry, so they
  // are picked without it too; only (m, d)'s static geometry is picked.
  mjvOption others_options = *vis_options;
  others_options.flags[mjVIS_STATIC] = 0;
  // Saves the model's own fields when it is not a row of the batch.
  std::vector<std::byte> own_fields;
  if (!has_active && !batch.model_fields.empty()) {
    SaveBatchedModelFields(m, batch.model_fields, &own_fields);
  }

  for (int i = 0; i < batch.nsim; ++i) {
    if (i == batch.active_sim) {
      continue;
    }
    if (!batch.model_fields.empty()) {
      ApplyBatchedModelFields(m, batch.model_fields, i);
    }
    mj_setState(m, scratch_data, batch.states + i * state_size, batch.state_sig);
    FwdKinematicsAll(m, scratch_data);
    mjtNum ray_pos_i[3];
    mjtNum ray_dir_i[3];
    ToSimLocalRay(ray_pos, ray_dir, batch, i, ray_pos_i, ray_dir_i);
    PickResult picked = PickRay(m, scratch_data, ray_pos_i, ray_dir_i, &others_options,
                                PrepareSkins(m, scratch_data, &others_options));
    if (picked.dist >= 0 && (best.dist < 0 || picked.dist < best.dist)) {
      best = picked;
      hit_sim = i;
    }
  }

  if (!batch.model_fields.empty()) {
    if (has_active) {
      ApplyBatchedModelFields(m, batch.model_fields, batch.active_sim);
    } else {
      RestoreBatchedModelFields(m, batch.model_fields, own_fields);
    }
  }
  if (sim != nullptr) {
    *sim = hit_sim;
  }
  return best;
}

int SetCamera(const mjModel* m, mjvCamera* camera, int request_idx) {
  const int ncam = m ? m->ncam : 0;
  const int camera_idx = std::clamp(request_idx, kTumbleCameraIdx, ncam - 1);

  if (camera_idx == kTumbleCameraIdx) {
    camera->type = mjCAMERA_FREE;
    camera->fixedcamid = -1;
  } else if (camera_idx == kFreeCameraIdx) {
    camera->type = mjCAMERA_FREE;
    camera->distance = 2.0f;
    camera->fixedcamid = -1;
  } else if (camera_idx == kTrackingCameraIdx) {
    if (camera->trackbodyid >= 0) {
      camera->type = mjCAMERA_TRACKING;
    } else {
      camera->type = mjCAMERA_FREE;
    }
    camera->fixedcamid = -1;
  } else {
    camera->type = mjCAMERA_FIXED;
    camera->fixedcamid = camera_idx;
  }

  return camera_idx;
}
}  // namespace mujoco::studio
