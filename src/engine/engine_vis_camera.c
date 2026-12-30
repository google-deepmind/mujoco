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

#include "engine/engine_vis_camera.h"

#include <stddef.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjvisualize.h>
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"


// computes the camera frustum
void mjv_getFrustum(float zver[2], float zhor[2], float znear,
                    const float intrinsic[4], const float sensorsize[2]) {
  if (zhor) {
    zhor[0] = znear / intrinsic[0] * (sensorsize[0]/2.f - intrinsic[2]);
    zhor[1] = znear / intrinsic[0] * (sensorsize[0]/2.f + intrinsic[2]);
  }
  if (zver) {
    zver[0] = znear / intrinsic[1] * (sensorsize[1]/2.f - intrinsic[3]);
    zver[1] = znear / intrinsic[1] * (sensorsize[1]/2.f + intrinsic[3]);
  }
}


// compute camera position, forward, up, and right vectors
void mjv_cameraFrame(mjtNum headpos[3], mjtNum forward[3], mjtNum up[3], mjtNum right[3],
                     const mjData* d, const mjvCamera* cam) {
  switch (cam->type) {
    case mjCAMERA_FREE:
    case mjCAMERA_TRACKING: {
      const mjtNum ca = mju_cos(cam->azimuth/180.0*mjPI);
      const mjtNum sa = mju_sin(cam->azimuth/180.0*mjPI);
      const mjtNum ce = mju_cos(cam->elevation/180.0*mjPI);
      const mjtNum se = mju_sin(cam->elevation/180.0*mjPI);
      const mjtNum fwd[3] = {ce*ca, ce*sa, se};
      if (forward) {
        mju_copy3(forward, fwd);
      }
      if (up) {
        up[0] = -se*ca;
        up[1] = -se*sa;
        up[2] = ce;
      }
      if (right) {
        right[0] = sa;
        right[1] = -ca;
        right[2] = 0;
      }
      if (headpos) {
        if (cam->type == mjCAMERA_TRACKING && cam->trackbodyid >= 0) {
          if (!d) {
            mjERROR("data pointer is NULL");
          }
          mju_addScl3(headpos, d->subtree_com + 3*cam->trackbodyid, fwd, -cam->distance);
        } else {
          mju_addScl3(headpos, cam->lookat, fwd, -cam->distance);
        }
      }
      break;
    }

    case mjCAMERA_FIXED: {
      const int cid = cam->fixedcamid;
      if (cid < 0) {
        mjERROR("fixed camera id is outside valid range");
      }
      if (!d) {
        mjERROR("data pointer is NULL");
      }
      const mjtNum* mat = d->cam_xmat + 9*cid;
      if (forward) {
        forward[0] = -mat[2];
        forward[1] = -mat[5];
        forward[2] = -mat[8];
      }
      if (up) {
        up[0] = mat[1];
        up[1] = mat[4];
        up[2] = mat[7];
      }
      if (right) {
        right[0] = mat[0];
        right[1] = mat[3];
        right[2] = mat[6];
      }
      if (headpos) {
        mju_copy3(headpos, d->cam_xpos + 3*cid);
      }
      break;
    }

    default: {
      mjERROR("unknown camera type");
    }
  }
}


// compute camera vertical, horizontal, and clip frustum planes
void mjv_cameraFrustum(float zver[2], float zhor[2], float zclip[2], const mjModel* m,
                       const mjvCamera* cam) {
  mjtNum fovy;
  int orthographic = 0, cid = 0;
  float* intrinsic = NULL;
  float* sensorsize = NULL;

  // get fovy, orthographic, intrinsic
  switch (cam->type) {
  case mjCAMERA_FREE:
  case mjCAMERA_TRACKING:
    orthographic = cam->orthographic;
    fovy = m->vis.global.fovy;
    break;

  case mjCAMERA_FIXED:
    // get id, check range
    cid = cam->fixedcamid;
    if (cid < 0 || cid >= m->ncam) {
      mjERROR("fixed camera id is outside valid range");
    }
    orthographic = m->cam_projection[cid] == mjPROJ_ORTHOGRAPHIC;
    fovy = m->cam_fovy[cid];

    // if positive sensorsize, get sensorsize and intrinsic
    if (m->cam_sensorsize[2*cid+1]) {
      sensorsize = m->cam_sensorsize + 2*cid;
      intrinsic = m->cam_intrinsic + 4*cid;
    }
    break;

  default:
    mjERROR("unknown camera type");
  }

  const float znear = m->vis.map.znear * m->stat.extent;

  if (orthographic) {
    if (zver) {
      if (cam->type == mjCAMERA_FIXED) {
        zver[0] = zver[1] = fovy / 2;
      } else {
        // match the height of the perspective view at the lookat point
        zver[0] = zver[1] = cam->distance * mju_tan(fovy * mjPI/360.0);
      }
    }
    if (zhor) zhor[0] = zhor[1] = 0.0f;
  } else if (intrinsic) {
    mjv_getFrustum(zver, zhor, znear, intrinsic, sensorsize);
  } else {
    if (zver) zver[0] = zver[1] = znear * mju_tan(fovy * mjPI/360.0);
    if (zhor) zhor[0] = zhor[1] = 0.0f;
  }

  if (zclip) {
    zclip[0] = znear;
    zclip[1] = m->vis.map.zfar * m->stat.extent;
  }
}


// moves the eye of an orthographic free or tracking camera behind the model, extends zfar to match
static void mjv_orthographicEye(mjtNum headpos[3], float zclip[2], const mjModel* m,
                                const mjtNum lookat[3], const mjtNum forward[3]) {
  // put the eye one extent behind the model's bounding sphere, wherever the lookat point is, so
  // that zooming in does not clip the model at the near plane; the sphere comes from the model
  // statistics, so geometry that moves far from both its center and the lookat point can still end
  // up behind the eye
  mjtNum offset[3];
  mju_sub3(offset, lookat, m->stat.center);
  mjtNum eye_distance = mju_norm3(offset) + 2*m->stat.extent;
  mju_addScl3(headpos, lookat, forward, -eye_distance);

  // keep the far side of the model in front of the far plane
  zclip[1] = mjMAX(zclip[1], (float)(2*eye_distance));
}


// update camera only
void mjv_updateCamera(const mjModel* m, const mjData* d, mjvCamera* cam, mjvScene* scn) {
  // return if nothing to do
  if (!m || !cam || cam->type == mjCAMERA_USER) {
    return;
  }

  // move lookat for tracking
  if (cam->type == mjCAMERA_TRACKING) {
    // get id and check
    int bid = cam->trackbodyid;
    if (bid < 0 || bid >= m->nbody) {
      mjERROR("track body id is outside valid range");
    }

    mju_copy3(cam->lookat, d->subtree_com + 3*bid);
  }

  // get camera frustum; for a fixed camera this validates fixedcamid
  float zver[2], zhor[2], zclip[2] = {0, 0};
  mjv_cameraFrustum(zver, zhor, zclip, m, cam);

  // get camera frame (fixedcamid already validated by mjv_cameraFrustum above)
  mjtNum headpos[3], forward[3], up[3], right[3];
  mjv_cameraFrame(headpos, forward, up, right, d, cam);

  // get ipd, projection, lens distortion
  int orthographic = 0;
  int projection = mjPROJ_PERSPECTIVE;
  const float* distortion = NULL;
  mjtNum ipd;

  switch (cam->type) {
  case mjCAMERA_FREE:
  case mjCAMERA_TRACKING:
    ipd = m->vis.global.ipd;
    orthographic = cam->orthographic;
    projection = orthographic ? mjPROJ_ORTHOGRAPHIC : mjPROJ_PERSPECTIVE;
    break;
  case mjCAMERA_FIXED: {
    // fixedcamid range already validated by mjv_cameraFrustum
    int cid = cam->fixedcamid;
    ipd = m->cam_ipd[cid];
    projection = m->cam_projection[cid];
    orthographic = projection == mjPROJ_ORTHOGRAPHIC;
    distortion = m->cam_distortion + mjNDISTCOEF*cid;
    break;
  }

  default:
    mjERROR("unknown camera type");
  }

  // move the eye of an orthographic free or tracking camera behind the model
  if (orthographic && (cam->type == mjCAMERA_FREE || cam->type == mjCAMERA_TRACKING)) {
    mjv_orthographicEye(headpos, zclip, m, cam->lookat, forward);
  }

  // compute GL cameras
  for (int view=0; view < 2; view++) {
    // set frame
    for (int i=0; i < 3; i++) {
      scn->camera[view].pos[i] = (float)(headpos[i] + (view ? ipd : -ipd)*right[i]/2);
      scn->camera[view].forward[i] = (float)forward[i];
      scn->camera[view].up[i] = (float)up[i];
    }

    // set orthographic, projection, and lens distortion
    scn->camera[view].orthographic = orthographic;
    scn->camera[view].projection = projection;
    for (int i=0; i < mjNDISTCOEF; i++) {
      scn->camera[view].distortion[i] = distortion ? distortion[i] : 0;
    }

    // set frustum planes
    scn->camera[view].frustum_top = zver[0];
    scn->camera[view].frustum_bottom = -zver[1];
    scn->camera[view].frustum_center = (zhor[1] - zhor[0]) / 2;
    scn->camera[view].frustum_width = (zhor[1] + zhor[0]) / 2;
    scn->camera[view].frustum_near = zclip[0];
    scn->camera[view].frustum_far = zclip[1];
  }

  // disable model transformation (do not clear float data; user may need it later)
  scn->enabletransform = 0;
}


// transform pose from room to model space
void mjv_room2model(mjtNum* modelpos, mjtNum* modelquat, const mjtNum* roompos,
                    const mjtNum* roomquat, const mjvScene* scn) {
  mjtNum translate[3], rotate[4], invpos[3], invquat[4];

  // check scale
  if (scn->scale < mjMINVAL) {
    mjERROR("mjvScene scale too small");
  }

  // enabled: transform
  if (scn->enabletransform) {
    // convert translate, rotate to mjtNum
    mju_f2n(translate, scn->translate, 3);
    mju_f2n(rotate, scn->rotate, 4);

    // invert model pose (without scale)
    mju_negPose(invpos, invquat, translate, rotate);

    // map from room to model space
    mju_mulPose(modelpos, modelquat, invpos, invquat, roompos, roomquat);

    // divide position by scale
    mju_scl3(modelpos, modelpos, 1.0/scn->scale);
  }

  // disabled: copy
  else {
    mju_copy3(modelpos, roompos);
    mju_copy4(modelquat, roomquat);
  }
}


// transform pose from model to room space
void mjv_model2room(mjtNum* roompos, mjtNum* roomquat, const mjtNum* modelpos,
                    const mjtNum* modelquat, const mjvScene* scn) {
  mjtNum translate[3], rotate[4];

  // check scale
  if (scn->scale < mjMINVAL) {
    mjERROR("mjvScene scale too small");
  }

  // enabled: transform
  if (scn->enabletransform) {
    // convert translate, rotate to mjtNum
    mju_f2n(translate, scn->translate, 3);
    mju_f2n(rotate, scn->rotate, 4);

    // scale position and map from model to room space
    mjtNum scaledpos[3];
    mju_scl3(scaledpos, modelpos, scn->scale);
    mju_mulPose(roompos, roomquat, translate, rotate, scaledpos, modelquat);
  }

  // disabled: copy
  else {
    mju_copy3(roompos, modelpos);
    mju_copy4(roomquat, modelquat);
  }
}


// get camera info in model space: average left and right OpenGL cameras
void mjv_cameraInModel(mjtNum* headpos, mjtNum* forward, mjtNum* up, const mjvScene* scn) {
  mjtNum pos[3], fwd[3], u[3], quat[4];
  mjtNum modelpos[3], modelquat[4], modelmat[9];

  // check znear
  if (scn->camera[0].frustum_near < mjMINVAL || scn->camera[1].frustum_near < mjMINVAL) {
    mjERROR("mjvScene frustum_near too small");
  }

  // clear results
  if (headpos) {
    mju_zero3(headpos);
  }
  if (forward) {
    mju_zero3(forward);
  }
  if (up) {
    mju_zero3(up);
  }

  // average over cameras
  for (int n=0; n < 2; n++) {
    // convert pos, fwd, u
    mju_f2n(pos, scn->camera[n].pos, 3);
    mju_f2n(fwd, scn->camera[n].forward, 3);
    mju_f2n(u, scn->camera[n].up, 3);

    // normalize just in case
    mju_normalize3(fwd);
    mju_normalize3(u);

    // make orientation matrix: x = left, y = up, z = forward
    mjtNum left[3];
    mju_cross(left, u, fwd);
    mju_normalize3(left);
    mjtNum mat[9] = {
      left[0], u[0], fwd[0],
      left[1], u[1], fwd[1],
      left[2], u[2], fwd[2]
    };
    mju_mat2Quat(quat, mat);

    // convert to model space, make orientation matrix
    mjv_room2model(modelpos, modelquat, pos, quat, scn);
    mju_quat2Mat(modelmat, modelquat);

    // finalize results
    if (headpos) {
      mju_addToScl3(headpos, modelpos, 0.5);
    }
    if (forward) {
      forward[0] += modelmat[2]/2;
      forward[1] += modelmat[5]/2;
      forward[2] += modelmat[8]/2;
    }
    if (up) {
      up[0] += modelmat[1]/2;
      up[1] += modelmat[4]/2;
      up[2] += modelmat[7]/2;
    }
  }

  // normalize forward and up
  if (forward) {
    mju_normalize3(forward);
  }
  if (up) {
    mju_normalize3(up);
  }
}


// get camera info in room space: average left and right OpenGL cameras
void mjv_cameraInRoom(mjtNum* headpos, mjtNum* forward, mjtNum* up, const mjvScene* scn) {
  mjtNum pos[3], fwd[3], u[3];

  // check znear
  if (scn->camera[0].frustum_near < mjMINVAL || scn->camera[1].frustum_near < mjMINVAL) {
    mjERROR("mjvScene frustum_near too small");
  }

  // clear results
  if (headpos) {
    mju_zero3(headpos);
  }
  if (forward) {
    mju_zero3(forward);
  }
  if (up) {
    mju_zero3(up);
  }

  // average over cameras
  for (int n=0; n < 2; n++) {
    // convert pos, fwd, u
    mju_f2n(pos, scn->camera[n].pos, 3);
    mju_f2n(fwd, scn->camera[n].forward, 3);
    mju_f2n(u, scn->camera[n].up, 3);

    // finalize results
    if (headpos) {
      mju_addToScl3(headpos, pos, 0.5);
    }
    if (forward) {
      mju_addToScl3(forward, fwd, 0.5);
    }
    if (up) {
      mju_addToScl3(up, u, 0.5);
    }
  }

  // normalize
  if (forward) {
    mju_normalize3(forward);
  }
  if (up) {
    mju_normalize3(up);
  }
}


// get frustum height at unit distance from camera; average left and right OpenGL cameras
mjtNum mjv_frustumHeight(const mjvScene* scn) {
  const mjvGLCamera* cam1 = scn->camera;
  const mjvGLCamera* cam2 = scn->camera + 1;

  if (cam1->orthographic != cam2->orthographic) {
    mjERROR("cannot average frustums of perspective and orthographic cameras");
  }

  // get height
  mjtNum height;
  if (!cam1->orthographic) {
    // check znear
    if (cam1->frustum_near < mjMINVAL || cam2->frustum_near < mjMINVAL) {
      mjERROR("mjvScene frustum_near too small");
    }

    // add normalized height for left and right cameras
    height = (cam1->frustum_top - cam1->frustum_bottom) / cam1->frustum_near +
             (cam2->frustum_top - cam2->frustum_bottom) / cam2->frustum_near;
  } else {
    // add height for left and right cameras
    height = (cam1->frustum_top - cam1->frustum_bottom) +
             (cam2->frustum_top - cam2->frustum_bottom);
  }

  // average
  return height/2;
}


// return the average of two OpenGL cameras
mjvGLCamera mjv_averageCamera(const mjvGLCamera* cam1, const mjvGLCamera* cam2) {
  mjtNum pos[3], forward[3], up[3], projection, tmp1[3], tmp2[3];
  mjvGLCamera cam;

  // compute pos
  mju_f2n(tmp1, cam1->pos, 3);
  mju_f2n(tmp2, cam2->pos, 3);
  mju_add3(pos, tmp1, tmp2);
  mju_scl3(pos, pos, 0.5);

  // compute forward
  mju_f2n(tmp1, cam1->forward, 3);
  mju_f2n(tmp2, cam2->forward, 3);
  mju_add3(forward, tmp1, tmp2);
  mju_normalize3(forward);

  // compute up, make it orthogonal to forward
  mju_f2n(tmp1, cam1->up, 3);
  mju_f2n(tmp2, cam2->up, 3);
  mju_add3(up, tmp1, tmp2);
  projection = mju_dot3(up, forward);
  mju_addToScl3(up, forward, -projection);
  mju_normalize3(up);

  // assign 3d quantities
  mju_n2f(cam.pos, pos, 3);
  mju_n2f(cam.forward, forward, 3);
  mju_n2f(cam.up, up, 3);

  // average frustum
  cam.frustum_bottom = 0.5f * (cam1->frustum_bottom + cam2->frustum_bottom);
  cam.frustum_top    = 0.5f * (cam1->frustum_top + cam2->frustum_top);
  cam.frustum_center = 0.5f * (cam1->frustum_center + cam2->frustum_center);
  cam.frustum_width  = 0.5f * (cam1->frustum_width + cam2->frustum_width);
  cam.frustum_near   = 0.5f * (cam1->frustum_near + cam2->frustum_near);
  cam.frustum_far    = 0.5f * (cam1->frustum_far + cam2->frustum_far);

  if (cam1->orthographic != cam2->orthographic) {
    mjERROR("cannot average perspective and orthographic cameras");
  } else {
    cam.orthographic = cam1->orthographic;
  }

  // projection and lens distortion: both views of a stereo camera have the same lens
  cam.projection = cam1->projection;
  for (int i=0; i < mjNDISTCOEF; i++) {
    cam.distortion[i] = cam1->distortion[i];
  }

  return cam;
}


// converts a mjvCamera to a mjvGLCamera
mjvGLCamera mjv_camera2GLCamera(const mjModel* model, const mjData* data,
                                const mjvCamera* mjv_camera) {
  mjvGLCamera gl_camera;
  memset(&gl_camera, 0, sizeof(mjvGLCamera));
  gl_camera.orthographic = mjv_camera->orthographic;
  gl_camera.projection = mjv_camera->orthographic ? mjPROJ_ORTHOGRAPHIC : mjPROJ_PERSPECTIVE;
  if (mjv_camera->type == mjCAMERA_FIXED) {
    const int cid = mjv_camera->fixedcamid;
    if (cid < 0 || cid >= model->ncam) {
      mjERROR("fixed camera id is outside valid range");
    }
    gl_camera.projection = model->cam_projection[cid];
    gl_camera.orthographic = model->cam_projection[cid] == mjPROJ_ORTHOGRAPHIC;
    for (int i=0; i < mjNDISTCOEF; i++) {
      gl_camera.distortion[i] = model->cam_distortion[mjNDISTCOEF*cid+i];
    }
  } else if (mjv_camera->type == mjCAMERA_TRACKING) {
    const int bid = mjv_camera->trackbodyid;
    if (bid < 0 || bid >= model->nbody) {
      mjERROR("track body id is outside valid range");
    }
  }

  mjtNum headpos[3], forward[3], up[3];
  mjv_cameraFrame(headpos, forward, up, NULL, data, mjv_camera);

  float zver[2], zhor[2], zclip[2];
  mjv_cameraFrustum(zver, zhor, zclip, model, mjv_camera);

  // move the eye of an orthographic free or tracking camera behind the model
  if (gl_camera.orthographic &&
      (mjv_camera->type == mjCAMERA_FREE || mjv_camera->type == mjCAMERA_TRACKING)) {
    const mjtNum* lookat = (mjv_camera->type == mjCAMERA_TRACKING)
                           ? data->subtree_com + 3*mjv_camera->trackbodyid
                           : mjv_camera->lookat;
    mjv_orthographicEye(headpos, zclip, model, lookat, forward);
  }

  mju_n2f(gl_camera.pos, headpos, 3);
  mju_n2f(gl_camera.forward, forward, 3);
  mju_n2f(gl_camera.up, up, 3);
  gl_camera.frustum_top = zver[0];
  gl_camera.frustum_bottom = -zver[1];
  gl_camera.frustum_center = (zhor[1] - zhor[0]) / 2;
  gl_camera.frustum_width = (zhor[1] + zhor[0]) / 2;
  gl_camera.frustum_near = zclip[0];
  gl_camera.frustum_far = zclip[1];
  return gl_camera;
}
