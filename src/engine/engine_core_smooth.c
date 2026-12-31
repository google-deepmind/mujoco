// Copyright 2021 DeepMind Technologies Limited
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

#include "engine/engine_core_smooth.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_macro.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_sleep.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"


//--------------------------- position -------------------------------------------------------------

// return 1 iff all 3 elements are +0.0 (excludes -0.0 for signed-zero bit-exactness)
static inline int isZero3(const mjtNum v[3]) {
#ifdef mjUSESINGLE
  uint32_t b[3];
#else
  uint64_t b[3];
#endif
  memcpy(b, v, sizeof(b));
  return (b[0] | b[1] | b[2]) == 0;
}


// forward kinematics part 1: bodies
static void mj_kinematics1(const mjModel* m, mjData* d) {
  int nbody = m->nbody;

  // set world position and orientation
  mju_zero3(d->xpos);
  mju_unit4(d->xquat);
  mju_zero3(d->xipos);
  mju_unit4(d->xiquat);
  mju_zero(d->xmat, 9);
  mju_zero(d->ximat, 9);
  d->xmat[0] = d->xmat[4] = d->xmat[8] = 1;
  d->ximat[0] = d->ximat[4] = d->ximat[8] = 1;

  int sleep_filter = mjENABLED(mjENBL_SLEEP);

  // compute global cartesian positions and orientations of all bodies
  for (int i=1; i < nbody; i++) {
    // skip static bodies
    if (sleep_filter && d->body_awake[i] == mjS_STATIC) continue;

    mjtNum xpos[3], xquat[4];
    int jntadr = m->body_jntadr[i];
    int jntnum = m->body_jntnum[i];

    // free joint
    if (jntnum == 1 && m->jnt_type[jntadr] == mjJNT_FREE) {
      // get qpos address
      int qadr = m->jnt_qposadr[jntadr];

      // copy pos and quat from qpos
      mju_copy3(xpos, d->qpos+qadr);
      mju_copy4(xquat, d->qpos+qadr+3);
      mju_normalize4(xquat);

      // assign xanchor and xaxis
      mju_copy3(d->xanchor+3*jntadr, xpos);
      mju_copy3(d->xaxis+3*jntadr, m->jnt_axis+3*jntadr);
    }

    // regular or no joint
    else {
      int pid = m->body_parentid[i];

      // get body pos and quat: from model or mocap
      mjtNum *bodypos, *bodyquat, quat[4];
      if (m->body_mocapid[i] >= 0) {
        bodypos = d->mocap_pos + 3*m->body_mocapid[i];
        mju_copy4(quat, d->mocap_quat + 4*m->body_mocapid[i]);
        mju_normalize4(quat);
        bodyquat = quat;
      } else {
        bodypos = m->body_pos+3*i;
        bodyquat = m->body_quat+4*i;
      }

      // apply fixed translation and rotation relative to parent
      if (pid) {
        mji_mulMatVec3(xpos, d->xmat+9*pid, bodypos);
        mju_addTo3(xpos, d->xpos+3*pid);
        mji_mulQuat(xquat, d->xquat+4*pid, bodyquat);
      } else {
        // parent is the world
        mju_copy3(xpos, bodypos);
        mju_copy4(xquat, bodyquat);
      }

      // accumulate joints, compute xpos and xquat for this body
      mjtNum xanchor[3], xaxis[3];
      for (int j=0; j < jntnum; j++) {
        // get joint id, qpos address, joint type
        int jid = jntadr + j;
        int qadr = m->jnt_qposadr[jid];
        mjtJoint jtype = m->jnt_type[jid];
        const mjtNum* jpos = m->jnt_pos + 3*jid;
        int zero_jpos = isZero3(jpos);

        // compute axis in global frame; ball jnt_axis is (0,0,1), set by compiler
        mju_rotVecQuat(xaxis, m->jnt_axis+3*jid, xquat);

        // compute anchor in global frame (for +0.0 jnt_pos, rotVecQuat is +0.0; "+ 0"
        // canonicalizes -0.0 to +0.0 to match mju_addTo3(xanchor, xpos))
        if (zero_jpos) {
          xanchor[0] = xpos[0] + 0;
          xanchor[1] = xpos[1] + 0;
          xanchor[2] = xpos[2] + 0;
        } else {
          mju_rotVecQuat(xanchor, jpos, xquat);
          mju_addTo3(xanchor, xpos);
        }

        // apply joint transformation
        switch (jtype) {
        case mjJNT_SLIDE:
          mju_addToScl3(xpos, xaxis, d->qpos[qadr] - m->qpos0[qadr]);
          break;

        case mjJNT_BALL:
        case mjJNT_HINGE:
          {
            // compute local quaternion rotation
            mjtNum qloc[4];
            if (jtype == mjJNT_BALL) {
              mju_copy4(qloc, d->qpos+qadr);
              mju_normalize4(qloc);
            } else {
              mju_axisAngle2Quat(qloc, m->jnt_axis+3*jid, d->qpos[qadr] - m->qpos0[qadr]);
            }

            // apply rotation
            mju_mulQuat(xquat, xquat, qloc);

            // correct for off-center rotation (for +0.0 jnt_pos, xanchor already normalized -0.0)
            if (zero_jpos) {
              mju_copy3(xpos, xanchor);
            } else {
              mjtNum vec[3];
              mju_rotVecQuat(vec, jpos, xquat);
              mju_sub3(xpos, xanchor, vec);
            }
          }
          break;

        default:
          mjERROR("unknown joint type %d", jtype);  // SHOULD NOT OCCUR
        }

        // assign xanchor and xaxis
        mju_copy3(d->xanchor+3*jid, xanchor);
        mju_copy3(d->xaxis+3*jid, xaxis);
      }
    }

    // normalize quaternion
    mju_normalize4(xquat);

    // sleeping body, check for mismatch
    if (sleep_filter && jntnum && d->body_awake[i] == mjS_ASLEEP) {
      // compare new and existing xpos and xquat
      const mjtNum* pos = d->xpos+3*i;
      const mjtNum* xq = d->xquat+4*i;
      int match = xpos[0] == pos[0] && xpos[1] == pos[1] && xpos[2] == pos[2] &&
                  xquat[0] == xq[0] && xquat[1] == xq[1] && xquat[2] == xq[2] && xquat[3] == xq[3];

      // match: continue to next body
      if (match) {
        continue;
      }

      // mismatch: mark the tree for waking later (in mj_wakePerturbed)
      else {
        d->tree_awake[m->body_treeid[i]] = 1;
      }
    }

    // assign xquat and xpos, construct xmat
    mju_copy4(d->xquat+4*i, xquat);
    mju_copy3(d->xpos+3*i, xpos);
    mji_quat2Mat(d->xmat+9*i, xquat);
  }
}


// map from body local to global Cartesian position, quaternion and matrix (all pointers non-null)
static mjALWAYS_INLINE void local2GlobalQuat(const mjData* d, mjtNum* restrict xpos,
                                             mjtNum* restrict xquat, mjtNum* restrict xmat,
                                             const mjtNum pos[3], const mjtNum quat[4],
                                             int body, mjtByte sameframe) {
  mjtSameFrame sf = sameframe;

  // position
  if (sf == mjSAMEFRAME_BODY) {
    mju_copy3(xpos, d->xpos+3*body);
  } else if (sf == mjSAMEFRAME_INERTIA) {
    mju_copy3(xpos, d->xipos+3*body);
  } else if (sf == mjSAMEFRAME_NONE || sf == mjSAMEFRAME_BODYROT ||
             sf == mjSAMEFRAME_INERTIAROT) {
    mji_mulMatVec3(xpos, d->xmat+9*body, pos);
    mju_addTo3(xpos, d->xpos+3*body);
  }

  // orientation
  if (sf == mjSAMEFRAME_BODYROT || sf == mjSAMEFRAME_BODY) {
    mju_copy4(xquat, d->xquat+4*body);
    mju_copy9(xmat, d->xmat+9*body);
  } else if (sf == mjSAMEFRAME_NONE) {
    mji_mulQuat(xquat, d->xquat+4*body, quat);
    mji_quat2Mat(xmat, xquat);
  } else if (sf == mjSAMEFRAME_INERTIAROT || sf == mjSAMEFRAME_INERTIA) {
    mju_copy4(xquat, d->xiquat+4*body);
    mju_copy9(xmat, d->ximat+9*body);
  }
}


// forward kinematics part 2: body inertias, geoms and sites
static void mj_kinematics2(const mjModel* m, mjData* d) {
  int sleep_enabled = mjENABLED(mjENBL_SLEEP);
  int sleep_filter = sleep_enabled && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  // compute/copy Cartesian positions and orientations of body inertial frames
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // skip static body
    if (sleep_enabled && d->body_awake[i] == mjS_STATIC) continue;

    local2GlobalQuat(d, d->xipos+3*i, d->xiquat+4*i, d->ximat+9*i,
                     m->body_ipos+3*i, m->body_iquat+4*i,
                     i, m->body_sameframe[i]);
  }

  // compute/copy Cartesian positions and orientations of geoms
  for (int b=0; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // skip geoms in static body
    if (sleep_enabled && d->body_awake[i] == mjS_STATIC) continue;

    int start = m->body_geomadr[i];
    int end = start + m->body_geomnum[i];
    for (int g=start; g < end; g++) {
      local2GlobalQuat(d, d->geom_xpos+3*g, d->geom_xquat+4*g, d->geom_xmat+9*g,
                       m->geom_pos+3*g, m->geom_quat+4*g,
                       i, m->geom_sameframe[g]);
    }
  }

  // compute/copy Cartesian positions and orientations of sites
  int nsite = m->nsite;
  for (int i=0; i < nsite; i++) {
    int bodyid = m->site_bodyid[i];

    // skip site in sleeping or static body
    if (sleep_enabled && d->body_awake[bodyid] != mjS_AWAKE) continue;

    local2GlobalQuat(d, d->site_xpos+3*i, d->site_xquat+4*i, d->site_xmat+9*i,
                     m->site_pos+3*i, m->site_quat+4*i,
                     bodyid, m->site_sameframe[i]);
  }
}


// forward kinematics
void mj_kinematics(const mjModel* m, mjData* d) {
  mj_kinematics1(m, d);
  if (mj_wakePerturbed(m, d)) {
    mj_updateSleep(m, d);
  }
  mj_kinematics2(m, d);
}


// map inertias and motion dofs to global frame centered at subtree-CoM
void mj_comPos(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  int nparent = sleep_filter ? d->nparent_awake : m->nbody;

  // subtree_com: initialize with body moment
  for (int b=0; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    mju_scl3(d->subtree_com+3*i, d->xipos+3*i, m->body_mass[i]);
  }

  // subtree_com: accumulate to parent in backward pass
  for (int b=nparent-1; b >= 0; b--) {
    int i = sleep_filter ? d->parent_awake_ind[b] : b;
    if (!i) continue;

    // accumulate moment to parent, rescale if sleeping
    int parent = m->body_parentid[i];
    if (sleep_filter && d->body_awake[i] == mjS_ASLEEP) {
      mjtNum child_moment[3];
      mju_scl3(child_moment, d->subtree_com+3*i, m->body_subtreemass[i]);
      mju_addTo3(d->subtree_com+3*parent, child_moment);
    } else {
      mju_addTo3(d->subtree_com+3*parent, d->subtree_com+3*i);
    }
  }

  // subtree_com: normalize
  for (int b=0; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    if (m->body_subtreemass[i] < mjMINVAL) {
      mju_copy3(d->subtree_com+3*i, d->xipos+3*i);
    } else {
      mju_scl3(d->subtree_com + 3 * i, d->subtree_com + 3 * i,
               1 / m->body_subtreemass[i]);
    }
  }

  // zero out CoM frame inertia for the world body
  mju_zero(d->cinert, 10);

  // map inertias to frame centered at subtree_com
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    mjtNum offset[3];
    mju_sub3(offset, d->xipos+3*i, d->subtree_com+3*m->body_rootid[i]);
    mju_inertCom(d->cinert+10*i, m->body_inertia+3*i, d->ximat+9*i, offset, m->body_mass[i]);
  }

  // map motion dofs to global frame centered at subtree_com
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    int jntnum = m->body_jntnum[i];
    if (!jntnum) continue;

    int start = m->body_jntadr[i];
    int end = start + jntnum;
    for (int j=start; j < end; j++) {
      // get cdof address
      int da = 6*m->jnt_dofadr[j];

      // compute com-anchor vector
      mjtNum offset[3], axis[3];
      mju_sub3(offset, d->subtree_com+3*m->body_rootid[i], d->xanchor+3*j);

      // create motion dof
      int skip = 0;
      switch ((mjtJoint) m->jnt_type[j]) {
      case mjJNT_FREE:
        // translation components: x, y, z in global frame
        mju_zero(d->cdof+da, 18);
        d->cdof[da+3+7*0] = 1;
        d->cdof[da+3+7*1] = 1;
        d->cdof[da+3+7*2] = 1;

        // rotation components: same as ball
        skip = 18;
        mjFALLTHROUGH;

      case mjJNT_BALL:
        for (int k=0; k < 3; k++) {
          // I_3 rotation in child frame (assume no subsequent rotations)
          axis[0] = d->xmat[9*i + k + 0];
          axis[1] = d->xmat[9*i + k + 3];
          axis[2] = d->xmat[9*i + k + 6];

          mju_dofCom(d->cdof+da+skip+6*k, axis, offset);
        }
        break;

      case mjJNT_SLIDE:
        mju_dofCom(d->cdof+da, d->xaxis+3*j, 0);
        break;

      case mjJNT_HINGE:
        mju_dofCom(d->cdof+da, d->xaxis+3*j, offset);
        break;
      }
    }
  }
}


// return 1 if a camera or light is guaranteed stationary; static *COM subtrees may still move
static inline int camLightSkip(const mjData* d, int id, int id1, mjtCamLight mode) {
  if (d->body_awake[id] == mjS_AWAKE) {
    return 0;
  }

  switch (mode) {
  case mjCAMLIGHT_FIXED:
  case mjCAMLIGHT_TRACK:
    return 1;
  case mjCAMLIGHT_TRACKCOM:
    return d->body_awake[id] == mjS_ASLEEP;
  case mjCAMLIGHT_TARGETBODY:
    return id1 < 0 || d->body_awake[id1] != mjS_AWAKE;
  case mjCAMLIGHT_TARGETBODYCOM:
    return id1 < 0 || d->body_awake[id1] == mjS_ASLEEP;
  }
  return 0;
}


// compute camera and light positions and orientations
void mj_camlight(const mjModel* m, mjData* d) {
  int ncam = m->ncam, nlight = m->nlight;
  int sleep_filter = mjENABLED(mjENBL_SLEEP);

  // compute Cartesian positions and orientations of cameras
  for (int i=0; i < ncam; i++) {
    // get camera body id, target body id, and mode
    int id = m->cam_bodyid[i];
    int id1 = m->cam_targetbodyid[i];
    mjtCamLight mode = (mjtCamLight) m->cam_mode[i];

    // skip camera if its reference bodies are asleep or static (static subtrees may still move)
    if (sleep_filter && camLightSkip(d, id, id1, mode)) {
      continue;
    }

    // default processing for fixed mode
    mj_local2Global(d, d->cam_xpos+3*i, d->cam_xmat+9*i,
                    m->cam_pos+3*i, m->cam_quat+4*i, id, 0);

    // adjust for mode
    switch (mode) {
    case mjCAMLIGHT_FIXED:
      break;
    case mjCAMLIGHT_TRACK:
    case mjCAMLIGHT_TRACKCOM:
      // fixed global orientation
      mju_copy9(d->cam_xmat+9*i, m->cam_mat0+9*i);

      // position: track camera body
      if (m->cam_mode[i] == mjCAMLIGHT_TRACK) {
        mju_add3(d->cam_xpos+3*i, d->xpos+3*id, m->cam_pos0+3*i);
      }

      // position: track subtree com
      else {
        mju_add3(d->cam_xpos+3*i, d->subtree_com+3*id, m->cam_poscom0+3*i);
      }
      break;

    case mjCAMLIGHT_TARGETBODY:
    case mjCAMLIGHT_TARGETBODYCOM:
      // only if target body is specified
      if (id1 >= 0) {
        mjtNum pos[3];
        // get position to look at
        if (m->cam_mode[i] == mjCAMLIGHT_TARGETBODY) {
          mju_copy3(pos, d->xpos+3*id1);
        } else {
          mju_copy3(pos, d->subtree_com+3*id1);
        }

        // zaxis = -desired camera direction, in global frame
        mjtNum matT[9];
        mju_sub3(matT+6, d->cam_xpos+3*i, pos);
        mju_normalize3(matT+6);

        // xaxis: orthogonal to zaxis and to (0,0,1)
        matT[3] = 0;
        matT[4] = 0;
        matT[5] = 1;
        mji_cross(matT, matT+3, matT+6);
        mju_normalize3(matT);

        // yaxis: orthogonal to xaxis and zaxis
        mji_cross(matT+3, matT+6, matT);
        mju_normalize3(matT+3);

        // set camera frame
        mju_transpose(d->cam_xmat+9*i, matT, 3, 3);
      }
    }
  }

  // compute Cartesian positions and directions of lights
  for (int i=0; i < nlight; i++) {
    // get light body id, target body id, and mode
    int id = m->light_bodyid[i];
    int id1 = m->light_targetbodyid[i];
    mjtCamLight mode = (mjtCamLight) m->light_mode[i];

    // skip light if its reference bodies are asleep or static (static subtrees may still move)
    if (sleep_filter && camLightSkip(d, id, id1, mode)) {
      continue;
    }

    // default processing for fixed mode
    mj_local2Global(d, d->light_xpos+3*i, 0, m->light_pos+3*i, 0, id, 0);
    mju_rotVecQuat(d->light_xdir+3*i, m->light_dir+3*i, d->xquat+4*id);

    // adjust for mode
    switch (mode) {
    case mjCAMLIGHT_FIXED:
      break;
    case mjCAMLIGHT_TRACK:
    case mjCAMLIGHT_TRACKCOM:
      // fixed global orientation
      mju_copy3(d->light_xdir+3*i, m->light_dir0+3*i);

      // position: track light body
      if (m->light_mode[i] == mjCAMLIGHT_TRACK) {
        mju_add3(d->light_xpos+3*i, d->xpos+3*id, m->light_pos0+3*i);
      }

      // position: track subtree com
      else {
        mju_add3(d->light_xpos+3*i, d->subtree_com+3*id, m->light_poscom0+3*i);
      }
      break;

    case mjCAMLIGHT_TARGETBODY:
    case mjCAMLIGHT_TARGETBODYCOM:
      // only if target body is specified
      if (id1 >= 0) {
        // get position to look at
        mjtNum lookat[3];
        if (m->light_mode[i] == mjCAMLIGHT_TARGETBODY) {
          mju_copy3(lookat, d->xpos+3*id1);
        } else {
          mju_copy3(lookat, d->subtree_com+3*id1);
        }

        // set dir
        mju_sub3(d->light_xdir+3*i, lookat, d->light_xpos+3*i);
      }
    }

    // normalize dir
    mju_normalize3(d->light_xdir+3*i);
  }
}


// copy a 6-element leaf AABB from src to dst and compute [c - s, c + s]
// (lane 3 of lo/hi is src[3] +/- src[2]; callers only write lanes 0..2 via v4_store3)
static mjALWAYS_INLINE void flexLeafCopyBVH(mjtNum* restrict dst, const mjtNum* restrict src,
                                            mjtNum4* lo, mjtNum4* hi) {
  mjtNum4 a0 = v4_load(src);
  mjtNum4 a1 = v4_load(src + 2);
  v4_store(dst, a0);
  dst[4] = src[4];
  dst[5] = src[5];
  mjtNum4 s = v4_shuffle(a1, 1, 2, 3, 0);
  *lo = v4_sub(a0, s);
  *hi = v4_add(a0, s);
}


// compute padded element AABBs for n (2, 3, or 4) vertices per element; uses full v4_load when
// all vertex indices are strictly below lastvert (lane 3 is ignored by v4_store3)
static mjALWAYS_INLINE void flexElemAABB(mjtNum* restrict aabb, const mjtNum* restrict vert,
                                         const int* edata, int elemnum, int n, int lastvert,
                                         mjtNum4 half, mjtNum4 vpad) {
  for (int e=0; e < elemnum; e++, edata += n, aabb += 6) {
    int idx[4];
    int mx = idx[0] = edata[0];
    for (int j=1; j < n; j++) {
      idx[j] = edata[j];
      mx = mjMAX(mx, idx[j]);
    }
    mjtNum4 v[4];
    if (mx < lastvert) {
      for (int j=0; j < n; j++) {
        v[j] = v4_load(vert + 3*idx[j]);
      }
    } else {
      for (int j=0; j < n; j++) {
        v[j] = v4_load3(vert + 3*idx[j]);
      }
    }
    mjtNum4 lo = v[0], hi = v[0];
    for (int j=1; j < n; j++) {
      lo = v4_min(lo, v[j]);
      hi = v4_max(hi, v[j]);
    }
    v4_store3(aabb,   v4_mul(half, v4_add(hi, lo)));
    v4_store3(aabb+3, v4_add(v4_mul(half, v4_sub(hi, lo)), vpad));
  }
}


// update dynamic BVH in a single bottom-up pass using an arena reverse-preorder stack
// (relies on strict DFS preorder validated by mj_validateReferences: MakeBVH always emits
// left child == i+1 and right subtree immediately following the left subtree)
static void updateDynamicBVH(const mjModel* m, mjData* d, int bvhadr, int bvhnum,
                             const mjtNum* restrict leaf_aabb) {
  if (bvhnum <= 0) {
    return;
  }

  const int* nodeid = m->bvh_nodeid + bvhadr;
  mjtNum* restrict bvh = d->bvh_aabb_dyn + 6*(bvhadr - m->nbvhstatic);

  if (bvhnum == 1) {
    if (nodeid[0] >= 0) {
      mju_copy(bvh, leaf_aabb+6*nodeid[0], 6);
    }
    return;
  }

  mj_markStack(d);
  int cap = bvhnum / 2 + 1;
  mjtNum* restrict sminmax = mjSTACKALLOC(d, 8*cap, mjtNum);
  mjtNum4 half = v4_splat(0.5);
  int sp = 0;

  // update leaves and internal nodes in reverse DFS preorder
  for (int i=bvhnum-1; i >= 0; ) {
    int nid = nodeid[i];
    if (nid >= 0) {
      mjtNum4 lo0, hi0;
      flexLeafCopyBVH(bvh + 6*i, leaf_aabb + 6*nid, &lo0, &hi0);

      // fast path: (internal, leaf, leaf) triple at [i-2, i-1, i]
      if (i >= 2 && nodeid[i-1] >= 0 && nodeid[i-2] < 0) {
        mjtNum4 lo1, hi1;
        flexLeafCopyBVH(bvh + 6*(i-1), leaf_aabb + 6*nodeid[i-1], &lo1, &hi1);
        mjtNum4 lo = v4_min(lo1, lo0);
        mjtNum4 hi = v4_max(hi1, hi0);
        v4_store3(bvh + 6*(i-2),   v4_mul(half, v4_add(hi, lo)));
        v4_store3(bvh + 6*(i-2)+3, v4_mul(half, v4_sub(hi, lo)));
        i -= 3;

        // optional size-3 extension: [i-1: internal, i: leaf] parent of i+1
        if (i >= 1 && nodeid[i] >= 0 && nodeid[i-1] < 0) {
          mjtNum4 lo2, hi2;
          flexLeafCopyBVH(bvh + 6*i, leaf_aabb + 6*nodeid[i], &lo2, &hi2);
          lo = v4_min(lo2, lo);
          hi = v4_max(hi2, hi);
          v4_store3(bvh + 6*(i-1),   v4_mul(half, v4_add(hi, lo)));
          v4_store3(bvh + 6*(i-1)+3, v4_mul(half, v4_sub(hi, lo)));
          i -= 2;
        }

        v4_store(sminmax + 8*sp, lo);
        v4_store(sminmax + 8*sp + 4, hi);
        sp++;
        continue;
      }

      v4_store(sminmax + 8*sp, lo0);
      v4_store(sminmax + 8*sp + 4, hi0);
      sp++;
      i--;
    } else {
      mjtNum* restrict top = sminmax + 8*(sp - 2);
      mjtNum4 lo = v4_min(v4_load(top + 8), v4_load(top));
      mjtNum4 hi = v4_max(v4_load(top + 12), v4_load(top + 4));
      v4_store(top, lo);
      v4_store(top + 4, hi);
      sp--;
      v4_store3(bvh + 6*i,   v4_mul(half, v4_add(hi, lo)));
      v4_store3(bvh + 6*i+3, v4_mul(half, v4_sub(hi, lo)));
      i--;
    }
  }
  mj_freeStack(d);
}


// return 1 if any vertex or node body of flex f is a mocap body or descendant of one
static int flexHasMocap(const mjModel* m, int f) {
  const int* bodyid = m->flex_interp[f] ? m->flex_nodebodyid + m->flex_nodeadr[f]
                                        : m->flex_vertbodyid + m->flex_vertadr[f];
  int num = m->flex_interp[f] ? m->flex_nodenum[f] : m->flex_vertnum[f];
  for (int i=0; i < num; i++) {
    int b = bodyid[i];
    if (b >= 0 && m->body_treeid[b] < 0 && m->body_mocapid[m->body_rootid[b]] >= 0) {
      return 1;
    }
  }
  return 0;
}


// follow parent dofs with indices greater than limit
// fill the sparse row from right to left and return the next slot
static inline int flexEdgeWalkChain(const mjModel* m, const mjData* d,
                                    const int* restrict colind, int* da_ptr,
                                    int limit, int ci, const mjtNum tau[3],
                                    const mjtNum dir[3], mjtNum* restrict out) {
  const int* restrict dof_parent = m->dof_parentid;
  const mjtNum* restrict cdof_base = d->cdof;
  int da = *da_ptr;
  while (da > limit) {
    int cur = da;
    da = dof_parent[cur];
    while (ci >= 0 && colind[ci] > cur) {
      out[ci--] = 0;
    }
    if (ci < 0) {
      return -1;
    }
    if (colind[ci] == cur) {
      const mjtNum* cdof = cdof_base + 6*cur;
      out[ci--] = (cdof[0]*tau[0] + cdof[1]*tau[1] + cdof[2]*tau[2]) +
                  (cdof[3]*dir[0] + cdof[4]*dir[1] + cdof[5]*dir[2]);
    }
  }
  *da_ptr = da;
  return ci;
}


// compute the Jacobian of the length of edge eidx
static void flexEdgeJacobian(const mjModel* m, mjData* d, int eidx, int b1, int b2,
                             const mjtNum pos1[3], const mjtNum pos2[3], const mjtNum vec[3]) {
  int nnz = m->flexedge_J_rownnz[eidx];
  if (!nnz) {
    return;
  }
  int adr = m->flexedge_J_rowadr[eidx];
  const int* colind = m->flexedge_J_colind + adr;
  mjtNum* out = d->flexedge_J + adr;

  int b1w = m->body_weldid[b1];
  int b2w = m->body_weldid[b2];
  int da0 = m->body_dofnum[b1w] ? m->body_dofadr[b1w] + m->body_dofnum[b1w] - 1 : -1;
  int da1 = m->body_dofnum[b2w] ? m->body_dofadr[b2w] + m->body_dofnum[b2w] - 1 : -1;

  // compute moments of opposite unit forces along the edge about each subtree COM
  mjtNum dneg[3] = {-vec[0], -vec[1], -vec[2]};
  mjtNum tau0[3] = {0, 0, 0}, tau1[3] = {0, 0, 0};
  if (da0 != da1) {
    if (da0 >= 0) {
      mjtNum off0[3];
      mju_sub3(off0, pos1, d->subtree_com + 3*m->body_rootid[b1]);
      mji_cross(tau0, off0, dneg);
    }
    if (da1 >= 0) {
      mjtNum off1[3];
      mju_sub3(off1, pos2, d->subtree_com + 3*m->body_rootid[b2]);
      mji_cross(tau1, off1, vec);
    }
  }

  // stop when the chains meet since a common ancestor moves both endpoints rigidly
  int ci = nnz - 1;
  while (da0 != da1) {
    ci = flexEdgeWalkChain(m, d, colind, &da1, da0, ci, tau1, vec, out);
    if (ci < 0) {
      return;
    }
    ci = flexEdgeWalkChain(m, d, colind, &da0, da1, ci, tau0, dneg, out);
    if (ci < 0) {
      return;
    }
  }
  while (ci >= 0) {
    out[ci--] = 0;
  }
}


// compute flex-related quantities, optionally skipping rigid flexes
void mj_flexSkip(const mjModel* m, mjData* d, int skiprigid) {
  // skip if no flexes
  if (!m->nflex) {
    return;
  }

  // sleep filtering: skip sleeping flexes without mocap bodies (static/mocap still update)
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  mjtByte* skip = NULL;
  if (sleep_filter) {
    mj_markStack(d);
    skip = mjSTACKALLOC(d, m->nflex, mjtByte);
    int any_active = 0, any_skip = 0;
    for (int f=0; f < m->nflex; f++) {
      skip[f] = (mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_ASLEEP) &&
                (!m->nmocap || !flexHasMocap(m, f));
      any_active |= !skip[f];
      any_skip |= skip[f];
    }
    if (!any_active) {
      mj_freeStack(d);
      return;
    }
    if (!any_skip) {
      // all flexes are active (only unrelated rigid bodies sleep): keep unfiltered path
      mj_freeStack(d);
      skip = NULL;
    }
  }
  if (!skip) {
    // geometry updates invalidate the lazily prepared Cartesian stretch Hessian
    memset(d->flex_hessian_valid, 0, m->nflex * sizeof(mjtBool));
  }

  // compute Cartesian positions of flex vertices
  for (int f=0; f < m->nflex; f++) {
    if (skip) {
      if (skip[f]) {
        continue;
      }
      d->flex_hessian_valid[f] = 0;
    }
    int vstart = m->flex_vertadr[f];
    int vend = m->flex_vertadr[f] + m->flex_vertnum[f];
    int nstart = m->flex_nodeadr[f];
    int nend = m->flex_nodeadr[f] + m->flex_nodenum[f];

    // 0: vertices are the mesh vertices, 1: vertices are interpolated from nodal dofs
    if (m->flex_interp[f] == 0) {
      for (int i=vstart; i < vend; i++) {
        if (m->flex_centered[f] ||
            (m->flex_vert[3*i+0] == 0 &&
             m->flex_vert[3*i+1] == 0 &&
             m->flex_vert[3*i+2] == 0)) {
          mju_copy3(d->flexvert_xpos+3*i, d->xpos+3*m->flex_vertbodyid[i]);
        } else {
          mji_mulMatVec3(d->flexvert_xpos+3*i, d->xmat+9*m->flex_vertbodyid[i], m->flex_vert+3*i);
          mju_addTo3(d->flexvert_xpos+3*i, d->xpos+3*m->flex_vertbodyid[i]);
        }
      }
    }

    // interpolated flex (volume Lagrange or shrink-wrapped shell cage)
    else {
      int nodenum = nend - nstart;
      int interp = m->flex_interp[f];
      int order = interp < 0 ? -interp : interp;
      const int* cn = m->flex_cellnum + 3*f;
      int ex = cn[0]*order, ey = cn[1]*order, ez = cn[2]*order;
      int expected = interp < 0 ? 2*(ex*ey + ey*ez + ex*ez) + 2
                                : (ex + 1)*(ey + 1)*(ez + 1);
      if (nodenum != expected) {
        mjERROR("flex_interp_order mismatch");
      }
      mj_markStack(d);
      mjtNum* nodexpos = mjSTACKALLOC(d, 3*nodenum, mjtNum);
      mju_flexGatherState(m, d, f, nodexpos, NULL);
      mj_flexInterpVert(m, f, nodexpos, d->flexvert_xpos + 3*vstart);
      mj_freeStack(d);
    }
  }

  // compute flex element aabb and update flex bvh_aabb_dyn per flex (keeps elem AABBs warm in L2)
  mjtNum4 half = v4_splat(0.5);
  int update_bvh = !mjDISABLED(mjDSBL_MIDPHASE);
  for (int f=0; f < m->nflex; f++) {
    if (skip && skip[f]) {
      continue;
    }
    int dim = m->flex_dim[f];
    mjtNum box[2];
    mjtNum pad = mj_rodBoxSize(m, f, box) ? mju_max(m->flex_radius[f], mju_norm(box, 2))
                                          : m->flex_radius[f];
    mjtNum4 vpad = v4_splat(pad);
    int elemnum = m->flex_elemnum[f];
    int lastvert = m->flex_vertnum[f] - 1;
    const int* edata = m->flex_elem + m->flex_elemdataadr[f];
    const mjtNum* restrict vert = d->flexvert_xpos + 3*m->flex_vertadr[f];
    mjtNum* restrict aabb = d->flexelem_aabb + 6*m->flex_elemadr[f];

    if (dim == 0) {
      for (int e=0; e < elemnum; e++) {
        const mjtNum* v = vert + 3*edata[e];
        mjtNum* box_e = aabb + 6*e;
        box_e[0] = v[0];
        box_e[1] = v[1];
        box_e[2] = v[2];
        box_e[3] = pad;
        box_e[4] = pad;
        box_e[5] = pad;
      }
    } else if (dim == 1) {
      flexElemAABB(aabb, vert, edata, elemnum, 2, lastvert, half, vpad);
    } else if (dim == 2) {
      flexElemAABB(aabb, vert, edata, elemnum, 3, lastvert, half, vpad);
    } else if (dim == 3) {
      flexElemAABB(aabb, vert, edata, elemnum, 4, lastvert, half, vpad);
    }

    if (update_bvh && m->flex_bvhadr[f] >= 0) {
      updateDynamicBVH(m, d, m->flex_bvhadr[f], m->flex_bvhnum[f],
                       d->flexelem_aabb+6*m->flex_elemadr[f]);
    }
  }

  // compute lengths and Jacobians of edges
  for (int f=0; f < m->nflex; f++) {
    // skip if edges cannot generate forces
    if ((skiprigid && m->flex_rigid[f]) || m->flex_interp[f] || (skip && skip[f])) {
      continue;
    }

    // skip edge Jacobian if no built-in passive force is needed
    // rigid flex: no forces, no Jacobian rows allocated
    int skipjacobian = m->flex_rigid[f] ||
                       (m->flex_edgeequality[f] != 1 &&
                        !m->flex_edgedamping[f] &&
                        !m->flex_edgestiffness[f] &&
                        !m->flex_damping[f]);

    // process edges of this flex
    int vbase = m->flex_vertadr[f];
    int ebase = m->flex_edgeadr[f];
    int edgenum = m->flex_edgenum[f];

    for (int e=0; e < edgenum; e++) {
      int v1 = m->flex_edge[2*(ebase+e)];
      int v2 = m->flex_edge[2*(ebase+e)+1];
      int b1 = m->flex_vertbodyid[vbase+v1];
      int b2 = m->flex_vertbodyid[vbase+v2];
      mjtNum* pos1 = d->flexvert_xpos + 3*(vbase+v1);
      mjtNum* pos2 = d->flexvert_xpos + 3*(vbase+v2);

      // vec = unit vector from v1 to v2, compute edge length
      mjtNum vec[3];
      mju_sub3(vec, pos2, pos1);
      d->flexedge_length[ebase+e] = mju_normalize3(vec);

      // skip Jacobian if not needed
      if (skipjacobian) {
        continue;
      }

      flexEdgeJacobian(m, d, ebase+e, b1, b2, pos1, pos2, vec);
    }
  }

  if (skip) {
    mj_freeStack(d);
  }
}


// compute flex-related quantities
void mj_flex(const mjModel* m, mjData* d) {
  mj_flexSkip(m, d, 1);
}


// predicted winding angle of the spool wrap at address adr in the wrap arrays: the winding angle
// from its anchor to the next site around the cylinder axis, up to the motion of the next site;
// wrap_prm holds it in qpos0 in the sense of the hinge, positive if positive rotation winds on
static mjtNum mj_spoolWind(const mjModel* m, const mjData* d, int adr) {
  // the hinge of the spool is the last joint of the cylinder's body
  int geomid = m->wrap_objid[adr];
  int bodyid = m->geom_bodyid[geomid];
  int jntid = m->body_jntadr[bodyid] + m->body_jntnum[bodyid] - 1;

  // hinge axis along or against the cylinder axis
  const mjtNum* axis = d->xaxis + 3*jntid;
  const mjtNum* mat = d->geom_xmat + 9*geomid;
  int sgn = (axis[0]*mat[2] + axis[1]*mat[5] + axis[2]*mat[8] < 0 ? -1 : 1);

  // the hinge rotates the anchor around the cylinder axis, relative to the next site; the winding
  // from the next site to the anchor grows with the hinge angle
  int qadr = m->jnt_qposadr[jntid];
  return -sgn*(m->wrap_prm[adr] + (d->qpos[qadr] - m->qpos0[qadr]));
}


// signed angle in (-pi, pi] from the 2D direction p to the 2D direction q
static mjtNum planarAngle(const mjtNum p[2], const mjtNum q[2]) {
  return mju_atan2(p[0]*q[1] - p[1]*q[0], p[0]*q[0] + p[1]*q[1]);
}


// winding angle of the spool wrap at address adr in the wrap arrays: the branch of the angle from
// the anchor to the reference point ref around the cylinder axis nearest to the predicted winding
// angle; 2D points in the frame of the cylinder
mjtNum mj_spoolChainWind(const mjModel* m, const mjData* d, int adr, const mjtNum anchor[2],
                         const mjtNum ref[2]) {
  const mjtNum pi = mjPI;
  mjtNum angle = planarAngle(anchor, ref);
  return angle + 2*pi*mju_round((mj_spoolWind(m, d, adr) - angle) / (2*pi));
}


// arc angle on the cylinder of a spool wrap from the entry point to the exit point, given the
// winding angle from the anchor to the reference point ref: the winding angle less the angles from
// the anchor to the entry point and from the exit point to the reference point
mjtNum mj_spoolChainArc(mjtNum wind, const mjtNum anchor[2], const mjtNum entry[2],
                        const mjtNum exit[2], const mjtNum ref[2]) {
  return wind - planarAngle(anchor, entry) - planarAngle(exit, ref);
}


// dot product of 3D point translation Jacobian at cdof with unit direction dir
static inline mjtNum jacDotDir(const mjtNum cdof[6], const mjtNum off[3], const mjtNum dir[3]) {
  mjtNum cross[3];
  mji_cross(cross, cdof, off);

  // keep sequential accumulation order matching mju_mulMatTVec for bit-exactness
  mjtNum val = 0;
  val += (cdof[3] + cross[0])*dir[0];
  val += (cdof[4] + cross[1])*dir[1];
  val += (cdof[5] + cross[2])*dir[2];
  return val;
}


// walk dof chain *da_ptr descending while > limit, projecting cdof onto dir into out;
// ten_J_colind is a sorted superset of every segment's non-common dof chain so a single cursor
// ci suffices (unindexed dofs are silently skipped, matching mju_combineSparseInc)
static inline int tendonWalkChain(const mjModel* m, const mjData* d, int adr,
                                  int* da_ptr, int limit, int ci,
                                  const mjtNum off[3], const mjtNum dir[3],
                                  mjtNum inv_div, mjtNum* restrict out) {
  const int* restrict dof_parent = m->dof_parentid;
  const int* restrict colind = m->ten_J_colind + adr;
  const mjtNum* restrict cdof_base = d->cdof;
  int unit = (inv_div == 1);  // skip multiply on no-pulley tendons
  int da = *da_ptr;
  while (da > limit) {
    int cur = da;
    da = dof_parent[cur];
    while (ci >= 0 && colind[ci] > cur) {
      ci--;
    }
    if (ci < 0) {
      return -1;
    }
    if (colind[ci] == cur) {
      mjtNum val = jacDotDir(cdof_base + 6*cur, off, dir);
      out[ci--] += unit ? val : inv_div*val;
    }
  }
  *da_ptr = da;
  return ci;
}


// add to out (ten_J row or capstan group row) the moment of the straight segment from point p0 on
// body b0 to point p1 on body b1 with unit direction dir, scaled by inv_div = 1 / divisor
static void tendonSegment(const mjModel* m, const mjData* d, int i, int b0, int b1,
                          const mjtNum p0[3], const mjtNum p1[3], const mjtNum dir[3],
                          mjtNum inv_div, mjtNum* restrict out) {
  // resolve welded bodies; skip if both endpoints share the same dof chain tip
  int bw0 = m->body_weldid[b0];
  int bw1 = m->body_weldid[b1];
  int da0 = m->body_dofnum[bw0] ? m->body_dofadr[bw0] + m->body_dofnum[bw0] - 1 : -1;
  int da1 = m->body_dofnum[bw1] ? m->body_dofadr[bw1] + m->body_dofnum[bw1] - 1 : -1;
  int nnz = m->ten_J_rownnz[i];
  if (da0 == da1 || !nnz) {
    return;
  }

  // point-to-subtree-CoM offsets and negated direction for body b0
  mjtNum off0[3] = {0, 0, 0}, off1[3] = {0, 0, 0};
  if (da0 >= 0) {
    mju_sub3(off0, p0, d->subtree_com + 3*m->body_rootid[b0]);
  }
  if (da1 >= 0) {
    mju_sub3(off1, p1, d->subtree_com + 3*m->body_rootid[b1]);
  }
  mjtNum dpos[3] = {dir[0], dir[1], dir[2]};
  mjtNum dneg[3] = {-dir[0], -dir[1], -dir[2]};

  // alternate stepping da1 and da0 down to their lowest common ancestor in globally descending
  // dof order (shared ancestor dofs cancel and need no updates)
  int adr = m->ten_J_rowadr[i];
  int ci = nnz - 1;
  while (da0 != da1) {
    ci = tendonWalkChain(m, d, adr, &da1, da0, ci, off1, dpos, inv_div, out);
    if (ci < 0) {
      return;
    }
    ci = tendonWalkChain(m, d, adr, &da0, da1, ci, off0, dneg, inv_div, out);
    if (ci < 0) {
      return;
    }
  }
}


// accumulate straight-segment moment for tendon i into out, skipping normalization when welded
// and dir_out is NULL; return the segment length computed once via mju_normalize3, and copy the
// unit direction into dir_out if non-NULL and length >= mjMINVAL
static inline mjtNum tendonSegmentAdd(const mjModel* m, const mjData* d, int i, int b0, int b1,
                                      const mjtNum p0[3], const mjtNum p1[3], mjtNum inv_div,
                                      mjtNum* restrict out, mjtNum dir_out[3]) {
  int same_weld = (m->body_weldid[b0] == m->body_weldid[b1]);
  if (same_weld && !dir_out) {
    return mju_dist3(p0, p1);
  }
  mjtNum dif[3];
  mju_sub3(dif, p1, p0);
  mjtNum len = mju_normalize3(dif);
  if (!same_weld) {
    tendonSegment(m, d, i, b0, b1, p0, p1, dif, inv_div, out);
  }
  if (dir_out && len >= mjMINVAL) {
    mju_copy3(dir_out, dif);
  }
  return len;
}


// 1 if wrap object type is a geom
static int isGeomWrap(int type) {
  return type == mjWRAP_SPHERE || type == mjWRAP_CYLINDER;
}


// build an SO(3) frame with z-axis equal to column 2 of xmat, independent of rotation around it
static void axisFrame(mjtNum mat[9], const mjtNum xmat[9]) {
  mjtNum f[9] = {xmat[2], xmat[5], xmat[8], 0, 0, 0, 0, 0, 0};
  mju_makeFrame(f);
  for (int r=0; r < 3; r++) {
    mat[3*r]   = f[3+r];
    mat[3*r+1] = f[6+r];
    mat[3*r+2] = f[r];
  }
}


// angle in [0, pi] between two unit vectors
static mjtNum unitAngle(const mjtNum u[3], const mjtNum v[3]) {
  mjtNum sub[3], add[3];
  mju_sub3(sub, v, u);
  mju_add3(add, v, u);
  return 2*mju_atan2(mju_norm3(sub), mju_norm3(add));
}


// tendon i: chain of consecutive cylinders after the site at path address adr, up to the next site,
// possibly starting with a spool anchored at that site; writes the chain's wrap points except the
// last site at wrap address wrapcount, adds its length and moment; returns the number of wrap
// points written, sets ngeom to the number of geoms
static int tendonChain(const mjModel* m, mjData* d, int i, int adr, int wrapcount, mjtNum divisor,
                       int* ngeom, int capadr, int capnum, int* cur_grp, mjtNum* Jgrp,
                       mjtNum* grplen, mjtNum dir_in[3], int* has_in, mjtNum dir_out[3],
                       int* has_out) {
  // spool: the drum precedes the idlers
  int spool = (m->wrap_type[adr+1] == mjWRAP_SPOOL);
  int n = 0;
  while (isGeomWrap(m->wrap_type[adr+spool+n+1])) {
    n++;
  }
  *ngeom = n + spool;
  const int* geomid = m->wrap_objid + adr + spool + 1;
  const mjtNum* site0 = d->site_xpos + 3*m->wrap_objid[adr];
  const mjtNum* site1 = d->site_xpos + 3*m->wrap_objid[adr+spool+n+1];

  // allocate
  mj_markStack(d);
  int nn = 2*n + 2;
  mjtNum* center = mjSTACKALLOC(d, 2*n, mjtNum);
  mjtNum* radius = mjSTACKALLOC(d, n, mjtNum);
  mjtNum* side = mjSTACKALLOC(d, 2*n, mjtNum);
  mjtNum* pnt = mjSTACKALLOC(d, 4*n, mjtNum);
  mjtNum* angle = mjSTACKALLOC(d, n, mjtNum);
  mjtNum* dir = mjSTACKALLOC(d, 2*n+2, mjtNum);
  mjtNum* wpnt = mjSTACKALLOC(d, 3*(nn+2), mjtNum);
  mjtNum* scratch = mjSTACKALLOC(d, 6*nn*nn, mjtNum);
  int* active = mjSTACKALLOC(d, n, int);
  int* wbody = mjSTACKALLOC(d, nn+2, int);
  int* wobj = mjSTACKALLOC(d, nn+2, int);
  int* iscratch = mjSTACKALLOC(d, 4*nn*nn, int);

  // map to an axis-only frame of the first cylinder, or of the drum of a spool, whose xy plane
  // contains all circles (independent of spin about the cylinder axis)
  int frameid = spool ? m->wrap_objid[adr+1] : geomid[0];
  const mjtNum* xpos = d->geom_xpos + 3*frameid;
  mjtNum xmat[9];
  axisFrame(xmat, d->geom_xmat + 9*frameid);
  mjtNum dif[3], p0[3], p1[3], loc[3];
  mju_sub3(dif, site0, xpos);
  mju_mulMatTVec3(p0, xmat, dif);
  mju_sub3(dif, site1, xpos);
  mju_mulMatTVec3(p1, xmat, dif);
  mjtNum end[4] = {p0[0], p0[1], p1[0], p1[1]};
  for (int k=0; k < n; k++) {
    mju_sub3(dif, d->geom_xpos+3*geomid[k], xpos);
    mju_mulMatTVec3(loc, xmat, dif);
    center[2*k] = loc[0];
    center[2*k+1] = loc[1];
    radius[k] = m->geom_size[3*geomid[k]];
    int sideid = mju_round(m->wrap_prm[adr+spool+k+1]);
    if (sideid < 0 || sideid >= m->nsite) {
      mjERROR("invalid sideid %d in wrap_prm", sideid);  // SHOULD NOT OCCUR
    }
    mju_sub3(dif, d->site_xpos+3*sideid, xpos);
    mju_mulMatTVec3(loc, xmat, dif);
    side[2*k] = loc[0];
    side[2*k+1] = loc[1];
  }

  // spool: the tendon is wound on the drum if the arc from the entry point, where the tendon from
  // the anchor touches the drum, to the exit point, where it leaves towards the chain or end site,
  // is positive in the direction of the winding angle; otherwise it is paid out and starts at the
  // anchor
  int wound = 0, o0 = 0;
  mjtNum dentry[2] = {0}, dexit[2] = {0}, darc = 0, len0 = 0, len2 = 0;
  if (spool) {
    mjtNum r0 = m->geom_size[3*frameid];
    mjtNum sqrad = r0*r0;
    mjtNum sqlen0 = p0[0]*p0[0] + p0[1]*p0[1];
    mjtNum sqlen1 = p1[0]*p1[0] + p1[1]*p1[1];
    if (sqlen0 >= mjMINVAL && r0 >= mjMINVAL && (n || sqlen1 >= sqrad)) {
      const mjtNum* ref = n ? center : end + 2;
      mjtNum wind = mj_spoolChainWind(m, d, adr+1, p0, ref);
      o0 = (wind > 0 ? 1 : -1);
      mjtNum cdrum[4] = {0, 0, p1[0], p1[1]};
      mjtNum lenc = mju_wrapChainCircle(pnt, angle, active, dir, dexit, cdrum, cdrum, r0, o0, n,
                                        center, radius, side, scratch, iscratch);

      // end site inside the drum with no active idler: skip the drum wrap, as for n == 0
      int valid = (sqlen1 >= sqrad);
      for (int k=0; !valid && k < n; k++) {
        valid = active[k];
      }
      if (valid) {
        // entry point: tangent point from an anchor outside the drum, or its projection
        if (sqlen0 > sqrad) {
          mjtNum sqrt0 = mju_sqrt(sqlen0 - sqrad);
          mjtNum inv = 1 / sqlen0;
          dentry[0] = (p0[0]*sqrad - o0*r0*p0[1]*sqrt0) * inv;
          dentry[1] = (p0[1]*sqrad + o0*r0*p0[0]*sqrt0) * inv;
        } else {
          mjtNum scale = r0 / mju_sqrt(sqlen0);
          dentry[0] = p0[0]*scale;
          dentry[1] = p0[1]*scale;
        }
        darc = mj_spoolChainArc(wind, p0, dentry, dexit, ref);
        wound = (o0*darc > 0);
        mjtNum l0 = mju_sqrt((p0[0]-dentry[0])*(p0[0]-dentry[0]) +
                             (p0[1]-dentry[1])*(p0[1]-dentry[1]));
        len0 = l0 + r0*mju_abs(darc);
        len2 = len0 + lenc;
      }
    }
  }

  // planar wrap from the anchor point, unless wound on a drum; a paid out spool keeps the polyline
  // from the center of the drum, so that the sides of the idlers do not change at payout
  if (!wound && spool) {
    mjtNum cdrum[2] = {0, 0};
    len2 = mju_wrapChainCircle(pnt, angle, active, dir, NULL, end, cdrum, 0, o0, n, center, radius,
                               side, scratch, iscratch);
  } else if (!wound) {
    len2 = mju_wrapChain(pnt, angle, active, dir, end, n, center, radius, side,
                         scratch, iscratch);
  }

  // unroll the axial coordinate: linear in cumulative planar length
  mjtNum slope = len2 > mjMINVAL ? (p1[2] - p0[2]) / len2 : 0;
  int npnt = 0;
  mjtNum len = 0, cum = 0;
  const mjtNum* prev = end;
  mju_copy3(wpnt, site0);
  wobj[npnt] = -1;
  wbody[npnt++] = m->site_bodyid[m->wrap_objid[adr]];

  // spool wound: entry and exit points on the drum, the arc between them is helical
  if (wound) {
    int drum = m->wrap_objid[adr+1];
    mjtNum step[2] = {len0 - m->geom_size[3*frameid]*mju_abs(darc),
                      m->geom_size[3*frameid]*mju_abs(darc)};
    const mjtNum* pt[2] = {dentry, dexit};
    for (int e=0; e < 2; e++) {
      cum += step[e];
      loc[0] = pt[e][0];
      loc[1] = pt[e][1];
      loc[2] = p0[2] + slope*cum;
      mju_mulMatVec3(wpnt+3*npnt, xmat, loc);
      mju_addTo3(wpnt+3*npnt, xpos);
      wobj[npnt] = drum;
      wbody[npnt++] = m->geom_bodyid[drum];
    }
    prev = dexit;
    len += step[1]*mju_sqrt(1 + slope*slope);
  }
  for (int k=0; k < n; k++) {
    if (!active[k]) {
      continue;
    }

    // entry point after the straight segment, exit point after the arc
    mjtNum seg[2] = {pnt[4*k]-prev[0], pnt[4*k+1]-prev[1]};
    mjtNum arc = radius[k]*mju_abs(angle[k]);
    mjtNum step[2] = {mju_sqrt(seg[0]*seg[0] + seg[1]*seg[1]), arc};
    for (int e=0; e < 2; e++) {
      cum += step[e];
      loc[0] = pnt[4*k+2*e];
      loc[1] = pnt[4*k+2*e+1];
      loc[2] = p0[2] + slope*cum;
      mju_mulMatVec3(wpnt+3*npnt, xmat, loc);
      mju_addTo3(wpnt+3*npnt, xpos);
      wobj[npnt] = geomid[k];
      wbody[npnt++] = m->geom_bodyid[geomid[k]];
    }
    prev = pnt+4*k+2;

    // helical arc length
    len += arc*mju_sqrt(1 + slope*slope);
  }
  mju_copy3(wpnt+3*npnt, site1);
  wobj[npnt] = -1;
  wbody[npnt++] = m->site_bodyid[m->wrap_objid[adr+spool+n+1]];

  // straight segments: length, moments if consecutive points are in different bodies
  mjtNum* Jten = d->ten_J + m->ten_J_rowadr[i];
  mjtNum sec = 0;
  int nnz = m->ten_J_rownnz[i], next_idler = 0;
  if (capnum > 0) {
    *has_in = 0;
    *has_out = 0;
    sec = mju_sqrt(1 + slope*slope);
  }
#ifdef mjUSESINGLE
  const mjtNum seg_eps = 1e-5f;
#else
  const mjtNum seg_eps = 1e-13;
#endif
  // wound drum turns contribute to ten_length above, but are excluded from mean tension grplen
  for (int k=0; k < npnt-1; k += 2) {
    mjtNum seg[3];
    mju_sub3(seg, wpnt+3*k+3, wpnt+3*k);
    mjtNum seglen = mju_normalize3(seg);
    len += seglen;
    if (capnum > 0) {
      grplen[*cur_grp] += seglen;
    }
    int end_seg = capnum > 0 && npnt > 2 && ((!wound && k == 0) || k == npnt-2);
    mjtNum seg_tol = end_seg ? mju_max((mjtNum)mjMINVAL,
        seg_eps*(m->geom_size[3*wobj[k == 0 ? 1 : k]] +
                 mju_max(mju_norm3(wpnt+3*k), mju_norm3(wpnt+3*k+3)))) : (mjtNum)mjMINVAL;
    int valid = 1;
    // zero/degenerate length (touching or pinched circles): direction from the planar wrap
    if (seglen < seg_tol && (wbody[k] != wbody[k+1] || end_seg)) {
      int q = wound ? k-2 : k;
      if (q < 0) {
        valid = 0;
      } else {
        mjtNum u[3] = {dir[q], dir[q+1], slope};
        mju_normalize3(u);
        mju_mulMatVec3(seg, xmat, u);
      }
    }
    if (wbody[k] != wbody[k+1] && valid) {
      mjtNum* out = (capnum > 0 && Jgrp) ? Jgrp + (*cur_grp)*nnz : Jten;
      tendonSegment(m, d, i, wbody[k], wbody[k+1], wpnt+3*k, wpnt+3*k+3, seg, 1/divisor, out);
    }
    if (capnum == 0) {
      continue;
    }

    // end directions, for the bend angle at an adjacent frictional site
    if (valid && (seglen >= mjMINVAL || end_seg)) {
      if (k == 0) {
        mju_copy3(dir_in, seg);
        *has_in = 1;
      }
      if (k == npnt-2) {
        mju_copy3(dir_out, seg);
        *has_out = 1;
      }
    }

    // advance capstan bend slots across idlers (spool drum never carries capstan friction)
    if (k == npnt-2) {
      while (next_idler < n) {
        if (*cur_grp < capnum && m->wrap_capstan[adr+spool+1+next_idler] > 0) {
          (*cur_grp)++;
        }
        next_idler++;
      }
    } else if (!(wound && k == 0)) {
      while (next_idler < n && !active[next_idler]) {
        if (*cur_grp < capnum && m->wrap_capstan[adr+spool+1+next_idler] > 0) {
          (*cur_grp)++;
        }
        next_idler++;
      }
      if (next_idler < n) {
        int idx = next_idler++;
        mjtNum half_arc = (radius[idx] / 2) * mju_abs(angle[idx]) * sec;
        grplen[*cur_grp] += half_arc;
        if (*cur_grp < capnum && m->wrap_capstan[adr+spool+1+idx] > 0) {
          d->cap_beta[capadr + *cur_grp] =
              m->wrap_capstan[adr+spool+1+idx] * mju_abs(angle[idx]) / sec;
          (*cur_grp)++;
        }
        grplen[*cur_grp] += half_arc;
      }
    }
  }
  d->ten_length[i] += len / divisor;

  // assign to wrap, except the last site
  mju_copy(d->wrap_xpos+3*wrapcount, wpnt, 3*(npnt-1));
  for (int k=0; k < npnt-1; k++) {
    d->wrap_obj[wrapcount+k] = wobj[k];
  }

  mj_freeStack(d);
  return npnt-1;
}


// compute one spatial tendon length, wrap points, and Jacobian; returns updated wrapcount
// (specialize has_cap=0 vs 1 so non-capstan tendons eliminate capstan state and branches)
static mjALWAYS_INLINE int tendonSpatialImpl(const mjModel* m, mjData* d, int i, int adr,
                                             int tendon_num, int wrapcount, int has_cap) {
  int capnum = has_cap ? m->tendon_capnum[i] : 0;
  int capadr = has_cap ? m->tendon_capadr[i] : 0;
  int nnz = m->ten_J_rownnz[i];
  mjtNum* Jgrp = NULL;
  mjtNum* grplen = NULL;
  if (capnum > 0) {
    // per-tendon scratch, freed after the slip Jacobians
    mj_markStack(d);
    if (nnz > 0) {
      Jgrp = mjSTACKALLOC(d, (capnum+1)*nnz, mjtNum);
      mju_zero(Jgrp, (capnum+1)*nnz);
    }
    grplen = mjSTACKALLOC(d, capnum+1, mjtNum);
    mju_zero(grplen, capnum+1);
  }

  mjtNum prev_dir[3] = {0, 0, 0};
  int has_prev_dir = 0, cur_grp = 0;
  mjtNum divisor = 1;
  mjtNum inv_div = 1;
  int wraptype, j = 0;
  while (j < tendon_num-1) {
    // get 1st and 2nd object
    int type0 = m->wrap_type[adr+j+0];
    int type1 = m->wrap_type[adr+j+1];
    int id0 = m->wrap_objid[adr+j+0];
    int id1 = m->wrap_objid[adr+j+1];

    // pulley
    if (type0 == mjWRAP_PULLEY || type1 == mjWRAP_PULLEY) {
      // get divisor, insert obj=-2
      if (type0 == mjWRAP_PULLEY) {
        divisor = m->wrap_prm[adr+j];
        inv_div = 1 / divisor;
        mju_zero3(d->wrap_xpos+wrapcount*3);
        d->wrap_obj[wrapcount] = -2;
        d->ten_wrapnum[i]++;
        wrapcount++;
      }

      // move to next
      j++;
      continue;
    }

    // check if this interior site starts a new capstan tension group
    int bend_here = (j > 0 && cur_grp < capnum && m->wrap_capstan[adr+j] > 0);
    int site_cap = -1;
    if (bend_here) {
      site_cap = cur_grp;
      cur_grp++;
    }
    mjtNum dir_in[3], dir_out[3];
    int has_in = 0, has_out = 0;

    // spool or chain of consecutive geoms: process site-[spool]-geom-...-geom-site
    if (type1 == mjWRAP_SPOOL || (isGeomWrap(type1) && isGeomWrap(m->wrap_type[adr+j+2]))) {
      int ngeom;
      int nchain = tendonChain(m, d, i, adr+j, wrapcount, divisor, &ngeom,
                               capadr, capnum, &cur_grp, Jgrp, grplen,
                               capnum > 0 ? dir_in : NULL, capnum > 0 ? &has_in : NULL,
                               capnum > 0 ? dir_out : NULL, capnum > 0 ? &has_out : NULL);
      if (capnum > 0) {
        if (bend_here && has_prev_dir && has_in) {
          d->cap_beta[capadr+site_cap] = m->wrap_capstan[adr+j] * unitAngle(prev_dir, dir_in);
        }
        if (has_out) {
          mju_copy3(prev_dir, dir_out);
        }
        has_prev_dir = has_out;
      }
      d->ten_wrapnum[i] += nchain;
      wrapcount += nchain;
      j += ngeom + 1;
      id1 = m->wrap_objid[adr+j];

      // assign last site before pulley or tendon end
      if (j == tendon_num-1 || m->wrap_type[adr+j+1] == mjWRAP_PULLEY) {
        mju_copy3(d->wrap_xpos+wrapcount*3, d->site_xpos+3*id1);
        d->wrap_obj[wrapcount] = -1;
        d->ten_wrapnum[i]++;
        wrapcount++;
      }
      continue;
    }

    // init sequence; assume it starts with site
    mjtNum wlen = -1;
    int wrapid = -1;
    const mjtNum* site0 = d->site_xpos + 3*id0;
    int body0 = m->site_bodyid[id0];
    mjtNum wpnt[6];
    mjtNum wrap_theta = 0;

    // second object is geom: process site-geom-site
    if (type1 == mjWRAP_SPHERE || type1 == mjWRAP_CYLINDER) {
      // reassign, get 2nd site info
      wraptype = type1;
      wrapid = id1;
      type1 = m->wrap_type[adr+j+2];
      id1 = m->wrap_objid[adr+j+2];

      // do wrapping, possibly get 2 extra points (wlen>=0)
      int sideid = mju_round(m->wrap_prm[adr+j+1]);
      if (sideid < -1 || sideid >= m->nsite) {
        mjERROR("invalid sideid %d in wrap_prm", sideid);  // SHOULD NOT OCCUR
      }

      const mjtNum* sidepos = sideid >= 0 ? d->site_xpos+3*sideid : 0;
      if (has_cap) {
        wlen = mju_wrapGeom(wpnt, &wrap_theta, site0, d->site_xpos+3*id1,
                            d->geom_xpos+3*wrapid, d->geom_xmat+9*wrapid,
                            m->geom_size[3*wrapid], wraptype, sidepos);
      } else {
        wlen = mju_wrap(wpnt, site0, d->site_xpos+3*id1,
                        d->geom_xpos+3*wrapid, d->geom_xmat+9*wrapid,
                        m->geom_size[3*wrapid], wraptype, sidepos);
      }
    } else {
      wraptype = mjWRAP_NONE;
    }

    // complete sequence, accumulate lengths and moments (reuse norm from mju_normalize3)
    const mjtNum* site1 = d->site_xpos + 3*id1;
    int body1 = m->site_bodyid[id1];
    mju_copy3(d->wrap_xpos+wrapcount*3, site0);
    d->wrap_obj[wrapcount] = -1;
    int grp_in = cur_grp;
    int geom_bend = (capnum > 0 && wraptype != mjWRAP_NONE && cur_grp < capnum &&
                     m->wrap_capstan[adr+j+1] > 0);
    mjtNum* Jten = d->ten_J + m->ten_J_rowadr[i];
    if (wlen < 0) {
      mjtNum len = tendonSegmentAdd(m, d, i, body0, body1, site0, site1, inv_div,
                                    Jgrp ? Jgrp + grp_in*nnz : Jten,
                                    capnum > 0 ? dir_in : NULL);
      mjtNum chunk_len = divisor == 1 ? len : len / divisor;  // skip divsd on no-pulley tendons
      d->ten_length[i] += chunk_len;
      d->ten_wrapnum[i]++;
      wrapcount++;
      if (capnum > 0) {
        has_in = (len >= mjMINVAL);
        if (has_in) {
          mju_copy3(dir_out, dir_in);
        }
        has_out = has_in;
        grplen[grp_in] += chunk_len;
        if (geom_bend) {
          cur_grp++;
        }
      }
    } else {
      int bg = m->geom_bodyid[wrapid];
      int grp_out = geom_bend ? cur_grp + 1 : cur_grp;
      mjtNum len0 = tendonSegmentAdd(m, d, i, body0, bg, site0, wpnt, inv_div,
                                     Jgrp ? Jgrp + grp_in*nnz : Jten,
                                     capnum > 0 ? dir_in : NULL);
      mjtNum len1 = tendonSegmentAdd(m, d, i, bg, body1, wpnt+3, site1, inv_div,
                                     Jgrp ? Jgrp + grp_out*nnz : Jten,
                                     capnum > 0 ? dir_out : NULL);
      mjtNum sum = len0 + wlen + len1;
      mjtNum chunk_len = divisor == 1 ? sum : sum / divisor;  // skip divsd on no-pulley tendons
      d->ten_length[i] += chunk_len;
      mju_copy3(d->wrap_xpos+wrapcount*3+3, wpnt);
      mju_copy3(d->wrap_xpos+wrapcount*3+6, wpnt+3);
      d->wrap_obj[wrapcount+1] = d->wrap_obj[wrapcount+2] = wrapid;
      d->ten_wrapnum[i] += 3;
      wrapcount += 3;
      if (capnum > 0) {
        has_in = (len0 >= mjMINVAL);
        has_out = (len1 >= mjMINVAL);
        if (geom_bend) {
          mjtNum half_wlen = wlen / 2;
          grplen[grp_in] += len0 + half_wlen;
          grplen[grp_out] += half_wlen + len1;
          mjtNum theta = wrap_theta;
          if (wlen == 0) {
            // inside wrap or grazing tangent: point-bounce bend angle
            theta = (has_in && has_out) ? unitAngle(dir_in, dir_out) : 0;
          }
          d->cap_beta[capadr+grp_in] = m->wrap_capstan[adr+j+1] * theta;
          cur_grp++;
        } else {
          grplen[grp_in] += chunk_len;
        }
      }
    }
    if (capnum > 0) {
      if (bend_here && has_prev_dir && has_in) {
        d->cap_beta[capadr+site_cap] = m->wrap_capstan[adr+j] * unitAngle(prev_dir, dir_in);
      }
      if (has_out) {
        mju_copy3(prev_dir, dir_out);
      }
      has_prev_dir = has_out;
    }

    // advance
    j += (wraptype != mjWRAP_NONE ? 2 : 1);

    // assign last site before pulley or tendon end
    if (j == tendon_num-1 || m->wrap_type[adr+j+1] == mjWRAP_PULLEY) {
      mju_copy3(d->wrap_xpos+wrapcount*3, site1);
      d->wrap_obj[wrapcount] = -1;
      d->ten_wrapnum[i]++;
      wrapcount++;
    }
  }

  // finalize capstan reference weights and bend slip Jacobians
  if (capnum > 0) {
    int ngrp = capnum + 1;
    mjtNum* wgrp = mjSTACKALLOC(d, ngrp, mjtNum);
    mju_zero(wgrp, ngrp);
    switch ((mjtTendonRef) m->tendon_tensionref[i]) {
    case mjTENREF_FIRST:
      wgrp[0] = 1;
      break;
    case mjTENREF_LAST:
      wgrp[capnum] = 1;
      break;
    case mjTENREF_MEAN:
    default: {
      mjtNum ltot = 0;
      for (int g=0; g < ngrp; g++) {
        ltot += grplen[g];
      }
      if (ltot > mjMINVAL) {
        for (int g=0; g < ngrp; g++) {
          wgrp[g] = grplen[g] / ltot;
        }
      } else {
        for (int g=0; g < ngrp; g++) {
          wgrp[g] = 1 / (mjtNum)ngrp;
        }
      }
      break;
    }
    }

    // suffix-sum Jgrp in place: row b+1 becomes sum_{g>b} Jgrp[g], Jten becomes sum_g Jgrp[g]
    mjtNum* Jten = d->ten_J + m->ten_J_rowadr[i];
    if (nnz > 0) {
      for (int b=capnum-1; b >= 1; b--) {
        mju_addTo(Jgrp + b*nnz, Jgrp + (b+1)*nnz, nnz);
      }
      for (int k=0; k < nnz; k++) {
        Jten[k] = Jgrp[k] + Jgrp[nnz + k];
      }
    }

    // backward pass: tail weights and slip Jacobians J_slip[b] = W_tail[b]*J - sum_{g>b} Jgrp[g]
    mjtNum W_tail = 0;
    int slipadr = m->tendon_slipadr[i];
    for (int b=capnum-1; b >= 0; b--) {
      W_tail += wgrp[b+1];
      d->cap_weight[capadr+b] = W_tail;
      if (nnz > 0) {
        const mjtNum* Jtail = Jgrp + (b+1)*nnz;
        mjtNum* Jslip = d->ten_Jslip + slipadr + b*nnz;
        for (int k=0; k < nnz; k++) {
          Jslip[k] = W_tail*Jten[k] - Jtail[k];
        }
      }
    }

    mj_freeStack(d);
  }
  return wrapcount;
}


// out-of-line capstan specialization keeps cold capstan code outside mj_tendon's hot loop
static mjNOINLINE int tendonSpatialCap(const mjModel* m, mjData* d, int i, int adr, int tendon_num,
                                       int wrapcount) {
  return tendonSpatialImpl(m, d, i, adr, tendon_num, wrapcount, /*has_cap=*/1);
}


// compute tendon lengths and moments
void mj_tendon(const mjModel* m, mjData* d) {
  int nten = m->ntendon;
  const int *rownnz = m->ten_J_rownnz, *rowadr = m->ten_J_rowadr, *colind = m->ten_J_colind;
  mjtNum *L = d->ten_length, *J = d->ten_J;

  if (!nten) {
    return;
  }

  // clear results
  mju_zero(L, nten);

  // clear Jacobian and capstan arrays
  mju_zero(J, m->nJten);
  if (m->ncap > 0) {
    if (m->nJtenslip > 0) {
      mju_zero(d->ten_Jslip, m->nJtenslip);
    }
    mju_zero(d->cap_beta, m->ncap);
    mju_zero(d->cap_weight, m->ncap);
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  // loop over tendons
  int wrapcount = 0;
  for (int i=0; i < nten; i++) {
    // skip sleeping tendon
    if (sleep_filter && mj_tendonSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    // initialize tendon path
    int adr = m->tendon_adr[i];
    d->ten_wrapadr[i] = wrapcount;
    d->ten_wrapnum[i] = 0;
    int tendon_num = m->tendon_num[i];

    // process fixed tendon
    if (m->tendon_type[i] == mjTENDON_FIXED) {
      // process all defined joints
      for (int j=0; j < tendon_num; j++) {
        // get joint id
        int k = m->wrap_objid[adr+j];

        // add to length
        L[i] += m->wrap_prm[adr+j] * d->qpos[m->jnt_qposadr[k]];

        mjtNum coef = 1;
        int dofadr = m->jnt_dofadr[k];
        mju_combineSparseInc(J + rowadr[i], &coef, m->nv, 1, m->wrap_prm[adr+j],
                             rownnz[i], 1, colind + rowadr[i], &dofadr);
      }

      continue;
    }

    // process spatial tendon
    if (m->tendon_capnum[i] > 0) {
      wrapcount = tendonSpatialCap(m, d, i, adr, tendon_num, wrapcount);
    } else {
      wrapcount = tendonSpatialImpl(m, d, i, adr, tendon_num, wrapcount, /*has_cap=*/0);
    }
  }
}


// lowest common ancestral dof of two bodies, or -1 if none
static int commonDofAncestor(const mjModel* m, int body0, int body1) {
  int b0 = m->body_weldid[body0];
  int b1 = m->body_weldid[body1];
  int da0 = m->body_dofnum[b0] ? m->body_dofadr[b0] + m->body_dofnum[b0] - 1 : -1;
  int da1 = m->body_dofnum[b1] ? m->body_dofadr[b1] + m->body_dofnum[b1] - 1 : -1;
  while (da0 != da1) {
    if (da0 > da1) {
      da0 = m->dof_parentid[da0];
    } else {
      da1 = m->dof_parentid[da1];
    }
  }
  return da0;
}


// return dot product of tendon Jacobian time derivative with vector
mjtNum mj_tendonDot(const mjModel* m, mjData* d, int id, const mjtNum* vec) {
  int nv = m->nv;
  mjtNum res = 0;

  // tendon id is invalid: return
  if (id < 0 || id >= m->ntendon) {
    return 0;
  }

  // fixed tendon has zero Jdot: return
  if (m->tendon_type[id] == mjTENDON_FIXED) {
    return 0;
  }

  // allocate stack arrays
  mj_markStack(d);
  int issparse = mj_isSparse(m);
  int* chain = issparse ? mjSTACKALLOC(d, nv, int) : NULL;
  mjtNum* jac1 = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* jac2 = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* jacdif = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* tmp = mjSTACKALLOC(d, nv, mjtNum);

  // process spatial tendon
  mjtNum divisor = 1;
  int wraptype, j = 0;
  int adr = m->tendon_adr[id];
  int num = m->tendon_num[id];
  while (j < num-1) {
    // get 1st and 2nd object
    int type0 = m->wrap_type[adr+j+0];
    int type1 = m->wrap_type[adr+j+1];
    int id0 = m->wrap_objid[adr+j+0];
    int id1 = m->wrap_objid[adr+j+1];

    // pulley
    if (type0 == mjWRAP_PULLEY || type1 == mjWRAP_PULLEY) {
      // get divisor
      if (type0 == mjWRAP_PULLEY) {
        divisor = m->wrap_prm[adr+j];
      }

      // move to next
      j++;
      continue;
    }

    // init sequence; assume it starts with site
    mjtNum wpnt[6];
    mju_copy3(wpnt, d->site_xpos+3*id0);
    mjtNum vel[6];
    mj_objectVelocity(m, d, mjOBJ_SITE, id0, vel, /*flg_local=*/0);
    mjtNum wvel[6] = {vel[3], vel[4], vel[5], 0, 0, 0};
    int wbody[2];
    wbody[0] = m->site_bodyid[id0];

    // second object is geom: process site-geom-site
    if (isGeomWrap(type1) || type1 == mjWRAP_SPOOL) {
      // TODO(tassa) support geom wrapping (requires derivatives of mju_wrap)
      mjERROR("geom wrapping not supported");
    } else {
      wraptype = mjWRAP_NONE;
    }

    // complete sequence
    wbody[1] = m->site_bodyid[id1];
    mju_copy3(wpnt+3, d->site_xpos+3*id1);
    mj_objectVelocity(m, d, mjOBJ_SITE, id1, vel, /*flg_local=*/0);
    mju_copy3(wvel+3, vel+3);

    // accumulate moments if consecutive points are in different bodies
    if (wbody[0] != wbody[1]) {
      // dpnt = 3D position difference, normalize
      mjtNum dpnt[3];
      mju_sub3(dpnt, wpnt+3, wpnt);
      mjtNum norm = mju_normalize3(dpnt);

      // dvel = d / dt (dpnt)
      mjtNum dvel[3];
      mju_sub3(dvel, wvel+3, wvel);
      mjtNum dot = mju_dot3(dpnt, dvel);
      mju_addToScl3(dvel, dpnt, -dot);
      mju_scl3(dvel, dvel, norm > mjMINVAL ? 1/norm : 0);

      // sparse
      if (issparse) {
        // construct merged chain (shared ancestor dofs cancel in J and Jdot)
        int NV = mj_mergeChain(m, chain, wbody[0], wbody[1], /*flg_skipcommon=*/1);

        if (NV) {
          // get endpoint JacobianDots, subtract
          mj_jacDotSparse(m, d, jac1, 0, wpnt, wbody[0], NV, chain, /*flg_skipcommon=*/1);
          mj_jacDotSparse(m, d, jac2, 0, wpnt+3, wbody[1], NV, chain, /*flg_skipcommon=*/1);
          mju_sub(jacdif, jac2, jac1, 3*NV);

          // chain rule, first term: Jdot += d/dt(jac2 - jac1) * dpnt
          mju_mulMatTVec(tmp, jacdif, dpnt, 3, NV);

          for (int k=0; k < NV; k++) {
            res += (tmp[k] / divisor) * vec[chain[k]];
          }

          // get endpoint Jacobians, subtract
          mj_jacSparse(m, d, jac1, 0, wpnt, wbody[0], NV, chain, /*flg_skipcommon=*/1);
          mj_jacSparse(m, d, jac2, 0, wpnt+3, wbody[1], NV, chain, /*flg_skipcommon=*/1);
          mju_sub(jacdif, jac2, jac1, 3*NV);

          // chain rule, second term: Jdot += (jac2 - jac1) * d/dt(dpnt)
          mju_mulMatTVec(tmp, jacdif, dvel, 3, NV);

          for (int k=0; k < NV; k++) {
            res += (tmp[k] / divisor) * vec[chain[k]];
          }
        }
      }

      // dense
      else {
        // get endpoint JacobianDots, subtract
        mj_jacDot(m, d, jac1, 0, wpnt, wbody[0]);
        mj_jacDot(m, d, jac2, 0, wpnt+3, wbody[1]);
        mju_sub(jacdif, jac2, jac1, 3*nv);

        // chain rule, first term: Jdot += d/dt(jac2 - jac1) * dpnt
        mju_mulMatTVec(tmp, jacdif, dpnt, 3, nv);

        // zero shared ancestor dofs when dvel is zeroed (no second-term cancellation)
        if (norm <= mjMINVAL) {
          int da = commonDofAncestor(m, wbody[0], wbody[1]);
          while (da >= 0) {
            tmp[da] = 0;
            da = m->dof_parentid[da];
          }
        }

        res += mju_dot(tmp, vec, nv) / divisor;

        // get endpoint Jacobians, subtract
        mj_jac(m, d, jac1, 0, wpnt, wbody[0]);
        mj_jac(m, d, jac2, 0, wpnt+3, wbody[1]);
        mju_sub(jacdif, jac2, jac1, 3*nv);

        // chain rule, second term: Jdot += (jac2 - jac1) * d/dt(dpnt)
        mju_mulMatTVec(tmp, jacdif, dvel, 3, nv);

        res += mju_dot(tmp, vec, nv) / divisor;
      }
    }

    // advance
    j += (wraptype != mjWRAP_NONE ? 2 : 1);
  }

  mj_freeStack(d);
  return res;
}


// compress nonzero entries of a dense actuator moment row into sparse arrays, scaling by scale;
// only consider the n dofs in chain, or the first n dofs if chain is NULL: other entries are 0,
// or NaN in a diverged state, and either have no space in nJmom or belong to unrelated trees
static int compressMomentRow(mjtNum* moment, int* colind, const mjtNum* row, const int* chain,
                             int n, mjtNum scale) {
  int nnz = 0;
  for (int k=0; k < n; k++) {
    int j = chain ? chain[k] : k;
    if (row[j]) {
      moment[nnz] = row[j] * scale;
      colind[nnz] = j;
      nnz++;
    }
  }
  return nnz;
}


// compute actuator/transmission lengths and moments
void mj_transmission(const mjModel* m, mjData* d) {
  int nv = m->nv, nactuator = m->nactuator;

  // nothing to do
  if (!nactuator) {
    return;
  }

  // outputs
  mjtNum* length = d->actuator_length;
  mjtNum* moment = d->actuator_moment;
  int* rownnz = d->moment_rownnz;
  int* rowadr = d->moment_rowadr;
  int* colind = d->moment_colind;

  // allocate Jacobians
  mj_markStack(d);
  mjtNum* jac  = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* jacA = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* jacS = mjSTACKALLOC(d, 3*nv, mjtNum);

  // define stack variables required for body transmission, don't allocate
  int issparse = mj_isSparse(m);
  int body_alloc = 0;
  mjtNum *efc_force = NULL, *moment_exclude = NULL;
  mjtNum *jacdifp = NULL, *jac1p = NULL, *jac2p = NULL;
  int* chain = NULL;

  // define stack variables required for site transmission, don't allocate
  mjtNum *jacref = NULL, *moment_row = NULL;
  int* moment_chain = NULL;

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < nv;

  // compute lengths and moments
  for (int i=0; i < nactuator; i++) {
    // address of the actuator's output block (1 row except mjTRN_SO3, which has 3)
    int out = m->actuator_outadr[i];
    rowadr[out] = out == 0 ? 0 : rowadr[out-1] + rownnz[out-1];
    int adr = rowadr[out];

    // skip sleeping actuator: zero all rows of its output block
    if (sleep_filter && mj_actuatorSleepState(m, d, i) == mjS_ASLEEP) {
      rownnz[out] = 0;
      for (int k=1; k < m->actuator_outnum[i]; k++) {
        rowadr[out+k] = adr;
        rownnz[out+k] = 0;
      }
      continue;
    }

    // extract info
    int id = m->actuator_trnid[2*i];
    mjtNum* gear = m->actuator_gear+6*out;

    // process according to transmission type
    switch ((mjtTrn) m->actuator_trntype[i]) {
    case mjTRN_JOINT:                   // joint
    case mjTRN_JOINTINPARENT:           // joint, force in parent frame
      // slide and hinge joint: scalar gear
      if (m->jnt_type[id] == mjJNT_SLIDE || m->jnt_type[id] == mjJNT_HINGE) {
        // sparsity
        rownnz[out] = 1;
        colind[adr] = m->jnt_dofadr[id];

        length[out] = d->qpos[m->jnt_qposadr[id]]*gear[0];
        moment[adr] = gear[0];
      }

      // ball joint: 3D wrench gear
      else if (m->jnt_type[id] == mjJNT_BALL) {
        // axis: expmap representation of quaternion
        mjtNum axis[3], quat[4];
        mju_copy4(quat, d->qpos+m->jnt_qposadr[id]);
        mju_normalize4(quat);
        mju_quat2Vel(axis, quat, 1);

        // gearAxis: rotate to parent frame if necessary
        mjtNum gearAxis[3];
        if (m->actuator_trntype[i] == mjTRN_JOINT) {
          mju_copy3(gearAxis, gear);
        } else {
          mju_negQuat(quat, quat);
          mju_rotVecQuat(gearAxis, gear, quat);
        }

        // length: axis*gearAxis
        length[out] = mju_dot3(axis, gearAxis);

        // dof start address
        int jnt_dofadr = m->jnt_dofadr[id];

        // sparsity
        for (int j = 0; j < 3; j++) {
          colind[adr+j] = jnt_dofadr + j;
        }
        rownnz[out] = 3;

        // moment: gearAxis
        mju_copy3(moment+adr, gearAxis);
      }

      // free joint: 6D wrench gear
      else {
        // cannot compute meaningful length, set to 0
        length[out] = 0;

        // gearAxis: rotate to world frame if necessary
        mjtNum gearAxis[3];
        if (m->actuator_trntype[i] == mjTRN_JOINT) {
          mju_copy3(gearAxis, gear+3);
        } else {
          mjtNum quat[4];
          mju_copy4(quat, d->qpos+m->jnt_qposadr[id]+3);
          mju_normalize4(quat);
          mju_negQuat(quat, quat);
          mju_rotVecQuat(gearAxis, gear+3, quat);
        }

        // dof start address
        int jnt_dofadr = m->jnt_dofadr[id];

        // sparsity
        for (int j = 0; j < 6; j++) {
          colind[adr+j] = jnt_dofadr + j;
        }
        rownnz[out] = 6;

        // moment: gear(tran), gearAxis
        mju_copy3(moment+adr, gear);
        mju_copy3(moment+adr+3, gearAxis);
      }
      break;

    case mjTRN_SLIDERCRANK:             // slider-crank
      {
        // get data
        int idslider = m->actuator_trnid[2*i+1];
        mjtNum rod = m->actuator_cranklength[i];
        mjtNum axis[3] = {d->site_xmat[9*idslider+2],
                          d->site_xmat[9*idslider+5],
                          d->site_xmat[9*idslider+8]};
        mjtNum vec[3];
        mju_sub3(vec, d->site_xpos+3*id, d->site_xpos+3*idslider);

        // compute length and determinant
        //  length = a'*v - sqrt(det);  det = (a'*v)^2 + r^2 - v'*v
        mjtNum av = mju_dot3(vec, axis);
        mjtNum sdet, det = av*av + rod*rod - mju_dot3(vec, vec);
        int ok = 1;
        if (det <= 0) {
          ok = 0;
          sdet = 0;
          length[out] = av;
        } else {
          sdet = mju_sqrt(det);
          length[out] = av - sdet;
        }

        // compute derivatives of length w.r.t. vec and axis
        mjtNum dlda[3], dldv[3];
        if (ok) {
          mju_scl3(dldv, axis, 1-av/sdet);
          mju_scl3(dlda, vec, 1/sdet);        // use dlda as temp
          mju_addTo3(dldv, dlda);

          mju_scl3(dlda, vec, 1-av/sdet);
        } else {
          mju_copy3(dlda, vec);
          mju_copy3(dldv, axis);
        }

        // get Jacobians of axis(jacA) and vec(jac)
        mj_jacPointAxis(m, d, jacS, jacA, d->site_xpos+3*idslider,
                        axis, m->site_bodyid[idslider]);
        mj_jacSite(m, d, jac, 0, id);
        mju_subFrom(jac, jacS, 3*nv);

        if (!moment_row) {
          moment_row = mjSTACKALLOC(d, nv, mjtNum);
        }

        // clear moment
        mju_zero(moment_row, nv);

        // apply chain rule
        for (int j=0; j < nv; j++) {
          for (int k=0; k < 3; k++) {
            moment_row[j] += dlda[k]*jacA[k*nv+j] + dldv[k]*jac[k*nv+j];
          }
        }

        // scale by gear ratio
        length[out] *= gear[0];

        // sparsity (compress), over the dofs of both sites
        if (!moment_chain) moment_chain = mjSTACKALLOC(d, nv, int);
        int nchain = mj_mergeChain(m, moment_chain, m->site_bodyid[id], m->site_bodyid[idslider],
                                   /*flg_skipcommon=*/0);
        rownnz[out] = compressMomentRow(moment+adr, colind+adr, moment_row, moment_chain, nchain,
                                        gear[0]);
      }
      break;

    case mjTRN_TENDON:                  // tendon
      length[out] = d->ten_length[id]*gear[0];

      // moment
      {
        int ten_J_rownnz = m->ten_J_rownnz[id];
        int ten_J_rowadr = m->ten_J_rowadr[id];
        rownnz[out] = ten_J_rownnz;
        if (ten_J_rownnz) {
          mju_copyInt(colind + adr, m->ten_J_colind + ten_J_rowadr, ten_J_rownnz);
          mju_scl(moment + adr, d->ten_J + ten_J_rowadr, gear[0], ten_J_rownnz);
        }
      }
      break;

    case mjTRN_SO3:                     // relative orientation: 3 lengths, 3 moment rows
      // ball joint: lengths = expmap of the joint quaternion, rows = identity at the joint dofs
      if (m->actuator_trnid[2*i+1] == -1) {
        mjtNum axis[3], quat[4];
        mju_copy4(quat, d->qpos+m->jnt_qposadr[id]);
        mju_normalize4(quat);
        mju_quat2Vel(axis, quat, 1);
        for (int k=0; k < 3; k++) {
          int outk = out + k;
          rowadr[outk] = k == 0 ? adr : rowadr[outk-1] + rownnz[outk-1];
          length[outk] = axis[k];
          rownnz[outk] = 1;
          colind[rowadr[outk]] = m->jnt_dofadr[id] + k;
          moment[rowadr[outk]] = 1;
        }
      }

      // site+refsite: lengths = relative expmap, rows = relative rotational Jacobian
      else {
        int refid = m->actuator_trnid[2*i+1];
        if (!jacref) jacref = mjSTACKALLOC(d, 3*nv, mjtNum);
        if (!moment_row) moment_row = mjSTACKALLOC(d, nv, mjtNum);

        // relative rotation as expmap in the refsite frame
        mjtNum vec[3];
        mju_subQuat(vec, d->site_xquat+4*id, d->site_xquat+4*refid);

        // relative rotational Jacobian in global frame
        mj_jacSite(m, d, NULL, jacS, id);
        mj_jacSite(m, d, NULL, jacref, refid);
        mju_subFrom(jacS, jacref, 3*nv);

        // dofs which move the site relative to the reference site
        if (!moment_chain) moment_chain = mjSTACKALLOC(d, nv, int);
        int nchain = mj_mergeChain(m, moment_chain, m->site_bodyid[id], m->site_bodyid[refid],
                                   /*flg_skipcommon=*/1);

        // row k: site axis k in global frame, projected on the relative Jacobian; torque and
        // velocity components are in the site frame, matching the ball branch's child frame
        // (the expmap length components are frame-invariant: exp fixes its own axis)
        for (int k=0; k < 3; k++) {
          int outk = out + k;
          rowadr[outk] = k == 0 ? adr : rowadr[outk-1] + rownnz[outk-1];
          length[outk] = vec[k];

          mjtNum wrench[3] = {d->site_xmat[9*id+k], d->site_xmat[9*id+k+3],
                              d->site_xmat[9*id+k+6]};
          mju_mulMatTVec(moment_row, jacS, wrench, 3, nv);

          // sparsity (compress)
          rownnz[outk] = compressMomentRow(moment+rowadr[outk], colind+rowadr[outk],
                                           moment_row, moment_chain, nchain, 1);
        }
      }
      break;

    case mjTRN_SITE:                    // site
      // get site translation (jac) and rotation (jacS) Jacobians in global frame
      mj_jacSite(m, d, jac, jacS, id);

      // clear length
      length[out] = 0;

      if (!moment_row) moment_row = mjSTACKALLOC(d, nv, mjtNum);

      // reference site undefined
      if (m->actuator_trnid[2*i+1] == -1) {
        // wrench: gear expressed in global frame
        mjtNum wrench[6];
        mji_mulMatVec3(wrench, d->site_xmat+9*id, gear);      // translation
        mji_mulMatVec3(wrench+3, d->site_xmat+9*id, gear+3);  // rotation

        // moment: global Jacobian projected on wrench
        mju_mulMatTVec(moment_row, jac, wrench, 3, nv);       // translation
        mju_mulMatTVec(jac, jacS, wrench+3, 3, nv);           // rotation
        mju_addTo(moment_row, jac, nv);                       // add the two
      }

      // reference site defined
      else {
        int refid = m->actuator_trnid[2*i+1];
        if (!jacref) jacref = mjSTACKALLOC(d, 3*nv, mjtNum);

        // clear moment
        mju_zero(moment_row, nv);

        // translational transmission
        if (!mju_isZero(gear, 3)) {
          // vec: site position in reference site frame
          mjtNum vec[3];
          mju_sub3(vec, d->site_xpos+3*id, d->site_xpos+3*refid);
          mju_mulMatTVec3(vec, d->site_xmat+9*refid, vec);

          // length: dot product with gear
          length[out] += mju_dot3(vec, gear);

          // jacref: global Jacobian of reference site
          mj_jacSite(m, d, jacref, NULL, refid);

          // subtract jacref from jac
          mju_subFrom(jac, jacref, 3*nv);

          // wrench: translational gear expressed in global frame
          mjtNum wrench[3];
          mji_mulMatVec3(wrench, d->site_xmat+9*refid, gear);

          // moment: global Jacobian projected on wrench
          mju_mulMatTVec(moment_row, jac, wrench, 3, nv);
        }

        // rotational transmission
        if (!mju_isZero(gear+3, 3)) {
          // convert difference to expmap (axis-angle)
          mjtNum vec[3];
          mju_subQuat(vec, d->site_xquat+4*id, d->site_xquat+4*refid);

          // add length: dot product with gear
          length[out] += mju_dot3(vec, gear+3);

          // jacref: global rotational Jacobian of reference site
          mj_jacSite(m, d, NULL, jacref, refid);

          // subtract jacref from jacS
          mju_subFrom(jacS, jacref, 3*nv);

          // wrench: rotational gear expressed in global frame
          mjtNum wrench[3];
          mji_mulMatVec3(wrench, d->site_xmat+9*refid, gear+3);

          // global Jacobian projected on wrench, add to moment
          // reuse jac as temporary storage
          mju_mulMatTVec(jac, jacS, wrench, 3, nv);
          mju_addTo(moment_row, jac, nv);
        }
      }

      // sparsity (compress), over the dofs which move the site relative to the reference site
      {
        int refid = m->actuator_trnid[2*i+1];
        int refbody = refid >= 0 ? m->site_bodyid[refid] : 0;
        if (!moment_chain) moment_chain = mjSTACKALLOC(d, nv, int);
        int nchain = mj_mergeChain(m, moment_chain, m->site_bodyid[id], refbody,
                                   /*flg_skipcommon=*/1);
        rownnz[out] = compressMomentRow(moment+adr, colind+adr, moment_row,
                                        moment_chain, nchain, 1);
      }

      break;

    case mjTRN_BODY:                  // body (adhesive contacts)
      // cannot compute meaningful length, set to 0
      length[out] = 0;

      // clear moment
      if (!moment_row) moment_row = mjSTACKALLOC(d, nv, mjtNum);
      mju_zero(moment_row, nv);

      // moment is average of all contact normal Jacobians
      {
        // allocate stack variables for the first mjTRN_BODY
        if (!body_alloc) {
          body_alloc = 1;
          efc_force = mjSTACKALLOC(d, d->nefc, mjtNum);
          moment_exclude = mjSTACKALLOC(d, nv, mjtNum);
          jacdifp = mjSTACKALLOC(d, 3*nv, mjtNum);
          jac1p = mjSTACKALLOC(d, 3*nv, mjtNum);
          jac2p = mjSTACKALLOC(d, 3*nv, mjtNum);
          chain = issparse ? mjSTACKALLOC(d, nv, int) : NULL;
        }

        // clear efc_force and moment_exclude
        if (d->nefc) {
          mju_zero(efc_force, d->nefc);
        }
        mju_zero(moment_exclude, nv);

        // count all relevant contacts, accumulate Jacobians
        int counter = 0, ncon = d->ncon;
        for (int j=0; j < ncon; j++) {
          const mjContact* con = d->contact+j;

          // get geom ids
          int g1 = con->geom[0];
          int g2 = con->geom[1];

          // contact involving flex, continue
          if (g1 < 0 || g2 < 0) {
            continue;
          }

          // get body ids
          int b1 = m->geom_bodyid[g1];
          int b2 = m->geom_bodyid[g2];

          // irrelevant contact, continue
          if (b1 != id && b2 != id) {
            continue;
          }

          // mark contact normals in efc_force
          if (!con->exclude) {
            if (con->efc_address < 0) {
              continue;
            }
            counter++;

            // condim 1 or elliptic cones: normal is in the first row
            if (con->dim == 1 || m->opt.cone == mjCONE_ELLIPTIC) {
              efc_force[con->efc_address] = 1;
            }

            // pyramidal cones: average all pyramid directions
            else {
              int npyramid = con->dim-1;  // number of frictional directions
              for (int k=0; k < 2*npyramid; k++) {
                efc_force[con->efc_address+k] = 0.5/npyramid;
              }
            }
          }

          // excluded contact in gap: get sparse or dense Jacobian, accumulate
          else if (con->exclude == 1) {
            counter++;

            // get Jacobian difference
            int NV = mj_jacDifPair(m, d, chain, b1, b2, con->pos, con->pos,
                                   jac1p, jac2p, jacdifp, NULL, NULL, NULL, issparse,
                                   /*flg_skipcommon=*/0);

            // project Jacobian along the normal of the contact frame
            mju_mulMatMat(jac, con->frame, jacdifp, 1, 3, NV);

            // accumulate in moment_exclude
            if (issparse) {
              for (int k=0; k < NV; k++) {
                moment_exclude[chain[k]] += jac[k];
              }
            } else {
              mju_addTo(moment_exclude, jac, nv);
            }
          }
        }

        // moment is average over contact normal Jacobians, make negative for adhesion
        if (counter) {
          // accumulate active contact Jacobians into moment
          mj_mulJacTVec(m, d, moment_row, efc_force);

          // add Jacobians from excluded contacts
          mju_addTo(moment_row, moment_exclude, nv);

          // normalize by total contacts, flip sign
          mju_scl(moment_row, moment_row, -1.0/counter, nv);
        }
      }

      // sparsity (compress)
      rownnz[out] = compressMomentRow(moment+adr, colind+adr, moment_row, NULL, nv, 1);

      break;

    default:
      mjERROR("unknown transmission type %d", m->actuator_trntype[i]);  // SHOULD NOT OCCUR
    }
  }

  mj_freeStack(d);
}


//-------------------------- inertia ---------------------------------------------------------------

// add tendon armature to M
static void mj_tendonArmature(const mjModel* m, mjData* d) {
  int nv = m->nv, ntendon = m->ntendon;
  const int* M_rownnz = m->M_rownnz;
  const int* M_rowadr = m->M_rowadr;
  const int* M_colind = m->M_colind;

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < nv;

  for (int k=0; k < ntendon; k++) {
    // skip sleeping tendon
    if (sleep_filter && mj_tendonSleepState(m, d, k) == mjS_ASLEEP) {
      continue;
    }

    mjtNum armature = m->tendon_armature[k] + mj_actuatorArmature(m, mjOBJ_TENDON, k);
    if (!armature) {
      continue;
    }

    // get sparse info for tendon k
    int J_rowadr = m->ten_J_rowadr[k];
    int J_rownnz = m->ten_J_rownnz[k];
    const int* J_colind = m->ten_J_colind + J_rowadr;
    const mjtNum* ten_J = d->ten_J + J_rowadr;

    // M += armature * ten_J' * ten_J
    for (int j=0; j < J_rownnz; j++) {
      mjtNum ten_J_i = ten_J[j];
      if (!ten_J_i) {
        continue;
      }

      // M[i,:] += armature * ten_J[i] * ten_J
      int i = J_colind[j];
      // TODO: wake trees coupled by two-tree armature tendons in mj_wakeTendon
      if (sleep_filter && mj_dofSleepState(m, d, i) == mjS_ASLEEP) {
        continue;
      }
      int M_adr = M_rowadr[i];
      mju_addToSclSparseInc(d->M + M_adr, ten_J,
                            M_rownnz[i], M_colind + M_adr,
                            J_rownnz, J_colind, armature * ten_J_i);
    }
  }
}


// composite rigid body inertia algorithm
void mj_crb(const mjModel* m, mjData* d) {
  // outputs
  mjtNum* crb = d->crb;
  mjtNum* M   = d->M;

  // inputs
  const mjtNum* cinert        = d->cinert;
  const mjtNum* cdof          = d->cdof;
  const mjtNum* dof_M0        = m->dof_M0;
  const mjtNum* dof_armature  = m->dof_armature;
  const int* body_awake_ind   = d->body_awake_ind;
  const int* parent_awake_ind = d->parent_awake_ind;
  const int* dof_awake_ind    = d->dof_awake_ind;
  const int* rownnz           = m->M_rownnz;
  const int* rowadr           = m->M_rowadr;
  const int* body_parentid    = m->body_parentid;
  const int* dof_parentid     = m->dof_parentid;
  const int* dof_simplenum    = m->dof_simplenum;
  const int* dof_bodyid       = m->dof_bodyid;

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  int nparent = sleep_filter ? d->nparent_awake : m->nbody;
  int nv = sleep_filter ? d->nv_awake : m->nv;

  // crb = cinert
  if (!sleep_filter) {
    mju_copy(crb, cinert, 10*nbody);
  } else {
    mju_copyRows(crb, cinert, body_awake_ind, nbody, 10);
  }

  // backward pass over bodies, accumulate composite inertias
  for (int b = nparent - 1; b >= 0; b--) {
    int i = sleep_filter ? parent_awake_ind[b] : b;
    if (body_parentid[i] > 0) {
      mju_addTo(crb + 10*body_parentid[i], crb + 10*i, 10);
    }
  }

  // clear M
  if (!sleep_filter) {
    mju_zero(M, m->nC);
  } else {
    mju_zeroSparse(M, rownnz, rowadr, dof_awake_ind, nv);
  }

  // dense forward pass over dofs
  for (int v=0; v < nv; v++) {
    int i = sleep_filter ? dof_awake_ind[v] : v;

    // simple dof: fixed diagonal inertia
    int adr = rowadr[i];
    if (dof_simplenum[i]) {
      M[adr] = dof_M0[i];
      continue;
    }

    // init M(i,i) with armature inertia
    int Madr_ij = adr + rownnz[i] - 1;
    M[Madr_ij] = dof_armature[i] + mj_actuatorArmature(m, mjOBJ_JOINT, m->dof_jntid[i]);

    // precompute buf = crb_body_i * cdof_i
    mjtNum buf[6];
    mju_mulInertVec(buf, crb+10*dof_bodyid[i], cdof+6*i);

    // sparse backward pass over ancestors
    for (int j=i; j >= 0; j = dof_parentid[j]) {
      // M(i,j) += cdof_j * (crb_body_i * cdof_i)
      M[Madr_ij--] += mju_dot(cdof+6*j, buf, 6);
    }
  }
}


// make inertia matrix
void mj_makeM(const mjModel* m, mjData* d) {
  TM_START;
  mj_crb(m, d);
  mj_tendonArmature(m, d);
  TM_END(mjTIMER_POS_INERTIA);
}


// sparse L'*D*L factorization of the inertia matrix M, assumed spd
void mj_factorM(const mjModel* m, mjData* d) {
  TM_START;

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  const int* index;
  int nv;

  // no sleep filtering: copy everything
  if (!sleep_filter) {
    index = NULL;
    nv = m->nv;
    mju_copy(d->qLD, d->M, m->nC);
  }

  // sleep filtering: copy only awake dofs
  else {
    index = d->dof_awake_ind;
    nv = d->nv_awake;
    mju_copySparse(d->qLD, d->M, m->M_rownnz, m->M_rowadr, d->dof_awake_ind, d->nv_awake);
  }

  // factorize
  int clamped = mj_factorI(d->qLD, d->qLDiagInv, nv, m->M_rownnz, m->M_rowadr, m->M_colind,
                           index);

  // near-singular inertia: a pivot was clamped
  if (clamped >= 0) {
    mj_warning(d, mjWARN_INERTIA, clamped);
  }

  TM_ADD(mjTIMER_POS_INERTIA);
}


// r[0..3][0..n-1] += s[0..n-1] * f[0..3]  (n > 0, multiple of 4)
static inline void factorIAddToScl4(mjtNum* const r[4], const mjtNum* restrict s,
                                    const mjtNum f[4], int n) {
  mjtNum* restrict r0 = r[0];
  mjtNum* restrict r1 = r[1];
  mjtNum* restrict r2 = r[2];
  mjtNum* restrict r3 = r[3];
  mjtNum4 vf0 = v4_splat(f[0]);
  mjtNum4 vf1 = v4_splat(f[1]);
  mjtNum4 vf2 = v4_splat(f[2]);
  mjtNum4 vf3 = v4_splat(f[3]);

  // scalar equivalent: r[m][q] += s[q] * f[m]
  for (int q=0; q < n; q += 4) {
    mjtNum4 sv = v4_load(s + q);
    v4_store(r3 + q, v4_add(v4_load(r3 + q), v4_mul(sv, vf3)));
    v4_store(r2 + q, v4_add(v4_load(r2 + q), v4_mul(sv, vf2)));
    v4_store(r1 + q, v4_add(v4_load(r1 + q), v4_mul(sv, vf1)));
    v4_store(r0 + q, v4_add(v4_load(r0 + q), v4_mul(sv, vf0)));
  }
}


// r0[0..n-1] = (r0 + s0*f0) + s1*f1  (n > 0, multiple of 4)
static inline void factorIAddToScl1x2(mjtNum* restrict r0, const mjtNum* restrict s0,
                                      const mjtNum* restrict s1,
                                      mjtNum f0, mjtNum f1, int n) {
  mjtNum4 vf0 = v4_splat(f0);
  mjtNum4 vf1 = v4_splat(f1);

  // scalar equivalent: r0[q] = (r0[q] + s0[q] * f0) + s1[q] * f1
  for (int q=0; q < n; q += 4) {
    mjtNum4 rv = v4_add(v4_load(r0 + q), v4_mul(v4_load(s0 + q), vf0));
    v4_store(r0 + q, v4_add(rv, v4_mul(v4_load(s1 + q), vf1)));
  }
}


// r[0..3][0..n-1] = (r + s0*f0) + s1*f1  (n > 0, multiple of 4)
static inline void factorIAddToScl4x2(mjtNum* const r[4], const mjtNum* restrict s0,
                                      const mjtNum* restrict s1, const mjtNum f0[4],
                                      const mjtNum f1[4], int n) {
  mjtNum* restrict r0 = r[0];
  mjtNum* restrict r1 = r[1];
  mjtNum* restrict r2 = r[2];
  mjtNum* restrict r3 = r[3];
  mjtNum4 vf00 = v4_splat(f0[0]), vf01 = v4_splat(f0[1]);
  mjtNum4 vf02 = v4_splat(f0[2]), vf03 = v4_splat(f0[3]);
  mjtNum4 vf10 = v4_splat(f1[0]), vf11 = v4_splat(f1[1]);
  mjtNum4 vf12 = v4_splat(f1[2]), vf13 = v4_splat(f1[3]);

  // scalar equivalent: r[m][q] = (r[m][q] + s0[q] * f0[m]) + s1[q] * f1[m]
  for (int q=0; q < n; q += 4) {
    mjtNum4 v0 = v4_load(s0 + q);
    mjtNum4 v1 = v4_load(s1 + q);
    v4_store(r3 + q, v4_add(v4_add(v4_load(r3 + q), v4_mul(v0, vf03)), v4_mul(v1, vf13)));
    v4_store(r2 + q, v4_add(v4_add(v4_load(r2 + q), v4_mul(v0, vf02)), v4_mul(v1, vf12)));
    v4_store(r1 + q, v4_add(v4_add(v4_load(r1 + q), v4_mul(v0, vf01)), v4_mul(v1, vf11)));
    v4_store(r0 + q, v4_add(v4_add(v4_load(r0 + q), v4_mul(v0, vf00)), v4_mul(v1, vf10)));
  }
}


// unrolled scalar update and in-place scaling for short rows (1 <= diag <= 3)
static inline void factorIUpdateShort(mjtNum* mat, const int* rowadr, const int* colind,
                                      int start, int diag, mjtNum invD) {
  mjtNum* s = mat + start;
  const int* col = colind + start;

  if (diag == 1) {
    mjtNum s0 = s[0];
    mjtNum t0 = s0 * invD;
    mat[rowadr[col[0]]] += s0 * (-t0);
    s[0] = t0;
  } else if (diag == 2) {
    mjtNum s0 = s[0], s1 = s[1];
    mjtNum t0 = s0 * invD, t1 = s1 * invD;
    mjtNum f0 = -t0, f1 = -t1;
    mjtNum* r1 = mat + rowadr[col[1]];
    r1[0] += s0 * f1;
    r1[1] += s1 * f1;
    mat[rowadr[col[0]]] += s0 * f0;
    s[0] = t0;
    s[1] = t1;
  } else {
    mjtNum s0 = s[0], s1 = s[1], s2 = s[2];
    mjtNum t0 = s0 * invD, t1 = s1 * invD, t2 = s2 * invD;
    mjtNum f0 = -t0, f1 = -t1, f2 = -t2;
    mjtNum* r2 = mat + rowadr[col[2]];
    mjtNum* r1 = mat + rowadr[col[1]];
    r2[0] += s0 * f2;
    r2[1] += s1 * f2;
    r2[2] += s2 * f2;
    r1[0] += s0 * f1;
    r1[1] += s1 * f1;
    mat[rowadr[col[0]]] += s0 * f0;
    s[0] = t0;
    s[1] = t1;
    s[2] = t2;
  }
}


// update triangle above row k (diag >= 4) and scale L(k, 0..diag-1) in place;
// outlined so diagonal-only and short rows keep a small frame in mj_factorI
// tree-sparse invariant: ancestor i = colind[start + p] has rownnz[i] == p + 1
static mjNOINLINE void factorIUpdateRow(mjtNum* mat, const int* rowadr, const int* colind,
                                        int start, int diag, mjtNum invD) {
  mjtNum* s = mat + start;
  const int* col = colind + start;
  int b = diag & ~3;

  // top rem (0..3) ancestor rows above the 4-aligned blocks
  for (int p=diag-1; p >= b; p--) {
    mjtNum* rp = mat + rowadr[col[p]];
    mjtNum tp = s[p] * invD;
    mji_addToScl(rp, s, -tp, p + 1);
    s[p] = tp;
  }

  // remaining ancestor rows in 4-row blocks, writing scaled L(k, :) in place
  mjtNum4 v_invD = v4_splat(invD);
  for (int base=b-4; base >= 0; base -= 4) {
    mjtNum* r[4] = {
      mat + rowadr[col[base+0]],
      mat + rowadr[col[base+1]],
      mat + rowadr[col[base+2]],
      mat + rowadr[col[base+3]],
    };

    // scale 4 entries of row k and negate for rank-1 updates
    mjtNum4 sb = v4_load(s + base);
    mjtNum4 tb = v4_mul(sb, v_invD);
    mjtNum t[4];
    v4_store(t, tb);
    mjtNum f[4] = {-t[0], -t[1], -t[2], -t[3]};

    // update prefix columns 0..base-1 of the 4 ancestor rows
    if (base) {
      factorIAddToScl4(r, s, f, base);
    }

    // 4x4 lower-triangular corner at base;
    // scalar equivalent: r[3][base+q] += s[base+q] * f[3]
    mjtNum s0 = s[base+0], s1 = s[base+1], s2 = s[base+2];
    v4_store(r[3] + base, v4_add(v4_load(r[3] + base), v4_mul(sb, v4_splat(f[3]))));
    r[2][base+0] += s0 * f[2];
    r[2][base+1] += s1 * f[2];
    r[2][base+2] += s2 * f[2];
    r[1][base+0] += s0 * f[1];
    r[1][base+1] += s1 * f[1];
    r[0][base+0] += s0 * f[0];

    // update row k:  L(k, :) /= L(k, k)
    v4_store(s + base, tb);
  }
}


// fuse elimination for two consecutive chain rows (k and k-1, diag >= 5);
// return 1 if row k-1's pivot was clamped, 0 otherwise;
// outlined so diagonal-only and short rows keep a small frame in mj_factorI
static mjNOINLINE int factorIUpdateChain2(mjtNum* mat, mjtNum* diaginv,
                                          const int* rowadr, const int* colind,
                                          int k, int diag, mjtNum invD0) {
  int start0 = rowadr[k];
  int start1 = rowadr[k-1];
  int diag1 = diag - 1;
  mjtNum* s0 = mat + start0;
  mjtNum* s1 = mat + start1;
  const int* col = colind + start0;

  // eliminate row k into row k-1 first so k-1's pivot is ready
  mjtNum t_top = s0[diag1] * invD0;
  mji_addToScl(s1, s0, -t_top, diag);
  s0[diag1] = t_top;

  // clamp small or non-positive pivot of row k-1 from below
  int k1_clamped = 0;
  if (s1[diag1] < mjMINVAL) {
    s1[diag1] = mjMINVAL;
    k1_clamped = 1;
  }
  mjtNum invD1 = 1 / s1[diag1];
  if (diaginv) diaginv[k-1] = invD1;

  // top rem (0..3) shared ancestor rows above the 4-aligned blocks
  int b = diag1 & ~3;
  for (int p=diag1-1; p >= b; p--) {
    mjtNum* rp = mat + rowadr[col[p]];
    mjtNum t0 = s0[p] * invD0;
    mjtNum t1 = s1[p] * invD1;
    mjtNum f0 = -t0;
    mjtNum f1 = -t1;
    factorIAddToScl1x2(rp, s0, s1, f0, f1, b);
    for (int q=b; q <= p; q++) {
      rp[q] = (rp[q] + s0[q] * f0) + s1[q] * f1;
    }
    s0[p] = t0;
    s1[p] = t1;
  }

  // remaining shared ancestor rows in 4-row blocks, row k then row k-1
  mjtNum4 v_invD0 = v4_splat(invD0);
  mjtNum4 v_invD1 = v4_splat(invD1);
  for (int base=b-4; base >= 0; base -= 4) {
    mjtNum* r[4] = {
      mat + rowadr[col[base+0]],
      mat + rowadr[col[base+1]],
      mat + rowadr[col[base+2]],
      mat + rowadr[col[base+3]],
    };

    // scale 4 entries of rows k and k-1 and negate for rank-1 updates
    mjtNum4 sb0 = v4_load(s0 + base);
    mjtNum4 sb1 = v4_load(s1 + base);
    mjtNum4 tb0 = v4_mul(sb0, v_invD0);
    mjtNum4 tb1 = v4_mul(sb1, v_invD1);
    mjtNum t0[4], t1[4];
    v4_store(t0, tb0);
    v4_store(t1, tb1);
    mjtNum f0[4] = {-t0[0], -t0[1], -t0[2], -t0[3]};
    mjtNum f1[4] = {-t1[0], -t1[1], -t1[2], -t1[3]};

    // update prefix columns 0..base-1 of the 4 ancestor rows
    if (base) {
      factorIAddToScl4x2(r, s0, s1, f0, f1, base);
    }

    // 4x4 lower-triangular corner at base;
    // scalar equivalent: r[3][base+q] = (r[3][base+q] + s0[base+q]*f0[3]) + s1[base+q]*f1[3]
    v4_store(r[3] + base, v4_add(v4_add(v4_load(r[3] + base), v4_mul(sb0, v4_splat(f0[3]))),
                                 v4_mul(sb1, v4_splat(f1[3]))));
    r[2][base+0] = (r[2][base+0] + s0[base+0] * f0[2]) + s1[base+0] * f1[2];
    r[2][base+1] = (r[2][base+1] + s0[base+1] * f0[2]) + s1[base+1] * f1[2];
    r[2][base+2] = (r[2][base+2] + s0[base+2] * f0[2]) + s1[base+2] * f1[2];
    r[1][base+0] = (r[1][base+0] + s0[base+0] * f0[1]) + s1[base+0] * f1[1];
    r[1][base+1] = (r[1][base+1] + s0[base+1] * f0[1]) + s1[base+1] * f1[1];
    r[0][base+0] = (r[0][base+0] + s0[base+0] * f0[0]) + s1[base+0] * f1[0];

    // update rows k and k-1:  L(k, :) /= L(k, k)
    v4_store(s0 + base, tb0);
    v4_store(s1 + base, tb1);
  }

  return k1_clamped;
}


// sparse L'*D*L factorization of inertia-like matrix M, assumed spd (with dof skipping);
// clamp non-positive pivots up to mjMINVAL, return first clamped dof index or -1 if none
int mj_factorI(mjtNum* mat, mjtNum* diaginv, int nv,
               const int* rownnz, const int* rowadr, const int* colind,
               const int* index) {
  int clamped = -1;

  // backward loop over rows
  for (int j=nv-1; j >= 0; ) {
    int k = index ? index[j] : j;

    // get row k's address, diagonal index
    int start = rowadr[k];
    int diag = rownnz[k] - 1;

    // diagonal-only rows: stream contiguous runs 4-wide with SIMD division
    if (!diag && !index) {
      const mjtNum4 v_minval = v4_splat(mjMINVAL);
      const mjtNum4 v_one = v4_splat(1);

      // scalar equivalent: check mat[s0-3..s0] >= mjMINVAL, diaginv[j-3..j] = 1 / mat[s0-3..s0]
      while (j >= 3 &&
             rownnz[j] == 1 && rownnz[j-1] == 1 && rownnz[j-2] == 1 && rownnz[j-3] == 1) {
        // require contiguous storage
        int s0 = rowadr[j];
        if (rowadr[j-1] != s0 - 1 || rowadr[j-2] != s0 - 2 || rowadr[j-3] != s0 - 3) {
          break;
        }

        // fall back to scalar if any pivot needs clamping
        mjtNum4 piv = v4_load(mat + s0 - 3);
        if (v4_any(v4_cmplt(piv, v_minval))) {
          break;
        }
        if (diaginv) {
          v4_store(diaginv + j - 3, v4_div(v_one, piv));
        }
        j -= 4;
      }

      // batch ended on a non-diagonal row or finished all rows
      if (j < 0 || rownnz[j] != 1) {
        continue;
      }
      k = j;
      start = rowadr[k];
    }

    int end = start + diag;

    // clamp small or non-positive pivot from below, save first clamped dof
    if (mat[end] < mjMINVAL) {
      mat[end] = mjMINVAL;
      if (clamped < 0) {
        clamped = k;
      }
    }

    // inverse diagonal value
    mjtNum invD = 1 / mat[end];
    if (diaginv) diaginv[k] = invD;

    // nothing above a diagonal-only row
    if (!diag) {
      j--;
      continue;
    }

    // short rows (diag <= 3): unrolled scalar update and in-place scaling
    if (diag <= 3) {
      factorIUpdateShort(mat, rowadr, colind, start, diag, invD);
      j--;
      continue;
    }

    // fuse two consecutive chain rows when k-1 is k's immediate parent
    if (diag >= 5 && j >= 1 && (!index || index[j-1] == k - 1) &&
        rownnz[k-1] == diag && colind[end-1] == k - 1) {
      if (factorIUpdateChain2(mat, diaginv, rowadr, colind, k, diag, invD) && clamped < 0) {
        clamped = k - 1;
      }
      j -= 2;
      continue;
    }

    // update triangle above row k:  L(i, 0..i) -= L(k, 0..i) * L(k, i) / L(k, k)
    // and update row k:  L(k, :) /= L(k, k)
    factorIUpdateRow(mat, rowadr, colind, start, diag, invD);
    j--;
  }

  return clamped;
}


// single-vector sparse backsubstitution:  x = inv(L'*D*L)*x  (no dof skipping)
static void solveLD1(mjtNum* restrict x, const mjtNum* qLD, const mjtNum* qLDiagInv, int nv,
                     const int* rownnz, const int* rowadr, const int* colind) {
  // x <- L^-T x
  for (int i = nv - 1; i >= 0; i--) {
    int d = rownnz[i] - 1;
    if (d > 0) {
      mjtNum x_i = x[i];
      if (x_i) {
        int adr = rowadr[i];
        if (d == 1) {
          x[colind[adr]] -= qLD[adr] * x_i;
        } else if (d == 2) {
          x[colind[adr]] -= qLD[adr] * x_i;
          x[colind[adr+1]] -= qLD[adr+1] * x_i;
        } else {
          int end = adr + d;
          for (; adr < end; adr++) {
            x[colind[adr]] -= qLD[adr] * x_i;
          }
        }
      }
    }
  }

  // x <- D^-1 x
  for (int i = 0; i < nv; i++) {
    x[i] *= qLDiagInv[i];
  }

  // x <- L^-1 x
  for (int i = 0; i < nv; i++) {
    int d = rownnz[i] - 1;
    if (d > 0) {
      int adr = rowadr[i];
      if (d == 1) {
        mjtNum res = qLD[adr] * x[colind[adr]];
        x[i] -= res;
      } else if (d == 2) {
        mjtNum res = qLD[adr] * x[colind[adr]];
        res += qLD[adr+1] * x[colind[adr+1]];
        x[i] -= res;
      } else {
        x[i] -= mju_dotSparse(qLD + adr, x, d, colind + adr);
      }
    }
  }
}


// in-place sparse backsubstitution:  x = inv(L'*D*L)*x  (with dof skipping)
void mj_solveLD(mjtNum* restrict x, const mjtNum* qLD, const mjtNum* qLDiagInv, int nv, int n,
                const int* rownnz, const int* rowadr, const int* colind, const int* index) {
  // single vector, no dof skipping: fast path
  if (n == 1 && !index) {
    solveLD1(x, qLD, qLDiagInv, nv, rownnz, rowadr, colind);
    return;
  }

  // x <- L^-T x
  for (int k = nv - 1; k >= 0; k--) {
    int i = index ? index[k] : k;

    // skip diagonal rows
    if (rownnz[i] == 1) {
      continue;
    }

    // one vector
    if (n == 1) {
      mjtNum x_i;
      if ((x_i = x[i])) {
        int start = rowadr[i];
        int end = start + rownnz[i] - 1;
        for (int adr=start; adr < end; adr++) {
          x[colind[adr]] -= qLD[adr] * x_i;
        }
      }
    }

    // multiple vectors
    else {
      int start = rowadr[i];
      int end = start + rownnz[i] - 1;
      for (int offset=0; offset < n*nv; offset+=nv) {
        mjtNum x_i;
        if ((x_i = x[i+offset])) {
          for (int adr=start; adr < end; adr++) {
            x[offset + colind[adr]] -= qLD[adr] * x_i;
          }
        }
      }
    }
  }

  // x <- D^-1 x
  for (int k = 0; k < nv; k++) {
    int i = index ? index[k] : k;

    mjtNum invD_i = qLDiagInv[i];

    // one vector
    if (n == 1) {
      x[i] *= invD_i;
    }

    // multiple vectors
    else {
      for (int offset=0; offset < n*nv; offset+=nv) {
        x[i+offset] *= invD_i;
      }
    }
  }

  // x <- L^-1 x
  for (int k = 0; k < nv; k++) {
    int i = index ? index[k] : k;

    // skip diagonal rows
    if (rownnz[i] == 1) {
      continue;
    }

    int d;
    if ((d = rownnz[i] - 1) > 0) {
      int adr = rowadr[i];

      // one vector
      if (n == 1) {
        x[i] -= mju_dotSparse(qLD+adr, x, d, colind+adr);
      }

      // multiple vectors
      else {
        for (int offset=0; offset < n*nv; offset+=nv) {
          x[i+offset] -= mju_dotSparse(qLD+adr, x+offset, d, colind+adr);
        }
      }
    }
  }
}


// sparse backsubstitution:  x = inv(L'*D*L)*y
//  use factorization in d
void mj_solveM(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* y, int n) {
  if (x != y) {
    mju_copy(x, y, n*m->nv);
  }
  mj_solveLD(x, d->qLD, d->qLDiagInv, m->nv, n, m->M_rownnz, m->M_rowadr, m->M_colind, NULL);
}


// half of sparse backsubstitution:  x = sqrt(inv(D))*inv(L')*y
void mj_solveM2(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* y,
                const mjtNum* sqrtInvD, int n) {
  mj_solveM2_impl(x, y, sqrtInvD, d->qLD, m->nv, n,
                  m->M_rownnz, m->M_rowadr, m->M_colind, m->dof_simplenum);
}


// implementation of mj_solveM2: backsubstitute against a caller-selected factor (qLD or qH)
void mj_solveM2_impl(mjtNum* x, const mjtNum* y, const mjtNum* sqrtInvD, const mjtNum* factor,
                     int nv, int n, const int* rownnz, const int* rowadr, const int* colind,
                     const int* diagnum) {
  // x = y
  mju_copy(x, y, n * nv);

  // x <- L^-T x
  for (int i=nv-1; i > 0; i--) {
    // skip diagonal rows
    if (diagnum[i]) {
      continue;
    }

    // prepare row i column address range
    int start = rowadr[i];
    int end = start + rownnz[i] - 1;

    // process all vectors
    for (int offset=0; offset < n*nv; offset+=nv) {
      mjtNum x_i;
      if ((x_i = x[i+offset])) {
        for (int adr=start; adr < end; adr++) {
          x[offset + colind[adr]] -= factor[adr] * x_i;
        }
      }
    }
  }

  // x <- D^-1/2 x
  for (int i=0; i < nv; i++) {
    mjtNum invD_i = sqrtInvD[i];
    for (int offset=0; offset < n*nv; offset+=nv) {
      x[i+offset] *= invD_i;
    }
  }
}


//---------------------------------- velocity ------------------------------------------------------

// compute cvel, cdof_dot
void mj_comVel(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  // set world vel to 0
  mju_zero(d->cvel, 6);

  // forward pass over bodies
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // cvel = cvel_parent
    mjtNum cvel[6];
    mju_copy(cvel, d->cvel+6*m->body_parentid[i], 6);

    // cvel = cvel_parent + cdof * qvel,  cdofdot = cvel x cdof
    int dofnum = m->body_dofnum[i];
    int bda = m->body_dofadr[i];
    mjtNum cdofdot[36];
    for (int j=0; j < dofnum; j++) {
      mjtNum tmp[6];

      // compute cvel and cdofdot
      switch ((mjtJoint) m->jnt_type[m->dof_jntid[bda+j]]) {
      case mjJNT_FREE:
        // cdofdot = 0
        mju_zero(cdofdot, 18);

        // update velocity
        mju_mulDofVec(tmp, d->cdof+6*bda, d->qvel+bda, 3);
        mju_addTo(cvel, tmp, 6);

        // continue with rotations
        j += 3;
        mjFALLTHROUGH;

      case mjJNT_BALL:
        // compute all 3 cdofdots using parent velocity
        mju_crossMotion(cdofdot+6*(j+0), cvel, d->cdof+6*(bda+j+0));
        mju_crossMotion(cdofdot+6*(j+1), cvel, d->cdof+6*(bda+j+1));
        mju_crossMotion(cdofdot+6*(j+2), cvel, d->cdof+6*(bda+j+2));

        // update velocity
        mju_mulDofVec(tmp, d->cdof+6*(bda+j), d->qvel+bda+j, 3);
        mju_addTo(cvel, tmp, 6);

        // adjust for 3-dof joint
        j += 2;
        break;

      default:
        // in principle we should use the new velocity to compute cdofdot,
        // but it makes no difference because crossMotion(cdof, cdof) = 0,
        // and using the old velocity may be more accurate numerically
        mju_crossMotion(cdofdot+6*j, cvel, d->cdof+6*(bda+j));

        // update velocity
        mju_mulDofVec(tmp, d->cdof+6*(bda+j), d->qvel+bda+j, 1);
        mju_addTo(cvel, tmp, 6);
      }
    }

    // assign cvel, cdofdot
    mju_copy(d->cvel+6*i, cvel, 6);
    mju_copy(d->cdof_dot+6*bda, cdofdot, 6*dofnum);
  }
}


// subtree linear velocity and angular momentum
void mj_subtreeVel(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  int nparent = sleep_filter ? d->nparent_awake : m->nbody;

  mj_markStack(d);
  mjtNum* body_vel = mjSTACKALLOC(d, 6*m->nbody, mjtNum);

  // bodywise quantities
  for (int b=0; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // compute and save body velocity
    mj_objectVelocity(m, d, mjOBJ_BODY, i, body_vel+6*i, 0);

    // body linear momentum
    mju_scl3(d->subtree_linvel+3*i, body_vel+6*i+3, m->body_mass[i]);

    // body angular momentum
    mjtNum dv[3];
    mju_mulMatTVec3(dv, d->ximat+9*i, body_vel+6*i);
    dv[0] *= m->body_inertia[3*i];
    dv[1] *= m->body_inertia[3*i+1];
    dv[2] *= m->body_inertia[3*i+2];
    mji_mulMatVec3(d->subtree_angmom+3*i, d->ximat+9*i, dv);
  }

  // subtree linear velocity
  for (int b=nbody-1; b >= 0; b--) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // non-world: add linear momentum to parent
    if (i) {
      mju_addTo3(d->subtree_linvel+3*m->body_parentid[i], d->subtree_linvel+3*i);
    }

    // convert linear momentum to linear velocity
    mju_scl3(d->subtree_linvel+3*i, d->subtree_linvel+3*i,
             1/mju_max(mjMINVAL, m->body_subtreemass[i]));
  }

  // subtree angular momentum
  for (int b=nparent-1; b >= 0; b--) {
    int i = sleep_filter ? d->parent_awake_ind[b] : b;
    if (!i) continue;

    int parent = m->body_parentid[i];
    mjtNum dx[3], dv[3], dp[3], dL[3];

    if (sleep_filter && d->body_awake[i] == mjS_ASLEEP) {
      mju_zero3(d->subtree_linvel+3*i);
      mju_zero3(d->subtree_angmom+3*i);
    } else {
      // momentum wrt body i
      mju_sub3(dx, d->xipos+3*i, d->subtree_com+3*i);
      mju_sub3(dv, body_vel+6*i+3, d->subtree_linvel+3*i);
      mju_scl3(dp, dv, m->body_mass[i]);
      mji_cross(dL, dx, dp);

      // add to subtree i
      mju_addTo3(d->subtree_angmom+3*i, dL);

      // add to parent
      mju_addTo3(d->subtree_angmom+3*parent, d->subtree_angmom+3*i);
    }

    // momentum wrt parent
    mju_sub3(dx, d->subtree_com+3*i, d->subtree_com+3*parent);
    mju_sub3(dv, d->subtree_linvel+3*i, d->subtree_linvel+3*parent);
    mju_scl3(dv, dv, m->body_subtreemass[i]);
    mji_cross(dL, dx, dv);

    // add to parent
    mju_addTo3(d->subtree_angmom+3*parent, dL);
  }

  mj_freeStack(d);

  // mark as computed
  d->flg_subtreevel = 1;
}


//---------------------------------- RNE -----------------------------------------------------------

// RNE: compute M(qpos)*qacc + C(qpos,qvel); flg_acc=0 removes inertial term
void mj_rne(const mjModel* m, mjData* d, int flg_acc, mjtNum* result) {
  // filter sleeping bodies only for qfrc_bias; caller buffers require all DOFs
  int sleep_filter = (result == d->qfrc_bias) &&
                     mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  int nv = sleep_filter ? d->nv_awake : m->nv;

  mj_markStack(d);
  mjtNum* loc_cacc = mjSTACKALLOC(d, m->nbody*6, mjtNum);
  mjtNum* loc_cfrc_body = mjSTACKALLOC(d, m->nbody*6, mjtNum);

  // set world acceleration to -gravity
  mju_zero(loc_cacc, 6);
  if (!mjDISABLED(mjDSBL_GRAVITY)) {
    mju_scl3(loc_cacc+3, m->opt.gravity, -1);
  }

  // forward pass over bodies: accumulate cacc, set cfrc_body
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    // get body's first dof address
    int bda = m->body_dofadr[i];

    // cacc = cacc_parent + cdofdot * qvel
    mjtNum tmp[6];
    mju_mulDofVec(tmp, d->cdof_dot+6*bda, d->qvel+bda, m->body_dofnum[i]);
    mju_add(loc_cacc+6*i, loc_cacc+6*m->body_parentid[i], tmp, 6);

    // cacc += cdof * qacc
    if (flg_acc) {
      mju_mulDofVec(tmp, d->cdof+6*bda, d->qacc+bda, m->body_dofnum[i]);
      mju_addTo(loc_cacc+6*i, tmp, 6);
    }

    // cfrc_body = cinert * cacc + cvel x (cinert * cvel)
    mju_mulInertVec(loc_cfrc_body+6*i, d->cinert+10*i, loc_cacc+6*i);
    mju_mulInertVec(tmp, d->cinert+10*i, d->cvel+6*i);
    mjtNum tmp1[6];
    mju_crossForce(tmp1, d->cvel+6*i, tmp);
    mju_addTo(loc_cfrc_body+6*i, tmp1, 6);
  }

  // clear world cfrc_body
  mju_zero(loc_cfrc_body, 6);

  // backward pass over bodies: accumulate cfrc_body from children
  for (int b=nbody-1; b > 0; b--) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;
    int j = m->body_parentid[i];

    if (j) {
      mju_addTo(loc_cfrc_body+6*j, loc_cfrc_body+6*i, 6);
    }
  }

  // result = cdof * cfrc_body
  for (int v=0; v < nv; v++) {
    int i = sleep_filter ? d->dof_awake_ind[v] : v;
    result[i] = mju_dot(d->cdof+6*i, loc_cfrc_body+6*m->dof_bodyid[i], 6);
  }

  mj_freeStack(d);
}


// add world-oriented wrench (torque:force) applied at point to cfrc_ext of body, scaled
static void addExternal(const mjModel* m, mjData* d, int body, const mjtNum point[3],
                        const mjtNum cfrc[6], mjtNum scale) {
  // nothing to accumulate on the world
  if (!body) {
    return;
  }

  // map to the subtree com of the body's root, accumulate
  mjtNum cfrc_com[6];
  mju_transformSpatial(cfrc_com, cfrc, 1, d->subtree_com+3*m->body_rootid[body], point, 0);
  mju_addToScl(d->cfrc_ext+6*body, cfrc_com, scale, 6);
}


// force along group grp (0..capnum) from reference force base and capstan bend forces cap_f:
// step forward from segment 0 and backward from the last segment directly into base
static mjNOINLINE mjtNum capstanGroupForce(mjtNum base, int capnum, const mjtNum* weight,
                                           const mjtNum* cap_f, int grp) {
  for (int b=0; b < grp; b++) {
    mjtNum coeff = weight[b] - 1;
    if (coeff) {
      base += coeff * cap_f[b];
    }
  }
  for (int b=capnum-1; b >= grp; b--) {
    if (weight[b]) {
      base += weight[b] * cap_f[b];
    }
  }
  return base;
}


// add the force along spatial tendon t to cfrc_ext of the bodies on its path
static void addTendon(const mjModel* m, mjData* d, int t, mjtNum frc, const mjtNum* cap_f) {
  int adr = m->tendon_adr[t], num = m->tendon_num[t];
  int p = d->ten_wrapadr[t], pend = p + d->ten_wrapnum[t];
  int capadr = m->tendon_capadr[t], capnum = m->tendon_capnum[t];
  mjtNum base = frc, divisor = 1;

  // group 0 force when capstan friction is present
  if (cap_f && capnum > 0) {
    frc = capstanGroupForce(base, capnum, d->cap_weight+capadr, cap_f+capadr, 0);
  }

  // previous point of the branch, none at the start of a branch
  int prevbody = -1;
  const mjtNum* prevpnt = NULL;
  int grp = 0;

  // walk the wrap objects in lockstep with the path computed by mj_tendon
  for (int j=adr; j < adr+num; j++) {
    int type = m->wrap_type[j], objid = m->wrap_objid[j];

    // pulley: divides the force in the next branch, skip its marker in the path
    if (type == mjWRAP_PULLEY) {
      divisor = m->wrap_prm[j];
      prevbody = -1;
      p++;
      continue;
    }

    // site: one point; geom: two points if the tendon wraps around it
    int npnt, body;
    if (type == mjWRAP_SITE) {
      npnt = 1;
      body = m->site_bodyid[objid];
    } else {
      npnt = (p < pend && d->wrap_obj[p] == objid) ? 2 : 0;
      body = m->geom_bodyid[objid];
    }

    // straight segments between points on different bodies carry the force
    for (int k=0; k < npnt; k++) {
      const mjtNum* pnt = d->wrap_xpos + 3*p;
      if (prevbody >= 0 && body != prevbody && frc) {
        mjtNum cfrc[6] = {0, 0, 0, 0, 0, 0};
        mju_sub3(cfrc+3, pnt, prevpnt);
        if (mju_normalize3(cfrc+3) >= mjMINVAL) {
          mju_scl3(cfrc+3, cfrc+3, frc/divisor);
          addExternal(m, d, body, pnt, cfrc, 1);
          addExternal(m, d, prevbody, prevpnt, cfrc, -1);
        }
      }
      prevbody = body;
      prevpnt = pnt;
      p++;
    }

    // step force across frictional bend (site or wrapping geom)
    if (cap_f && grp < capnum && type != mjWRAP_SPOOL &&
        j > adr && j < adr + num - 1 && m->wrap_capstan[j] > 0) {
      frc = capstanGroupForce(base, capnum, d->cap_weight+capadr, cap_f+capadr, ++grp);
    }
  }
}


// RNE with complete data: compute cacc, cfrc_ext, cfrc_int
void mj_rnePostConstraint(const mjModel* m, mjData* d) {
  int nbody = m->nbody, ntendon = m->ntendon, nactuator = m->nactuator;
  mjtNum cfrc[6], *ten_frc = NULL;
  int* ten_nlimit = NULL;

  // clear cacc, set world acceleration to -gravity
  mju_zero(d->cacc, 6);
  if (!mjDISABLED(mjDSBL_GRAVITY)) {
    mju_scl3(d->cacc+3, m->opt.gravity, -1);
  }

  // total force along each tendon: constraint, actuator, passive and armature
  mjtNum* cap_f = NULL;
  if (ntendon) {
    mj_markStack(d);
    ten_frc = mjSTACKALLOC(d, ntendon, mjtNum);
    ten_nlimit = mjSTACKALLOC(d, ntendon, int);
    mju_zero(ten_frc, ntendon);
    mju_zeroInt(ten_nlimit, ntendon);
    if (m->ncap > 0) {
      cap_f = mjSTACKALLOC(d, m->ncap, mjtNum);
      mju_zero(cap_f, m->ncap);
    }
  }

  // cfrc_ext = perturb
  mju_zero(d->cfrc_ext, 6*nbody);
  for (int i=1; i < nbody; i++) {
    if (!mju_isZero(d->xfrc_applied+6*i, 6)) {
      // rearrange as torque:force, apply at body com
      mju_copy3(cfrc, d->xfrc_applied+6*i+3);
      mju_copy3(cfrc+3, d->xfrc_applied+6*i);
      addExternal(m, d, i, d->xipos+3*i, cfrc, 1);
    }
  }

  // cfrc_ext += contacts
  int ncon = d->ncon;
  for (int i=0; i < ncon; i++) {
    // get contact pointer
    const mjContact* con = d->contact+i;

    // skip excluded contacts
    if (con->efc_address < 0) {
      continue;
    }

    // skip contact involving flex
    if (con->geom[0] < 0 || con->geom[1] < 0) {
      continue;
    }

    // lfrc = contact-local force:torque vector
    mjtNum lfrc[6];
    mj_contactForce(m, d, i, lfrc);

    // cfrc = world-oriented torque:force vector (swap in the process)
    mju_mulMatTVec3(cfrc, con->frame, lfrc+3);
    mju_mulMatTVec3(cfrc+3, con->frame, lfrc);

    // apply at the contact point, opposite for body 1
    addExternal(m, d, m->geom_bodyid[con->geom[0]], con->pos, cfrc, -1);
    addExternal(m, d, m->geom_bodyid[con->geom[1]], con->pos, cfrc, 1);
  }

  // cfrc_ext += connect, weld, flex constraints
  int i = 0, ne = d->ne;
  while (i < ne) {
    if (d->efc_type[i] != mjCNSTR_EQUALITY) {
      mjERROR("row %d of efc is not an equality constraint", i);  // SHOULD NOT OCCUR
    }

    int id = d->efc_id[i];
    mjtNum* eq_data = m->eq_data + mjNEQDATA*id;
    mjtNum pos[3], *offset;
    int k, obj1, obj2, body_semantic;
    switch ((mjtEq) m->eq_type[id]) {
    case mjEQ_CONNECT:
    case mjEQ_WELD:
      body_semantic = m->eq_objtype[id] == mjOBJ_BODY;
      obj1 = m->eq_obj1id[id];
      obj2 = m->eq_obj2id[id];

      // cfrc = world-oriented torque:force vector
      mju_copy3(cfrc + 3, d->efc_force + i);
      if (m->eq_type[id] == mjEQ_CONNECT) {
        mju_zero3(cfrc);  // no torque from connect
      } else {
        // the rotational rows are 0.5*torquescale * neg(q1)*(jac0-jac1)*q0*relpose (see
        // mj_instantiateEquality), so the torque is the adjoint applied to the multiplier:
        // 0.5*torquescale * q1*force*neg(q0*relpose), with site frames as q1 and q0*relpose
        mjtNum q0[4], q1[4], quat[4];
        if (body_semantic) {
          mju_mulQuat(q0, d->xquat+4*obj1, eq_data+6);
          mju_copy4(q1, d->xquat+4*obj2);
        } else {
          mju_mulQuat(q0, d->xquat+4*m->site_bodyid[obj1], m->site_quat+4*obj1);
          mju_mulQuat(q1, d->xquat+4*m->site_bodyid[obj2], m->site_quat+4*obj2);
        }
        mju_negQuat(q0, q0);
        mju_mulQuatAxis(quat, q1, d->efc_force+i+3);
        mju_mulQuat(quat, quat, q0);
        mju_scl3(cfrc, quat+1, eq_data[10]/2);
      }

      // body 1 (connect anchor is eq_data[0..2]; weld anchor is eq_data[3..5], see setKinematics0)
      k = body_semantic ? obj1 : m->site_bodyid[obj1];
      if (k) {
        offset = body_semantic ? eq_data + 3 * (m->eq_type[id] == mjEQ_WELD) :
                                 m->site_pos + 3 * obj1;

        // transform point on body1: local -> global, apply
        mj_local2Global(d, pos, 0, offset, 0, k, 0);
        addExternal(m, d, k, pos, cfrc, 1);
      }

      // body 2
      k = body_semantic ? obj2 : m->site_bodyid[obj2];
      if (k) {
        offset = body_semantic ? eq_data + 3 * (m->eq_type[id] == mjEQ_CONNECT) :
                                 m->site_pos + 3 * obj2;

        // transform point on body2: local -> global, apply (opposite for body 2)
        mj_local2Global(d, pos, 0, offset, 0, k, 0);
        addExternal(m, d, k, pos, cfrc, -1);
      }

      // increment rows
      i += m->eq_type[id] == mjEQ_WELD ? 6 : 3;
      break;

    case mjEQ_JOINT:
      // increment 1 row
      i++;
      break;

    case mjEQ_TENDON:
      // force along tendon 1, and along tendon 2 through the derivative of the coupling
      obj1 = m->eq_obj1id[id];
      obj2 = m->eq_obj2id[id];
      ten_frc[obj1] += d->efc_force[i];
      if (obj2 >= 0) {
        mjtNum dif = d->ten_length[obj2] - m->tendon_length0[obj2];
        mjtNum deriv = eq_data[1] + 2*eq_data[2]*dif + 3*eq_data[3]*dif*dif +
                       4*eq_data[4]*dif*dif*dif;
        ten_frc[obj2] -= deriv * d->efc_force[i];
      }

      // increment 1 row
      i++;
      break;

    case mjEQ_FLEX:
    case mjEQ_FLEXSTRAIN:
      // advance past all rows instantiated for this flex constraint (zero rows may be dropped)
      while (i < ne && d->efc_id[i] == id) {
        i++;
      }
      break;

    default:
      mjERROR("unknown constraint type %d", m->eq_type[id]);    // SHOULD NOT OCCUR
    }
  }

  if (ntendon) {
    // ten_frc += friction and limit rows; the lower limit row precedes the upper
    int nf = d->nf, nl = d->nl;
    for (int r=ne; r < ne+nf+nl; r++) {
      int t = d->efc_id[r];
      if (d->efc_type[r] == mjCNSTR_FRICTION_TENDON) {
        ten_frc[t] += d->efc_force[r];
      } else if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN) {
        cap_f[t] = d->efc_force[r];
      } else if (d->efc_type[r] == mjCNSTR_LIMIT_TENDON) {
        // Jacobian is -side*ten_J, the lower limit (side -1) comes first if active
        int lower = ten_nlimit[t]++ == 0 &&
                    -(m->tendon_range[2*t] - d->ten_length[t]) < m->tendon_margin[t];
        ten_frc[t] += lower ? d->efc_force[r] : -d->efc_force[r];
      }
    }

    // ten_frc += actuators
    for (int j=0; j < nactuator; j++) {
      if (m->actuator_trntype[j] == mjTRN_TENDON) {
        int out = m->actuator_outadr[j];
        ten_frc[m->actuator_trnid[2*j]] += d->actuator_force[out] * m->actuator_gear[6*out];
      }
    }

    // cfrc_ext += spatial tendons
    int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
    for (int t=0; t < ntendon; t++) {
      // fixed tendon: acts through the joints
      if (m->tendon_type[t] == mjTENDON_FIXED) {
        continue;
      }

      // sleeping tendon: no path
      if (sleep_filter && mj_tendonSleepState(m, d, t) == mjS_ASLEEP) {
        continue;
      }

      // ten_frc += spring and damper (direct -T for cables avoids -S + (S - T) cancellation)
      mjtNum frc;
      if (mj_tendonCable(m, d, t, &frc, NULL, NULL, NULL, NULL)) {
        ten_frc[t] += frc;
      } else {
        mjtNum frc_spring, frc_damper;
        mj_tendonSpringDamper(m, d, t, &frc_spring, &frc_damper);
        ten_frc[t] += frc_spring + frc_damper;
      }

      // ten_frc -= armature * tendon acceleration: reaction of the armature inertia
      mjtNum armature = m->tendon_armature[t] + mj_actuatorArmature(m, mjOBJ_TENDON, t);
      if (armature) {
        mjtNum acc = mj_tendonDot(m, d, t, d->qvel);
        int end = m->ten_J_rowadr[t] + m->ten_J_rownnz[t];
        for (int j=m->ten_J_rowadr[t]; j < end; j++) {
          acc += d->ten_J[j] * d->qacc[m->ten_J_colind[j]];
        }
        ten_frc[t] -= armature * acc;
      }

      // apply along the path
      if (ten_frc[t] || m->tendon_capnum[t] > 0) {
        addTendon(m, d, t, ten_frc[t], cap_f);
      }
    }

    mj_freeStack(d);
  }

  // forward pass over bodies: compute cacc, cfrc_int
  mjtNum cacc[6], cfrc_body[6], cfrc_corr[6];
  mju_zero(d->cfrc_int, 6);
  for (int j=1; j < nbody; j++) {
    // get body's first dof address
    int bda = m->body_dofadr[j];

    // cacc = cacc_parent + cdofdot * qvel + cdof * qacc
    mju_mulDofVec(cacc, d->cdof_dot+6*bda, d->qvel+bda, m->body_dofnum[j]);
    mju_add(d->cacc+6*j, d->cacc+6*m->body_parentid[j], cacc, 6);
    mju_mulDofVec(cacc, d->cdof+6*bda, d->qacc+bda, m->body_dofnum[j]);
    mju_addTo(d->cacc+6*j, cacc, 6);

    // cfrc_body = cinert * cacc + cvel x (cinert * cvel)
    mju_mulInertVec(cfrc_body, d->cinert+10*j, d->cacc+6*j);
    mju_mulInertVec(cfrc_corr, d->cinert+10*j, d->cvel+6*j);
    mju_crossForce(cfrc, d->cvel+6*j, cfrc_corr);
    mju_addTo(cfrc_body, cfrc, 6);

    // set cfrc_int = cfrc_body - cfrc_ext
    mju_sub(d->cfrc_int+6*j, cfrc_body, d->cfrc_ext+6*j, 6);
  }

  // backward pass over bodies: accumulate cfrc_int from children
  for (int j=nbody-1; j > 0; j--) {
    mju_addTo(d->cfrc_int+6*m->body_parentid[j], d->cfrc_int+6*j, 6);
  }

  // mark as computed
  d->flg_rnepost = 1;
}


// add bias force due to tendon armature
void mj_tendonBias(const mjModel* m, mjData* d, mjtNum* qfrc) {
  int sleep = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int sleep_filter = (qfrc == d->qfrc_bias) && sleep;
  int ntendon = m->ntendon;

  // add bias term due to tendon armature
  for (int i=0; i < ntendon; i++) {
    // skip sleeping tendon
    if (sleep && mj_tendonSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    mjtNum armature = m->tendon_armature[i] + mj_actuatorArmature(m, mjOBJ_TENDON, i);

    // no armature: skip
    if (!armature) {
      continue;
    }

    // get d/dt(tendon Jacobian) dotted with qvel for tendon i
    mjtNum dot = mj_tendonDot(m, d, i, d->qvel);

    // add bias term:  qfrc += ten_J * armature * dot(ten_Jdot, qvel)
    mjtNum coef = armature * dot;

    if (coef) {
      // sparse
      int nnz = m->ten_J_rownnz[i];
      int adr = m->ten_J_rowadr[i];
      const int* colind = m->ten_J_colind + adr;
      const mjtNum* ten_J = d->ten_J + adr;
      for (int j=0; j < nnz; j++) {
        int dof = colind[j];
        if (sleep_filter && mj_dofSleepState(m, d, dof) == mjS_ASLEEP) {
          continue;
        }
        qfrc[dof] += coef * ten_J[j];
      }
    }
  }
}
