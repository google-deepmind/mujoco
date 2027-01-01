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

#include "engine/engine_collision_convex.h"

#include <stddef.h>

#include <ccd/ccd.h>
#include <ccd/vec3.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_collision_gjk.h"
#include "engine/engine_collision_nonconvex.h"
#include "engine/engine_core_util.h"
#include "engine/engine_inline.h"
#include "engine/engine_macro.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"

#define mjMINVAL2 (mjMINVAL * mjMINVAL)

// CCD internal buffer used for batched processing; if NULL, stack memory allocated on each
// mjc_penetration call
static mjTHREADLOCAL void* ccd_buffer = NULL;

// set CCD internal buffer
void mjc_setCCDBuffer(void* buffer) {
  ccd_buffer = buffer;
}


// ccd prism first dir (heightfield global +Z axis)
static void prismFirstDir(const void* o1, const void* o2, ccd_vec3_t* vec) {
  const mjCCDObj* obj1 = (const mjCCDObj*)o1;
  const mjCCDObj* obj = (obj1->geom_type == mjGEOM_HFIELD) ? obj1 : (const mjCCDObj*)o2;
  ccdVec3Set(vec, obj->mat[2], obj->mat[5], obj->mat[8]);
}


// wrapper around libccd; returns number of collisions found
static inline int _libccd_wrapper(const mjModel* m, mjCCDObj* obj1, mjCCDObj* obj2,
                                  mjPreContact* con, mjtNum margin) {
  ccd_t ccd;
  CCD_INIT(&ccd);
  ccd.mpr_tolerance = m->opt.ccd_tolerance;
  ccd.epa_tolerance = m->opt.ccd_tolerance;  // use MPR tolerance for EPA
  ccd.max_iterations = m->opt.ccd_iterations;
  ccd.support1 = mjccd_support;
  ccd.support2 = mjccd_support;
  ccd.center1 = mjccd_center;
  ccd.center2 = mjccd_center;
  if (obj1->geom_type == mjGEOM_HFIELD || obj2->geom_type == mjGEOM_HFIELD) {
    ccd.first_dir = prismFirstDir;
  } else {
    ccd.first_dir = ccdFirstDirDefault;
  }

  ccd_real_t ccd_depth;
  ccd_vec3_t ccd_dir, ccd_pos;
  int ret = ccdMPRPenetration(obj1, obj2, &ccd, &ccd_depth, &ccd_dir, &ccd_pos);
  if (ret == 0) {
    if (ccdVec3Eq(&ccd_dir, ccd_vec3_origin)) {
      return 0;
    }
    con[0].dist = margin - ccd_depth;
    mju_copy3(con[0].normal, ccd_dir.v);
    mju_copy3(con[0].pos, ccd_pos.v);
    mju_zero3(con[0].tangent);
    return 1;
  }
  return 0;
}


// find penetration info between two geoms; returns number of collisions found
static int mjc_penetration(const mjModel* m, mjData* d, mjCCDObj* obj1, mjCCDObj* obj2,
                           mjPreContact* con, int nconmax, mjtNum margin) {
  if (mjDISABLED(mjDSBL_NATIVECCD)) {
    return _libccd_wrapper(m, obj1, obj2, con, margin);
  }

  // nativeccd
  mjCCDConfig config;
  mjCCDStatus status;
  mjtNum dist;
  void* buffer = ccd_buffer;

  int is_prism = ((obj1->geom_type == mjGEOM_HFIELD && obj1->data.hfield.prism_id >= 0) ||
                  (obj2->geom_type == mjGEOM_HFIELD && obj2->data.hfield.prism_id >= 0));

  // match config bounds to allocated scratch size
  int npolygonmax = mjDISABLED(mjDSBL_MULTICCD) ? 0 : m->npolygonmax;
  int nmeshdegmax = mjDISABLED(mjDSBL_MULTICCD) ? 0 : m->nmeshdegmax;

  // set config (for prisms, run multicontact after exterior-face projection)
  config.max_iterations = m->opt.ccd_iterations;
  config.tolerance = m->opt.ccd_tolerance;
  config.max_contacts = is_prism ? 1 : nconmax;
  config.dist_cutoff = 0;  // no geom distances needed
  config.npolygonmax = npolygonmax;
  config.nmeshdegmax = nmeshdegmax;
  if (buffer) {
    config.buffer = buffer;
  } else {
    mj_markStack(d);
    config.buffer = mj_stackAllocByte(d, mjc_ccdSize(npolygonmax, nmeshdegmax,
                                                     config.max_iterations), mjCCD_ALIGN);
  }

  int ncon = 0;
  int rejected = 0;
  if ((dist = mjc_ccd(&config, &status, obj1, obj2)) < 0) {
    if (is_prism && status.nx > 0) {
      if (!mjc_hfieldCheckAndProject(obj1, obj2, status.x1, status.x2, status.dist,
                                     status.normal, config.tolerance)) {
        // preserve the uncorrected contact in con[0] and signal rejection via -1 so the caller
        // can fall back to it if every prism in the pair rejects
        rejected = 1;
        status.nx = 1;
      } else if (nconmax > 1 && config.buffer && obj1->nsupp > 0 && obj2->nsupp > 0) {
        status.nx = mjc_multicontact(obj1, obj2, status.x1, status.x2, status.dist,
                                     status.normal, nconmax, config.nmeshdegmax,
                                     config.npolygonmax, config.buffer);
      }
    }
    int nwitness = status.nx;
    for (int i = 0; i < nwitness; i++) {
      con[i].dist = margin + status.dist[i];
      mju_add3(con[i].pos, status.x1 + 3*i, status.x2 + 3*i);
      mju_scl3(con[i].pos, con[i].pos, 0.5);
      mju_copy3(con[i].normal, status.normal);
      mju_zero3(con[i].tangent);
    }
    ncon = rejected ? -1 : nwitness;
  }
  if (!buffer) {
    mj_freeStack(d);
  }
  return ncon;
}


// ccd center function
void mjccd_center(const void* obj, ccd_vec3_t* center) {
  mjc_center(center->v, (const mjCCDObj*) obj);
}


// return 1 if 3x3 matrix is exact identity (skips redundant rotations for axis-aligned hfields)
static inline int isIdentityMat3(const mjtNum mat[9]) {
  return mat[0] == 1 && mat[4] == 1 && mat[8] == 1 &&
         mat[1] == 0 && mat[2] == 0 && mat[3] == 0 &&
         mat[5] == 0 && mat[6] == 0 && mat[7] == 0;
}


// center function for convex collision algorithms
void mjc_center(mjtNum res[3], const mjCCDObj *obj) {
  int g = obj->geom;
  int s = obj->site;
  int f = obj->flex;
  int e = obj->elem;
  int v = obj->vert;

  if (obj->geom_type == mjGEOM_HFIELD) {
    mjtNum lcen[3] = {0, 0, 0};
    for (int i=0; i < 6; i++) {
      mju_addTo3(lcen, obj->data.hfield.prism + 3*i);
    }
    mju_scl3(lcen, lcen, 1.0/6.0);
    if (isIdentityMat3(obj->mat)) {
      mju_add3(res, lcen, obj->pos);
    } else {
      mji_mulMatVec3(res, obj->mat, lcen);
      mju_addTo3(res, obj->pos);
    }
    return;
  }

  // return geom, site, or box-section flex rod position
  if (g >= 0 || s >= 0 || obj->geom_type == mjGEOM_BOX) {
    mju_copy3(res, obj->pos);
    return;
  }

  // return flex element position
  if (e >= 0) {
    mju_copy3(res, obj->data.flex.aabb);
    return;
  }

  // return flex vertex position
  if (f >= 0) {
    mju_copy3(res, obj->data.flex.vert_xpos + 3*v);
    return;
  }
}

//--------------------------------------- Support functions ----------------------------------------

// transform a vector from global to local frame
static inline void mulMatTVec3(mjtNum res[3], const mjtNum mat[9], const mjtNum dir[3]) {
  // perform matT * dir
  res[0] = mat[0]*dir[0] + mat[3]*dir[1] + mat[6]*dir[2];
  res[1] = mat[1]*dir[0] + mat[4]*dir[1] + mat[7]*dir[2];
  res[2] = mat[2]*dir[0] + mat[5]*dir[1] + mat[8]*dir[2];
}


// point support function
void mjc_pointSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  mju_copy3(res, obj->pos);
}


// sphere support function
static void mjc_sphereSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // sphere data
  const mjtNum* pos = obj->pos;
  mjtNum radius = obj->size[0];

  res[0] = radius*dir[0] + pos[0];
  res[1] = radius*dir[1] + pos[1];
  res[2] = radius*dir[2] + pos[2];
}


// line support function (capsule)
void mjc_lineSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // capsule data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  mjtNum length = obj->size[1];

  mjtNum dot = mat[2]*dir[0] + mat[5]*dir[1] + mat[8]*dir[2];
  mjtNum scl = dot >= 0 ? length : -length;

  // transform result to global frame
  res[0] = mat[2]*scl + pos[0];
  res[1] = mat[5]*scl + pos[1];
  res[2] = mat[8]*scl + pos[2];
}


// capsule support function
static void mjc_capsuleSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // capsule data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  mjtNum radius = obj->size[0];
  mjtNum length = obj->size[1];

  // rotate dir to geom local frame
  mjtNum local_dir[3], local_supp[3];
  mulMatTVec3(local_dir, mat, dir);

  // start with sphere
  local_supp[0] = local_dir[0] * radius;
  local_supp[1] = local_dir[1] * radius;
  local_supp[2] = local_dir[2] * radius;

  // add cylinder contribution
  local_supp[2] += (local_dir[2] >= 0 ? length : -length);

  // transform result to global frame
  mjc_localToGlobal(res, mat, local_supp, pos);
}


// ellipsoid support function
static void mjc_ellipsoidSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // ellipsoid data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;

  // rotate dir to geom local frame
  mjtNum local_dir[3], local_supp[3];
  mulMatTVec3(local_dir, mat, dir);

  // find support point on unit sphere: scale dir by ellipsoid sizes
  local_supp[0] = local_dir[0] * size[0];
  local_supp[1] = local_dir[1] * size[1];
  local_supp[2] = local_dir[2] * size[2];

  mjtNum norm2 = local_supp[0]*local_supp[0] +
                 local_supp[1]*local_supp[1] +
                 local_supp[2]*local_supp[2];

  // too small to normalize
  if (norm2 < mjMINVAL2) {
    res[0] = mat[0]*size[0] + pos[0];
    res[1] = mat[3]*size[0] + pos[1];
    res[2] = mat[6]*size[0] + pos[2];
    return;
  }

  // normalize and transform to ellipsoid
  mjtNum norm_inv = 1/mju_sqrt(norm2);
  local_supp[0] *= norm_inv * size[0];
  local_supp[1] *= norm_inv * size[1];
  local_supp[2] *= norm_inv * size[2];

  // transform result to global frame
  mjc_localToGlobal(res, mat, local_supp, pos);
}


// cylinder support function
static void mjc_cylinderSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // cylinder data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;

  // rotate dir to geom local frame
  mjtNum local_dir[3], local_supp[3];
  mulMatTVec3(local_dir, mat, dir);

  mjtNum n2 = local_dir[0]*local_dir[0] + local_dir[1]*local_dir[1];
  mjtNum scl = n2 >= mjMINVAL2 ? size[0] / mju_sqrt(n2) : 0;
  local_supp[0] = scl * local_dir[0];
  local_supp[1] = scl * local_dir[1];

  // set result in Z direction
  local_supp[2] = local_dir[2] >= 0 ? size[1] : -size[1];
  obj->vertindex = local_dir[2] >= 0 ? 0 : 1;

  // transform result to global frame
  mjc_localToGlobal(res, mat, local_supp, pos);
}


// cone support function: radius size[0] at -z, size[2] at +z
static void mjc_coneSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // cone data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;

  // rotate dir to geom local frame
  mjtNum local_dir[3], local_supp[3];
  mulMatTVec3(local_dir, mat, dir);

  // support point on the rim of the top or bottom disk
  mjtNum n2 = local_dir[0]*local_dir[0] + local_dir[1]*local_dir[1];
  mjtNum n = n2 >= mjMINVAL2 ? mju_sqrt(n2) : 0;
  int top = size[2]*n + size[1]*local_dir[2] >= size[0]*n - size[1]*local_dir[2];
  mjtNum scl = n > 0 ? (top ? size[2] : size[0]) / n : 0;
  local_supp[0] = scl * local_dir[0];
  local_supp[1] = scl * local_dir[1];
  local_supp[2] = top ? size[1] : -size[1];
  obj->vertindex = top ? 0 : 1;

  // transform result to global frame
  mjc_localToGlobal(res, mat, local_supp, pos);
}


// box support function
static void mjc_boxSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  // box data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;

  // rotate dir to geom local frame
  mjtNum local_dir[3], local_supp[3];
  mulMatTVec3(local_dir, mat, dir);

  // find support point in local frame
  local_supp[0] = local_dir[0] >= 0 ? size[0] : -size[0];
  local_supp[1] = local_dir[1] >= 0 ? size[1] : -size[1];
  local_supp[2] = local_dir[2] >= 0 ? size[2] : -size[2];

  // mark the index of the corner of the box for fast lookup
  obj->vertindex  = (local_supp[0] > 0) ? 1 : 0;
  obj->vertindex |= (local_supp[1] > 0) ? 2 : 0;
  obj->vertindex |= (local_supp[2] > 0) ? 4 : 0;

  // transform support point to global frame
  mjc_localToGlobal(res, mat, local_supp, pos);
}


// dot product between mjtNum and float
static inline mjtNum dot3f(const mjtNum a[3], const float b[3]) {
  return a[0]*(mjtNum)b[0] + a[1]*(mjtNum)b[1] + a[2]*(mjtNum)b[2];
}


// a mesh support vertex interior to a polygon merged from nearly coplanar faces (mapped to a single
// polygon but not on its outline) is not part of the polygonal geometry: replace it with the polygon
// outline vertex furthest along local_dir, which is the exact support with the polygon flat
static int meshOutlineSupport(const mjCCDObj* obj, const mjtNum local_dir[3], int vertid) {
  if (!obj->data.mesh.mesh_polynum || obj->data.mesh.mpolymapnum[vertid] != 1) {
    return vertid;
  }
  int poly = obj->data.mesh.polymap[obj->data.mesh.mpolymapadr[vertid]];
  const int* outline = obj->data.mesh.polyvert + obj->data.mesh.polyvertadr[poly];
  int noutline = obj->data.mesh.polyvertnum[poly];
  const float* verts = obj->data.mesh.vert;

  int best = vertid;
  mjtNum max = -mjMAX_LIMIT;
  for (int i=0; i < noutline; i++) {
    // vertex on the outline: not interior
    if (outline[i] == vertid) {
      return vertid;
    }
    mjtNum vdot = dot3f(local_dir, verts + 3*outline[i]);
    if (vdot > max) {
      max = vdot;
      best = outline[i];
    }
  }
  return best;
}


// mesh support function via exhaustive search
static void mjc_meshSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const float* verts = obj->data.mesh.vert;
  int nverts = obj->data.mesh.nvert;

  mjtNum local_dir[3];
  mulMatTVec3(local_dir, mat, dir);

  mjtNum max = -mjMAX_LIMIT;
  int imax = 0;

  // used cached results from previous search
  if (obj->vertindex >= 0) {
    imax = obj->vertindex;
    max = dot3f(local_dir, verts + 3*imax);
  }

  // search all vertices, find maximum dot product
  for (int i=0; i < nverts; i++) {
    mjtNum vdot = dot3f(local_dir, verts + 3*i);

    // update max
    if (vdot > max) {
      max = vdot;
      imax = i;
    }
  }

  // record vertex index of maximum
  obj->vertindex = imax = meshOutlineSupport(obj, local_dir, imax);

  local_dir[0] = (mjtNum)verts[3*imax + 0];
  local_dir[1] = (mjtNum)verts[3*imax + 1];
  local_dir[2] = (mjtNum)verts[3*imax + 2];

  // transform result to global frame
  mjc_localToGlobal(res, mat, local_dir, pos);
}


// rotate dir to local frame and return initial hillclimb vertex (dot product in max)
static inline int hillclimbSeed(mjtNum local_dir[3], mjtNum* max,
                                const mjCCDObj* obj, const mjtNum dir[3]) {
  int numvert = obj->data.mesh.graph[0];
  const int* vert_globalid = obj->data.mesh.graph + 2 + numvert;
  const float* verts = obj->data.mesh.vert;

  // rotate dir to geom local frame
  mulMatTVec3(local_dir, obj->mat, dir);

  // map direction to discrete 3x3x3 grid (-1, 0, 1); squared form matches unit |d_i| > 0.4
  mjtNum d0 = local_dir[0], d1 = local_dir[1], d2 = local_dir[2];
  mjtNum d0s = d0*d0, d1s = d1*d1, d2s = d2*d2;
  mjtNum thr2 = (mjtNum)0.16 * (d0s + d1s + d2s);
  int cx = (d0s > thr2) ? (d0 > 0 ? 2 : 0) : 1;
  int cy = (d1s > thr2) ? (d1 > 0 ? 2 : 0) : 1;
  int cz = (d2s > thr2) ? (d2 > 0 ? 2 : 0) : 1;
  int grid_idx = obj->data.mesh.extrema[cx*9 + cy*3 + cz];

  // warm start: pick the better of cached vertex vs grid seed; cold start: grid seed
  int imax = obj->meshindex >= 0 ? obj->meshindex : grid_idx;
  mjtNum best = dot3f(local_dir, verts + 3*vert_globalid[imax]);
  if (grid_idx != imax) {
    mjtNum seed_dot = dot3f(local_dir, verts + 3*vert_globalid[grid_idx]);
    if (seed_dot > best) {
      best = seed_dot;
      imax = grid_idx;
    }
  }
  *max = best;
  return imax;
}


// record hillclimb support vertex and transform to global frame
static inline void hillclimbFinish(mjtNum res[3], mjCCDObj* obj,
                                   const mjtNum local_dir[3], int imax) {
  int numvert = obj->data.mesh.graph[0];
  const int* vert_globalid = obj->data.mesh.graph + 2 + numvert;
  const float* verts = obj->data.mesh.vert;

  // record vertex index of maximum (local id)
  obj->meshindex = imax;

  // get resulting support vertex
  obj->vertindex = imax = meshOutlineSupport(obj, local_dir, vert_globalid[imax]);
  mjtNum local_res[3] = {
    (mjtNum)verts[3*imax + 0],
    (mjtNum)verts[3*imax + 1],
    (mjtNum)verts[3*imax + 2]
  };

  // transform result to global frame
  mjc_localToGlobal(res, obj->mat, local_res, obj->pos);
}


#ifdef mjUSESINGLE
// mesh support function via hill climbing using edge differences to avoid float32 rounding ties
static void mjc_hillclimbSupportSingle(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  int numvert = obj->data.mesh.graph[0];
  const int* vert_globalid = obj->data.mesh.graph + 2 + numvert;
  const float* verts = obj->data.mesh.vert;
  const int* hullblk = obj->data.mesh.hullblk;
  const float* edgevert = obj->data.mesh.hulledge_vert;
  const int* edgeid = obj->data.mesh.hulledge_id;

  mjtNum local_dir[3], max;
  int imax = hillclimbSeed(local_dir, &max, obj, dir);

  // hillclimb until no change using 4-wide SoA edge blocks and relative edge differences
  mjtNum4 dx = v4_splat(local_dir[0]);
  mjtNum4 dy = v4_splat(local_dir[1]);
  mjtNum4 dz = v4_splat(local_dir[2]);
  int prev, tie_steps = 0;
  const float* vc = verts + 3*vert_globalid[imax];
  do {
    prev = imax;
    mjtNum4 vcx = v4_splat(vc[0]);
    mjtNum4 vcy = v4_splat(vc[1]);
    mjtNum4 vcz = v4_splat(vc[2]);
    mjtNum best_delta = 0;
    mjtNum4 vbest = v4_splat(best_delta);
    int b0 = hullblk[2*prev];
    int b1 = hullblk[2*prev+1];
    for (int b=b0; b < b1; b++) {
      const float* ev = edgevert + 12*(mjtSize)b;
      mjtNum4 ex = v4_sub(v4_load_f32(ev + 0), vcx);
      mjtNum4 ey = v4_sub(v4_load_f32(ev + 4), vcy);
      mjtNum4 ez = v4_sub(v4_load_f32(ev + 8), vcz);
      mjtNum4 vdelta = v4_add(v4_add(v4_mul(dx, ex), v4_mul(dy, ey)), v4_mul(dz, ez));

      // update only if a lane beats best_delta (padded owner-vertex lanes give delta == 0)
      if (v4_any(v4_cmpgt(vdelta, vbest))) {
        mjtNum deltas[4];
        v4_store(deltas, vdelta);
        const int* ids = edgeid + 4*(mjtSize)b;
        for (int k=0; k < 4; k++) {
          if (deltas[k] > best_delta) {
            best_delta = deltas[k];
            imax = ids[k];
          }
        }
        vbest = v4_splat(best_delta);
      }
    }
    if (imax != prev) {
      vc = verts + 3*vert_globalid[imax];
      mjtNum dnew = dot3f(local_dir, vc);

      // cap non-increasing tie steps to prevent rounding cycles on flat faces
      if (dnew > max) {
        max = dnew;
      } else if (++tie_steps >= numvert) {
        break;
      }
    }
  } while (imax != prev);

  hillclimbFinish(res, obj, local_dir, imax);
}
#else
// mesh support function via hill climbing
static void mjc_hillclimbSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  const int* hullblk = obj->data.mesh.hullblk;
  const float* edgevert = obj->data.mesh.hulledge_vert;
  const int* edgeid = obj->data.mesh.hulledge_id;

  mjtNum local_dir[3], max;
  int imax = hillclimbSeed(local_dir, &max, obj, dir);

  // hillclimb until no change using 4-wide SoA edge blocks
  // scalar equivalent: dot3f(local_dir, edge_vert[k]) > max
  mjtNum4 dx = v4_splat(local_dir[0]);
  mjtNum4 dy = v4_splat(local_dir[1]);
  mjtNum4 dz = v4_splat(local_dir[2]);
  mjtNum4 vmax = v4_splat(max);
  int prev;
  do {
    prev = imax;
    int b0 = hullblk[2*imax];
    int b1 = hullblk[2*imax+1];
    for (int b=b0; b < b1; b++) {
      const float* ev = edgevert + 12*(mjtSize)b;
      mjtNum4 vx = v4_load_f32(ev + 0);
      mjtNum4 vy = v4_load_f32(ev + 4);
      mjtNum4 vz = v4_load_f32(ev + 8);
      mjtNum4 vdot = v4_add(v4_add(v4_mul(dx, vx), v4_mul(dy, vy)), v4_mul(dz, vz));

      // update only if a lane beats max (padded owner-vertex lanes never trigger strict >)
      if (v4_any(v4_cmpgt(vdot, vmax))) {
        mjtNum dots[4];
        v4_store(dots, vdot);
        const int* ids = edgeid + 4*(mjtSize)b;
        for (int k=0; k < 4; k++) {
          if (dots[k] > max) {
            max = dots[k];
            imax = ids[k];
          }
        }
        vmax = v4_splat(max);
      }
    }
  } while (imax != prev);

  hillclimbFinish(res, obj, local_dir, imax);
}
#endif  // mjUSESINGLE


// prism support function
static void mjc_prismSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  mjtNum local_dir[3];
  mulMatTVec3(local_dir, obj->mat, dir);

  int istart, ibest;
  mjtNum best, tmp;
  const mjtNum* prism = obj->data.hfield.prism;

  // find best vertex in halfspace determined by local_dir.z
  istart = local_dir[2] < 0 ? 0 : 3;
  ibest = istart;
  best = mju_dot3(prism + 3*istart, local_dir);
  for (int i=1; i < 3; i++) {
    if ((tmp = mju_dot3(prism + 3*(istart + i), local_dir)) > best) {
      ibest = istart + i;
      best = tmp;
    }
  }

  obj->vertindex = ibest;
  mjc_localToGlobal(res, obj->mat, prism + 3*ibest, obj->pos);
}


// hfield prism support when obj->mat is exact identity
static void mjc_prismSupportIdentity(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  const mjtNum* prism = obj->data.hfield.prism;
  int istart = dir[2] < 0 ? 0 : 3;
  int ibest = istart;
  mjtNum best = prism[3*istart]*dir[0] + prism[3*istart+1]*dir[1] + prism[3*istart+2]*dir[2];
  for (int i=1; i < 3; i++) {
    const mjtNum* v = prism + 3*(istart + i);
    mjtNum tmp = v[0]*dir[0] + v[1]*dir[1] + v[2]*dir[2];
    if (tmp > best) {
      ibest = istart + i;
      best = tmp;
    }
  }
  obj->vertindex = ibest;
  res[0] = prism[3*ibest+0] + obj->pos[0];
  res[1] = prism[3*ibest+1] + obj->pos[1];
  res[2] = prism[3*ibest+2] + obj->pos[2];
}


// initialize a virtual hfield triangular prism piece in hfield-local coordinates
static void mjc_initHFieldPrism(mjCCDObj* obj, int prism_id) {
  mjtNum* prism = obj->data.hfield.prism;

  // top vertices 3, 4, 5, with bottom vertices 0, 1, 2 directly below them at z = -size[3]
  mjc_hfieldTopTriangle(prism + 9, obj, prism_id);
  for (int k = 0; k < 3; k++) {
    prism[3*k + 0] = prism[3*(3 + k) + 0];
    prism[3*k + 1] = prism[3*(3 + k) + 1];
    prism[3*k + 2] = -obj->size[3];
  }
  obj->data.hfield.prism_id = prism_id;
  obj->support = isIdentityMat3(obj->mat) ? mjc_prismSupportIdentity : mjc_prismSupport;
}


// flex support function
static void mjc_flexSupport(mjtNum* restrict res, mjCCDObj* obj, const mjtNum* restrict dir) {
  int f = obj->flex;
  int dim = obj->data.flex.dim[f];

  // flex element
  if (obj->elem >= 0) {
    const int* edata = obj->data.flex.elem;
    const mjtNum* vert = obj->data.flex.vert_xpos;

    // find element vertex with largest projection along dir
    mju_copy3(res, vert+3*edata[0]);
    mjtNum best = mju_dot3(res, dir);
    for (int i=1; i <= dim; i++) {
      mjtNum dot = mju_dot3(vert+3*edata[i], dir);

      // better vertex found: assign
      if (dot > best) {
        best = dot;
        mju_copy3(res, vert+3*edata[i]);
      }
    }

    // add radius and margin/2
    mji_addToScl3(res, dir, obj->data.flex.xradius[f] + obj->margin/2);
    return;
  }

  // flex vertex
  else {
    const mjtNum* vert = obj->data.flex.vert_xpos + 3*obj->vert;
    mju_addScl3(res, vert, dir, obj->data.flex.xradius[f] + obj->margin/2);
    return;
  }
}


// box-section 1D flex element support function; includes margin/2 like mjc_flexSupport
static void mjc_flexBoxSupport(mjtNum res[3], mjCCDObj* obj, const mjtNum dir[3]) {
  mjc_boxSupport(res, obj, dir);
  if (obj->margin > 0) {
    mji_addToScl3(res, dir, obj->margin/2);
  }
}


// libccd support function
void mjccd_support(const void* _obj, const ccd_vec3_t* _dir, ccd_vec3_t* vec) {
  mjCCDObj *obj = (mjCCDObj *)_obj;
  mjtNum* res = vec->v;
  const mjtNum* dir = _dir->v;

  int f = obj->flex;
  if (f >= 0 && obj->geom_type == mjGEOM_FLEX) {
    int dim = obj->data.flex.dim[f];

    // flex element
    if (obj->elem >= 0) {
      const int* edata = obj->data.flex.elem;
      const mjtNum* vert = obj->data.flex.vert_xpos;

      // find element vertex with largest projection along dir
      mju_copy3(res, vert+3*edata[0]);
      mjtNum best = mju_dot3(res, dir);
      for (int i=1; i <= dim; i++) {
        mjtNum dot = mju_dot3(vert+3*edata[i], dir);

        // better vertex found: assign
        if (dot > best) {
          best = dot;
          mju_copy3(res, vert+3*edata[i]);
        }
      }

      // add radius and margin/2
      mju_addToScl3(res, dir, obj->data.flex.xradius[f] + obj->margin/2);
      return;
    }

    // flex vertex
    else {
      const mjtNum* vert = obj->data.flex.vert_xpos + 3*obj->vert;
      mju_addScl3(res, vert, dir, obj->data.flex.xradius[f] + obj->margin/2);
      return;
    }
  }

  const float* vertdata;
  int ibest, numvert, change, locid;
  mjtNum tmp, vdot;

  const mjtNum* size = obj->size;          // geom sizes
  mjtNum local_dir[3];                    // direction in geom local frame

  // rotate dir to geom local frame
  mju_mulMatTVec3(local_dir, obj->mat, dir);

  // compute result according to geom type
  switch ((mjtGeom) obj->geom_type) {
  case mjGEOM_SPHERE:
    mju_scl3(res, local_dir, size[0]);
    break;

  case mjGEOM_CAPSULE:
    // start with sphere
    mju_scl3(res, local_dir, size[0]);

    // add cylinder contribution
    res[2] += mju_sign(local_dir[2]) * size[1];
    break;

  case mjGEOM_ELLIPSOID:
    // find support point on unit sphere: scale dir by ellipsoid sizes and renormalize
    for (int i=0; i < 3; i++) {
      res[i] = local_dir[i] * size[i];
    }
    mju_normalize3(res);

    // transform to ellipsoid
    for (int i=0; i < 3; i++) {
      res[i] *= size[i];
    }
    break;

  case mjGEOM_CYLINDER:
    // set result in XY plane: support on circle
    tmp = mju_sqrt(local_dir[0]*local_dir[0] + local_dir[1]*local_dir[1]);
    if (tmp > mjMINVAL) {
      res[0] = local_dir[0]/tmp*size[0];
      res[1] = local_dir[1]/tmp*size[0];
    } else {
      res[0] = res[1] = 0;
    }

    // set result in Z direction
    res[2] = mju_sign(local_dir[2]) * size[1];
    break;

  case mjGEOM_CONE: {
    // support on the rim of the top or bottom disk
    tmp = mju_sqrt(local_dir[0]*local_dir[0] + local_dir[1]*local_dir[1]);
    int top = size[2]*tmp + size[1]*local_dir[2] >= size[0]*tmp - size[1]*local_dir[2];
    mjtNum radius = top ? size[2] : size[0];
    if (tmp > mjMINVAL) {
      res[0] = local_dir[0]/tmp*radius;
      res[1] = local_dir[1]/tmp*radius;
    } else {
      res[0] = res[1] = 0;
    }
    res[2] = top ? size[1] : -size[1];
    break;
  }

  case mjGEOM_BOX:
    for (int i=0; i < 3; i++) {
      res[i] = mju_sign(local_dir[i]) * size[i];
    }
    break;

  case mjGEOM_MESH:
  case mjGEOM_SDF:
    // init search
    vertdata = obj->data.mesh.vert;
    tmp = -1E+10;
    ibest = -1;

    // no graph data: exhaustive search
    if (obj->data.mesh.graph == NULL) {
      // search all vertices, find best
      for (int i=0; i < obj->data.mesh.nvert; i++) {
        // vdot = dot(vertex, dir)
        vdot = dot3f(local_dir, vertdata + 3*i);

        // update best
        if (vdot > tmp) {
          tmp = vdot;
          ibest = i;
        }
      }

      // record best vertex index, in globalid format
      obj->meshindex = ibest;
    }

    // hill-climb using graph data
    else {
      // get info
      numvert = obj->data.mesh.graph[0];
      const int* vert_edgeadr = obj->data.mesh.graph + 2;
      const int* vert_globalid = obj->data.mesh.graph + 2 + numvert;
      const int* edge_localid = obj->data.mesh.graph + 2 + 2*numvert;

      // init with first vertex in convex hull or warmstart
      ibest = obj->meshindex < 0 ? 0 : obj->meshindex;
      tmp = dot3f(local_dir, vertdata + 3*vert_globalid[ibest]);

      // hill-climb until no change
      change = 1;
      while (change) {
        // look for improvement in ibest neighborhood
        change = 0;
        int i = vert_edgeadr[ibest];
        while ((locid=edge_localid[i]) >= 0) {
          // vdot = dot(vertex, local_dir)
          vdot = dot3f(local_dir, vertdata + 3*vert_globalid[locid]);

          // update best
          if (vdot > tmp) {
            tmp = vdot;
            ibest = locid;
            change = 1;
          }

          // advance to next edge
          i++;
        }
      }

      // record best vertex index, in locid format
      obj->meshindex = ibest;

      // map best index to globalid
      ibest = vert_globalid[ibest];
    }

    // sanity check, SHOULD NOT OCCUR
    if (ibest < 0) {
      mju_warning("mesh_support could not find support vertex");
      mju_zero3(res);
    }

    // copy best vertex (on a polygon outline)
    else {
      ibest = meshOutlineSupport(obj, local_dir, ibest);
      for (int i=0; i < 3; i++) {
        res[i] = (mjtNum)vertdata[3*ibest + i];
      }
    }
    break;

  case mjGEOM_HFIELD:
    mjc_prismSupport(res, obj, dir);
    mju_addToScl3(res, dir, obj->margin/2);
    return;

  default:
    mjERROR("ccd support function is undefined for geom type %d", obj->geom_type);
  }

  // add local_dir*margin/2 to result
  for (int i=0; i < 3; i++) {
    res[i] += local_dir[i] * obj->margin/2;
  }

  // rotate result to global frame
  mju_mulMatVec3(res, obj->mat, res);

  // add geom position
  mju_addTo3(res, obj->pos);
}

// ------------------------------------------------------------------------------------------------

// initialize support function and mesh/hfield data for a CCD object
static void mjc_initCCDObjSupport(mjCCDObj* obj, const mjModel* m, int dataid) {
  switch ((mjtGeom) obj->geom_type) {
  case mjGEOM_ELLIPSOID:
    obj->support = mjc_ellipsoidSupport;
    break;
  case mjGEOM_MESH:
  case mjGEOM_SDF:
    if (dataid >= 0) {
      int vertadr = m->mesh_vertadr[dataid];
      int polyadr = m->mesh_polyadr[dataid];
      int nvert = m->mesh_vertnum[dataid];

      // small meshes use brute-force search, skip graph and hull lookups
      int graphadr = nvert < mjMESH_HILLCLIMB_MIN ? -1 : m->mesh_graphadr[dataid];
      int hvadr = graphadr < 0 ? -1 : m->mesh_hullvertadr[dataid];
      if (hvadr < 0) {
        obj->data.mesh.graph = NULL;
        obj->data.mesh.extrema = NULL;
        obj->support = mjc_meshSupport;
      } else {
        obj->data.mesh.graph = m->mesh_graph + graphadr;
        obj->data.mesh.extrema = m->mesh_extrema + 27*dataid;
        obj->data.mesh.hullblk = m->mesh_hullblk + 2*(mjtSize)hvadr;
        obj->data.mesh.hulledge_vert = m->mesh_hulledge_vert;
        obj->data.mesh.hulledge_id = m->mesh_hulledge_id;
#ifdef mjUSESINGLE
        obj->support = mjc_hillclimbSupportSingle;
#else
        obj->support = mjc_hillclimbSupport;
#endif
      }
      obj->data.mesh.vert = m->mesh_vert + 3*vertadr;
      obj->data.mesh.nvert = nvert;
      obj->data.mesh.mpolymapadr = m->mesh_polymapadr + vertadr;
      obj->data.mesh.mpolymapnum = m->mesh_polymapnum + vertadr;
      obj->data.mesh.polymap = m->mesh_polymap;
      obj->data.mesh.polynormal = m->mesh_polynormal + 3*polyadr;
      obj->data.mesh.polyvertadr = m->mesh_polyvertadr + polyadr;
      obj->data.mesh.polyvertnum = m->mesh_polyvertnum + polyadr;
      obj->data.mesh.polyvert = m->mesh_polyvert;
      obj->data.mesh.mesh_polynum = m->mesh_polynum[dataid];
    } else {
      obj->support = NULL;
    }
    break;
  case mjGEOM_SPHERE:
    obj->support = mjc_sphereSupport;
    break;
  case mjGEOM_CAPSULE:
    obj->support = mjc_capsuleSupport;
    break;
  case mjGEOM_CYLINDER:
    obj->support = mjc_cylinderSupport;
    break;
  case mjGEOM_CONE:
    obj->support = mjc_coneSupport;
    break;
  case mjGEOM_BOX:
    obj->support = mjc_boxSupport;
    break;
  case mjGEOM_HFIELD:
    obj->support = mjc_prismSupport;
    obj->data.hfield.prism_id = -1;
    if (dataid >= 0) {
      obj->data.hfield.hfield_nrow = m->hfield_nrow[dataid];
      obj->data.hfield.hfield_ncol = m->hfield_ncol[dataid];
      mju_copy(obj->size, m->hfield_size + 4*dataid, 4);
      obj->data.hfield.hfield_data = m->hfield_data + m->hfield_adr[dataid];
    }
    break;
  default:
    obj->support = NULL;
    break;
  }
}


// initialize common default fields on a CCD object
static inline void initCCDObjBase(mjCCDObj* obj, int geom, int site, mjtNum margin) {
  obj->geom = geom;
  obj->site = site;
  obj->margin = margin;
  obj->center = mjc_center;
  obj->vertindex = -1;
  obj->meshindex = -1;
  obj->nsupp = 0;
  obj->flex = -1;
  obj->elem = -1;
  obj->vert = -1;
  mju_zero4(obj->rotate);
  obj->rotate[0] = 1;
}


// initialize a CCD object
void mjc_initCCDObj(mjCCDObj* obj, const mjModel* m, const mjData* d, int g, mjtNum margin) {
  initCCDObjBase(obj, g, -1, margin);
  if (g >= 0) {
    mju_copy(obj->size, m->geom_size+3*g, 3);
    if (d) {
      mju_copy(obj->pos, d->geom_xpos+3*g, 3);
      mju_copy(obj->mat, d->geom_xmat+9*g, 9);
    }
    obj->geom_type = m->geom_type[g];
    mjc_initCCDObjSupport(obj, m, m->geom_dataid[g]);
  } else {
    obj->geom_type = mjGEOM_FLEX;
    obj->data.flex.dim = m->flex_dim;
    obj->support = mjc_flexSupport;
    obj->data.flex.aabb = d ? d->flexelem_aabb : NULL;
    obj->data.flex.elemadr = m->flex_elemadr;
    obj->data.flex.vert_xpos = d ? d->flexvert_xpos : NULL;
    obj->data.flex.vertadr = m->flex_vertadr;
    obj->data.flex.xradius = m->flex_radius;
    obj->data.flex.elemdataadr = m->flex_elemdataadr;
    obj->data.flex.elem = m->flex_elem;
  }
}


// initialize a CCD object from a site
void mjc_initCCDObjSite(mjCCDObj* obj, const mjModel* m, const mjData* d, int s, mjtNum margin) {
  initCCDObjBase(obj, -1, s, margin);
  if (s >= 0 && s < m->nsite) {
    int dataid = m->site_dataid[s];
    mju_copy3(obj->size, m->site_size+3*s);
    obj->size[3] = 0;
    obj->geom_type = m->site_type[s];
    if (obj->geom_type == mjGEOM_MESH && dataid >= 0) {
      mjtNum xquat[4];
      mji_mulQuat(xquat, d->site_xquat+4*s, m->mesh_quat+4*dataid);
      mji_quat2Mat(obj->mat, xquat);
      mji_mulMatVec3(obj->pos, d->site_xmat+9*s, m->mesh_pos+3*dataid);
      mju_addTo3(obj->pos, d->site_xpos+3*s);
    } else {
      mju_copy3(obj->pos, d->site_xpos+3*s);
      mju_copy9(obj->mat, d->site_xmat+9*s);
    }
    mjc_initCCDObjSupport(obj, m, dataid);
  }
}


// set flex data for CCD object
static void mjc_setCCDObjFlex(mjCCDObj* obj, const mjModel* m, const mjData* d,
                              int flex, int elem, int vert) {
  obj->flex = flex;
  obj->elem = elem;
  obj->vert = vert;
  if (flex >= 0) {
    obj->data.flex.vert_xpos += 3 * obj->data.flex.vertadr[flex];
    if (elem >= 0) {
      int dim = obj->data.flex.dim[flex];
      obj->data.flex.aabb += 6 * (obj->data.flex.elemadr[flex] + elem);
      obj->data.flex.elem += obj->data.flex.elemdataadr[flex] + elem * (dim + 1);
      if (d && dim == 1 && mj_rodBoxElem(m, d, flex, elem, obj->pos, obj->mat, obj->size)) {
        obj->geom_type = mjGEOM_BOX;
        obj->support = mjc_flexBoxSupport;
      }
    }
  }
}


// compare new contact to previous contacts, return 1 if it is far from all of them
static int mjc_isDistinctContact(const mjPreContact* con, int ncon, mjtNum tolerance) {
  const mjtNum* last_pos = con[ncon-1].pos;
  for (int i=0; i < ncon-1; i++) {
    if (mju_dist3(con[i].pos, last_pos) <= tolerance) {
      return 0;
    }
  }
  return 1;
}


// in-place rotation of spatial frame around given point of origin
static void rotateFrame(const mjtNum origin[3], const mjtNum rot[9],
                        mjtNum xmat[9], mjtNum xpos[3]) {
  mjtNum mat[9], vec[3], rel[3];

  // rotate frame: xmat = rot*xmat
  mji_mulMatMat3(mat, rot, xmat);
  mju_copy9(xmat, mat);

  // vector to rotation origin: rel = origin - xpos
  mju_sub3(rel, origin, xpos);

  // displacement of origin due to rotation: vec = rot*rel - rel
  mji_mulMatVec3(vec, rot, rel);
  mju_subFrom3(vec, rel);

  // correct xpos by subtracting displacement: xpos = xpos - vec
  mju_subFrom3(xpos, vec);
}


// return number of contacts supported by a single pass of narrowphase
int mjc_maxContacts(const mjModel* m, int type1, int type2) {
  // single pass not supported for libccd
  if (mjDISABLED(mjDSBL_NATIVECCD)) {
    return 1;
  }

  // always return up to 8 contacts for box-box collision in one pass
  if (type1 == mjGEOM_BOX && type2 == mjGEOM_BOX) {
    return 8;
  }

  // multicontact isn't available
  if (mjDISABLED(mjDSBL_MULTICCD)) {
    return 1;
  }

  // geoms with flat faces
  int hasface1 = (type1 == mjGEOM_BOX || type1 == mjGEOM_MESH || type1 == mjGEOM_CYLINDER ||
                  type1 == mjGEOM_HFIELD || type1 == mjGEOM_CONE);
  int hasface2 = (type2 == mjGEOM_BOX || type2 == mjGEOM_MESH || type2 == mjGEOM_CYLINDER ||
                  type2 == mjGEOM_HFIELD || type2 == mjGEOM_CONE);

  // geoms with only edges
  int hasedge1 = (type1 == mjGEOM_CAPSULE);
  int hasedge2 = (type2 == mjGEOM_CAPSULE);

  // colliding geoms with flat faces
  if (hasface1 && hasface2) {
    return 4;
  }

  // colliding geoms with edges
  if ((hasedge1 && hasface2) || (hasface1 && hasedge2) || (hasedge1 && hasedge2)) {
    return 2;
  }

  // not supported for other geom types
  return 1;
}


// single-piece convex-convex collision (sub_g1/sub_g2 >= 0 select virtual hfield prisms or pieces)
int mjc_SubConvex(const mjModel* m, mjData* d, mjPreContact* con, int g1, int sub_g1,
                  int g2, int sub_g2, mjtNum margin) {
  // init ccd objects
  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m, d, g1, margin);
  mjc_initCCDObj(&obj2, m, d, g2, margin);
  if (sub_g1 >= 0 && obj1.geom_type == mjGEOM_HFIELD) {
    mjc_initHFieldPrism(&obj1, sub_g1);
  }
  if (sub_g2 >= 0 && obj2.geom_type == mjGEOM_HFIELD) {
    mjc_initHFieldPrism(&obj2, sub_g2);
  }
  int max_contacts = mjc_maxContacts(m, obj1.geom_type, obj2.geom_type);

  // ellipsoid (including sphere) geoms don't require multiple contacts
  int isellipsoid1 = (obj1.geom_type == mjGEOM_ELLIPSOID || obj1.geom_type == mjGEOM_SPHERE);
  int isellipsoid2 = (obj2.geom_type == mjGEOM_ELLIPSOID || obj2.geom_type == mjGEOM_SPHERE);

  // find initial contact
  int ncon = mjc_penetration(m, d, &obj1, &obj2, con, max_contacts, margin);

  // fix normal for libccd
  if (mjDISABLED(mjDSBL_NATIVECCD) && ncon && g1 >= 0 && g2 >= 0) {
    mjc_fixNormal(m, d, con, g1, g2);
  }

  // no additional contacts needed
  if (max_contacts > 1 || isellipsoid1 || isellipsoid2 || sub_g1 >= 0 || sub_g2 >= 0) {
    return ncon;
  }

  // look for additional contacts
  if (ncon == 1 && !mjDISABLED(mjDSBL_MULTICCD)) {
    // multiCCD parameters
    const mjtNum relative_tolerance = 1e-3;
    const mjtNum perturbation_angle = 1e-3;

    // complete frame of initial contact
    mjtNum frame[9];
    mju_copy3(frame, con[0].normal);
    mju_zero(frame+3, 6);
    mju_makeFrame(frame);

    // tolerance for determining if newly found contacts are distinct
    const mjtNum tolerance = relative_tolerance * mju_min(m->geom_rbound[g1], m->geom_rbound[g2]);

    // axes and rotation angles for perturbation test
    mjtNum* axes[2] = {frame+3, frame+6};
    mjtNum angles[2] = {-perturbation_angle, perturbation_angle};

    // rotate both geoms, search for new contacts
    for (int axis_id = 0; axis_id < 2; ++axis_id) {
      for (int angle_id = 0; angle_id < 2; ++angle_id) {
        mjtNum* axis = axes[axis_id];
        mjtNum angle = angles[angle_id];

        // make rotation matrix rot
        mjtNum quat[4], rot[9];
        mju_axisAngle2Quat(quat, axis, angle);
        mji_quat2Mat(rot, quat);

        // rotate g1 around initial contact point
        rotateFrame(con[0].pos, rot, obj1.mat, obj1.pos);

        // inversely rotate g2 around initial contact point
        mjtNum invrot[9];
        mju_transpose(invrot, rot, 3, 3);
        rotateFrame(con[0].pos, invrot, obj2.mat, obj2.pos);

        // search for new contact
        int n = mjc_penetration(m, d, &obj1, &obj2, con + ncon, 1, margin);
        if (mjDISABLED(mjDSBL_NATIVECCD) && n && g1 >= 0 && g2 >= 0) {
          mjc_fixNormal(m, d, con + ncon, g1, g2);
        }

        // check new contact
        if (n && mjc_isDistinctContact(con, ncon + 1, tolerance)) {
          // set penetration of new point to equal that of initial point
          con[ncon].dist = con[0].dist;
          // add new point
          ncon += 1;
        }

        // reset positions and orientations of g1 and g2
        mju_copy3(obj1.pos, d->geom_xpos+3*g1);
        mju_copy9(obj1.mat, d->geom_xmat+9*g1);
        mju_copy3(obj2.pos, d->geom_xpos+3*g2);
        mju_copy9(obj2.mat, d->geom_xmat+9*g2);
      }
    }
  }
  return ncon;
}


// multi-point convex-convex collision, using ccd
int mjc_Convex(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  return mjc_SubConvex(m, d, con, g1, -1, g2, -1, margin);
}


// subtract two float3 vectors into mjtNum[3]
static inline void sub3f(mjtNum res[3], const float* a, const float* b) {
  res[0] = (mjtNum)a[0] - (mjtNum)b[0];
  res[1] = (mjtNum)a[1] - (mjtNum)b[1];
  res[2] = (mjtNum)a[2] - (mjtNum)b[2];
}


// return whether a mesh polygon vertex lies within plane margin and not above mesh center
static inline int planeVertValid(const float* vert, int vi, const mjtNum local_n[3], mjtNum limit) {
  const float* v = vert + 3*vi;
  return local_n[0]*(mjtNum)v[0] + local_n[1]*(mjtNum)v[1] + local_n[2]*(mjtNum)v[2] <= limit;
}


// return next step >= start in [start, nhull) whose vertex satisfies planeVertValid, or nhull
static inline int nextPlaneVert(const float* vert, const int* idx, int nhull, int a, int start,
                                const mjtNum local_n[3], mjtNum limit) {
  for (int s = start; s < nhull; s++) {
    int vi = idx[(a + s) % nhull];
    if (planeVertValid(vert, vi, local_n, limit)) {
      return s;
    }
  }
  return nhull;
}


// compute squared magnitude of twice the triangle area (ac x (vp - va)) for float vertices
static inline mjtNum triCross2f(const mjtNum ac[3], const float* va, const float* vp) {
  mjtNum diff[3], cr[3];
  sub3f(diff, vp, va);
  mji_cross(cr, ac, diff);
  return mju_dot3(cr, cr);
}


// prune valid vertices of a convex polygon to a maximum-area quadrilateral using anchor a
// returns number of vertices kept in res (res[0] == a)
static inline int hull4f(int res[4], const float* hull, const int* idx, int nhull, int a,
                         const mjtNum local_n[3], mjtNum limit) {
  res[0] = a;
  if (nhull <= 4) {
    for (int i = 1; i < nhull; i++) {
      res[i] = (a + i) % nhull;
    }
    return nhull;
  }

  int steps[4];
  int n = 1;
  for (int s = 1; s < nhull; s++) {
    int k = (a + s) % nhull;
    if (planeVertValid(hull, idx[k], local_n, limit)) {
      steps[n - 1] = s;
      if (n < 4) {
        res[n] = k;
      }
      n++;
      if (n == 5) {
        break;
      }
    }
  }
  if (n <= 4) {
    return n;
  }

  // exact O(nhull) two-pointer sweep over valid vertices anchored at a
  const float* va = hull + 3*idx[a];
  int sb = steps[0];
  int sb_next = steps[1];
  int sc = sb_next;
  int sd = steps[2];
  int sd_next = steps[3];
  mjtNum best = -1;
  while (sc < nhull) {
    if (sd <= sc) {
      sd = sd_next;
      if (sd >= nhull) {
        break;
      }
      sd_next = nextPlaneVert(hull, idx, nhull, a, sd + 1, local_n, limit);
    }
    int c = (a + sc) % nhull;
    mjtNum ac[3];
    sub3f(ac, hull + 3*idx[c], va);
    if (mju_dot3(ac, ac) == 0) {
      sc = nextPlaneVert(hull, idx, nhull, a, sc + 1, local_n, limit);
      continue;
    }

    mjtNum bb = triCross2f(ac, va, hull + 3*idx[(a + sb) % nhull]);
    while (sb_next < sc) {
      mjtNum bn = triCross2f(ac, va, hull + 3*idx[(a + sb_next) % nhull]);
      if (bn < bb) {
        break;
      }
      sb = sb_next;
      bb = bn;
      sb_next = nextPlaneVert(hull, idx, nhull, a, sb + 1, local_n, limit);
    }
    mjtNum dd = triCross2f(ac, va, hull + 3*idx[(a + sd) % nhull]);
    while (sd_next < nhull) {
      mjtNum dn = triCross2f(ac, va, hull + 3*idx[(a + sd_next) % nhull]);
      if (dn < dd) {
        break;
      }
      sd = sd_next;
      dd = dn;
      sd_next = nextPlaneVert(hull, idx, nhull, a, sd + 1, local_n, limit);
    }

    int b = (a + sb) % nhull;
    int d = (a + sd) % nhull;
    mjtNum bd[3], cr[3];
    sub3f(bd, hull + 3*idx[d], hull + 3*idx[b]);
    mji_cross(cr, ac, bd);
    mjtNum area2 = mju_dot3(cr, cr);
    if (area2 > best) {
      best = area2;
      res[0] = a, res[1] = b, res[2] = c, res[3] = d;
    }
    sc = nextPlaneVert(hull, idx, nhull, a, sc + 1, local_n, limit);
  }
  return 4;
}

// plane-convex collision
int mjc_PlaneConvex(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  const mjtNum* pos1 = d->geom_xpos + 3*g1;
  const mjtNum* mat1 = d->geom_xmat + 9*g1;
  const mjtNum* pos2 = d->geom_xpos + 3*g2;
  const mjtNum* mat2 = d->geom_xmat + 9*g2;

  mjtNum diff[3], normal[3] = {mat1[2], mat1[5], mat1[8]};
  mjCCDObj obj;
  mjc_initCCDObj(&obj, m, d, g2, 0);

  // get support point in negative plane normal direction
  mjtNum v[3], dir[3] = {-mat1[2], -mat1[5], -mat1[8]};
  obj.support(v, &obj, dir);

  // compute normal distance, return if too far
  mju_sub3(diff, v, pos1);
  mjtNum dist = mju_dot3(normal, diff);
  if (dist > margin) {
    return 0;
  }

  // always include the support point (deepest contact) as the first contact
  con[0].dist = dist;
  mju_copy3(con[0].pos, v);
  mju_addToScl3(con[0].pos, normal, -dist/2);
  mju_copy3(con[0].normal, normal);
  mju_zero3(con[0].tangent);

  // geom without mesh data (e.g. ellipsoid): return single contact only
  if ((obj.geom_type != mjGEOM_MESH && obj.geom_type != mjGEOM_SDF) ||
      m->geom_dataid[g2] < 0 || !obj.data.mesh.mesh_polynum || obj.vertindex < 0) {
    return 1;
  }

  // mesh polygon data
  int vertadr = m->mesh_vertadr[m->geom_dataid[g2]];
  int polyadr = m->mesh_polyadr[m->geom_dataid[g2]];
  int polymapadr = m->mesh_polymapadr[vertadr+obj.vertindex];
  int polymapnum = m->mesh_polymapnum[vertadr+obj.vertindex];

  // find mesh face with normal most anti-aligned with plane normal
  int best_poly = -1;
  mjtNum best_dot = 1;
  mjtNum local_normal[3];
  mju_mulMatTVec3(local_normal, mat2, normal);

  for (int i = 0; i < polymapnum; i++) {
    int idx = m->mesh_polymap[polymapadr+i];
    const mjtNum* pn = m->mesh_polynormal + 3*(polyadr + idx);
    mjtNum ndot = pn[0]*local_normal[0] + pn[1]*local_normal[1] + pn[2]*local_normal[2];
    if (ndot < best_dot) {
      best_dot = ndot;
      best_poly = idx;
    }
  }

  // no suitable face found
  if (best_poly < 0) {
    return 1;
  }

  // get all vertices of the best polygon face
  int face_vertadr = m->mesh_polyvertadr[polyadr + best_poly];
  int face_vertnum = m->mesh_polyvertnum[polyadr + best_poly];
  const float* vertdata = m->mesh_vert + 3*vertadr;
  const int* face_polyvert = m->mesh_polyvert + face_vertadr;

  // find obj.vertindex within the face to use as the fixed anchor for pruning
  int a = 0;
  for (int i = 0; i < face_vertnum; i++) {
    if (face_polyvert[i] == obj.vertindex) {
      a = i;
      break;
    }
  }

  // local height bound combining plane margin (offset + d <= margin) and mesh-center test (d <= 0)
  mjtNum limit = 0;
  if (face_vertnum > 4) {
    mju_sub3(diff, pos2, pos1);
    limit = mju_min(margin - mju_dot3(normal, diff), 0);
  }

  // filter to valid vertices and prune to 4 supporting contacts
  int ncon = 1, indices[4];
  int n = hull4f(indices, vertdata, face_polyvert, face_vertnum, a, local_normal, limit);

  // add supporting face vertices (skip the anchor vertex)
  for (int i = 1; i < n; i++) {
    mjtNum local_vert[3] = {
      (mjtNum)vertdata[3*face_polyvert[indices[i]] + 0],
      (mjtNum)vertdata[3*face_polyvert[indices[i]] + 1],
      (mjtNum)vertdata[3*face_polyvert[indices[i]] + 2]
    };
    mjtNum pnt[3];
    mjc_localToGlobal(pnt, mat2, local_vert, pos2);

    mju_sub3(diff, pnt, pos1);
    mjtNum vdist = mju_dot3(normal, diff);

    // skip vertex if above margin or above mesh center
    mju_sub3(diff, pnt, pos2);
    if (vdist > margin || mju_dot3(normal, diff) > 0) {
      continue;
    }
    con[ncon].dist = vdist;
    mju_copy3(con[ncon].pos, pnt);
    mju_addToScl3(con[ncon].pos, normal, -vdist/2);
    mju_copy3(con[ncon].normal, normal);
    mju_zero3(con[ncon].tangent);
    ncon++;
  }

  return ncon;
}


//----------------------------  heightfield collisions ---------------------------------------------


// fallback entry point for heightfield collisions (used by mj_geomDistance and direct table calls)
int mjc_ConvexHField(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2,
                     mjtNum margin) {
  int rmin, rmax, cmin, cmax;
  mjtNum zmin;
  if (!mjc_hfieldSubgridGeom(m, d, g1, g2, margin, &rmin, &rmax, &cmin, &cmax, &zmin)) {
    return 0;
  }

  int hid = m->geom_dataid[g1];
  int ncol = m->hfield_ncol[hid];
  int nc = ncol - 1;
  mjtNum size2 = m->hfield_size[4*hid + 2];
  const float* hdata = m->hfield_data + m->hfield_adr[hid];
  mjtNum tol2 = mjc_dedupeTol2(m->geom_rbound[g1], m->geom_rbound[g2]);

  // collide prisms in row-major order, merging contacts shared across prism edges and vertices
  int ncon = 0;
  int has_rej = 0;
  mjPreContact best_rej;
  int conprism[mjMAXCONPAIR];
  mjPreContact tmp[4];
  for (int r = rmin; r < rmax && ncon < mjMAXCONPAIR; r++) {
    for (int c = cmin; c < cmax && ncon < mjMAXCONPAIR; c++) {
      int mask = mjc_hfieldCellMask(hdata, ncol, size2, r, c, zmin);
      for (int tri = 0; tri < 2 && ncon < mjMAXCONPAIR; tri++) {
        if (!(mask & (1 << tri))) {
          continue;
        }
        int prism = mjc_hfieldPrismId(r, c, tri, nc);
        int k = mjc_SubConvex(m, d, tmp, g1, prism, g2, -1, margin);
        if (k < 0) {
          if (!has_rej || tmp[0].dist < best_rej.dist) {
            best_rej = tmp[0];
            has_rej = 1;
          }
          continue;
        }
        for (int i = 0; i < k && ncon < mjMAXCONPAIR; i++) {
          int dup = 0;
          for (int j = 0; j < ncon && !dup; j++) {
            dup = mjc_dedupePreContact(con + j, tmp + i, tol2,
                                       mjc_isAdjacent(m, g1, conprism[j], prism));
          }
          if (!dup) {
            conprism[ncon] = prism;
            con[ncon++] = tmp[i];
          }
        }
      }
    }
  }
  // safety net: if penetrating prisms were found but all rejected, keep the deepest uncorrected one
  if (ncon == 0 && has_rej) {
    con[0] = best_rej;
    ncon = 1;
  }
  return ncon;
}


//--------------------------- fix contact frame normal ---------------------------------------------

// compute normal for point inside unit-scaled ellipsoid, using ray-projection SQP
static int mjc_ellipsoidInside(mjtNum nrm[3], const mjtNum pos[3], const mjtNum size[3]) {
  // algorithm constants
  const int maxiter = 30;
  const mjtNum tolerance = 1e-6;

  // precompute quantities
  mjtNum S2inv[3] = {1/(size[0]*size[0]), 1/(size[1]*size[1]), 1/(size[2]*size[2])};
  mjtNum C = pos[0]*pos[0]*S2inv[0] + pos[1]*pos[1]*S2inv[1] + pos[2]*pos[2]*S2inv[2] - 1;
  if (C > 0) {
    return 0;
  }

  // normalize initial normal (just in case)
  mju_normalize3(nrm);

  // main iteration
  int iter;
  for (iter=0; iter < maxiter; iter++) {
    // coefficients and determinant of quadratic
    mjtNum A = nrm[0]*nrm[0]*S2inv[0] + nrm[1]*nrm[1]*S2inv[1] + nrm[2]*nrm[2]*S2inv[2];
    mjtNum B = pos[0]*nrm[0]*S2inv[0] + pos[1]*nrm[1]*S2inv[1] + pos[2]*nrm[2]*S2inv[2];
    mjtNum det = B*B - A*C;
    if (det < mjMINVAL || A < mjMINVAL) {
      return (iter > 0);
    }

    // ray intersection with ellipse: pos + x*nrm, x>=0
    mjtNum x = (-B + mju_sqrt(det))/A;
    if (x < 0) {
      return (iter > 0);
    }

    // new point on ellipsoid
    mjtNum pnt[3];
    mju_addScl3(pnt, pos, nrm, x);

    // normal at new point
    mjtNum newnrm[3] = {pnt[0]*S2inv[0], pnt[1]*S2inv[1], pnt[2]*S2inv[2]};
    mju_normalize3(newnrm);

    // save change and assign
    mjtNum change = mju_dist3(nrm, newnrm);
    mju_copy3(nrm, newnrm);

    // terminate if converged
    if (change < tolerance) {
      break;
    }
  }

  return 1;
}


// compute normal for point outside unit-scaled ellipsoid, using diagonal QCQP
static int mjc_ellipsoidOutside(mjtNum nrm[3], const mjtNum pos[3], const mjtNum size[3]) {
  // algorithm constants
  const int maxiter = 30;
  const mjtNum tolerance = 1e-6;

  // precompute quantities
  mjtNum S2[3] = {size[0]*size[0], size[1]*size[1], size[2]*size[2]};
  mjtNum minS2 = mju_min(S2[0], mju_min(S2[1], S2[2]));
  mjtNum PS[3] = {pos[0]*size[0], pos[1]*size[1], pos[2]*size[2]};

  // main iteration
  mjtNum la = 0;
  for (int iter=0; iter < maxiter; iter++) {
    // precompute 1/(s^2+la) and pos*s/(s^2+la)
    mjtNum R[3] = {1/(S2[0]+la), 1/(S2[1]+la), 1/(S2[2]+la)};
    mjtNum U[3] = {PS[0]*R[0], PS[1]*R[1], PS[2]*R[2]};
    mjtNum U2[3] = {U[0]*U[0], U[1]*U[1], U[2]*U[2]};

    // value
    mjtNum val = U2[0] + U2[1] + U2[2] - 1;
    if (val < tolerance) {
      break;
    }

    // derivative
    mjtNum deriv = -2*(U2[0]*R[0] + U2[1]*R[1] + U2[2]*R[2]);
    if (deriv > -mjMINVAL) {
      break;
    }

    // delta (relative to smallest denominator s^2+la)
    mjtNum delta = -val/deriv;
    if (delta < tolerance*(minS2 + la)) {
      break;
    }

    // update
    la += delta;
  }

  // compute normal given lambda
  nrm[0] = pos[0]/(S2[0]+la);
  nrm[1] = pos[1]/(S2[1]+la);
  nrm[2] = pos[2]/(S2[2]+la);
  mju_normalize3(nrm);

  return 1;
}


// fix normals if required
void mjc_fixNormal(const mjModel* m, const mjData* d, mjPreContact* con, int g1, int g2) {
  // get geom ids and types
  int gid[2] = {g1, g2};
  mjtGeom type[2];
  for (int i=0; i < 2; i++) {
    if (gid[i] < 0) {
      type[i] = mjGEOM_NONE;
    } else {
      type[i] = m->geom_type[gid[i]];
    }

    // set to mjGEOM_NONE if type cannot be processed
    if (type[i] != mjGEOM_SPHERE && type[i] != mjGEOM_CAPSULE &&
        type[i] != mjGEOM_ELLIPSOID && type[i] != mjGEOM_CYLINDER &&
        type[i] != mjGEOM_CONE) {
      type[i] = mjGEOM_NONE;
    }
  }

  // neither type can be processed: nothing to do
  if (type[0] == mjGEOM_NONE && type[1] == mjGEOM_NONE) {
    return;
  }

  // init normals
  mjtNum normal[2][3] = {
    {con->normal[0], con->normal[1], con->normal[2]},
    {-con->normal[0], -con->normal[1], -con->normal[2]}
  };

  // process geoms in type range
  int processed[2] = {0, 0};
  for (int i=0; i < 2; i++) {
    if (type[i] != mjGEOM_NONE) {
      // get geom mat and size
      const mjtNum* mat = d->geom_xmat + 9*gid[i];
      const mjtNum* size = m->geom_size + 3*gid[i];

      // map contact point and normal to local frame
      mjtNum dif[3], pos1[3], nrm[3];
      mju_sub3(dif, con->pos, d->geom_xpos+3*gid[i]);
      mju_mulMatTVec3(pos1, mat, dif);
      mju_mulMatTVec3(nrm, mat, normal[i]);

      // process according to type
      switch (type[i]) {
      case mjGEOM_SPHERE:
        mju_copy3(nrm, pos1);
        processed[i] = 1;
        break;

      case mjGEOM_CAPSULE:
        // Z: bottom cap
        if (pos1[2] < -size[1]) {
          nrm[2] = pos1[2]+size[1];
        }

        // Z: top cap
        else if (pos1[2] > size[1]) {
          nrm[2] = pos1[2]-size[1];
        }

        // Z: cylinder
        else {
          nrm[2] = 0;
        }

        // copy XY
        nrm[0] = pos1[0];
        nrm[1] = pos1[1];
        processed[i] = 1;
        break;

      case mjGEOM_ELLIPSOID: {
        // rescale pos and size by max semi-axis for scale invariance
        mjtNum maxsize = mju_max(size[0], mju_max(size[1], size[2]));
        if (maxsize < mjMINVAL) {
          break;
        }
        mjtNum inv = 1/maxsize;
        mjtNum s[3], p[3];
        mju_scl3(s, size, inv);
        mju_scl3(p, pos1, inv);

        // guard against invalid ellipsoid size (just in case)
        if (s[0] < mjMINVAL || s[1] < mjMINVAL || s[2] < mjMINVAL) {
          break;
        }

        // compute elliptic distance^2
        mjtNum dst1 = p[0]*p[0]/(s[0]*s[0]) + p[1]*p[1]/(s[1]*s[1]) + p[2]*p[2]/(s[2]*s[2]);

        // dispatch to inside or outside solver
        if (dst1 <= 1) {
          processed[i] = mjc_ellipsoidInside(nrm, p, s);
        } else {
          processed[i] = mjc_ellipsoidOutside(nrm, p, s);
        }
        break;
      }

      case mjGEOM_CYLINDER: {
        // skip if within 5% length of flat wall
        if (mju_abs(pos1[2]) > (mjtNum)0.95*size[1]) {
          break;
        }

        // skip if normal tilts > 30 deg off radial plane (cap/rim) or opposes radial vector
        if (mju_abs(nrm[2]) > 0.5f || pos1[0]*nrm[0] + pos1[1]*nrm[1] <= 0) {
          break;
        }

        // compute radial distance and distances to flat and round wall
        mjtNum r = mju_norm(pos1, 2);
        mjtNum dst1 = mju_abs(size[1]-mju_abs(pos1[2]));
        mjtNum dst2 = mju_abs(size[0]-r);

        // require non-zero radius and 4x closer to round than flat wall
        if (r < mjMINVAL || dst1 < 4*dst2) {
          break;
        }

        // set normal for round wall
        nrm[0] = pos1[0];
        nrm[1] = pos1[1];
        nrm[2] = 0;
        processed[i] = 1;
        break;
      }

      case mjGEOM_CONE: {
        // skip if within 5% length of flat wall
        if (mju_abs(pos1[2]) > 0.95*size[1]) {
          break;
        }

        // radius at the height of the contact, slope of the round wall
        mjtNum slope = (size[2] - size[0]) / (2*size[1]);
        mjtNum radius = 0.5*(size[0] + size[2]) + slope*pos1[2];
        mjtNum rxy = mju_norm(pos1, 2);

        // compute distances to flat and round wall
        mjtNum dst1 = mju_abs(size[1]-mju_abs(pos1[2]));
        mjtNum dst2 = mju_abs(radius-rxy);

        // require 4x closer to round than flat wall, skip near the apex
        if (rxy < mjMINVAL || dst1 < 4*dst2) {
          break;
        }

        // set normal for round wall, tilted along the axis
        nrm[0] = pos1[0];
        nrm[1] = pos1[1];
        nrm[2] = -slope*rxy;
        processed[i] = 1;
        break;
      }

      default:
        // do nothing: only sphere, capsule, ellipsoid, cylinder and cone are processed
        break;
      }

      // normalize and map normal to global frame
      if (processed[i]) {
        mju_normalize3(nrm);
        mji_mulMatVec3(normal[i], mat, nrm);
      }
    }
  }

  // both processed: average
  if (processed[0] && processed[1]) {
    mju_sub3(con->normal, normal[0], normal[1]);
    mju_normalize3(con->normal);
  }

  // first processed: copy
  else if (processed[0]) {
    mju_copy3(con->normal, normal[0]);
  }

  // second processed: copy reverse
  else if (processed[1]) {
    mju_scl3(con->normal, normal[1], -1);
  }
}


//---------------------------------------- flex collisions -----------------------------------------

// geom-elem or elem-elem or vert-elem convex collision using ccd (sub_g1 >= 0 selects a piece)
int mjc_SubConvexElem(const mjModel* m, mjData* d, mjPreContact* con, int g1, int sub_g1,
                      int f1, int e1, int v1, int f2, int e2, mjtNum margin) {
  // serial fallback when an unexpanded heightfield-elem pair reaches narrowphase
  if (sub_g1 < 0 && g1 >= 0 && m->geom_type[g1] == mjGEOM_HFIELD) {
    int rmin, rmax, cmin, cmax;
    mjtNum zmin;
    if (!mjc_hfieldSubgridElem(m, d, g1, f2, e2, margin, &rmin, &rmax, &cmin, &cmax, &zmin)) {
      return 0;
    }
    int hid = m->geom_dataid[g1];
    int ncol = m->hfield_ncol[hid];
    int nc = ncol - 1;
    mjtNum size2 = m->hfield_size[4*hid+2];
    const float* hdata = m->hfield_data + m->hfield_adr[hid];
    const mjtNum* eaabb = d->flexelem_aabb + 6*(m->flex_elemadr[f2] + e2);
    mjtNum re = mju_max(mju_max(eaabb[3], eaabb[4]), eaabb[5]);
    mjtNum tol2 = mjc_dedupeTol2(m->geom_rbound[g1], re);

    int ncon = 0;
    int has_rej = 0;
    int conprism[mjMAXCONPAIR];
    mjPreContact best_rej, tmp;
    for (int r = rmin; r < rmax && ncon < mjMAXCONPAIR; r++) {
      for (int c = cmin; c < cmax && ncon < mjMAXCONPAIR; c++) {
        int mask = mjc_hfieldCellMask(hdata, ncol, size2, r, c, zmin);
        for (int tri = 0; tri < 2 && ncon < mjMAXCONPAIR; tri++) {
          if (!(mask & (1 << tri))) {
            continue;
          }
          int prism = mjc_hfieldPrismId(r, c, tri, nc);
          int k = mjc_SubConvexElem(m, d, &tmp, g1, prism, f1, e1, v1, f2, e2, margin);
          if (k < 0) {
            if (!has_rej || tmp.dist < best_rej.dist) {
              best_rej = tmp;
              has_rej = 1;
            }
          } else if (k > 0) {
            int dup = 0;
            for (int j = 0; j < ncon && !dup; j++) {
              dup = mjc_dedupePreContact(con + j, &tmp, tol2,
                                         mjc_isAdjacent(m, g1, conprism[j], prism));
            }
            if (!dup) {
              conprism[ncon] = prism;
              con[ncon++] = tmp;
            }
          }
        }
      }
    }
    if (ncon == 0 && has_rej) {
      con[0] = best_rej;
      ncon = 1;
    }
    return ncon;
  }

  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m, d, g1, margin);
  if (sub_g1 >= 0 && obj1.geom_type == mjGEOM_HFIELD) {
    mjc_initHFieldPrism(&obj1, sub_g1);
  }
  mjc_initCCDObj(&obj2, m, d, -1, margin);
  mjc_setCCDObjFlex(&obj1, m, d, f1, e1, v1);
  mjc_setCCDObjFlex(&obj2, m, d, f2, e2, -1);

  // 2D flex curved-geom normal fixing runs after dedupFlexPreContacts on the raw CCD witness normal
  return mjc_penetration(m, d, &obj1, &obj2, con, 1, margin);
}


// geom-elem, elem-elem, or vert-elem collision using ccd
int mjc_ConvexElem(const mjModel* m, mjData* d, mjPreContact* con, int g1, int f1, int e1, int v1,
                   int f2, int e2, mjtNum margin) {
  return mjc_SubConvexElem(m, d, con, g1, -1, f1, e1, v1, f2, e2, margin);
}


// returns approximation (lower bound) of directed Hausdorff distance between two
// compact convex geoms; if distance is positive then obj1 is guaranteed to not be enclosed in obj2
mjtNum mjc_hausdorff(mjCCDObj* obj1, mjCCDObj* obj2, int nitermax,
                     mjtNum stepsize, mjtNum tolerance) {
  if (!obj1 || !obj2 || !obj1->support || !obj2->support) {
    mjERROR("invalid ccd object or null support function");
  }
  mjtGeom type1 = (mjtGeom)obj1->geom_type;
  mjtGeom type2 = (mjtGeom)obj2->geom_type;
  if (!mju_isCompactConvexGeom(type1) || !mju_isCompactConvexGeom(type2)) {
    mjERROR("only compact convex shapes are supported, got types %d and %d", type1, type2);
  }

  mjtNum x_k[6][3], best_x[6][3], best_grad[6][3], best_val[6], step[6];
  int active[6] = {1, 1, 1, 1, 1, 1};

  // seed with obj2's local axes
  for (int s = 0; s < 6; s++) {
    int axis = s / 2;
    mjtNum sgn = (s % 2) ? -1.0 : 1.0;
    x_k[s][0] = sgn * obj2->mat[0+axis];
    x_k[s][1] = sgn * obj2->mat[3+axis];
    x_k[s][2] = sgn * obj2->mat[6+axis];
    mju_copy3(best_x[s], x_k[s]);
    mju_zero3(best_grad[s]);
    best_val[s] = -mjMAXVAL;
    step[s] = stepsize;
  }

  for (int k = 0; k < nitermax; k++) {
    int any_active = 0;
    for (int s = 0; s < 6; s++) {
      if (!active[s]) {
        continue;
      }

      mjtNum v1[3], v2[3], vert[3];
      obj1->support(v1, obj1, x_k[s]);
      obj2->support(v2, obj2, x_k[s]);
      mju_sub3(vert, v1, v2);
      mjtNum val = mju_dot3(vert, x_k[s]);

      // compute tangent gradient on S^2: grad = vert - (val * x_k[s])
      mjtNum grad[3], scaled_x[3];
      mju_scl3(scaled_x, x_k[s], val);
      mju_sub3(grad, vert, scaled_x);
      mjtNum grad_norm = mju_norm3(grad);

      if (k == 0 || val > best_val[s]) {
        best_val[s] = val;
        mju_copy3(best_x[s], x_k[s]);

        // scale-invariant angular convergence check
        if (grad_norm <= mjMINVAL || grad_norm <= tolerance * mju_abs(val)) {
          active[s] = 0;
          continue;
        }
        mju_scl3(best_grad[s], grad, 1 / grad_norm);
      } else {
        // overshot a normal-cone ridge/peak: halve step and average subgradients
        step[s] /= 2;
        if (step[s] < tolerance) {
          active[s] = 0;
          continue;
        }
        if (grad_norm > mjMINVAL) {
          mju_addToScl3(best_grad[s], grad, 1 / grad_norm);
        }
        mjtNum proj = mju_dot3(best_grad[s], best_x[s]);
        mju_addToScl3(best_grad[s], best_x[s], -proj);
        mjtNum avg_norm = mju_norm3(best_grad[s]);
        if (avg_norm <= tolerance) {
          active[s] = 0;
          continue;
        }
        mju_scl3(best_grad[s], best_grad[s], 1 / avg_norm);
      }

      // step from best_x[s] in the unit tangent direction and normalize
      mju_copy3(x_k[s], best_x[s]);
      mju_addToScl3(x_k[s], best_grad[s], step[s]);
      mju_normalize3(x_k[s]);
      any_active = 1;
    }
    if (!any_active) {
      break;
    }
  }

  mjtNum max_val = best_val[0];
  for (int s = 1; s < 6; s++) {
    max_val = mju_max(max_val, best_val[s]);
  }
  return max_val;
}
