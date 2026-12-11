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

#include "engine/engine_collision_sdf.h"

#include <math.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_inline.h"
#include "engine/engine_plugin.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"




//---------------------------------------- interpolated sdf ----------------------------------------

// project outside point onto box in-place and return signed distance
static mjtNum boxProjection(mjtNum point[3], const mjtNum box[6]) {
  mjtNum r[3] = {point[0] - box[0], point[1] - box[1], point[2] - box[2]};
  mjtNum q[3] = {mju_abs(r[0]) - box[3], mju_abs(r[1]) - box[4],
                 mju_abs(r[2]) - box[5]};
  mjtNum dist_sqr = 0;
  mjtNum eps = 1e-6;

  // skip the projection if inside
  if (q[0] <= 0 && q[1] <= 0 && q[2] <= 0) {
    return mju_max(q[0], mju_max(q[1], q[2]));
  }

  // in-place projection inside the box if outside
  // clamp: far from the box the subtraction cancels, error ~ulp(|r|) can exceed eps in float
  for (int i=0; i < 3; i++) {
    if (q[i] >= 0) {
      dist_sqr += q[i] * q[i];
      point[i] -= r[i] > 0 ? (q[i]+eps) : -(q[i]+eps);
      point[i] = mju_clip(point[i], box[i] - box[i+3], box[i] + box[i+3]);
    }
  }

  return mju_sqrt(dist_sqr);
}


// find the octree leaf containing the point p, return the index of the leaf and
// populate the weights of the interpolated function (if w is not null) and of
// its gradient (if dw is not null) using the vertices as degrees of freedom for
// trilinear interpolation.
static int findOct(mjtNum w[8], mjtNum dw[8][3], const mjtNum* oct_aabb,
                   const int* oct_child, const mjtNum p[3]) {
  int stack = 0;
#ifdef mjUSESINGLE
  mjtNum eps = 1e-5;
#else
  mjtNum eps = 1e-8;
#endif
  int niter = 100;

  while (niter-- > 0) {
    int node = stack;
    mjtNum vmin[3], vmax[3];

    if (node == -1) {  // SHOULD NOT OCCUR
      mju_error("Invalid node number");
      return -1;
    }

    for (int j = 0; j < 3; j++) {
      vmin[j] = oct_aabb[6*node+j] - oct_aabb[6*node+3+j];
      vmax[j] = oct_aabb[6*node+j] + oct_aabb[6*node+3+j];
    }

    // check if the point is inside the aabb of the octree node
    if (p[0] + eps < vmin[0] || p[0] - eps > vmax[0] ||
        p[1] + eps < vmin[1] || p[1] - eps > vmax[1] ||
        p[2] + eps < vmin[2] || p[2] - eps > vmax[2]) {
      break;
    }

    mjtNum coord[3] = {(p[0] - vmin[0]) / (vmax[0] - vmin[0]),
                       (p[1] - vmin[1]) / (vmax[1] - vmin[1]),
                       (p[2] - vmin[2]) / (vmax[2] - vmin[2])};

    // check if the node is a leaf
    if (oct_child[8*node+0] == -1 && oct_child[8*node+1] == -1 &&
        oct_child[8*node+2] == -1 && oct_child[8*node+3] == -1 &&
        oct_child[8*node+4] == -1 && oct_child[8*node+5] == -1 &&
        oct_child[8*node+6] == -1 && oct_child[8*node+7] == -1) {
      mjtNum inv_cell[3] = {1 / (vmax[0] - vmin[0]),
                            1 / (vmax[1] - vmin[1]),
                            1 / (vmax[2] - vmin[2])};
      for (int j = 0; j < 8; j++) {
        if (w) {
          w[j] = (j & 1 ? coord[0] : 1 - coord[0]) *
                 (j & 2 ? coord[1] : 1 - coord[1]) *
                 (j & 4 ? coord[2] : 1 - coord[2]);
        }
        if (dw) {
          dw[j][0] = (j & 1 ? 1 : -1) *
                     (j & 2 ? coord[1] : 1 - coord[1]) *
                     (j & 4 ? coord[2] : 1 - coord[2]) * inv_cell[0];
          dw[j][1] = (j & 1 ? coord[0] : 1 - coord[0]) *
                     (j & 2 ? 1 : -1) *
                     (j & 4 ? coord[2] : 1 - coord[2]) * inv_cell[1];
          dw[j][2] = (j & 1 ? coord[0] : 1 - coord[0]) *
                     (j & 2 ? coord[1] : 1 - coord[1]) *
                     (j & 4 ? 1 : -1) * inv_cell[2];
        }
      }
      return node;
    }

    // compute which of 8 children to visit next
    int x = coord[0] < 0.5f ? 0 : 1;
    int y = coord[1] < 0.5f ? 0 : 1;
    int z = coord[2] < 0.5f ? 0 : 1;
    stack = oct_child[8 * node + 4*z + 2*y + x];
  }

  mju_error("Node not found");  // SHOULD NOT OCCUR
  return -1;
}


// sdf
static mjtNum oct_distance(const mjModel* m, const mjtNum p[3], int meshid) {
  int octadr = m->mesh_octadr[meshid];
  if (octadr < 0) {
    mjERROR("Octree not found in mesh %d", meshid);
    return 0;
  }

  const int* oct_child = m->oct_child + 8*octadr;
  const mjtNum* oct_aabb = m->oct_aabb + 6*octadr;
  const mjtNum* oct_coeff = m->oct_coeff + 8*octadr;

  mjtNum w[8];
  mjtNum sdf = 0;
  mjtNum point[3] = {p[0], p[1], p[2]};
  mjtNum boxDist = boxProjection(point, oct_aabb);
  int node = findOct(w, NULL, oct_aabb, oct_child, point);
  if (node < 0) {
    return 0;
  }
  for (int i = 0; i < 8; ++i) {
    sdf += w[i] * oct_coeff[8*node+i];
  }
  return boxDist > 0 ? sdf + boxDist : sdf;
}


// gradient of sdf
static void oct_gradient(const mjModel* m, mjtNum grad[3], const mjtNum point[3], int meshid) {
  mju_zero3(grad);
  mjtNum p[3] = {point[0], point[1], point[2]};

  int octadr = m->mesh_octadr[meshid];
  if (octadr < 0) {
    mjERROR("Octree not found in mesh %d", meshid);
    return;
  }

  const int* oct_child = m->oct_child + 8*octadr;
  const mjtNum* oct_aabb = m->oct_aabb + 6*octadr;
  const mjtNum* oct_coeff = m->oct_coeff + 8*octadr;

  // analytic in the interior
  if (boxProjection(p, oct_aabb) <= 0) {
    mjtNum dw[8][3];
    int node = findOct(NULL, dw, oct_aabb, oct_child, p);
    if (node < 0) {
      return;
    }
    for (int i = 0; i < 8; ++i) {
      grad[0] += dw[i][0] * oct_coeff[8*node+i];
      grad[1] += dw[i][1] * oct_coeff[8*node+i];
      grad[2] += dw[i][2] * oct_coeff[8*node+i];
    }
    return;
  }

  // finite difference in the exterior
#ifdef mjUSESINGLE
  mjtNum eps = 1e-4f;
#else
  mjtNum eps = 1e-8;
#endif
  mjtNum dist0 = oct_distance(m, point, meshid);
  mjtNum pointX[3] = {point[0]+eps, point[1], point[2]};
  mjtNum distX = oct_distance(m, pointX, meshid);
  mjtNum pointY[3] = {point[0], point[1]+eps, point[2]};
  mjtNum distY = oct_distance(m, pointY, meshid);
  mjtNum pointZ[3] = {point[0], point[1], point[2]+eps};
  mjtNum distZ = oct_distance(m, pointZ, meshid);

  grad[0] = (distX - dist0) / eps;
  grad[1] = (distY - dist0) / eps;
  grad[2] = (distZ - dist0) / eps;
}


//----------------------------------------- primitives sdf -----------------------------------------

static void radialField3d(mjtNum field[3], const mjtNum a[3], const mjtNum x[3],
                          const mjtNum size[3]) {
  field[0] = -size[0] / a[0];
  field[1] = -size[1] / a[1];
  field[2] = -size[2] / a[2];
  mju_normalize3(field);

  // flip sign if necessary
  if (x[0] < 0) field[0] = -field[0];
  if (x[1] < 0) field[1] = -field[1];
  if (x[2] < 0) field[2] = -field[2];
}


// signed distance to geom i of the given type at local point x
static mjtNum geomDistance(const mjModel* m, const mjData* d, const mjpPlugin* p,
                           int i, const mjtNum x[3], mjtGeom type) {
  mjtNum a[3], b[3];
  const mjtNum* size = m->geom_size+3*i;

  // see https://iquilezles.org/articles/distfunctions/
  switch (type) {
  case mjGEOM_PLANE:
    return x[2];

  case mjGEOM_SPHERE:
    return mju_norm3(x) - size[0];

  case mjGEOM_BOX:
    // compute shortest distance to box surface if outside, otherwise
    // intersect with a unit gradient that linearly rotates from radial to the face normals
    a[0] = mju_abs(x[0]) - size[0];
    a[1] = mju_abs(x[1]) - size[1];
    a[2] = mju_abs(x[2]) - size[2];
    if (a[0] >= 0 || a[1] >= 0 || a[2] >= 0) {
      b[0] = mju_max(a[0], 0);
      b[1] = mju_max(a[1], 0);
      b[2] = mju_max(a[2], 0);
      return mju_norm3(b) + mju_min(mju_max(a[0], mju_max(a[1], a[2])), 0);
    }
    radialField3d(b, a, x, size);
    mjtNum t[3];
    t[0] = -a[0] / mju_abs(b[0]);
    t[1] = -a[1] / mju_abs(b[1]);
    t[2] = -a[2] / mju_abs(b[2]);
    return -mju_min(t[0], mju_min(t[1], t[2])) * mju_norm3(b);

  case mjGEOM_CAPSULE:
    a[0] = x[0];
    a[1] = x[1];
    a[2] = x[2] - mju_clip(x[2], -size[1], size[1]);
    return mju_norm3(a) - size[0];

  case mjGEOM_ELLIPSOID:
    a[0] = x[0] / size[0];
    a[1] = x[1] / size[1];
    a[2] = x[2] / size[2];
    b[0] = a[0] / size[0];
    b[1] = a[1] / size[1];
    b[2] = a[2] / size[2];
    mjtNum k0 = mju_norm3(a);
    mjtNum k1 = mju_norm3(b);
    if (k1 < mjMINVAL) {
      return -mju_min(size[0], mju_min(size[1], size[2]));
    }
    return k0 * (k0 - 1) / k1;

  case mjGEOM_CYLINDER:
    a[0] = mju_sqrt(x[0]*x[0]+x[1]*x[1]) - size[0];
    a[1] = mju_abs(x[2]) - size[1];
    b[0] = mju_max(a[0], 0);
    b[1] = mju_max(a[1], 0);
    return mju_min(mju_max(a[0], a[1]), 0) + mju_norm(b, 2);

  case mjGEOM_SDF:
    if (p) {
      return p->sdf_distance(x, d, i);
    } else {
      return oct_distance(m, x, i);
    }

  case mjGEOM_MESH:
    if (m->mesh_octadr[i] == -1) {
      mjERROR("sdf queries require needsdf=\"true\" on mesh %d", i);
      return 0;
    }
    return oct_distance(m, x, i);

  default:
    mjERROR("sdf collisions not available for geom type %d", type);
    return 0;
  }
}


// gradient of signed distance to geom i of the given type at local point x
static void geomGradient(mjtNum gradient[3], const mjModel* m, const mjData* d,
                         const mjpPlugin* p, int i, const mjtNum x[3],
                         mjtGeom type) {
  mjtNum a[3], b[3], c, e;
  const mjtNum* size = m->geom_size+3*i;

  // see https://iquilezles.org/articles/distfunctions/
  switch (type) {
  case mjGEOM_PLANE:
    mju_zero3(gradient);
    gradient[2] = 1;
    break;

  case mjGEOM_SPHERE:
    mju_copy3(gradient, x);
    c = mju_max(mju_norm3(x), 1 / mjMAXVAL);
    gradient[0] *= 1 / c;
    gradient[1] *= 1 / c;
    gradient[2] *= 1 / c;
    break;

  case mjGEOM_BOX:
    mju_zero3(gradient);
    a[0] = mju_abs(x[0]) - size[0];
    a[1] = mju_abs(x[1]) - size[1];
    a[2] = mju_abs(x[2]) - size[2];
    int k = a[0] > a[1] ? 0 : 1;
    int l = a[2] > a[k] ? 2 : k;
    if (a[l] < 0) {
      radialField3d(gradient, a, x, size);
    } else {
      b[0] = mju_max(a[0], 0);
      b[1] = mju_max(a[1], 0);
      b[2] = mju_max(a[2], 0);
      c = mju_norm3(b);
      if (c == 0) {
        for (int j=0; j < 3; j++) {
          if (a[j] == 0) {
            gradient[j] = x[j] < 0 ? -1 : 1;
          }
        }
        mju_normalize3(gradient);
      } else {
        gradient[0] = a[0] > 0 ? b[0] / c * x[0] / mju_abs(x[0]) : 0;
        gradient[1] = a[1] > 0 ? b[1] / c * x[1] / mju_abs(x[1]) : 0;
        gradient[2] = a[2] > 0 ? b[2] / c * x[2] / mju_abs(x[2]) : 0;
      }
    }
    break;

  case mjGEOM_CAPSULE:
    a[0] = x[0];
    a[1] = x[1];
    a[2] = x[2] - mju_clip(x[2], -size[1], size[1]);
    c = mju_max(mju_norm3(a), 1 / mjMAXVAL);
    gradient[0] = a[0] / c;
    gradient[1] = a[1] / c;
    gradient[2] = a[2] / c;
    break;

  case mjGEOM_ELLIPSOID:
    a[0] = x[0] / size[0];
    a[1] = x[1] / size[1];
    a[2] = x[2] / size[2];
    b[0] = a[0] / size[0];
    b[1] = a[1] / size[1];
    b[2] = a[2] / size[2];
    mjtNum k0 = mju_norm3(a);
    mjtNum k1 = mju_norm3(b);
    if (k0 < mjMINVAL || k1 < mjMINVAL) {
      mju_zero3(gradient);
      break;
    }
    mjtNum invK0 = 1 / k0;
    mjtNum invK1 = 1 / k1;
    mjtNum gk0[3] = {b[0]*invK0, b[1]*invK0, b[2]*invK0};
    mjtNum gk1[3] = {b[0]*invK1/(size[0]*size[0]),
                     b[1]*invK1/(size[1]*size[1]),
                     b[2]*invK1/(size[2]*size[2])};
    mjtNum df_dk0 = (2*k0 - 1) * invK1;
    mjtNum df_dk1 = k0*(k0 - 1) * invK1 * invK1;
    gradient[0] = gk0[0]*df_dk0 - gk1[0]*df_dk1;
    gradient[1] = gk0[1]*df_dk0 - gk1[1]*df_dk1;
    gradient[2] = gk0[2]*df_dk0 - gk1[2]*df_dk1;
    if (mju_norm3(gradient) < mjMINVAL) {
      mju_zero3(gradient);
    } else {
      mju_normalize3(gradient);
    }
    break;

  case mjGEOM_CYLINDER:
    c = mju_sqrt(x[0]*x[0]+x[1]*x[1]);
    e = mju_abs(x[2]);
    a[0] = c - size[0];
    a[1] = e - size[1];
    mjtNum grada[3] = {x[0] / mju_max(c, 1 / mjMAXVAL),
                       x[1] / mju_max(c, 1 / mjMAXVAL),
                       x[2] / mju_max(e, 1 / mjMAXVAL)};
    int j = a[0] > a[1] ? 0 : 1;
    if (a[j] < 0) {
      gradient[0] = j == 0 ? grada[0] : 0;
      gradient[1] = j == 0 ? grada[1] : 0;
      gradient[2] = j == 1 ? grada[2] : 0;
    } else {
      b[0] = mju_max(a[0], 0);
      b[1] = mju_max(a[1], 0);
      mjtNum bnorm = mju_max(mju_norm(b, 2), 1/mjMAXVAL);
      gradient[0] = grada[0] * b[0] / bnorm;
      gradient[1] = grada[1] * b[0] / bnorm;
      gradient[2] = grada[2] * b[1] / bnorm;
    }
    break;

  case mjGEOM_SDF:
    if (p) {
      p->sdf_gradient(gradient, x, d, i);
    } else {
      oct_gradient(m, gradient, x, i);
    }
    break;

  case mjGEOM_MESH:
    if (m->mesh_octadr[i] == -1) {
      mjERROR("sdf queries require needsdf=\"true\" on mesh %d", i);
      return;
    }
    oct_gradient(m, gradient, x, i);
    break;

  default:
    mjERROR("sdf collisions not available for geom type %d", type);
  }
}


//---------------------------------------- helper functions ----------------------------------------

// signed distance function
mjtNum mjc_distance(const mjModel* m, const mjData* d, const mjSDF* s, const mjtNum x[3]) {
  mjtNum y[3];

  switch (s->type) {
  case mjSDFTYPE_SINGLE:
    return geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]);

  case mjSDFTYPE_INTERSECTION:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    return mju_max(geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]),
                   geomDistance(m, d, s->plugin[1], s->id[1], y, s->geomtype[1]));

  case mjSDFTYPE_MIDSURFACE:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    return geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]) -
           geomDistance(m, d, s->plugin[1], s->id[1], y, s->geomtype[1]);

  case mjSDFTYPE_COLLISION:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    mjtNum A = geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]);
    mjtNum B = geomDistance(m, d, s->plugin[1], s->id[1], y, s->geomtype[1]);
    return A + B + mju_abs(mju_max(A, B));

  default:
    mjERROR("SDF type not available");
    return 0;
  }
}


// gradient of sdf
void mjc_gradient(const mjModel* m, const mjData* d, const mjSDF* s,
                  mjtNum gradient[3], const mjtNum x[3]) {
  mjtNum y[3];
  const mjtNum* point[2] = {x, y};
  mjtNum grad1[3], grad2[3];

  switch (s->type) {
  case mjSDFTYPE_INTERSECTION:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    int i = geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]) >
            geomDistance(m, d, s->plugin[1], s->id[1], y, s->geomtype[1]) ? 0 : 1;
    geomGradient(gradient, m, d, s->plugin[i], s->id[i], point[i], s->geomtype[i]);
    if (i == 1) {
      mju_mulMatTVec3(gradient, s->relmat, gradient);
    }
    break;

  case mjSDFTYPE_MIDSURFACE:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    geomGradient(grad1, m, d, s->plugin[0], s->id[0], x, s->geomtype[0]);
    mju_normalize3(grad1);
    geomGradient(grad2, m, d, s->plugin[1], s->id[1], y, s->geomtype[1]);
    mju_mulMatTVec3(grad2, s->relmat, grad2);
    mju_normalize3(grad2);
    mju_sub3(gradient, grad1, grad2);
    mju_normalize3(gradient);
    break;

  case mjSDFTYPE_COLLISION:
    mju_mulMatVec3(y, s->relmat, x);
    mju_addTo3(y, s->relpos);
    mjtNum A = geomDistance(m, d, s->plugin[0], s->id[0], x, s->geomtype[0]);
    mjtNum B = geomDistance(m, d, s->plugin[1], s->id[1], y, s->geomtype[1]);
    geomGradient(grad1, m, d, s->plugin[0], s->id[0], x, s->geomtype[0]);
    geomGradient(grad2, m, d, s->plugin[1], s->id[1], y, s->geomtype[1]);
    mju_mulMatTVec3(grad2, s->relmat, grad2);
    gradient[0] = grad1[0] + grad2[0];
    gradient[1] = grad1[1] + grad2[1];
    gradient[2] = grad1[2] + grad2[2];
    mju_addToScl3(gradient, A > B ? grad1 : grad2, mju_max(A, B) > 0 ? 1 : -1);
    break;

  case mjSDFTYPE_SINGLE:
    geomGradient(gradient, m, d, s->plugin[0], s->id[0], point[0], s->geomtype[0]);
    break;
  default:
    mjERROR("SDF type not available");
  }
}


// get sdf from geom id
const mjpPlugin* mjc_getSDF(const mjModel* m, int id) {
  int instance = m->geom_plugin[id];
  const int nslot = mjp_pluginCount();
  const int slot = m->plugin[instance];
  const mjpPlugin* sdf = mjp_getPluginAtSlotUnsafe(slot, nslot);
  if (!sdf) mjERROR("invalid plugin slot: %d", slot);
  if (!(sdf->capabilityflags & mjPLUGIN_SDF)) {
    mjERROR("Plugin is not a signed distance field at slot %d", slot);
  }
  return sdf;
}


// map (pos12, mat12) as (xpos2, xmat2)^-1 \circ (xpos1, xmat1)
static void mapPose(const mjtNum xpos1[3], const mjtNum xquat1[4],
                    const mjtNum xpos2[3], const mjtNum xquat2[4],
                    mjtNum pos12[3], mjtNum mat12[9]) {
  mjtNum negpos[3], negquat[4], quat12[4];
  mju_negPose(negpos, negquat, xpos2, xquat2);
  mju_mulPose(pos12, quat12, negpos, negquat, xpos1, xquat1);
  mji_quat2Mat(mat12, quat12);
}


//------------------------------------------ narrow phase ------------------------------------------

// relative contact deduplication tolerance matching convex collision filtering
static mjtNum contactTol(mjtNum r1, mjtNum r2) {
  mjtNum r = (r1 > 0 && r2 > 0) ? mju_min(r1, r2) : mju_max(r1, r2);
  return mju_max(mjMINVAL, (mjtNum)1e-3 * r);
}


// check if the collision point already exists
static int isknown(const mjtNum* points, const mjtNum x[3], int cnt, mjtNum tol) {
  for (int i = 0; i < cnt; i++) {
    if (mju_dist3(x, points + 3*i) < tol) {
      return 1;
    }
  }
  return 0;
}


// adds candidate point to result
// flipNormal: 0 = normal points INTO SDF (for mesh-SDF where SDF is g2)
//             1 = normal points OUT of SDF (for flex-SDF where SDF is g1)
static int addPreContact(mjtNum* points, mjPreContact* con, const mjtNum x[3],
                         const mjtNum pos2[3], const mjtNum quat2[4], mjtNum dist,
                         int cnt, const mjModel* m, const mjSDF* s, const mjData* d,
                         int flipNormal, mjtNum margin, mjtNum tol) {
  // check if there is a collision
  if (dist > margin || isknown(points, x, cnt, tol)) {
    return cnt;
  } else {
    mju_copy3(points+3*cnt, x);
  }

  // compute normal in local coordinates
  mjtNum norm[3], vec[3];
  mjc_gradient(m, d, s, norm, x);

  // validate normal - skip if gradient is degenerate (zero or near-zero)
  mjtNum norm_len = mju_normalize3(norm);
  if (!(norm_len >= mjMINVAL)) {
    return cnt;  // degenerate gradient, skip this contact
  }

  // normal direction: flipNormal=0 -> INTO SDF, flipNormal=1 -> OUT of SDF
  if (!flipNormal) {
    mju_scl3(norm, norm, -1);
  }

  // construct contact
  con->dist = dist;
  mju_rotVecQuat(con->normal, norm, quat2);
  mjtNum scl = (s->type == mjSDFTYPE_MIDSURFACE && dist > 0)
                   ? 0
                   : (flipNormal ? -dist/2 : dist/2);
  mju_scl3(vec, con->normal, scl);
  mju_rotVecQuat(con->pos, x, quat2);
  mju_zero3(con->tangent);
  mju_addTo3(con->pos, pos2);
  mju_addTo3(con->pos, vec);

  return cnt + 1;
}


// finds minimum of Frank-Wolfe objective
static mjtNum stepFrankWolfe(mjtNum x[3], const mjtNum* corners, int ncorners,
                             const mjModel* m, const mjSDF* sdf, const mjData* d) {
  for (int step=0; step < m->opt.sdf_iterations; step++) {
    mjtNum best = mjMAXVAL, fun, s[3], grad[3];

    // evaluate gradient
    mjc_gradient(m, d, sdf, grad, x);

    // evaluate all corners
    for (int i=0; i < ncorners; i++) {
      // compute sdf
      fun = mju_dot3(corners + 3*i, grad);

      // save argmin
      if (fun < best) {
        best = fun;
        mju_copy3(s, corners + 3*i);
      }
    }

    // update collision point
    mju_subFrom3(s, x);
    mju_addToScl3(x, s, 2. / (step+2.));
  }

  // compute distance
  return mjc_distance(m, d, sdf, x);
}


// finds minimum using gradient descent
static mjtNum stepGradient(mjtNum x[3], const mjModel* m, const mjSDF* s,
                           const mjData* d, int niter) {
  const mjtNum c = .1;       // reduction factor for the target decrease in the objective function
  const mjtNum rho = .5;     // reduction factor for the gradient scaling (alpha)
  const mjtNum amin = 1e-4;  // minimum value for alpha
  mjtNum dist = mjMAXVAL;

  for (int step=0; step < niter; step++) {
    mjtNum grad[3];
    mjtNum alpha = 2.;  // initial line search factor scaling the gradient
                        // the units of the gradient depend on s->type

    // evaluate gradient
    mjc_gradient(m, d, s, grad, x);

    // sanity check
    if (isnan(grad[0]) || grad[0] > mjMAXVAL || grad[0] < -mjMAXVAL ||
        isnan(grad[1]) || grad[1] > mjMAXVAL || grad[1] < -mjMAXVAL ||
        isnan(grad[2]) || grad[2] > mjMAXVAL || grad[2] < -mjMAXVAL) {
      return mjMAXVAL;
    }

    // save current solution
    mjtNum x0[] = {x[0], x[1], x[2]};

    // evaluate distance
    mjtNum dist0 = mjc_distance(m, d, s, x0);
    mjtNum wolfe = - c * alpha * mju_dot3(grad, grad);

    // backtracking line search
    do {
      alpha *= rho;
      wolfe *= rho;
      mju_addScl3(x, x0, grad, -alpha);
      dist = mjc_distance(m, d, s, x);
    } while (alpha > amin && dist - dist0 > wolfe);

    // if no improvement, early stop
    if (dist0 < dist) {
      mju_copy3(x, x0);
      return dist0;
    }
  }

  // the distance will be used for the contact creation
  return dist;
}

//---------------------------- bounding box vs sdf -------------------------------------------------

// max distance from point to triangle vertices
static mjtNum maxVertDist(const mjtNum triangle[9], const mjtNum p[3]) {
  mjtNum diff[3], max_dist2 = 0;
  for (int i = 0; i < 3; i++) {
    mju_sub3(diff, triangle + 3*i, p);
    max_dist2 = mju_max(max_dist2, mju_dot3(diff, diff));
  }
  return mju_sqrt(max_dist2);
}


// stricter triangle collision
static int triangleIntersect(const mjtNum triangle[9], const mjModel* m,
                             const mjSDF* sdf, const mjData* d, mjtNum margin) {
  mjtNum edges[6];
  mjtNum normal[3], center[3];
  mjtNum v[9], cross[9], centroid[3], p[3];
  mjtNum kDistanceScl = 10.;
  mjtNum kMinHeight = 0.1;  // minimum tetrahedron height to avoid degeneracy

  // triangle centroid
  mju_scl3(centroid, triangle, 1./3.);
  mju_addToScl3(centroid, triangle+3, 1./3.);
  mju_addToScl3(centroid, triangle+6, 1./3.);

  // SDF distance at centroid
  mjtNum dist_at_centroid = mjc_distance(m, d, sdf, centroid);

  // compute h = offset for fourth point
  mjtNum h = -dist_at_centroid/kDistanceScl;

  // if |h| is too small, we'd create a degenerate (nearly-flat) tetrahedron
  // whose circumsphere would be gigantic; fall back to simpler triangle check
  if (mju_abs(h) < kMinHeight) {
    // check if centroid is within max vertex distance of the SDF
    return dist_at_centroid < maxVertDist(triangle, centroid) + margin;
  }

  // triangle normal
  mju_sub3(edges+0, triangle+3, triangle);
  mju_sub3(edges+3, triangle+6, triangle);
  mju_cross(normal, edges, edges+3);
  mju_normalize3(normal);

  // fourth point: triangle centroid pushed along normal
  mju_copy3(p, centroid);
  mju_addToScl3(p, normal, -h);

  // circumsphere center (of tetrahedron formed by triangle + fourth point)
  mju_sub3(v+0, triangle+0, p);
  mju_sub3(v+3, triangle+3, p);
  mju_sub3(v+6, triangle+6, p);
  mju_cross(cross+0, v+3, v+6);
  mju_cross(cross+3, v+6, v+0);
  mju_cross(cross+6, v+0, v+3);
  mju_scl3(center, cross, mju_dot3(v, v));
  mju_addToScl3(center, cross+3, mju_dot3(v+3, v+3));
  mju_addToScl3(center, cross+6, mju_dot3(v+6, v+6));

  mjtNum denom = 2*mju_dot3(v, cross);
  if (mju_abs(denom) < mjMINVAL) {
    // degenerate: fall back to simple distance check
    return dist_at_centroid < maxVertDist(triangle, centroid) + margin;
  }
  mju_scl3(center, center, 1/denom);

  // circumsphere radius
  mjtNum r = mju_sqrt(mju_dot3(center, center));

  // coordinate change
  mju_addTo3(center, p);

  return mjc_distance(m, d, sdf, center) < r + margin;
}


// intersect with circumsphere of bounding box
static int boxIntersect(const mjtNum bvh[6], const mjtNum offset[3],
                        const mjtNum rotation[9], const mjModel* m,
                        const mjSDF* s, const mjData* d, mjtNum margin) {
  mjtNum candidate[3];
  mjtNum r = mju_norm3(bvh+3);

  mju_mulMatVec3(candidate, rotation, bvh);
  mju_addTo3(candidate, offset);

  // check if inside the bounding box
  return mjc_distance(m, d, s, candidate) < r + margin;
}


// max raw candidates collected before farthest point sampling
enum { mjMAXSDFCAND = 1024 };


// Farthest point sampling (FPS) to select spatially diverse contacts
// Returns indices of selected candidates in nselected, fills selected_indices array
static int selectFPS(const mjtNum* candidate, const mjtNum* dist, int ncandidate,
                     int* selected_indices, int max_select) {
  if (ncandidate <= 0) return 0;
  if (ncandidate > mjMAXSDFCAND) ncandidate = mjMAXSDFCAND;

  mjtBool selected[mjMAXSDFCAND] = {false};
  mjtNum min_dist2[mjMAXSDFCAND];
  for (int i = 0; i < ncandidate; i++) {
    min_dist2[i] = mjMAXVAL;
  }

  // start with deepest penetrating contact
  int best = 0;
  mjtNum bestval = -dist[0];
  for (int i = 1; i < ncandidate; i++) {
    if (-dist[i] > bestval) {
      bestval = -dist[i];
      best = i;
    }
  }

  // iteratively select contacts using FPS
  int nselected = 0;
  while (nselected < max_select && nselected < mjMAXCONPAIR && best >= 0) {
    selected[best] = true;
    selected_indices[nselected] = best;
    nselected++;

    const mjtNum* bestpos = candidate + 3*best;

    // find next farthest point
    int nextbest = -1;
    mjtNum nextbestdist = -1;
    for (int i = 0; i < ncandidate; i++) {
      if (selected[i]) continue;

      mjtNum dx = candidate[3*i+0] - bestpos[0];
      mjtNum dy = candidate[3*i+1] - bestpos[1];
      mjtNum dz = candidate[3*i+2] - bestpos[2];
      mjtNum d2 = dx*dx + dy*dy + dz*dz;
      if (d2 < min_dist2[i]) {
        min_dist2[i] = d2;
      }
      if (min_dist2[i] > nextbestdist) {
        nextbestdist = min_dist2[i];
        nextbest = i;
      }
    }
    best = nextbest;
  }

  return nselected;
}


// Process triangle corners against SDF using Halton sampling + Frank-Wolfe.
// Corners are assumed to already be in SDF local coordinates.
// Adds penetrating candidates to candidate/dist arrays.
static void processSdfCorners(const mjtNum corners[9], const mjModel* m, const mjData* d,
                              const mjSDF* sdf, mjtNum margin, mjtNum tol, int nstartpts,
                              mjtNum* candidate, mjtNum* dist, int* ncandidate,
                              int maxcandidate) {
  if (*ncandidate >= maxcandidate) {
    return;
  }

  mjtNum x[3], depth;

  // stricter culling using triangle circumsphere
  if (!triangleIntersect(corners, m, sdf, d, margin)) {
    return;
  }

  int face_start = *ncandidate;

  // sample multiple starting points using Halton sequence
  for (int sp = 0; sp < nstartpts; sp++) {
    // barycentric coordinates from Halton sequence
    mjtNum u = mju_Halton(sp + 1, 2);
    mjtNum v = mju_Halton(sp + 1, 3);
    if (u + v > 1) {
      u = 1 - u;
      v = 1 - v;
    }
    mjtNum b0 = 1 - u - v;
    mjtNum b1 = u;
    mjtNum b2 = v;

    // starting point
    x[0] = b0*corners[0] + b1*corners[3] + b2*corners[6];
    x[1] = b0*corners[1] + b1*corners[4] + b2*corners[7];
    x[2] = b0*corners[2] + b1*corners[5] + b2*corners[8];

    depth = stepFrankWolfe(x, corners, 3, m, sdf, d);

    // store candidate if within margin, deduplicating within this face
    if (depth < margin) {
      int dup = -1;
      for (int k = face_start; k < *ncandidate; k++) {
        if (mju_dist3(x, candidate + 3*k) < tol) {
          dup = k;
          break;
        }
      }
      if (dup >= 0) {
        if (depth < dist[dup]) {
          mju_copy3(candidate + 3*dup, x);
          dist[dup] = depth;
        }
      } else if (*ncandidate < maxcandidate) {
        int nc = (*ncandidate)++;
        mju_copy3(candidate + 3*nc, x);
        dist[nc] = depth;
      }
    }
  }
}


// Context for inline face processing during BVH traversal
typedef struct {
  const mjModel* m;
  const mjData* d;
  const mjSDF* sdf;
  const mjtNum* offset;
  const mjtNum* rotation;
  mjtNum margin;
  mjtNum tol;
  int vertadr;
  int faceadr;
  int nstartpts;
  mjtNum* candidate;
  mjtNum* dist;
  int* ncandidate;
  int maxcandidate;
} MeshSDFContext;

// process a single mesh face inline during BVH traversal
static void processOneFace(int faceid, MeshSDFContext* ctx) {
  mjtNum corners[9];
  const mjModel* m = ctx->m;
  int face = ctx->faceadr + faceid;

  // transform triangle vertices to SDF local coordinates
  for (int v = 0; v < 3; v++) {
    mjtNum vec[3] = {
      m->mesh_vert[3*(ctx->vertadr + m->mesh_face[3*face+v]) + 0],
      m->mesh_vert[3*(ctx->vertadr + m->mesh_face[3*face+v]) + 1],
      m->mesh_vert[3*(ctx->vertadr + m->mesh_face[3*face+v]) + 2],
    };
    mju_mulMatVec3(corners + 3*v, ctx->rotation, vec);
    mju_addTo3(corners + 3*v, ctx->offset);
  }

  // use shared helper for Halton sampling + Frank-Wolfe
  processSdfCorners(corners, m, ctx->d, ctx->sdf, ctx->margin, ctx->tol, ctx->nstartpts,
                    ctx->candidate, ctx->dist, ctx->ncandidate, ctx->maxcandidate);
}


// Callback type for leaf node processing during BVH traversal
// Returns 1 if node should be marked active (for visualization), 0 otherwise
typedef int (*BVHLeafCallback)(int leaf_id, int node, void* ctx);

// Generic BVH traversal with callback for leaf processing
// bvh: pointer to BVH AABBs (6 floats per node: center xyz, half-size xyz)
// nodeid: leaf ID per node (-1 for intermediate nodes)
// child: child indices (2 per node)
// bvh_active: visualization array or NULL
// offset/rotation: transform for boxIntersect
// m, d, sdf: for boxIntersect
// callback: function called for each leaf node
// ctx: user context passed to callback
static void traverseBVH(const mjtNum* bvh, const int* nodeid, const int* child,
                        mjtBool* bvh_active, const mjtNum* offset, const mjtNum* rotation,
                        const mjModel* m, const mjData* d, const mjSDF* sdf, mjtNum margin,
                        BVHLeafCallback callback, void* ctx) {
  int stack[64];
  int nstack = 0;
  stack[nstack++] = 0;

  while (nstack) {
    int node = stack[--nstack];

    if (!boxIntersect(bvh + 6*node, offset, rotation, m, sdf, d, margin)) {
      continue;
    }

    // leaf node: call callback
    if (nodeid[node] != -1) {
      int active = callback(nodeid[node], node, ctx);
      if (bvh_active && active) bvh_active[node] = true;
      continue;
    }

    if (bvh_active) bvh_active[node] = true;

    // push children
    for (int i = 0; i < 2; i++) {
      if (child[2*node+i] != -1) {
        if (nstack >= 64) {
          mjERROR("BVH stack depth exceeded.");
        }
        stack[nstack++] = child[2*node+i];
      }
    }
  }
}


// mesh face callback for traverseBVH
static int meshFaceCallback(int face_id, int node, void* ctx) {
  MeshSDFContext* mctx = (MeshSDFContext*)ctx;
  int ncandidate_before = *(mctx->ncandidate);
  processOneFace(face_id, mctx);
  return *(mctx->ncandidate) > ncandidate_before;  // mark active if candidates added
}


//------------------------------ collision functions -----------------------------------------------

// initialize an mjSDF descriptor for a single SDF geom (output storage must outlive sdf)
void mjc_initSingleSDF(mjSDF* sdf, int* instance, const mjpPlugin** plugin, mjtGeom* geomtype,
                       const mjModel* m, int g) {
  int inst = m->geom_plugin[g];
  *plugin = inst == -1 ? NULL : mjc_getSDF(m, g);
  *instance = inst == -1 ? m->geom_dataid[g] : inst;
  *geomtype = mjGEOM_SDF;
  sdf->id = instance;
  sdf->type = mjSDFTYPE_SINGLE;
  sdf->plugin = plugin;
  sdf->geomtype = geomtype;
}


// collision between a height field and a signed distance field
int mjc_HFieldSDF(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  mju_warning("HField vs SDF collision not yet supported!");
  return 0;
}


// collision between a mesh and a signed distance field
int mjc_MeshSDF(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  const mjtNum* pos1 = d->geom_xpos + 3*g1;
  const mjtNum* quat1 = d->geom_xquat + 4*g1;
  const mjtNum* pos2 = d->geom_xpos + 3*g2;
  const mjtNum* sdf_quat = d->geom_xquat + 4*g2;

  mjtNum offset[3], rotation[9];
  mjtNum points[3*mjMAXCONPAIR], dist[mjMAXSDFCAND], candidate[3*mjMAXSDFCAND];
  mjtNum tol = contactTol(m->geom_rbound[g1], m->geom_rbound[g2]);
  int cnt = 0, ncandidate = 0;

  // get sdf plugin
  int instance;
  const mjpPlugin* sdf_ptr;
  mjtGeom geomtype;
  mjSDF sdf;
  mjc_initSingleSDF(&sdf, &instance, &sdf_ptr, &geomtype, m, g2);

  // compute transformation from g1 to g2
  mapPose(pos1, quat1, pos2, sdf_quat, offset, rotation);

  // set up context for inline BVH processing
  MeshSDFContext ctx;
  ctx.m = m;
  ctx.d = d;
  ctx.sdf = &sdf;
  ctx.offset = offset;
  ctx.rotation = rotation;
  ctx.margin = margin;
  ctx.tol = tol;
  ctx.vertadr = m->mesh_vertadr[m->geom_dataid[g1]];
  ctx.faceadr = m->mesh_faceadr[m->geom_dataid[g1]];
  ctx.nstartpts = mju_max(1, m->opt.sdf_initpoints);
  ctx.candidate = candidate;
  ctx.dist = dist;
  ctx.ncandidate = &ncandidate;
  ctx.maxcandidate = mjMAXSDFCAND;

  // BVH traversal for mesh faces
  const int bvhadr = m->mesh_bvhadr[m->geom_dataid[g1]];
  if (bvhadr >= 0) {
    const int* nodeid = m->bvh_nodeid + bvhadr;
    const mjtNum* bvh = m->bvh_aabb + 6*bvhadr;
    const int* child = m->bvh_child + 2*bvhadr;
    mjtBool* bvh_active = m->vis.global.bvactive ? d->bvh_active + bvhadr : NULL;

    traverseBVH(bvh, nodeid, child, bvh_active, ctx.offset, ctx.rotation,
                m, d, ctx.sdf, margin, meshFaceCallback, &ctx);
  }

  // if few candidates, add them all directly
  if (ncandidate <= mjMAXCONPAIR) {
    for (int i = 0; i < ncandidate; i++) {
      cnt = addPreContact(points, con + cnt, candidate + 3*i, pos2, sdf_quat,
                          dist[i], cnt, m, &sdf, d, 0, margin, tol);
    }
    return cnt;
  }

  // farthest point sampling (FPS) for spatial coverage
  int selected_indices[mjMAXCONPAIR];
  int nselected = selectFPS(candidate, dist, ncandidate, selected_indices, mjMAXCONPAIR);

  // add selected contacts
  for (int i = 0; i < nselected; i++) {
    int idx = selected_indices[i];
    cnt = addPreContact(points, con + cnt, candidate + 3*idx, pos2, sdf_quat,
                        dist[idx], cnt, m, &sdf, d, 0, margin, tol);
  }

  return cnt;
}


// collision between two SDFs
int mjc_SDF(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  const mjtNum* pos1  = d->geom_xpos + 3*g1;
  const mjtNum* quat1 = d->geom_xquat + 4*g1;
  const mjtNum* pos2  = d->geom_xpos + 3*g2;
  const mjtNum* quat2 = d->geom_xquat + 4*g2;
  const mjtNum* size1 = m->geom_aabb + 6*g1;
  const mjtNum* size2 = m->geom_aabb + 6*g2;

  int cnt = 0;
  mjtNum x[3], y[3], dist, vec1[3], vec2[3];
  mjtNum aabb1[6] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
  mjtNum aabb2[6] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
  mjtNum aabb[6]  = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};

  // second geom must be an SDF
  if (m->geom_type[g2] != mjGEOM_SDF) {
    mjERROR("geom is not an SDF");
  }

  // compute transformations from/to g1 to/from g2
  mjtNum offset21[3], rotation21[9], rotation12[9];
  mjtNum offset12[3], offset2[3], rotation2[9];
  mapPose(pos1, quat1, pos1, quat1, offset2, rotation2);
  mapPose(pos2, quat2, pos1, quat1, offset21, rotation21);
  mapPose(pos1, quat1, pos2, quat2, offset12, rotation12);

  // axis-aligned bounding boxes in g1 frame
  for (int i=0; i < 8; i++) {
    vec1[0] = (i&1 ? size1[0]+size1[3] : size1[0]-size1[3]);
    vec1[1] = (i&2 ? size1[1]+size1[4] : size1[1]-size1[4]);
    vec1[2] = (i&4 ? size1[2]+size1[5] : size1[2]-size1[5]);

    vec2[0] = (i&1 ? size2[0]+size2[3] : size2[0]-size2[3]);
    vec2[1] = (i&2 ? size2[1]+size2[4] : size2[1]-size2[4]);
    vec2[2] = (i&4 ? size2[2]+size2[5] : size2[2]-size2[5]);

    mju_mulMatVec3(vec2, rotation21, vec2);
    mju_addTo3(vec2, offset21);

    for (int k=0; k < 3; k++) {
      aabb1[0+k] = mju_min(aabb1[0+k], vec1[k]);
      aabb1[3+k] = mju_max(aabb1[3+k], vec1[k]);
      aabb2[0+k] = mju_min(aabb2[0+k], vec2[k]);
      aabb2[3+k] = mju_max(aabb2[3+k], vec2[k]);
    }
  }

  // intersection of aabbs (pad only aabb1 so positive margin is not doubled)
  mjtNum pad = mju_max(0, margin);
  for (int k=0; k < 3; k++) {
    aabb[0+k] = mju_max(aabb1[0+k] - pad, aabb2[0+k]);
    aabb[3+k] = mju_min(aabb1[3+k] + pad, aabb2[3+k]);
  }

  // no intersection if max < min
  if (aabb[3] < aabb[0] || aabb[4] < aabb[1] || aabb[5] < aabb[2]) {
    return cnt;
  }

  // create sdf pointers
  int instance[2];
  const mjpPlugin* sdf_ptr[2];
  mjtGeom geomtypes[2] = {m->geom_type[g2], m->geom_type[g1]};

  instance[0] = m->geom_plugin[g2];
  sdf_ptr[0] = instance[0] == -1 ? NULL : mjc_getSDF(m, g2);

  // get sdf plugins
  if (m->geom_type[g1] == mjGEOM_SDF) {
    instance[1] = m->geom_plugin[g1];
    sdf_ptr[1] = instance[1] == -1 ? NULL : mjc_getSDF(m, g1);
  } else {
    instance[1] = g1;
    sdf_ptr[1] = NULL;
  }

  // reset visualization count
  if (sdf_ptr[0]) {
    sdf_ptr[0]->reset(m, NULL, (void*)(d->plugin_data[instance[0]]), instance[0]);
  }

  // copy into sdf
  mjSDF sdf;
  instance[0] = instance[0] == -1 ? m->geom_dataid[g2] : instance[0];
  instance[1] = instance[1] == -1 ? m->geom_dataid[g1] : instance[1];
  sdf.id = instance;
  sdf.relpos = offset21;
  sdf.relmat = rotation21;
  sdf.plugin = sdf_ptr;
  sdf.geomtype = geomtypes;

  // minimize sdf intersection
  mjtNum contacts[3*mjMAXCONPAIR];
  mjtNum tol = contactTol(m->geom_rbound[g1], m->geom_rbound[g2]);

  for (int i=0; i < m->opt.sdf_initpoints; i++) {
    x[0] = aabb[0] + (aabb[3]-aabb[0]) * mju_Halton(i, 2);
    x[1] = aabb[1] + (aabb[4]-aabb[1]) * mju_Halton(i, 3);
    x[2] = aabb[2] + (aabb[5]-aabb[2]) * mju_Halton(i, 5);

    mju_mulMatVec3(y, rotation2, x);
    mju_addTo3(y, offset2);

    mju_mulMatVec3(x, rotation12, y);
    mju_addTo3(x, offset12);

    // start counters
    if (sdf_ptr[0]) {
      sdf_ptr[0]->compute(m, d, instance[0], mjPLUGIN_SDF);
    }

    // gradient descent - we use a special function of the two SDF as objective
    sdf.type = mjSDFTYPE_COLLISION;
    dist = stepGradient(x, m, &sdf, d, m->opt.sdf_iterations);

    // inexact SDFs can yield spurious collisions, filter them by projecting on the midsurface
    sdf.type = mjSDFTYPE_INTERSECTION;
    dist = stepGradient(x, m, &sdf, d, 1);

    // on the midsurface (sdf1 == sdf2), positive intersection distance is half the separation
    if (dist > 0 && dist < mjMAXVAL) {
      dist *= 2;
    }

    // contact point and normal - we use the midsurface where SDF1=SDF2 as zero level set
    sdf.type = mjSDFTYPE_MIDSURFACE;
    cnt = addPreContact(contacts, con + cnt, x, pos2, quat2, dist, cnt, m, &sdf, d, 0, margin, tol);

    if (cnt >= mjMAXCONPAIR) {
      break;
    }
  }

  return cnt;
}


// canonical local vertex indices for triangular faces of a flex element
static const int kTetFaces[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};


// transform flex element face corners from world frame to SDF local frame
static void transformFlexTri(mjtNum corners[9], const mjModel* m, const mjtNum* vertxpos,
                             int f, int dim, int elem_idx, const int face[3],
                             const mjtNum rotation[9], const mjtNum offset[3]) {
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + elem_idx*(dim+1);
  for (int v=0; v < 3; v++) {
    mju_mulMatVec3(corners + 3*v, rotation, vertxpos + 3*edata[face[v]]);
    mju_addTo3(corners + 3*v, offset);
  }
}


// Context for flex element processing during BVH traversal
typedef struct {
  const mjModel* m;
  const mjData* d;
  const mjSDF* sdf;
  const mjtNum* offset;
  const mjtNum* rotation;
  const mjtNum* vertxpos;
  mjtNum margin;
  mjtNum tol;
  int f;
  int dim;
  int nstartpts;
  mjtNum* candidate;
  mjtNum* dist;
  int* elem_id;
  int* ncandidate;
  int maxcandidate;
} FlexSDFContext;

// flex element callback for traverseBVH
static int flexElemCallback(int elem_idx, int node, void* ctx) {
  FlexSDFContext* fctx = (FlexSDFContext*)ctx;
  const mjModel* m = fctx->m;
  int dim = fctx->dim;
  if (dim == 3 && m->flex_elemlayer[m->flex_elemadr[fctx->f] + elem_idx] >=
                  m->flex_activelayers[fctx->f]) {
    return 0;
  }

  int nfaces = (dim == 3) ? 4 : 1;
  int has_best = 0;
  mjtNum best_candidate[3] = {0, 0, 0};
  mjtNum best_dist = mjMAXVAL;
  mjtNum elem_candidate[3*mjMAXCONPAIR];
  mjtNum elem_dist[mjMAXCONPAIR];

  for (int fi = 0; fi < nfaces; fi++) {
    mjtNum corners[9];
    transformFlexTri(corners, m, fctx->vertxpos, fctx->f, dim, elem_idx, kTetFaces[fi],
                     fctx->rotation, fctx->offset);

    int elem_ncandidate = 0;
    processSdfCorners(corners, m, fctx->d, fctx->sdf, fctx->margin, fctx->tol, fctx->nstartpts,
                      elem_candidate, elem_dist, &elem_ncandidate, mjMAXCONPAIR);

    for (int i = 0; i < elem_ncandidate; i++) {
      if (!has_best || elem_dist[i] < best_dist) {
        has_best = 1;
        best_dist = elem_dist[i];
        mju_copy3(best_candidate, elem_candidate + 3*i);
      }
    }
  }

  // keep only deepest candidate from this element
  if (has_best) {
    int nc = *(fctx->ncandidate);
    if (nc < fctx->maxcandidate) {
      mju_copy3(fctx->candidate + 3*nc, best_candidate);
      fctx->dist[nc] = best_dist;
      fctx->elem_id[nc] = elem_idx;
      (*(fctx->ncandidate))++;
      return 1;  // mark active
    }
  }
  return 0;
}


// collision between an SDF geom and a dim-2 or dim-3 flex
int mjc_FlexSDF(const mjModel* m, const mjData* d, mjPreContact* con, int* elem,
                int g, int f, mjtNum margin) {
  // g = SDF geom, f = flex
  int dim = m->flex_dim[f];

  // only support dim==2 (triangular) and dim==3 (tetrahedral) elements
  if (dim != 2 && dim != 3) {
    return 0;
  }

  mjtNum points[3*mjMAXCONPAIR], dist[mjMAXSDFCAND], candidate[3*mjMAXSDFCAND];
  mjtNum tol = contactTol(m->geom_rbound[g], 0);
  int elem_id[mjMAXSDFCAND];  // track which element generated each candidate
  int cnt = 0, ncandidate = 0;

  // get SDF info (once for entire flex)
  int instance;
  const mjpPlugin* sdf_ptr;
  mjtGeom geomtype;
  mjSDF sdf;
  mjc_initSingleSDF(&sdf, &instance, &sdf_ptr, &geomtype, m, g);

  // get SDF pose (once for entire flex)
  const mjtNum* sdf_pos = d->geom_xpos + 3*g;
  const mjtNum* sdf_quat = d->geom_xquat + 4*g;

  // compute world-to-SDF transform (once for entire flex)
  mjtNum rotation[9], offset[3];
  mjtNum world_origin[3] = {0, 0, 0}, world_quat[4] = {1, 0, 0, 0};
  mapPose(world_origin, world_quat, sdf_pos, sdf_quat, offset, rotation);

  // get flex element and vertex data
  const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
  int nstartpts = mju_max(1, m->opt.sdf_initpoints);
  int elemnum = m->flex_elemnum[f];

  // flex has no BVH tree: iterate all elements directly
  const int bvhadr = m->flex_bvhadr[f];
  if (bvhadr < 0) {
    int nfaces = (dim == 3) ? 4 : 1;
    mjtNum elem_candidate[3*mjMAXCONPAIR];
    mjtNum elem_dist[mjMAXCONPAIR];
    for (int e = 0; e < elemnum && cnt < mjMAXCONPAIR; e++) {
      if (dim == 3 && m->flex_elemlayer[m->flex_elemadr[f] + e] >= m->flex_activelayers[f]) {
        continue;
      }

      // add contacts for this element immediately (per-element points tracking)
      mjtNum elem_points[3*mjMAXCONPAIR];
      int elem_cnt = 0;
      for (int fi = 0; fi < nfaces && cnt < mjMAXCONPAIR; fi++) {
        mjtNum corners[9];
        transformFlexTri(corners, m, vertxpos, f, dim, e, kTetFaces[fi], rotation, offset);

        int elem_ncandidate = 0;
        processSdfCorners(corners, m, d, &sdf, margin, tol, nstartpts,
                          elem_candidate, elem_dist, &elem_ncandidate, mjMAXCONPAIR);

        for (int i = 0; i < elem_ncandidate && cnt < mjMAXCONPAIR; i++) {
          int old_elem_cnt = elem_cnt;
          elem_cnt = addPreContact(elem_points, con + cnt, elem_candidate + 3*i, sdf_pos, sdf_quat,
                                   elem_dist[i], elem_cnt, m, &sdf, d, 1, margin, tol);
          // set element ID for successfully added contact
          if (elem_cnt > old_elem_cnt) {
            elem[cnt] = e;
            cnt++;
          }
        }
      }
    }
    return cnt;
  }

  // have BVH: use tree traversal for efficiency
  const int* elemid = m->bvh_nodeid + bvhadr;
  // flexes use dynamic AABBs (vertices move during simulation)
  const int nbvhstatic = m->nbvhstatic;
  const mjtNum* bvh = d->bvh_aabb_dyn + 6*(bvhadr - nbvhstatic);
  const int* child = m->bvh_child + 2*bvhadr;
  mjtBool* bvh_active = m->vis.global.bvactive ? d->bvh_active + bvhadr : NULL;

  // set up context for flex element processing
  FlexSDFContext fctx;
  fctx.m = m;
  fctx.d = d;
  fctx.sdf = &sdf;
  fctx.offset = offset;
  fctx.rotation = rotation;
  fctx.vertxpos = vertxpos;
  fctx.margin = margin;
  fctx.tol = tol;
  fctx.f = f;
  fctx.dim = dim;
  fctx.nstartpts = nstartpts;
  fctx.candidate = candidate;
  fctx.dist = dist;
  fctx.elem_id = elem_id;
  fctx.ncandidate = &ncandidate;
  fctx.maxcandidate = mjMAXSDFCAND;

  traverseBVH(bvh, elemid, child, bvh_active, offset, rotation,
              m, d, &sdf, margin, flexElemCallback, &fctx);


  // if few candidates, add them all directly
  if (ncandidate <= mjMAXCONPAIR) {
    for (int i = 0; i < ncandidate; i++) {
      int old_cnt = cnt;
      cnt = addPreContact(points, con + cnt, candidate + 3*i, sdf_pos, sdf_quat, dist[i], cnt, m,
                          &sdf, d, 1, margin, tol);
      // set element ID for successfully added contact
      if (cnt > old_cnt) {
        elem[old_cnt] = elem_id[i];
      }
    }
    return cnt;
  }

  // farthest point sampling (FPS) for spatial coverage
  int selected_indices[mjMAXCONPAIR];
  int nselected = selectFPS(candidate, dist, ncandidate, selected_indices, mjMAXCONPAIR);

  // add selected contacts
  for (int i = 0; i < nselected; i++) {
    int idx = selected_indices[i];
    int old_cnt = cnt;
    cnt = addPreContact(points, con + cnt, candidate + 3*idx, sdf_pos, sdf_quat, dist[idx], cnt, m,
                        &sdf, d, 1, margin, tol);
    // set element ID for successfully added contact
    if (cnt > old_cnt) {
      elem[old_cnt] = elem_id[idx];
    }
  }

  return cnt;
}
