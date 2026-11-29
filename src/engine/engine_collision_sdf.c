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

#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_inline.h"
#include "engine/engine_macro.h"
#include "engine/engine_memory.h"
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


// find the octree leaf containing point p, optionally starting at subtree hint start_node
// (0 = root, must be >= 0). relies on the invariant (enforced by mj_validateReferences) that every
// node is either a leaf (oct_child[8*node] < 0) or has all 8 children populated.
static int findOctLeafFrom(const mjtNum* oct_aabb, const int* oct_child,
                           int start_node, const mjtNum p[3]) {
#ifdef mjUSESINGLE
  mjtNum eps = 1e-5;
#else
  mjtNum eps = 1e-8;
#endif
  int node = start_node;
  if (node > 0) {
    const mjtNum* box = oct_aabb + 6*node;
    if (p[0] <= box[0] - box[3] + eps || p[0] >= box[0] + box[3] - eps ||
        p[1] <= box[1] - box[4] + eps || p[1] >= box[1] + box[4] - eps ||
        p[2] <= box[2] - box[5] + eps || p[2] >= box[2] + box[5] - eps) {
      node = 0;
    }
  }
  if (node == 0) {
    if (p[0] + eps < oct_aabb[0] - oct_aabb[3] || p[0] - eps > oct_aabb[0] + oct_aabb[3] ||
        p[1] + eps < oct_aabb[1] - oct_aabb[4] || p[1] - eps > oct_aabb[1] + oct_aabb[4] ||
        p[2] + eps < oct_aabb[2] - oct_aabb[5] || p[2] - eps > oct_aabb[2] + oct_aabb[5]) {
      mju_error("Node not found");  // SHOULD NOT OCCUR
      return -1;
    }
  }

  for (int niter = 0; niter < 100; niter++) {
    const int* ch = oct_child + 8*node;
    if (ch[0] < 0) {
      return node;
    }
    const mjtNum* c = oct_aabb + 6*node;
    int idx = (p[0] >= c[0]) | ((p[1] >= c[1]) << 1) | ((p[2] >= c[2]) << 2);
    node = ch[idx];
    if (node < 0) {  // SHOULD NOT OCCUR
      mju_error("Invalid node number");
      return -1;
    }
  }

  mju_error("Node not found");  // SHOULD NOT OCCUR
  return -1;
}


// evaluate signed distance (and optional gradient when dist <= max_dist) from mesh octree
static mjtNum oct_distGradFrom(const mjModel* m, mjtNum grad[3], const mjtNum p[3],
                               int meshid, mjtNum max_dist, int start_node) {
  int octadr = m->mesh_octadr[meshid];
  if (octadr < 0) {
    mjERROR("Octree not found in mesh %d", meshid);
    if (grad) mju_zero3(grad);
    return 0;
  }

  const int* oct_child = m->oct_child + 8*octadr;
  const mjtNum* oct_aabb = m->oct_aabb + 6*octadr;
  const mjtNum* oct_coeff = m->oct_coeff + 8*octadr;

  mjtNum point[3] = {p[0], p[1], p[2]};
  mjtNum boxDist = boxProjection(point, oct_aabb);
  int node = findOctLeafFrom(oct_aabb, oct_child, boxDist > 0 ? 0 : start_node, point);
  if (node < 0) {
    if (grad) mju_zero3(grad);
    return 0;
  }

  const mjtNum* box = oct_aabb + 6*node;
  const mjtNum* cf = oct_coeff + 8*node;
  mjtNum inv_cell[3] = {(mjtNum)0.5 / box[3], (mjtNum)0.5 / box[4], (mjtNum)0.5 / box[5]};
  mjtNum u0 = (point[0] - (box[0] - box[3])) * inv_cell[0];
  mjtNum u1 = (point[1] - (box[1] - box[4])) * inv_cell[1];
  mjtNum u2 = (point[2] - (box[2] - box[5])) * inv_cell[2];
  mjtNum v0 = 1 - u0, v1 = 1 - u1, v2 = 1 - u2;

  mjtNum c00 = cf[0]*v0 + cf[1]*u0;
  mjtNum c10 = cf[2]*v0 + cf[3]*u0;
  mjtNum c01 = cf[4]*v0 + cf[5]*u0;
  mjtNum c11 = cf[6]*v0 + cf[7]*u0;
  mjtNum c0 = c00*v1 + c10*u1;
  mjtNum c1 = c01*v1 + c11*u1;
  mjtNum sdf = c0*v2 + c1*u2;
  mjtNum dist = boxDist > 0 ? sdf + boxDist : sdf;

  if (grad) {
    if (dist > max_dist) {
      mju_zero3(grad);
    } else if (boxDist <= 0) {
      mjtNum dx00 = cf[1] - cf[0], dx10 = cf[3] - cf[2];
      mjtNum dx01 = cf[5] - cf[4], dx11 = cf[7] - cf[6];
      grad[0] = ((dx00*v1 + dx10*u1)*v2 + (dx01*v1 + dx11*u1)*u2) * inv_cell[0];
      grad[1] = ((c10 - c00)*v2 + (c11 - c01)*u2) * inv_cell[1];
      grad[2] = (c1 - c0) * inv_cell[2];
    } else {
      // finite difference in the exterior (reuse dist as center evaluation)
#ifdef mjUSESINGLE
      mjtNum eps = 1e-4f;
#else
      mjtNum eps = 1e-8;
#endif
      mjtNum px[3] = {p[0]+eps, p[1], p[2]};
      mjtNum py[3] = {p[0], p[1]+eps, p[2]};
      mjtNum pz[3] = {p[0], p[1], p[2]+eps};
      grad[0] = (oct_distGradFrom(m, NULL, px, meshid, mjMAXVAL, 0) - dist) / eps;
      grad[1] = (oct_distGradFrom(m, NULL, py, meshid, mjMAXVAL, 0) - dist) / eps;
      grad[2] = (oct_distGradFrom(m, NULL, pz, meshid, mjMAXVAL, 0) - dist) / eps;
    }
  }
  return dist;
}


// sdf
static mjtNum oct_distance(const mjModel* m, const mjtNum p[3], int meshid) {
  return oct_distGradFrom(m, NULL, p, meshid, mjMAXVAL, 0);
}


// gradient of sdf
static void oct_gradient(const mjModel* m, mjtNum grad[3], const mjtNum point[3], int meshid) {
  oct_distGradFrom(m, grad, point, meshid, mjMAXVAL, 0);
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


// signed distance and its gradient (if not NULL) of a cone with radius size[0] at z = -size[1] and
// size[2] at z = size[1]; the problem is solved in the half-plane (rho, z) containing x and the
// axis, where the cone is a trapezoid
static mjtNum coneDistance(mjtNum gradient[3], const mjtNum x[3], const mjtNum size[3]) {
  mjtNum rb = size[0], rt = size[2], h = size[1];

  // point in the half-plane, radial unit vector u
  mjtNum rho = mju_sqrt(x[0]*x[0] + x[1]*x[1]);
  mjtNum u[2] = {1, 0};
  if (rho > mjMINVAL) {
    u[0] = x[0] / rho;
    u[1] = x[1] / rho;
  }
  mjtNum p[2] = {rho, x[2]};

  // corners and outward normals of the edges: bottom cap, round side, top cap
  mjtNum corner[4][2] = {{0, -h}, {rb, -h}, {rt, h}, {0, h}};
  mjtNum len = mju_sqrt(4*h*h + (rb - rt)*(rb - rt));
  mjtNum edge_normal[3][2] = {{0, -1}, {2*h/len, (rb - rt)/len}, {0, 1}};

  // signed distances to the lines of the edges, skip edges of zero length (apex of a cone)
  int inside = 1, best = -1;
  mjtNum dist = 0, g[2] = {0, 0};
  for (int k=0; k < 3; k++) {
    mjtNum sdist = (p[0] - corner[k+1][0])*edge_normal[k][0] +
                   (p[1] - corner[k+1][1])*edge_normal[k][1];
    if (sdist > 0) {
      inside = 0;
    }
    int degenerate = (k == 0 && rb <= 0) || (k == 2 && rt <= 0);
    if (!degenerate && (best < 0 || sdist > dist)) {
      best = k;
      dist = sdist;
    }
  }

  // inside: distance to the nearest face
  if (inside) {
    g[0] = edge_normal[best][0];
    g[1] = edge_normal[best][1];
  }

  // outside: distance to the closest point on the boundary
  else {
    mjtNum dist_sqr = -1, dif[2] = {0, 0};
    for (int k=0; k < 3; k++) {
      mjtNum ab[2] = {corner[k+1][0] - corner[k][0], corner[k+1][1] - corner[k][1]};
      mjtNum ab_sqr = ab[0]*ab[0] + ab[1]*ab[1];
      mjtNum t = ab_sqr > mjMINVAL ?
                 ((p[0] - corner[k][0])*ab[0] + (p[1] - corner[k][1])*ab[1]) / ab_sqr : 0;
      t = mju_clip(t, 0, 1);
      mjtNum dk[2] = {p[0] - corner[k][0] - t*ab[0], p[1] - corner[k][1] - t*ab[1]};
      mjtNum dk_sqr = dk[0]*dk[0] + dk[1]*dk[1];
      if (dist_sqr < 0 || dk_sqr < dist_sqr) {
        dist_sqr = dk_sqr;
        dif[0] = dk[0];
        dif[1] = dk[1];
      }
    }
    dist = mju_sqrt(dist_sqr);
    if (dist > mjMINVAL) {
      g[0] = dif[0] / dist;
      g[1] = dif[1] / dist;
    }
  }

  // map gradient from the half-plane to 3D
  if (gradient) {
    gradient[0] = g[0]*u[0];
    gradient[1] = g[0]*u[1];
    gradient[2] = g[1];
  }
  return dist;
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

  case mjGEOM_CONE:
    return coneDistance(NULL, x, size);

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

  case mjGEOM_CONE:
    coneDistance(gradient, x, size);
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
    if (a[j] <= 0) {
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


//------------------------------------ unified sdf narrowphase -------------------------------------

// relative contact deduplication tolerance matching convex collision filtering
static mjtNum contactTol(mjtNum r1, mjtNum r2) {
  mjtNum r = (r1 > 0 && r2 > 0) ? mju_min(r1, r2) : mju_max(r1, r2);
  return mju_max(mjMINVAL, (mjtNum)1e-3 * r);
}

enum {
  kMaxSdfSeeds   = 512,   // max raw surface seeds per collision pair
  kMaxSdfPolish  = 3,     // max local tangent polish iterations per surviving candidate
  kMaxSdfCand    = 64,    // max candidates polished before final FPS reduction
  kMaxTreeStack  = 256,   // traversal stack for octree / static BVH
  kOctStopDepth  = 4,     // octree traversal depth cap for surface seeding
};

#ifdef mjUSESINGLE
static const mjtNum kPolishImproveEps = (mjtNum)1e-6;
#else
static const mjtNum kPolishImproveEps = (mjtNum)1e-9;
#endif


// lightweight geom-SDF descriptor referencing existing mjModel / mjData arrays
typedef struct {
  int g;                    // geom index
  int id;                   // plugin instance, mesh id, or geom id
  int meshid;               // associated mesh id, or -1
  mjtGeom type;             // geom type
  const mjpPlugin* plugin;  // non-NULL for plugin SDF
  const mjtNum* pos;        // world position (d->geom_xpos + 3*g)
  const mjtNum* mat;        // world rotation (d->geom_xmat + 9*g)
  const mjtNum* aabb;       // local AABB [center(3), half-size(3)]
  mjtNum rbound;            // bounding radius
} SdfGeom;


// surface-seeded contact candidate carrying source-surface state for local polish
typedef struct {
  mjtNum pos[3];            // world contact position (midpoint)
  mjtNum normal[3];         // world unit normal pointing g1 -> g2
  mjtNum dist;              // signed distance (< margin active)
  mjtNum x_src[3];          // seed point on source surface (src local)
  mjtNum n_src[3];          // unit outward normal on source surface (src local)
  mjtNum h_local;           // local patch spacing for polish trust region
  int side;                 // 0: g1->g2, 1: g2->g1 (or flex tet face index 0..3)
  int elem;                 // flex element id, or -1
} SdfSeed;


// bounded seed buffer with O(1) rejection of shallower entries once full
typedef struct {
  SdfSeed* data;            // external arena-allocated seed array
  int count;                // current number of stored seeds
  int cap;                  // maximum capacity
  int worst;                // index of shallowest stored seed (largest dist)
  mjtNum worst_dist;        // dist of shallowest stored seed
} SdfSeedBuf;


// thread-local scratch buffer for batched SDF narrowphase; if NULL, falls back to mj_stackAllocByte
static mjTHREADLOCAL void* sdf_buffer = NULL;


// size in bytes of per-thread scratch buffer used by SDF narrowphase
size_t mjc_sdfBufferSize(void) {
  return (kMaxSdfSeeds + kMaxSdfCand) * sizeof(SdfSeed);
}


// set thread-local scratch buffer for batched SDF narrowphase
void mjc_setSdfBuffer(void* buffer) {
  sdf_buffer = buffer;
}


// relative transform + two-sided AABB/OBB (or plane half-space) culling state from src to dst
typedef struct {
  mjtNum rot[9], trans[3];  // maps p_src -> p_dst = rot * p_src + trans
  mjtNum smin[3], smax[3];  // conservative padded dst AABB in src frame
  mjtNum dmin[3], dmax[3];  // padded dst AABB in dst frame (dmax[2] = pad for plane)
  int active;               // 0: off, 1: 3D OBB, 2: plane z <= dmax[2]
} BoxCull;


// initialize SdfGeom from geom index g
static void initSdfGeom(SdfGeom* sg, const mjModel* m, const mjData* d, int g) {
  sg->g = g;
  sg->type = (mjtGeom)m->geom_type[g];
  sg->pos = d->geom_xpos + 3*g;
  sg->mat = d->geom_xmat + 9*g;
  sg->aabb = m->geom_aabb + 6*g;
  sg->rbound = m->geom_rbound[g];
  sg->meshid = (sg->type == mjGEOM_SDF || sg->type == mjGEOM_MESH) ? m->geom_dataid[g] : -1;

  if (sg->type == mjGEOM_SDF) {
    int inst = m->geom_plugin[g];
    sg->plugin = (inst < 0) ? NULL : mjc_getSDF(m, g);
    sg->id = (inst < 0) ? m->geom_dataid[g] : inst;
  } else if (sg->type == mjGEOM_MESH) {
    sg->plugin = NULL;
    sg->id = m->geom_dataid[g];
  } else {
    sg->plugin = NULL;
    sg->id = g;
  }
}


// return 1 when target geom is a mesh without a compiled octree (uses BVH closest-point query)
static inline int useMeshBvhTarget(const mjModel* m, const SdfGeom* sg) {
  return sg->type == mjGEOM_MESH && (sg->meshid < 0 || m->mesh_octadr[sg->meshid] < 0);
}


// evaluate signed distance of geom sg at local point p
static inline mjtNum sdfGeomDist(const mjModel* m, const mjData* d,
                                 const SdfGeom* sg, const mjtNum p[3]) {
  return geomDistance(m, d, sg->plugin, sg->id, p, sg->type);
}


// evaluate signed distance gradient of geom sg at local point p
static inline void sdfGeomGrad(mjtNum grad[3], const mjModel* m, const mjData* d,
                               const SdfGeom* sg, const mjtNum p[3]) {
  geomGradient(grad, m, d, sg->plugin, sg->id, p, sg->type);
}


// evaluate signed distance and (when dist <= max_dist) gradient of geom sg in a single lookup
static inline mjtNum sdfGeomDistGradFrom(mjtNum grad[3], const mjModel* m, const mjData* d,
                                         const SdfGeom* sg, const mjtNum p[3], mjtNum max_dist,
                                         int start_node) {
  if (sg->type == mjGEOM_SDF && sg->plugin == NULL) {
    return oct_distGradFrom(m, grad, p, sg->id, max_dist, start_node);
  }
  mjtNum dist = geomDistance(m, d, sg->plugin, sg->id, p, sg->type);
  if (grad && !mju_isBad(dist) && dist <= max_dist) {
    geomGradient(grad, m, d, sg->plugin, sg->id, p, sg->type);
  }
  return dist;
}


// return 1 if all 3 components of v are finite and within [-mjMAXVAL, mjMAXVAL]
static inline int isValidVec3(const mjtNum v[3]) {
  return !mju_isBad(v[0]) && !mju_isBad(v[1]) && !mju_isBad(v[2]);
}


// initialize BoxCull mapping src local -> dst local with dst AABB padded by pad
static void initBoxCull(BoxCull* c, const mjtNum pos_src[3], const mjtNum mat_src[9],
                        const SdfGeom* dst, mjtNum pad) {
  mjtNum dp[3];
  mju_sub3(dp, pos_src, dst->pos);
  mji_mulMatTMat3(c->rot, dst->mat, mat_src);
  mji_mulMatTVec3(c->trans, dst->mat, dp);
  c->active = (dst->type != mjGEOM_PLANE);
  if (!c->active) {
    return;
  }

  mjtNum cd[3], hd[3], cs[3];
  for (int i = 0; i < 3; i++) {
    c->dmin[i] = dst->aabb[i] - dst->aabb[3+i] - pad;
    c->dmax[i] = dst->aabb[i] + dst->aabb[3+i] + pad;
    cd[i] = dst->aabb[i] - c->trans[i];
    hd[i] = dst->aabb[3+i] + pad;
  }
  mji_mulMatTVec3(cs, c->rot, cd);
  for (int i = 0; i < 3; i++) {
    mjtNum hs = mju_abs(c->rot[0+i])*hd[0] + mju_abs(c->rot[3+i])*hd[1] +
                mju_abs(c->rot[6+i])*hd[2];
    c->smin[i] = cs[i] - hs;
    c->smax[i] = cs[i] + hs;
  }
}


// dst-frame OBB half of boxCullOverlaps (called only after src-frame AABB passes)
static int boxCullOverlapsDst(const BoxCull* c, const mjtNum box[6]) {
  mjtNum cd[3];
  mji_mulMatVec3(cd, c->rot, box);
  mju_addTo3(cd, c->trans);
  for (int i = 0; i < 3; i++) {
    mjtNum hd = mju_abs(c->rot[3*i+0])*box[3] + mju_abs(c->rot[3*i+1])*box[4] +
                mju_abs(c->rot[3*i+2])*box[5];
    if (cd[i] + hd < c->dmin[i] || cd[i] - hd > c->dmax[i]) {
      return 0;
    }
  }
  return 1;
}


// test overlap between src-frame box [center(3), half-size(3)] and padded dst OBB
static inline int boxCullOverlaps(const BoxCull* c, const mjtNum box[6]) {
  if (!c->active) {
    return 1;
  }
  if (box[0] + box[3] < c->smin[0] || box[0] - box[3] > c->smax[0] ||
      box[1] + box[4] < c->smin[1] || box[1] - box[4] > c->smax[1] ||
      box[2] + box[5] < c->smin[2] || box[2] - box[5] > c->smax[2]) {
    return 0;
  }
  return boxCullOverlapsDst(c, box);
}


// load triangle vertices (and unit face normal if fn is non-NULL); returns 0 if degenerate
static inline int loadMeshTri(mjtNum tri[3][3], mjtNum fn[3], const mjModel* m,
                              int meshid, int fid) {
  int vadr = m->mesh_vertadr[meshid];
  const float* mv = m->mesh_vert;
  const int* f = m->mesh_face + 3*(m->mesh_faceadr[meshid] + fid);
  for (int v = 0; v < 3; v++) {
    tri[v][0] = mv[3*(vadr+f[v])+0];
    tri[v][1] = mv[3*(vadr+f[v])+1];
    tri[v][2] = mv[3*(vadr+f[v])+2];
  }
  if (!fn) {
    return 1;
  }
  mjtNum e1[3], e2[3];
  mju_sub3(e1, tri[1], tri[0]);
  mju_sub3(e2, tri[2], tri[0]);
  mji_cross(fn, e1, e2);
  return mju_normalize3(fn) >= mjMINVAL;
}


// initialize bounded seed buffer
static inline void initSeedBuf(SdfSeedBuf* buf, SdfSeed* data, int cap) {
  buf->data = data;
  buf->count = 0;
  buf->cap = cap;
  buf->worst = 0;
  buf->worst_dist = -mjMAXVAL;
}


// push seed into bounded buffer; O(1) rejection when full and shallower than worst stored entry
static void pushSeed(SdfSeedBuf* buf, const SdfSeed* item) {
  if (buf->count < buf->cap) {
    int idx = buf->count++;
    buf->data[idx] = *item;
    if (idx == 0 || item->dist > buf->worst_dist) {
      buf->worst = idx;
      buf->worst_dist = item->dist;
    }
    return;
  }
  if (item->dist >= buf->worst_dist) {
    return;
  }
  buf->data[buf->worst] = *item;
  int worst = 0;
  mjtNum wdist = buf->data[0].dist;
  for (int i = 1; i < buf->cap; i++) {
    if (buf->data[i].dist > wdist) {
      worst = i;
      wdist = buf->data[i].dist;
    }
  }
  buf->worst = worst;
  buf->worst_dist = wdist;
}


// damped Newton projection of x onto phi_sg = 0. if phi_in is non-NULL, uses *phi_in (and g_in
// when non-NULL) on entry instead of re-evaluating; g_in and g_out may alias. start_node is an
// optional octree subtree hint (0 = root, must be >= 0). updates x and g_out (if non-NULL) and
// returns 1 if converged within tol_out.
static int projectToSurfaceFrom(const mjModel* m, const mjData* d, const SdfGeom* sg,
                                mjtNum x[3], const mjtNum* phi_in, const mjtNum g_in[3],
                                mjtNum r_ref, mjtNum max_step, int max_it, mjtNum tol_out,
                                int start_node, mjtNum g_out[3]) {
  int free_grad = (sg->type == mjGEOM_SDF && sg->plugin == NULL);
  mjtNum tol = (mjtNum)1e-5 * r_ref;
  mjtNum phi = 0;
  mjtNum g[3] = {0, 0, 0};
  int have_g = 0;

  if (phi_in) {
    phi = *phi_in;
    if (g_in) {
      mju_copy3(g, g_in);
      have_g = 1;
    }
  } else {
    phi = free_grad ? oct_distGradFrom(m, g, x, sg->id, mjMAXVAL, start_node)
                    : sdfGeomDist(m, d, sg, x);
    if (mju_isBad(phi)) {
      return 0;
    }
    have_g = free_grad;
  }

  for (int it = 0; it < max_it && mju_abs(phi) > tol; it++) {
    if (!have_g) {
      sdfGeomGrad(g, m, d, sg, x);
    }
    if (!isValidVec3(g)) {
      return 0;
    }
    mjtNum g2 = mju_dot3(g, g);
    if (g2 < (mjtNum)1e-12) {
      return 0;
    }
    mji_addToScl3(x, g, -mju_clip(phi / g2, -max_step, max_step));
    if (free_grad) {
      int more_it = (it + 1 < max_it);
      int need_g = more_it || (g_out != NULL);
      mjtNum grad_lim = more_it ? mjMAXVAL : tol_out;
      phi = oct_distGradFrom(m, need_g ? g : NULL, x, sg->id, grad_lim, start_node);
      have_g = need_g;
    } else {
      phi = sdfGeomDist(m, d, sg, x);
      have_g = 0;
    }
    if (mju_isBad(phi)) {
      return 0;
    }
  }
  if (mju_abs(phi) > tol_out) {
    return 0;
  }
  if (g_out) {
    if (!have_g) {
      sdfGeomGrad(g, m, d, sg, x);
    }
    mju_copy3(g_out, g);
  }
  return 1;
}


// forward declaration for mesh target closest-point queries
static int meshClosestSignedPoint(const mjModel* m, int meshid, const mjtNum p[3],
                                  mjtNum max_dist, mjtNum r_ref,
                                  mjtNum* dist_out, mjtNum n_out[3]);


// evaluate signed distance and unit outward gradient of target geom (SDF, primitive, or mesh)
static int queryTargetDistGrad(const mjModel* m, const mjData* d, const SdfGeom* dst,
                               const mjtNum p_dst[3], mjtNum max_dist, mjtNum r_ref,
                               mjtNum* dist_out, mjtNum g_out[3]) {
  if (useMeshBvhTarget(m, dst)) {
    // non-octree meshes may be open single-sided sheets; cap penetration to avoid back-side bleed
    mjtNum t_back = (mjtNum)0.25 * r_ref;
    mjtNum dist;
    if (!meshClosestSignedPoint(m, dst->meshid, p_dst, max_dist, r_ref, &dist, g_out)) {
      return 0;
    }
    if (mju_isBad(dist) || dist < -t_back) {
      return 0;
    }
    *dist_out = dist;
    return 1;
  }

  mjtNum dist = sdfGeomDistGradFrom(g_out, m, d, dst, p_dst, max_dist, 0);
  if (mju_isBad(dist) || dist > max_dist) {
    return 0;
  }
  if (!isValidVec3(g_out) || mju_normalize3(g_out) < mjMINVAL) {
    return 0;
  }
  *dist_out = dist;
  return 1;
}


// populate world contact position, normal, and distance on SdfSeed from dst-local query
static void setSeedContact(SdfSeed* sc, const SdfGeom* dst, const mjtNum p_dst[3],
                           const mjtNum g_dst[3], mjtNum dist, int is_side2) {
  mjtNum n_dst[3], pos_dst[3];
  mjtNum shift;
  if (!is_side2) {
    // src = g1 -> dst = g2: normal points g1 -> g2 (-g_dst)
    mju_scl3(n_dst, g_dst, -1);
    shift = (mjtNum)0.5 * dist;
  } else {
    // src = g2 (or flex) -> dst = g1 (or SDF): normal points g1 -> g2 (+g_dst)
    mju_copy3(n_dst, g_dst);
    shift = (mjtNum)-0.5 * dist;
  }
  mju_addScl3(pos_dst, p_dst, n_dst, shift);
  mji_mulMatVec3(sc->pos, dst->mat, pos_dst);
  mju_addTo3(sc->pos, dst->pos);
  mji_mulMatVec3(sc->normal, dst->mat, n_dst);
  sc->dist = dist;
}


// evaluate a surface seed (x_src, n_src) on src against dst target and push if within margin+pad;
// src_oct_hint is an optional octree node index on src containing x_src (0 = root, must be >= 0)
static void evalSeedAgainstTarget(const mjModel* m, const mjData* d,
                                  const SdfGeom* src, const SdfGeom* dst, const BoxCull* cull,
                                  const mjtNum x_src_in[3], const mjtNum n_src_in[3],
                                  mjtNum h_local, mjtNum r_ref, mjtNum margin, int n_polish,
                                  int is_side2, int src_oct_hint, SdfSeedBuf* buf) {
  mjtNum x_src[3], n_src[3], p_dst[3];
  mju_copy3(x_src, x_src_in);
  mju_copy3(n_src, n_src_in);
  mji_mulMatVec3(p_dst, cull->rot, x_src);
  mju_addTo3(p_dst, cull->trans);

  mjtNum pad_cand = n_polish > 0 ? mju_min((mjtNum)0.15 * h_local, (mjtNum)0.015 * r_ref) : 0;
  mjtNum qm = margin + pad_cand;
  if (cull->active) {
    mjtNum pad = mju_max(0, qm);
    if (mju_abs(p_dst[0] - dst->aabb[0]) > dst->aabb[3] + pad ||
        mju_abs(p_dst[1] - dst->aabb[1]) > dst->aabb[4] + pad ||
        mju_abs(p_dst[2] - dst->aabb[2]) > dst->aabb[5] + pad) {
      return;
    }
  }

  int is_bvh_dst = useMeshBvhTarget(m, dst);
  mjtNum max_dist = is_bvh_dst ? mju_max(mju_max(0, qm), (mjtNum)0.25 * r_ref) : qm;
  mjtNum dist, g_dst[3];
  if (!queryTargetDistGrad(m, d, dst, p_dst, max_dist, r_ref, &dist, g_dst) || !(dist < qm)) {
    return;
  }

  // for SDF sources (MC crease burrs / coarse octree nodes), verify x_src lies on phi_src = 0
  if (src->type == mjGEOM_SDF) {
    mjtNum gs[3];
    int free_grad = (src->plugin == NULL);
    mjtNum phi_s = free_grad ? oct_distGradFrom(m, gs, x_src, src->id, mjMAXVAL, src_oct_hint)
                             : sdfGeomDist(m, d, src, x_src);
    if (mju_isBad(phi_s)) {
      return;
    }
    if (mju_abs(phi_s) > (mjtNum)1e-4 * r_ref) {
      mjtNum max_step = h_local > mjMINVAL ? (mjtNum)0.5 * h_local : (mjtNum)0.05 * r_ref;
      if (!projectToSurfaceFrom(m, d, src, x_src, &phi_s, free_grad ? gs : NULL, r_ref,
                                max_step, 3, (mjtNum)2e-4 * r_ref, src_oct_hint, gs)) {
        return;
      }
      if (isValidVec3(gs) && mju_normalize3(gs) >= mjMINVAL) mju_copy3(n_src, gs);
      mji_mulMatVec3(p_dst, cull->rot, x_src);
      mju_addTo3(p_dst, cull->trans);
      mjtNum eff_qm = (buf->count >= buf->cap && buf->worst_dist < qm) ? buf->worst_dist : qm;
      mjtNum qmax = is_bvh_dst ? max_dist : eff_qm;
      if (!queryTargetDistGrad(m, d, dst, p_dst, qmax, r_ref, &dist, g_dst) || !(dist < eff_qm)) {
        return;
      }
    }
  }

  // reject back-facing surface pairs (stricter for non-octree meshes to ignore side faces)
  mjtNum n_src_dst[3];
  mji_mulMatVec3(n_src_dst, cull->rot, n_src);
  if (mju_dot3(n_src_dst, g_dst) >= (is_bvh_dst ? (mjtNum)-0.25 : (mjtNum)0.25)) {
    return;
  }

  SdfSeed sc;
  setSeedContact(&sc, dst, p_dst, g_dst, dist, is_side2);
  mju_copy3(sc.x_src, x_src);
  mju_copy3(sc.n_src, n_src);
  sc.h_local = h_local;
  sc.side = is_side2;
  sc.elem = -1;
  pushSeed(buf, &sc);
}


// fetch one surface vertex and face normal from a mesh BVH subtree (zero SDF evals)
static int bvhSubtreeSample(mjtNum x_out[3], mjtNum n_out[3], const mjModel* m,
                            int meshid, int node) {
  int bvhadr = m->mesh_bvhadr[meshid];
  const int* nodeid = m->bvh_nodeid + bvhadr;
  const int* child = m->bvh_child + 2*bvhadr;
  int u = node, guard = 64;
  while (u >= 0 && nodeid[u] < 0 && guard-- > 0) {
    u = (child[2*u+0] >= 0) ? child[2*u+0] : child[2*u+1];
  }
  mjtNum tri[3][3];
  if (u < 0 || nodeid[u] < 0 || !loadMeshTri(tri, n_out, m, meshid, nodeid[u])) {
    return 0;
  }
  mju_copy3(x_out, tri[0]);
  return 1;
}


// project octree node center onto trilinear zero-isosurface using local oct_coeff
static int octNodeZeroSample(mjtNum x_out[3], mjtNum n_out[3],
                             const mjtNum box[6], const mjtNum cf[8]) {
  mjtNum phi0 = (mjtNum)0.125 * (cf[0] + cf[1] + cf[2] + cf[3] +
                                 cf[4] + cf[5] + cf[6] + cf[7]);
  mjtNum inv_dx = (mjtNum)0.125 / mju_max(box[3], mjMINVAL);
  mjtNum inv_dy = (mjtNum)0.125 / mju_max(box[4], mjMINVAL);
  mjtNum inv_dz = (mjtNum)0.125 / mju_max(box[5], mjMINVAL);

  mjtNum g[3];
  g[0] = ((cf[1]-cf[0]) + (cf[3]-cf[2]) + (cf[5]-cf[4]) + (cf[7]-cf[6])) * inv_dx;
  g[1] = ((cf[2]-cf[0]) + (cf[3]-cf[1]) + (cf[6]-cf[4]) + (cf[7]-cf[5])) * inv_dy;
  g[2] = ((cf[4]-cf[0]) + (cf[5]-cf[1]) + (cf[6]-cf[2]) + (cf[7]-cf[3])) * inv_dz;

  mjtNum g2 = mju_dot3(g, g);
  if (g2 < (mjtNum)1e-12) {
    return 0;
  }

  mjtNum r_node = mju_norm3(box + 3);
  mjtNum step = mju_clip(phi0 / g2, -r_node, r_node);
  for (int i = 0; i < 3; i++) {
    x_out[i] = mju_clip(box[i] - step*g[i], box[i] - box[3+i], box[i] + box[3+i]);
  }
  mjtNum inv_gn = 1 / mju_sqrt(g2);
  mju_scl3(n_out, g, inv_gn);
  return 1;
}


// emit deterministic analytic surface seeds for primitive geom src against dst SDF
static void seedPrimitiveAgainstSdf(const mjModel* m, const mjData* d,
                                    const SdfGeom* src, const SdfGeom* dst, const BoxCull* cull,
                                    mjtNum r_ref, mjtNum margin, int n_polish,
                                    int is_side2, SdfSeedBuf* buf) {
  const mjtNum* sz = m->geom_size + 3*src->g;
  mjtNum h_est = (mjtNum)0.25 * r_ref;

  switch (src->type) {
  case mjGEOM_SPHERE:
  case mjGEOM_ELLIPSOID: {
    const int npts = 64;
    const mjtNum ga = (mjtNum)2.39996322972865332;  // pi * (3 - sqrt(5))
    mjtNum rx = sz[0];
    mjtNum ry = (src->type == mjGEOM_ELLIPSOID) ? sz[1] : sz[0];
    mjtNum rz = (src->type == mjGEOM_ELLIPSOID) ? sz[2] : sz[0];
    for (int i = 0; i < npts; i++) {
      mjtNum z = 1 - 2 * ((mjtNum)i + (mjtNum)0.5) / npts;
      mjtNum rxy = mju_sqrt(mju_max(0, 1 - z*z));
      mjtNum dir[3] = {rxy * mju_cos(ga * i), rxy * mju_sin(ga * i), z};
      mjtNum x[3] = {rx * dir[0], ry * dir[1], rz * dir[2]};
      mjtNum n[3] = {dir[0] / mju_max(rx, mjMINVAL), dir[1] / mju_max(ry, mjMINVAL),
                     dir[2] / mju_max(rz, mjMINVAL)};
      mju_normalize3(n);
      evalSeedAgainstTarget(m, d, src, dst, cull, x, n, h_est, r_ref, margin, n_polish,
                            is_side2, 0, buf);
    }
    break;
  }

  case mjGEOM_BOX: {
    const int ng = 4;
    for (int axis = 0; axis < 3; axis++) {
      int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
      for (int sgn = -1; sgn <= 1; sgn += 2) {
        mjtNum n[3] = {0, 0, 0};
        n[axis] = (mjtNum)sgn;
        for (int i = 0; i < ng; i++) {
          for (int j = 0; j < ng; j++) {
            mjtNum x[3];
            x[axis] = sgn * sz[axis];
            x[a1] = (-1 + 2 * (mjtNum)i / (ng - 1)) * sz[a1];
            x[a2] = (-1 + 2 * (mjtNum)j / (ng - 1)) * sz[a2];
            evalSeedAgainstTarget(m, d, src, dst, cull, x, n, h_est, r_ref, margin, n_polish,
                                  is_side2, 0, buf);
          }
        }
      }
    }
    break;
  }

  case mjGEOM_CAPSULE:
  case mjGEOM_CYLINDER: {
    mjtNum r = sz[0], hl = sz[1];
    const mjtNum pi = mjPI;
    const int nring = 12, nz = 5;
    for (int iz = 0; iz < nz; iz++) {
      mjtNum z = -hl + 2 * hl * (mjtNum)iz / (nz - 1);
      for (int k = 0; k < nring; k++) {
        mjtNum th = 2 * pi * k / nring;
        mjtNum n[3] = {mju_cos(th), mju_sin(th), 0};
        mjtNum x[3] = {r * n[0], r * n[1], z};
        evalSeedAgainstTarget(m, d, src, dst, cull, x, n, h_est, r_ref, margin, n_polish,
                              is_side2, 0, buf);
      }
    }
    const mjtNum s45 = (mjtNum)0.7071067811865475;
    for (int sgn = -1; sgn <= 1; sgn += 2) {
      mjtNum npole[3] = {0, 0, (mjtNum)sgn};
      mjtNum xpole[3] = {0, 0, sgn * (hl + (src->type == mjGEOM_CAPSULE ? r : 0))};
      evalSeedAgainstTarget(m, d, src, dst, cull, xpole, npole, h_est, r_ref, margin, n_polish,
                            is_side2, 0, buf);
      for (int k = 0; k < nring; k++) {
        mjtNum th = 2 * pi * k / nring, c = mju_cos(th), s = mju_sin(th);
        mjtNum n[3] = {src->type == mjGEOM_CAPSULE ? s45 * c : 0,
                       src->type == mjGEOM_CAPSULE ? s45 * s : 0,
                       src->type == mjGEOM_CAPSULE ? sgn * s45 : (mjtNum)sgn};
        mjtNum x[3] = {src->type == mjGEOM_CAPSULE ? r * n[0] : r * c,
                       src->type == mjGEOM_CAPSULE ? r * n[1] : r * s,
                       sgn * hl + (src->type == mjGEOM_CAPSULE ? r * n[2] : 0)};
        evalSeedAgainstTarget(m, d, src, dst, cull, x, n, h_est, r_ref, margin, n_polish,
                              is_side2, 0, buf);
      }
    }
    break;
  }

  case mjGEOM_CONE: {
    // radius r(z) = rb at z = -hl to rt at z = hl
    mjtNum rb = sz[0], hl = sz[1], rt = sz[2];
    const mjtNum pi = mjPI;
    const int nring = 12, nz = 5;

    // slanted side: outward normal (2*hl*cos, 2*hl*sin, rb - rt), normalized
    mjtNum len = mju_sqrt(4*hl*hl + (rb - rt)*(rb - rt));
    mjtNum nr = 2*hl / len, nzs = (rb - rt) / len;
    for (int iz = 0; iz < nz; iz++) {
      mjtNum t = (mjtNum)iz / (nz - 1);
      mjtNum z = -hl + 2 * hl * t;
      mjtNum r = rb + (rt - rb) * t;
      for (int k = 0; k < nring; k++) {
        mjtNum th = 2 * pi * k / nring, c = mju_cos(th), sn = mju_sin(th);
        mjtNum n[3] = {nr * c, nr * sn, nzs};
        mjtNum x[3] = {r * c, r * sn, z};
        evalSeedAgainstTarget(m, d, src, dst, cull, x, n, h_est, r_ref, margin, n_polish,
                              is_side2, 0, buf);
      }
    }

    // caps with positive radius: center and rim
    for (int sgn = -1; sgn <= 1; sgn += 2) {
      mjtNum r = sgn < 0 ? rb : rt;
      if (r <= 0) continue;
      mjtNum npole[3] = {0, 0, (mjtNum)sgn};
      mjtNum xpole[3] = {0, 0, sgn * hl};
      evalSeedAgainstTarget(m, d, src, dst, cull, xpole, npole, h_est, r_ref, margin, n_polish,
                            is_side2, 0, buf);
      for (int k = 0; k < nring; k++) {
        mjtNum th = 2 * pi * k / nring;
        mjtNum x[3] = {r * mju_cos(th), r * mju_sin(th), sgn * hl};
        evalSeedAgainstTarget(m, d, src, dst, cull, x, npole, h_est, r_ref, margin, n_polish,
                              is_side2, 0, buf);
      }
    }
    break;
  }

  default:
    break;
  }
}


// zero-storage surface seeding of src (octree, plugin BVH, mesh BVH, or primitive) against dst
static void seedGeomAgainstTarget(const mjModel* m, mjData* d,
                                  const SdfGeom* src, const SdfGeom* dst,
                                  mjtNum r_ref, mjtNum margin, int n_polish,
                                  int is_side2, SdfSeedBuf* buf) {
  mjtNum h_target = r_ref / (mjtNum)12;
  mjtNum max_pad = n_polish > 0 ? (mjtNum)0.015 * r_ref : 0;
  mjtNum aabb_pad = mju_max(0, margin) + (src->type == mjGEOM_MESH ? 0 : max_pad);

  BoxCull cull;
  initBoxCull(&cull, src->pos, src->mat, dst, aabb_pad);

  // path A: non-SDF triangle mesh (static BVH deepest seed per triangle)
  // TODO: add targeted 1D edge search / barycentric PGD for thin coarse mesh edges crossing SDFs.
  if (src->type == mjGEOM_MESH) {
    int bvhadr = (src->meshid >= 0) ? m->mesh_bvhadr[src->meshid] : -1;
    if (bvhadr < 0) {
      return;
    }

    const mjtNum* bvh_aabb = m->bvh_aabb + 6*bvhadr;
    const int* bvh_child = m->bvh_child + 2*bvhadr;
    const int* bvh_nodeid = m->bvh_nodeid + bvhadr;
    mjtBool* bvh_active = m->vis.global.bvactive ? d->bvh_active + bvhadr : NULL;

    int stk[kMaxTreeStack], sp = 0;
    stk[sp++] = 0;
    while (sp > 0) {
      int u = stk[--sp];
      if (!boxCullOverlaps(&cull, bvh_aabb + 6*u)) continue;

      int fid = bvh_nodeid[u];
      if (fid >= 0) {
        mjtNum tri[3][3], fn[3];
        if (!loadMeshTri(tri, fn, m, src->meshid, fid)) continue;
        mjtNum cen[3] = {(tri[0][0]+tri[1][0]+tri[2][0])/3,
                         (tri[0][1]+tri[1][1]+tri[2][1])/3,
                         (tri[0][2]+tri[1][2]+tri[2][2])/3};
        // pick deepest of centroid + 3 vertices (centroid first avoids shared-vertex ties)
        const mjtNum* pts[4] = {cen, tri[0], tri[1], tri[2]};
        int best_v = -1;
        mjtNum best_d = margin;
        mjtNum pad = mju_max(0, margin);
        for (int v = 0; v < 4; v++) {
          mjtNum p_dst[3];
          mji_mulMatVec3(p_dst, cull.rot, pts[v]);
          mju_addTo3(p_dst, cull.trans);
          if (cull.active &&
              (mju_abs(p_dst[0] - dst->aabb[0]) > dst->aabb[3] + pad ||
               mju_abs(p_dst[1] - dst->aabb[1]) > dst->aabb[4] + pad ||
               mju_abs(p_dst[2] - dst->aabb[2]) > dst->aabb[5] + pad)) {
            continue;
          }
          mjtNum dist = sdfGeomDist(m, d, dst, p_dst);
          if (!mju_isBad(dist) && dist < best_d) {
            best_d = dist;
            best_v = v;
          }
        }
        if (best_v >= 0) {
          int nbefore = buf->count;
          evalSeedAgainstTarget(m, d, src, dst, &cull, pts[best_v], fn, 0, r_ref, margin, 0,
                                is_side2, 0, buf);
          if (bvh_active && buf->count > nbefore) bvh_active[u] = true;
        }
        continue;
      }

      if (bvh_active) bvh_active[u] = true;
      int c0 = bvh_child[2*u+0], c1 = bvh_child[2*u+1];
      if (c0 >= 0 && sp < kMaxTreeStack) stk[sp++] = c0;
      if (c1 >= 0 && sp < kMaxTreeStack) stk[sp++] = c1;
    }
    return;
  }

  // path B: analytic primitive source
  if (src->type != mjGEOM_SDF) {
    seedPrimitiveAgainstSdf(m, d, src, dst, &cull, r_ref, margin, n_polish, is_side2, buf);
    return;
  }

  // path C: mesh-octree SDF (traverse existing octree up to kOctStopDepth)
  if (src->plugin == NULL && src->meshid >= 0 && m->mesh_octadr[src->meshid] >= 0) {
    int octadr = m->mesh_octadr[src->meshid];
    const mjtNum* oct_aabb = m->oct_aabb + 6*octadr;
    const int* oct_child = m->oct_child + 8*octadr;
    const mjtNum* oct_coeff = m->oct_coeff + 8*octadr;

    int stk_node[kMaxTreeStack], stk_depth[kMaxTreeStack], sp = 0;
    stk_node[sp] = 0;
    stk_depth[sp++] = 0;

    while (sp > 0) {
      int u = stk_node[--sp], depth = stk_depth[sp];
      const mjtNum* box = oct_aabb + 6*u;
      if (!boxCullOverlaps(&cull, box)) continue;

      const mjtNum* cf = oct_coeff + 8*u;
      mjtNum cmin = cf[0], cmax = cf[0];
      for (int j = 1; j < 8; j++) {
        cmin = mju_min(cmin, cf[j]);
        cmax = mju_max(cmax, cf[j]);
      }
      mjtNum r_node = mju_norm3(box + 3);
      if (cmin > r_node || cmax < -r_node) continue;

      const int* ch = oct_child + 8*u;
      int has_child = (ch[0] >= 0);

      if (!has_child || depth >= kOctStopDepth) {
        mjtNum x_src[3], n_src[3];
        if (cmin <= 0 && cmax >= 0 && octNodeZeroSample(x_src, n_src, box, cf)) {
          mjtNum h_node = 2 * mju_max(box[3], mju_max(box[4], box[5]));
          evalSeedAgainstTarget(m, d, src, dst, &cull, x_src, n_src, h_node, r_ref, margin,
                                n_polish, is_side2, u, buf);
        }
        continue;
      }

      for (int j = 0; j < 8; j++) {
        if (ch[j] >= 0 && sp < kMaxTreeStack) {
          stk_node[sp] = ch[j];
          stk_depth[sp++] = depth + 1;
        }
      }
    }
    return;
  }

  // path D: plugin SDF (traverse compiled MC-mesh BVH, zero runtime src projection)
  if (src->meshid >= 0 && m->mesh_bvhadr[src->meshid] >= 0) {
    int bvhadr = m->mesh_bvhadr[src->meshid];
    const mjtNum* bvh_aabb = m->bvh_aabb + 6*bvhadr;
    const int* bvh_child = m->bvh_child + 2*bvhadr;
    const int* bvh_nodeid = m->bvh_nodeid + bvhadr;

    int stk[kMaxTreeStack], sp = 0;
    stk[sp++] = 0;
    while (sp > 0) {
      int u = stk[--sp];
      const mjtNum* box = bvh_aabb + 6*u;
      if (!boxCullOverlaps(&cull, box)) continue;

      mjtNum max_h = mju_max(box[3], mju_max(box[4], box[5]));
      mjtNum r_node = mju_norm3(box + 3);
      int c0 = bvh_child[2*u+0], c1 = bvh_child[2*u+1];

      if (bvh_nodeid[u] >= 0 || (c0 < 0 && c1 < 0) || 2*max_h <= h_target) {
        mjtNum x_src[3], n_src[3];
        if (bvhSubtreeSample(x_src, n_src, m, src->meshid, u)) {
          mjtNum h_eff = mju_max(2*max_h, (mjtNum)0.5 * h_target);
          evalSeedAgainstTarget(m, d, src, dst, &cull, x_src, n_src, h_eff, r_ref, margin,
                                n_polish, is_side2, 0, buf);
        }
        continue;
      }

      // mid-tree Lipschitz SDF culling when dst has an SDF or primitive field
      if (!useMeshBvhTarget(m, dst) && r_node <= (mjtNum)0.35 * r_ref) {
        mjtNum p_dst_c[3];
        mji_mulMatVec3(p_dst_c, cull.rot, box);
        mju_addTo3(p_dst_c, cull.trans);
        mjtNum d_c = sdfGeomDist(m, d, dst, p_dst_c);
        if (!mju_isBad(d_c) && d_c > margin + (mjtNum)1.5 * r_node + max_pad) {
          continue;
        }
      }

      if (c0 >= 0 && sp < kMaxTreeStack) stk[sp++] = c0;
      if (c1 >= 0 && sp < kMaxTreeStack) stk[sp++] = c1;
    }
  }
}


// secant-curvature tangent polish on phi_src = 0 minimizing distance to dst (SDF, prim, or mesh)
static void polishSeed(const mjModel* m, const mjData* d,
                       const SdfGeom* src, const SdfGeom* dst,
                       int is_side2, mjtNum r_ref, mjtNum margin,
                       int n_polish, SdfSeed* sc) {
  if (n_polish <= 0 || src->type == mjGEOM_MESH) {
    return;
  }

  mjtNum h_s = sc->h_local > mjMINVAL ? sc->h_local : (mjtNum)0.08 * r_ref;
  mjtNum tr_rad = 4 * h_s, tr_rad2 = tr_rad * tr_rad;
  int is_bvh_dst = useMeshBvhTarget(m, dst);
  mjtNum max_dist = is_bvh_dst
                        ? mju_max(mju_max(margin + tr_rad, 0), (mjtNum)0.25 * r_ref)
                        : mjMAXVAL;
  mjtNum face_lim = is_bvh_dst ? (mjtNum)-0.25 : (mjtNum)0.25;

  BoxCull cull;
  initBoxCull(&cull, src->pos, src->mat, dst, 0);

  mjtNum x_src0[3], x_src[3], n_src0[3], n_src[3], x_dst[3];
  mju_copy3(x_src0, sc->x_src);
  mju_copy3(x_src, x_src0);
  mju_copy3(n_src0, sc->n_src);
  mju_copy3(n_src, n_src0);
  mji_mulMatVec3(x_dst, cull.rot, x_src);
  mju_addTo3(x_dst, cull.trans);

  mjtNum dist, g_dst[3];
  if (!queryTargetDistGrad(m, d, dst, x_dst, max_dist, r_ref, &dist, g_dst)) {
    return;
  }

  int have_prev = 0;
  mjtNum prev_dir[3] = {0, 0, 0}, prev_slope = 0, prev_step = 0;

  for (int it = 0; it < n_polish; it++) {
    mjtNum g_dst_src[3], t_src[3];
    mji_mulMatTVec3(g_dst_src, cull.rot, g_dst);
    mjtNum gn = mju_dot3(g_dst_src, n_src);
    mju_addScl3(t_src, g_dst_src, n_src, -gn);
    mju_scl3(t_src, t_src, -1);
    mjtNum t_norm = mju_norm3(t_src);
    if (t_norm < (mjtNum)1e-3) {  // flat or aligned: avoid octree-seam jitter
      break;
    }

    mjtNum dir_src[3] = {t_src[0]/t_norm, t_src[1]/t_norm, t_src[2]/t_norm};
    mjtNum alpha;
    if (have_prev && prev_step > kPolishImproveEps * r_ref) {
      mjtNum curv = (mju_dot3(g_dst_src, prev_dir) - prev_slope) / prev_step;
      alpha = (curv > (mjtNum)1e-6 / r_ref) ? (t_norm / curv)
                                            : mju_min(tr_rad, (mjtNum)1.5 * prev_step);
    } else {
      alpha = mju_min((mjtNum)0.4 * h_s, r_ref * t_norm);
    }
    alpha = mju_clip(alpha, (mjtNum)1e-5 * h_s, tr_rad);

    int accepted = 0;
    for (int bt = 0; bt < 2 && !accepted; bt++, alpha *= (mjtNum)0.4) {
      mjtNum xc[3], dx0[3], xdc[3], dc, gdc[3], nsc[3], nsc_dst[3];
      mju_addScl3(xc, x_src, dir_src, alpha);
      mju_sub3(dx0, xc, x_src0);
      mjtNum d0_2 = mju_dot3(dx0, dx0);
      if (d0_2 > tr_rad2) mju_addScl3(xc, x_src0, dx0, tr_rad / mju_sqrt(d0_2));

      int src_free_grad = (src->type == mjGEOM_SDF && src->plugin == NULL);
      if (!projectToSurfaceFrom(m, d, src, xc, NULL, NULL, r_ref, (mjtNum)0.5 * h_s, 2,
                                (mjtNum)2e-4 * r_ref, 0, src_free_grad ? nsc : NULL)) {
        continue;
      }
      mju_sub3(dx0, xc, x_src0);
      if (mju_dot3(dx0, dx0) > (mjtNum)1.25 * tr_rad2) continue;

      mji_mulMatVec3(xdc, cull.rot, xc);
      mju_addTo3(xdc, cull.trans);
      if (!queryTargetDistGrad(m, d, dst, xdc, max_dist, r_ref, &dc, gdc) ||
          !(dc < dist - kPolishImproveEps * r_ref)) {
        continue;
      }

      if (!src_free_grad) {
        sdfGeomGrad(nsc, m, d, src, xc);
      }
      if (!isValidVec3(nsc) || mju_normalize3(nsc) < mjMINVAL ||
          mju_dot3(nsc, n_src0) < (mjtNum)0.25) {
        continue;
      }
      mji_mulMatVec3(nsc_dst, cull.rot, nsc);
      if (mju_dot3(nsc_dst, gdc) >= face_lim) continue;

      mjtNum moved[3];
      mju_sub3(moved, xc, x_src);
      prev_step = mju_norm3(moved);
      if (prev_step > mjMINVAL) {
        mju_scl3(prev_dir, moved, 1 / prev_step);
        prev_slope = mju_dot3(g_dst_src, prev_dir);
        have_prev = 1;
      }
      mju_copy3(x_src, xc);
      mju_copy3(n_src, nsc);
      mju_copy3(x_dst, xdc);
      mju_copy3(g_dst, gdc);
      dist = dc;
      accepted = 1;
    }
    if (!accepted) {
      break;
    }
  }

  setSeedContact(sc, dst, x_dst, g_dst, dist, is_side2);
}


// closest point on triangle (a, b, c) to p (Ericson RTCD 5.1.5)
// returns feature: 0=face, 1..3=edge, 4..6=vertex
static int closestPointTriangle(mjtNum q[3], const mjtNum p[3],
                                const mjtNum a[3], const mjtNum b[3], const mjtNum c[3]) {
  mjtNum ab[3], ac[3], ap[3];
  mju_sub3(ab, b, a);
  mju_sub3(ac, c, a);
  mju_sub3(ap, p, a);
  mjtNum d1 = mju_dot3(ab, ap);
  mjtNum d2 = mju_dot3(ac, ap);
  if (d1 <= 0 && d2 <= 0) {
    mju_copy3(q, a);
    return 4;
  }

  mjtNum bp[3];
  mju_sub3(bp, p, b);
  mjtNum d3 = mju_dot3(ab, bp);
  mjtNum d4 = mju_dot3(ac, bp);
  if (d3 >= 0 && d4 <= d3) {
    mju_copy3(q, b);
    return 5;
  }

  mjtNum vc = d1*d4 - d3*d2;
  if (vc <= 0 && d1 >= 0 && d3 < 0) {
    mjtNum v = d1 / (d1 - d3);
    mju_addScl3(q, a, ab, v);
    return 1;
  }

  mjtNum cp[3];
  mju_sub3(cp, p, c);
  mjtNum d5 = mju_dot3(ab, cp);
  mjtNum d6 = mju_dot3(ac, cp);
  if (d6 >= 0 && d5 <= d6) {
    mju_copy3(q, c);
    return 6;
  }

  mjtNum vb = d5*d2 - d1*d6;
  if (vb <= 0 && d2 >= 0 && d6 < 0) {
    mjtNum w = d2 / (d2 - d6);
    mju_addScl3(q, a, ac, w);
    return 3;
  }

  mjtNum va = d3*d6 - d5*d4;
  mjtNum denom_bc = (d4 - d3) + (d5 - d6);
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0 && denom_bc > 0) {
    mjtNum w = (d4 - d3) / denom_bc;
    mjtNum bc[3];
    mju_sub3(bc, c, b);
    mju_addScl3(q, b, bc, w);
    return 2;
  }

  mjtNum sum = va + vb + vc;
  if (sum <= 0) {
    mju_copy3(q, a);
    return 4;
  }
  mjtNum denom = 1 / sum;
  mjtNum v = vb * denom;
  mjtNum w = vc * denom;
  q[0] = a[0] + ab[0]*v + ac[0]*w;
  q[1] = a[1] + ab[1]*v + ac[1]*w;
  q[2] = a[2] + ab[2]*v + ac[2]*w;
  return 0;
}


// squared distance from point p to BVH box (center, half-size)
static inline mjtNum pointBoxDist2(const mjtNum p[3], const mjtNum box[6]) {
  mjtNum d2 = 0;
  for (int i = 0; i < 3; i++) {
    mjtNum d = mju_abs(p[i] - box[i]) - box[3+i];
    if (d > 0) d2 += d*d;
  }
  return d2;
}


// closest signed point on mesh (via static BVH) with on-the-fly angle-weighted pseudonormal
static int meshClosestSignedPoint(const mjModel* m, int meshid, const mjtNum p[3],
                                  mjtNum max_dist, mjtNum r_ref,
                                  mjtNum* dist_out, mjtNum n_out[3]) {
  if (meshid < 0) {
    return 0;
  }
  int bvhadr = m->mesh_bvhadr[meshid];
  if (bvhadr < 0) {
    return 0;
  }

  const mjtNum* bvh_aabb = m->bvh_aabb + 6*bvhadr;
  const int* bvh_child = m->bvh_child + 2*bvhadr;
  const int* bvh_nodeid = m->bvh_nodeid + bvhadr;

  mjtNum best_d2 = max_dist * max_dist;
  mjtNum eps_q = (mjtNum)1e-5 * r_ref;
  mjtNum eps_q2 = eps_q * eps_q;
  mjtNum eps_d2 = (mjtNum)1e-6 * best_d2 + 2 * max_dist * eps_q + eps_q2;
  mjtNum best_q[3] = {0, 0, 0}, best_n[3] = {0, 0, 0};
  int best_feat = -1, best_count = 0;

  int stk[kMaxTreeStack], sp = 0;
  if (pointBoxDist2(p, bvh_aabb) <= best_d2 + eps_d2) stk[sp++] = 0;

  while (sp > 0) {
    int u = stk[--sp];
    if (pointBoxDist2(p, bvh_aabb + 6*u) > best_d2 + eps_d2) continue;

    int fid = bvh_nodeid[u];
    if (fid >= 0) {
      mjtNum tri[3][3], q[3], diff[3];
      loadMeshTri(tri, NULL, m, meshid, fid);
      int feat = closestPointTriangle(q, p, tri[0], tri[1], tri[2]);
      mju_sub3(diff, p, q);
      mjtNum d2 = mju_dot3(diff, diff);
      if (d2 > best_d2 + eps_d2) continue;

      mjtNum e1[3], e2[3], fn[3];
      mju_sub3(e1, tri[1], tri[0]);
      mju_sub3(e2, tri[2], tri[0]);
      mji_cross(fn, e1, e2);
      if (mju_normalize3(fn) < mjMINVAL) continue;

      // Baerentzen-Aanaes angle weight (corner angle whenever q is within eps_q of a vertex)
      mjtNum w = 1;
      int corner = -1;
      for (int vi = 0; vi < 3; vi++) {
        mjtNum dv[3];
        mju_sub3(dv, q, tri[vi]);
        if (mju_dot3(dv, dv) <= eps_q2) {
          corner = vi;
          break;
        }
      }
      if (corner >= 0) {
        int i1 = (corner + 1) % 3, i2 = (corner + 2) % 3;
        mjtNum u1[3], u2[3];
        mju_sub3(u1, tri[i1], tri[corner]);
        mju_sub3(u2, tri[i2], tri[corner]);
        if (mju_normalize3(u1) >= mjMINVAL && mju_normalize3(u2) >= mjMINVAL) {
          w = mju_acos(mju_clip(mju_dot3(u1, u2), -1, 1));
        }
      }

      mjtNum dq[3];
      mju_sub3(dq, q, best_q);
      if (best_count > 0 && d2 >= best_d2 - eps_d2 && mju_dot3(dq, dq) <= eps_q2) {
        mji_addToScl3(best_n, fn, w);
        best_count++;
        if (d2 < best_d2) {
          best_d2 = d2;
          eps_d2 = (mjtNum)1e-6 * best_d2 + 2 * mju_sqrt(best_d2) * eps_q + eps_q2;
        }
      } else if (best_count == 0 || d2 < best_d2) {
        best_d2 = d2;
        eps_d2 = (mjtNum)1e-6 * best_d2 + 2 * mju_sqrt(best_d2) * eps_q + eps_q2;
        mju_copy3(best_q, q);
        mju_scl3(best_n, fn, w);
        best_feat = feat;
        best_count = 1;
      }
      continue;
    }

    int c0 = bvh_child[2*u+0], c1 = bvh_child[2*u+1];
    mjtNum d0 = (c0 >= 0) ? pointBoxDist2(p, bvh_aabb + 6*c0) : mjMAXVAL;
    mjtNum d1 = (c1 >= 0) ? pointBoxDist2(p, bvh_aabb + 6*c1) : mjMAXVAL;
    // push farther child first so closer child is popped first
    int far_c = (d0 <= d1) ? c1 : c0, near_c = (d0 <= d1) ? c0 : c1;
    mjtNum far_d = (d0 <= d1) ? d1 : d0, near_d = (d0 <= d1) ? d0 : d1;
    if (far_c >= 0 && far_d <= best_d2 + eps_d2 && sp < kMaxTreeStack) stk[sp++] = far_c;
    if (near_c >= 0 && near_d <= best_d2 + eps_d2 && sp < kMaxTreeStack) stk[sp++] = near_c;
  }

  if (best_count == 0 || mju_normalize3(best_n) < mjMINVAL) {
    return 0;
  }

  mjtNum diff[3];
  mju_sub3(diff, p, best_q);
  mjtNum dot = mju_dot3(diff, best_n);

  // reject open-sheet boundary overhang (single incident face with tangential offset)
  if (best_count == 1 && best_feat != 0) {
    mjtNum tang[3];
    mju_addScl3(tang, diff, best_n, -dot);
    if (mju_norm3(tang) > (mjtNum)1e-5 * r_ref) {
      return 0;
    }
  }

  mjtNum dabs = mju_sqrt(best_d2);
  *dist_out = (dot >= 0) ? dabs : -dabs;
  mju_copy3(n_out, best_n);
  return 1;
}


// depth-first deduplication + farthest-point sampling (FPS) on SdfSeed array
static int reduceSeedsFPS(const SdfSeed* in, int n_in, mjtNum r_merge,
                          int k_max, int* out_idx) {
  if (n_in <= 0 || k_max <= 0) {
    return 0;
  }
  if (n_in > kMaxSdfSeeds) n_in = kMaxSdfSeeds;

  int order[kMaxSdfSeeds], kept[kMaxSdfSeeds], nkept = 0;
  mjtNum r2 = r_merge * r_merge;

  // insertion sort indices by dist ascending (n_in <= 512, typically 10..200)
  for (int i = 0; i < n_in; i++) {
    int j = i;
    while (j > 0 && in[order[j-1]].dist > in[i].dist) {
      order[j] = order[j-1];
      j--;
    }
    order[j] = i;
  }

  for (int i = 0; i < n_in; i++) {
    int idx = order[i], merged = 0;
    for (int k = 0; k < nkept && !merged; k++) {
      mjtNum dpos[3];
      mju_sub3(dpos, in[idx].pos, in[kept[k]].pos);
      merged = (mju_dot3(dpos, dpos) <= r2 &&
                mju_dot3(in[idx].normal, in[kept[k]].normal) >= (mjtNum)0.90);
    }
    if (!merged) kept[nkept++] = idx;
  }

  if (nkept <= k_max) {
    for (int i = 0; i < nkept; i++) out_idx[i] = kept[i];
    return nkept;
  }

  // FPS starting from deepest kept contact
  mjtBool used[kMaxSdfSeeds] = {false};
  mjtNum min_d2[kMaxSdfSeeds];
  for (int i = 0; i < nkept; i++) min_d2[i] = mjMAXVAL;

  int nsel = 0, best = 0;
  while (nsel < k_max && best >= 0) {
    used[best] = true;
    out_idx[nsel++] = kept[best];
    int next = -1;
    mjtNum next_d2 = -1;
    for (int i = 1; i < nkept; i++) {
      if (used[i]) continue;
      mjtNum dpos[3];
      mju_sub3(dpos, in[kept[i]].pos, in[kept[best]].pos);
      mjtNum d2 = mju_dot3(dpos, dpos);
      if (d2 < min_d2[i]) min_d2[i] = d2;
      if (min_d2[i] > next_d2) { next_d2 = min_d2[i]; next = i; }
    }
    best = next;
  }
  return nsel;
}


// partition raw seeds in-place so active (dist < margin) seeds take FPS priority over near seeds
static int selectPolishCandidates(SdfSeed* raw, int nraw, mjtNum margin, mjtNum r_merge,
                                  int k_max, SdfSeed* cand) {
  int nraw_act = 0;
  for (int i = 0; i < nraw; i++) {
    if (raw[i].dist < margin) {
      if (i != nraw_act) {
        SdfSeed tmp = raw[nraw_act];
        raw[nraw_act] = raw[i];
        raw[i] = tmp;
      }
      nraw_act++;
    }
  }

  int ncand = 0, idx[kMaxSdfCand];
  if (nraw_act > 0) {
    int nsel = reduceSeedsFPS(raw, nraw_act, r_merge, mju_min(kMaxSdfCand, k_max + 8), idx);
    for (int i = 0; i < nsel; i++) cand[ncand++] = raw[idx[i]];
  }
  int near_budget = mju_min(12, mju_min(kMaxSdfCand - ncand, mju_max(0, k_max - ncand + 4)));
  if (nraw > nraw_act && near_budget > 0) {
    int nsel = reduceSeedsFPS(raw + nraw_act, nraw - nraw_act, r_merge, near_budget, idx);
    for (int i = 0; i < nsel; i++) cand[ncand++] = raw[nraw_act + idx[i]];
  }
  return ncand;
}


// FPS-reduce and emit SdfSeed entries into mjPreContact array (and optional flex elem array)
static int reduceAndEmit(mjPreContact* con, int* elem, const SdfSeed* seeds, int nseed,
                         mjtNum margin, mjtNum tol, mjtNum r_merge, int k_max) {
  k_max = mju_min(k_max, mjMAXCONPAIR);
  int idx[mjMAXCONPAIR];
  int nsel = reduceSeedsFPS(seeds, nseed, r_merge, k_max, idx);

  mjtNum seen[3*mjMAXCONPAIR];
  int cnt = 0;
  for (int i = 0; i < nsel && cnt < mjMAXCONPAIR; i++) {
    const SdfSeed* sc = seeds + idx[i];
    if (mju_isBad(sc->dist) || sc->dist > margin) continue;

    mjtNum norm[3], surf[3];
    mju_copy3(norm, sc->normal);
    if (!isValidVec3(norm) || mju_normalize3(norm) < mjMINVAL) continue;

    // unshifted surface point for deduplication matching contactTol contract
    mju_addScl3(surf, sc->pos, norm, (mjtNum)-0.5 * sc->dist);
    int dup = 0;
    for (int k = 0; k < cnt && !dup; k++) dup = (mju_dist3(surf, seen + 3*k) < tol);
    if (dup) continue;

    mju_copy3(seen + 3*cnt, surf);
    con[cnt].dist = sc->dist;
    mju_copy3(con[cnt].pos, sc->pos);
    mju_copy3(con[cnt].normal, norm);
    mju_zero3(con[cnt].tangent);
    if (elem) elem[cnt] = sc->elem;
    cnt++;
  }
  return cnt;
}


//------------------------------ collision functions -----------------------------------------------

// initialize an mjSDF descriptor for a single SDF geom (output storage must outlive sdf)
void mjc_initSingleSDF(mjSDF* sdf, int* instance, const mjpPlugin** plugin, mjtGeom* geomtype,
                       const mjModel* m, int g) {
  int inst = m->geom_plugin[g];
  *plugin = inst < 0 ? NULL : mjc_getSDF(m, g);
  *instance = inst < 0 ? m->geom_dataid[g] : inst;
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


// exact minimum half-width of sg's local AABB projected onto the tangent plane orthogonal to n
static mjtNum minTangentHalfWidth(const SdfGeom* sg, const mjtNum n_world[3]) {
  if (sg->type == mjGEOM_PLANE) {
    return mjMAXVAL;
  }
  mjtNum n[3];
  mji_mulMatTVec3(n, sg->mat, n_world);
  const mjtNum* h = sg->aabb + 3;
  mjtNum wmin = sg->rbound > mjMINVAL ? sg->rbound : mjMAXVAL;
  for (int k = 0; k < 3; k++) {
    int i1 = (k + 1) % 3, i2 = (k + 2) % 3;
    mjtNum len = mju_sqrt(n[i1]*n[i1] + n[i2]*n[i2]);
    if (len > (mjtNum)1e-4) {
      mjtNum w = (mju_abs(n[i2])*h[i1] + mju_abs(n[i1])*h[i2]) / len;
      wmin = mju_min(wmin, w);
    }
  }
  return wmin;
}


// unified narrowphase for SDF-SDF, primitive-SDF, and mesh-SDF pairs
static int collideSdfPair(const mjModel* m, mjData* d, mjPreContact* con,
                          int g1, int g2, mjtNum margin) {
  if (m->geom_type[g2] != mjGEOM_SDF) mjERROR("geom is not an SDF");

  SdfGeom sg1, sg2;
  initSdfGeom(&sg1, m, d, g1);
  initSdfGeom(&sg2, m, d, g2);

  // quick OBB or plane half-space overlap check in g1 frame
  BoxCull cull;
  initBoxCull(&cull, sg2.pos, sg2.mat, &sg1, mju_max(0, margin));
  if (!boxCullOverlaps(&cull, sg2.aabb)) {
    return 0;
  }

  // reset visualization state on plugin SDF if present
  if (sg2.plugin && sg2.plugin->reset) {
    sg2.plugin->reset(m, NULL, (void*)(d->plugin_data[sg2.id]), sg2.id);
  }

  mjtNum r_ref = (sg1.rbound > 0 && sg2.rbound > 0)
                     ? mju_min(sg1.rbound, sg2.rbound)
                     : mju_max(sg1.rbound, sg2.rbound);
  if (r_ref < mjMINVAL) r_ref = 1;

  int n_polish = m->opt.sdf_iterations > 0 ? mju_min(m->opt.sdf_iterations, kMaxSdfPolish) : 0;
  mjtNum tol = contactTol(sg1.rbound, sg2.rbound);
  mjtNum r_merge = mju_max(tol, (mjtNum)0.03 * r_ref);

  SdfSeed* scratch = (SdfSeed*)sdf_buffer;
  int own_stack = (scratch == NULL);
  if (own_stack) {
    mj_markStack(d);
    scratch = (SdfSeed*)mj_stackAllocByte(d, mjc_sdfBufferSize(), sizeof(mjtNum));
  }
  SdfSeed* raw = scratch;
  SdfSeed* cand = scratch + kMaxSdfSeeds;

  // reserve half the raw seed pool per side so one side cannot crowd out the other
  int half_cap = kMaxSdfSeeds / 2;
  SdfSeedBuf buf1, buf2;
  initSeedBuf(&buf1, raw, half_cap);
  seedGeomAgainstTarget(m, d, &sg1, &sg2, r_ref, margin, n_polish, 0, &buf1);
  initSeedBuf(&buf2, raw + buf1.count, half_cap);
  seedGeomAgainstTarget(m, d, &sg2, &sg1, r_ref, margin, n_polish, 1, &buf2);
  int nraw = buf1.count + buf2.count;

  int ncon = 0;
  if (nraw > 0) {
    int best_i = 0;
    for (int i = 1; i < nraw; i++) {
      if (raw[i].dist < raw[best_i].dist) best_i = i;
    }
    mjtNum w_tan = mju_min(minTangentHalfWidth(&sg1, raw[best_i].normal),
                           minTangentHalfWidth(&sg2, raw[best_i].normal));
    if (w_tan < mjMAXVAL) {
      r_merge = mju_max(tol, mju_min(r_merge, (mjtNum)0.8 * w_tan));
    }
    if (n_polish <= 0) {
      if (sg2.plugin && sg2.plugin->compute) sg2.plugin->compute(m, d, sg2.id, mjPLUGIN_SDF);
      ncon = reduceAndEmit(con, NULL, raw, nraw, margin, tol, r_merge, mjMAXCONPAIR);
    } else {
      int ncand = selectPolishCandidates(raw, nraw, margin, r_merge, mjMAXCONPAIR, cand);
      int nactive = 0;
      for (int k = 0; k < ncand; k++) {
        if (sg2.plugin && sg2.plugin->compute) sg2.plugin->compute(m, d, sg2.id, mjPLUGIN_SDF);
        SdfSeed sc = cand[k];
        polishSeed(m, d, sc.side ? &sg2 : &sg1, sc.side ? &sg1 : &sg2, sc.side,
                   r_ref, margin, n_polish, &sc);
        if (!mju_isBad(sc.dist) && sc.dist < margin) {
          cand[nactive++] = sc;
        }
      }
      if (nactive > 0) {
        ncon = reduceAndEmit(con, NULL, cand, nactive, margin, tol, r_merge, mjMAXCONPAIR);
      }
    }
  }
  if (own_stack) {
    mj_freeStack(d);
  }
  return ncon;
}


// collision between a mesh and a signed distance field
int mjc_MeshSDF(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  return collideSdfPair(m, d, con, g1, g2, margin);
}


// collision between two SDFs (or primitive g1 and SDF g2)
int mjc_SDF(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  return collideSdfPair(m, d, con, g1, g2, margin);
}


// canonical local vertex indices for triangular faces of a flex element
static const int kTetFaces[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};


// seed a single flex element (dim-2 triangle or dim-3 tet) against SDF geom sg
static int evalFlexElem(const mjModel* m, const mjData* d, const SdfGeom* sg,
                        const mjtNum* vertxpos, int f, int dim, int elem_idx,
                        mjtNum r_ref, mjtNum margin, int n_polish, SdfSeedBuf* buf) {
  if (dim == 3 && m->flex_elemlayer[m->flex_elemadr[f] + elem_idx] >= m->flex_activelayers[f]) {
    return 0;
  }

  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + elem_idx*(dim+1);
  mjtNum v[4][3], cen[4][3];
  for (int i = 0; i <= dim; i++) {
    mjtNum dp[3];
    mju_sub3(dp, vertxpos + 3*edata[i], sg->pos);
    mji_mulMatTVec3(v[i], sg->mat, dp);
  }

  // test element vertices and face centroids, keeping deepest candidate per element
  mjtNum best_d = mjMAXVAL, best_x[3] = {0, 0, 0};
  mjtNum vdist[4] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, mjMAXVAL};
  int best_fi = 0, best_vi = -1;
  for (int i = 0; i <= dim; i++) {
    mjtNum dist = sdfGeomDist(m, d, sg, v[i]);
    if (!mju_isBad(dist)) {
      vdist[i] = dist;
      if (dist < best_d) {
        best_d = dist;
        mju_copy3(best_x, v[i]);
        best_vi = i;
      }
    }
  }
  if (dim == 3 && best_vi >= 0) {
    // kTetFaces[3 - worst] is the unique face omitting vertex worst
    int worst = (best_vi == 0) ? 1 : 0;
    for (int i = 0; i < 4; i++) {
      if (i != best_vi && vdist[i] > vdist[worst]) {
        worst = i;
      }
    }
    best_fi = 3 - worst;
  }
  int nfaces = (dim == 3) ? 4 : 1;
  for (int fi = 0; fi < nfaces; fi++) {
    const int* face = kTetFaces[fi];
    for (int k = 0; k < 3; k++) cen[fi][k] = (v[face[0]][k] + v[face[1]][k] + v[face[2]][k]) / 3;
    mjtNum dist = sdfGeomDist(m, d, sg, cen[fi]);
    if (!mju_isBad(dist) && dist < best_d) {
      best_d = dist;
      mju_copy3(best_x, cen[fi]);
      best_fi = fi;
    }
  }

  mjtNum pad_tri = 0;
  if (n_polish > 0) {
    const int* face = kTetFaces[best_fi];
    mjtNum r2 = 0;
    for (int i = 0; i < 3; i++) {
      mjtNum dv[3];
      mju_sub3(dv, v[face[i]], cen[best_fi]);
      r2 = mju_max(r2, mju_dot3(dv, dv));
    }
    pad_tri = mju_min(mju_sqrt(r2), (mjtNum)0.25 * r_ref);
  }
  if (mju_isBad(best_d) || !(best_d < margin + pad_tri)) {
    return 0;
  }

  mjtNum g_sdf[3];
  sdfGeomGrad(g_sdf, m, d, sg, best_x);
  if (!isValidVec3(g_sdf) || mju_normalize3(g_sdf) < mjMINVAL) {
    return 0;
  }

  SdfSeed sc;
  setSeedContact(&sc, sg, best_x, g_sdf, best_d, 1);
  mju_copy3(sc.x_src, best_x);
  mju_zero3(sc.n_src);
  sc.h_local = pad_tri;
  sc.side = best_fi;
  sc.elem = elem_idx;
  pushSeed(buf, &sc);
  return 1;
}


// projected-gradient polish of a flex seed on its element face triangle against SDF geom sg
static void polishFlexSeed(const mjModel* m, const mjData* d, const SdfGeom* sg,
                           const mjtNum* vertxpos, int f, int dim, int n_polish,
                           mjtNum r_ref, SdfSeed* sc) {
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + sc->elem*(dim+1);
  const int* face = kTetFaces[sc->side];
  mjtNum tri[3][3], e01[3], e02[3];
  for (int i = 0; i < 3; i++) {
    mjtNum dp[3];
    mju_sub3(dp, vertxpos + 3*edata[face[i]], sg->pos);
    mju_mulMatTVec3(tri[i], sg->mat, dp);
  }
  mju_sub3(e01, tri[1], tri[0]);
  mju_sub3(e02, tri[2], tri[0]);
  mjtNum h_tri = mju_max(mju_norm3(e01), mju_norm3(e02));
  if (h_tri < mjMINVAL) {
    return;
  }

  mjtNum x[3], g[3], dist = sc->dist;
  mju_copy3(x, sc->x_src);
  for (int it = 0; it < n_polish; it++) {
    sdfGeomGrad(g, m, d, sg, x);
    mjtNum g_norm = isValidVec3(g) ? mju_norm3(g) : 0;
    if (g_norm < mjMINVAL) {
      break;
    }

    mjtNum alpha = mju_min((mjtNum)0.5 * h_tri, mju_max(mju_abs(dist), (mjtNum)0.1 * h_tri));
    int accepted = 0;
    for (int bt = 0; bt < 3 && !accepted; bt++, alpha *= (mjtNum)0.35) {
      mjtNum trial[3], proj[3];
      mju_addScl3(trial, x, g, -alpha / g_norm);
      closestPointTriangle(proj, trial, tri[0], tri[1], tri[2]);
      mjtNum dc = sdfGeomDist(m, d, sg, proj);
      if (!mju_isBad(dc) && dc < dist - kPolishImproveEps * r_ref) {
        mju_copy3(x, proj);
        dist = dc;
        accepted = 1;
      }
    }
    if (!accepted) {
      break;
    }
  }

  sdfGeomGrad(g, m, d, sg, x);
  if (isValidVec3(g) && mju_normalize3(g) >= mjMINVAL) setSeedContact(sc, sg, x, g, dist, 1);
}


// collision between an SDF geom and a dim-0, dim-2, or dim-3 flex
// TODO: add reverse SDF-to-flex BVH seeding for small SDF features poking inside coarse triangles.
int mjc_FlexSDF(const mjModel* m, mjData* d, mjPreContact* con, int* elem,
                int g, int f, mjtNum margin) {
  int dim = m->flex_dim[f];
  if (dim != 0 && dim != 2 && dim != 3) {
    return 0;
  }

  SdfGeom sg;
  initSdfGeom(&sg, m, d, g);

  const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];

  // 0D particle cloud: evaluate SDF at every particle sphere center (no mjMAXCONPAIR cap)
  if (dim == 0) {
    const int* elemdata = m->flex_elem + m->flex_elemdataadr[f];
    const int* vertbody = m->flex_vertbodyid + m->flex_vertadr[f];
    int elemnum = m->flex_elemnum[f];
    int gbody = m->geom_bodyid[g];
    mjtNum radius = m->flex_radius[f];
    mjtNum cutoff = radius + margin;
    int cnt = 0;

    for (int e = 0; e < elemnum; e++) {
      int v = elemdata[e];
      if (gbody >= 0 && gbody == vertbody[v]) {
        continue;
      }
      const mjtNum* vp = vertxpos + 3*v;

      // transform particle center to SDF local coordinates
      mjtNum dp[3], x[3];
      mju_sub3(dp, vp, sg.pos);
      mji_mulMatTVec3(x, sg.mat, dp);

      mjtNum sd = sdfGeomDist(m, d, &sg, x);
      if (sd > cutoff) {
        continue;
      }

      mjtNum grad[3];
      sdfGeomGrad(grad, m, d, &sg, x);
      mjtNum glen = mju_normalize3(grad);
      if (!(glen >= mjMINVAL)) {
        continue;
      }

      // normal points OUT of SDF (from g1=SDF to g2=flex)
      mji_mulMatVec3(con[cnt].normal, sg.mat, grad);
      con[cnt].dist = sd - radius;
      mju_addScl3(con[cnt].pos, vp, con[cnt].normal, -(radius + (mjtNum)0.5*con[cnt].dist));
      mju_zero3(con[cnt].tangent);
      elem[cnt] = e;
      cnt++;
    }
    return cnt;
  }

  const int bvhadr = m->flex_bvhadr[f];

  // estimate flex bounding radius so fine cloths on large SDFs keep an appropriate merge radius
  mjtNum flex_r = 0;
  if (bvhadr >= 0) {
    const mjtNum* root = d->bvh_aabb_dyn + 6*(bvhadr - m->nbvhstatic);
    flex_r = mju_norm3(root + 3);
  } else if (m->flex_vertnum[f] > 0) {
    mjtNum vmin[3], vmax[3];
    mju_copy3(vmin, vertxpos);
    mju_copy3(vmax, vertxpos);
    for (int i = 1; i < m->flex_vertnum[f]; i++) {
      for (int k = 0; k < 3; k++) {
        vmin[k] = mju_min(vmin[k], vertxpos[3*i+k]);
        vmax[k] = mju_max(vmax[k], vertxpos[3*i+k]);
      }
    }
    flex_r = (mjtNum)0.5 * mju_dist3(vmin, vmax);
  }

  mjtNum r_ref = (sg.rbound > mjMINVAL && flex_r > mjMINVAL)
                     ? mju_min(sg.rbound, flex_r)
                     : mju_max(sg.rbound, flex_r);
  if (r_ref < mjMINVAL) {
    r_ref = 1;
  }
  int n_polish = m->opt.sdf_iterations > 0 ? mju_min(m->opt.sdf_iterations, kMaxSdfPolish) : 0;
  mjtNum tol = contactTol(sg.rbound, flex_r);
  mjtNum r_merge = mju_max(tol, (mjtNum)0.03 * r_ref);

  SdfSeed* scratch = (SdfSeed*)sdf_buffer;
  int own_stack = (scratch == NULL);
  if (own_stack) {
    mj_markStack(d);
    scratch = (SdfSeed*)mj_stackAllocByte(d, mjc_sdfBufferSize(), sizeof(mjtNum));
  }
  SdfSeed* raw = scratch;
  SdfSeed* cand = scratch + kMaxSdfSeeds;

  SdfSeedBuf buf;
  initSeedBuf(&buf, raw, kMaxSdfSeeds);

  if (bvhadr < 0) {
    for (int e = 0; e < m->flex_elemnum[f]; e++) {
      evalFlexElem(m, d, &sg, vertxpos, f, dim, e, r_ref, margin, n_polish, &buf);
    }
  } else {
    mjtNum world_pos[3] = {0, 0, 0}, world_mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    BoxCull cull;
    initBoxCull(&cull, world_pos, world_mat, &sg, mju_max(0, margin));

    const int* elemid = m->bvh_nodeid + bvhadr;
    const mjtNum* bvh = d->bvh_aabb_dyn + 6*(bvhadr - m->nbvhstatic);
    const int* child = m->bvh_child + 2*bvhadr;
    mjtBool* bvh_active = m->vis.global.bvactive ? d->bvh_active + bvhadr : NULL;

    int stk[kMaxTreeStack], sp = 0;
    stk[sp++] = 0;
    while (sp > 0) {
      int u = stk[--sp];
      if (!boxCullOverlaps(&cull, bvh + 6*u)) continue;
      if (elemid[u] >= 0) {
        int active = evalFlexElem(m, d, &sg, vertxpos, f, dim, elemid[u],
                                  r_ref, margin, n_polish, &buf);
        if (bvh_active && active) bvh_active[u] = true;
        continue;
      }
      if (bvh_active) bvh_active[u] = true;
      int c0 = child[2*u+0], c1 = child[2*u+1];
      if (c0 >= 0 && sp < kMaxTreeStack) stk[sp++] = c0;
      if (c1 >= 0 && sp < kMaxTreeStack) stk[sp++] = c1;
    }
  }

  int ncon = 0;
  if (buf.count > 0) {
    int best_i = 0;
    for (int i = 1; i < buf.count; i++) {
      if (raw[i].dist < raw[best_i].dist) best_i = i;
    }
    mjtNum w_tan = minTangentHalfWidth(&sg, raw[best_i].normal);
    if (w_tan < mjMAXVAL) {
      r_merge = mju_max(tol, mju_min(r_merge, (mjtNum)0.8 * w_tan));
    }
    if (n_polish <= 0) {
      ncon = reduceAndEmit(con, elem, raw, buf.count, margin, tol, r_merge, mjMAXCONPAIR);
    } else {
      int ncand = selectPolishCandidates(raw, buf.count, margin, r_merge, mjMAXCONPAIR, cand);
      int nactive = 0;
      for (int k = 0; k < ncand; k++) {
        SdfSeed sc = cand[k];
        polishFlexSeed(m, d, &sg, vertxpos, f, dim, n_polish, r_ref, &sc);
        if (!mju_isBad(sc.dist) && sc.dist < margin) {
          cand[nactive++] = sc;
        }
      }
      if (nactive > 0) {
        ncon = reduceAndEmit(con, elem, cand, nactive, margin, tol, r_merge, mjMAXCONPAIR);
      }
    }
  }
  if (own_stack) {
    mj_freeStack(d);
  }
  return ncon;
}


// collision between a signed distance field and a cone: the cone, whose type comes after that of
// the SDF, is the first geom given to mjc_SDF, and the contact normals are reversed
int mjc_SDFCone(const mjModel* m, mjData* d, mjPreContact* con, int g1, int g2, mjtNum margin) {
  int ncon = mjc_SDF(m, d, con, g2, g1, margin);
  for (int i=0; i < ncon; i++) {
    mju_scl3(con[i].normal, con[i].normal, -1);
    mju_scl3(con[i].tangent, con[i].tangent, -1);
  }
  return ncon;
}
