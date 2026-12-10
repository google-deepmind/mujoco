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
//---------------------------------//

#include "engine/engine_ray.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjvisualize.h>
#include "engine/engine_collision_sdf.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_sort.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"



//---------------------------- utility functions ---------------------------------------------------

// map ray to local geom frame
static void ray_map(const mjtNum pos[3], const mjtNum mat[9],
                    const mjtNum pnt[3], const mjtNum vec[3],
                    mjtNum lpnt[3], mjtNum lvec[3]) {
  const mjtNum dif[3] = {pnt[0]-pos[0], pnt[1]-pos[1], pnt[2]-pos[2]};

  // lpnt = mat' * dif
  lpnt[0] = mat[0]*dif[0] + mat[3]*dif[1] + mat[6]*dif[2];
  lpnt[1] = mat[1]*dif[0] + mat[4]*dif[1] + mat[7]*dif[2];
  lpnt[2] = mat[2]*dif[0] + mat[5]*dif[1] + mat[8]*dif[2];

  // lvec = mat' * vec
  lvec[0] = mat[0]*vec[0] + mat[3]*vec[1] + mat[6]*vec[2];
  lvec[1] = mat[1]*vec[0] + mat[4]*vec[1] + mat[7]*vec[2];
  lvec[2] = mat[2]*vec[0] + mat[5]*vec[1] + mat[8]*vec[2];
}


// eliminate geom
static int ray_eliminate(const mjModel* m, const mjData* d, int geomid,
                         const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude) {
  // body exclusion
  if (m->geom_bodyid[geomid] == bodyexclude) {
    return 1;
  }

  // invisible geom exclusion
  if (m->geom_matid[geomid] < 0 && m->geom_rgba[4*geomid+3] == 0) {
    return 1;
  }

  // invisible material exclusion
  if (m->geom_matid[geomid] >= 0 && m->mat_rgba[4*m->geom_matid[geomid]+3] == 0) {
    return 1;
  }

  // static exclusion
  if (!flg_static && m->body_weldid[m->geom_bodyid[geomid]] == 0) {
    return 1;
  }

  // no geomgroup inclusion
  if (!geomgroup) {
    return 0;
  }

  // group inclusion/exclusion
  int groupid = mjMIN(mjNGROUP-1, mjMAX(0, m->geom_group[geomid]));

  return (geomgroup[groupid] == 0);
}


// cull geom by bounding sphere, return 1 if ray cannot improve closest hit
static int ray_cull(const mjModel* m, const mjData* d, int geomid, const mjtNum pnt[3],
                    const mjtNum dir[3], mjtNum vec_len, mjtNum dist) {
  // skip unbounded geoms and SDFs (plugin surface is not bounded by mesh AABB)
  mjtNum rbound = m->geom_rbound[geomid];
  if (rbound <= 0 || m->geom_type[geomid] == mjGEOM_SDF) {
    return 0;
  }

  // tolerance (~1e3 * machine epsilon) for rounding in projection and distance
#ifdef mjUSESINGLE
  const mjtNum bound_eps = 1e-4f;
#else
  const mjtNum bound_eps = 1e-12;
#endif
  mjtNum dif[3];
  mju_sub3(dif, d->geom_xpos+3*geomid, pnt);
  mjtNum proj = mju_dot3(dif, dir);
  mjtNum rpad = rbound + bound_eps*(mju_abs(proj) + rbound);

  // behind origin
  if (proj + rpad < 0) {
    return 1;
  }

  // beyond closest hit
  if (dist >= 0 && proj - rpad > dist*vec_len) {
    return 1;
  }

  // outside bounding sphere
  mjtNum perp[3];
  mju_addScl3(perp, dif, dir, -proj);
  return mju_dot3(perp, perp) > rpad*rpad;
}


// compute both real solutions of a*x^2 + 2*b*x + c = 0, return smallest non-negative solution if any
static mjtNum ray_quad(mjtNum a, mjtNum b, mjtNum c, mjtNum x[2]) {
  // compute determinant
  mjtNum det = b*b - a*c;

  // return if real finite solutions don't exist
  if (det < 0 || a < mjMINVAL) {
    x[0] = -1;
    x[1] = -1;
    return -1;
  }

  // compute the two solutions, x[0] <= x[1] is guaranteed
  det = mju_sqrt(det);
  x[0] = (-b-det)/a;
  x[1] = (-b+det)/a;

  // return smallest non-negative solution
  if (x[0] >= 0) {
    return x[0];
  } else if (x[1] >= 0) {
    return x[1];
  }

  // both solutions are negative
  return -1;
}


// intersect ray with triangle (internal inline core used by mju_rayTriangle and callers in TU)
static inline mjtNum ray_triangle(mjtNum v[][3], const mjtNum lpnt[3], const mjtNum lvec[3],
                                  const mjtNum b0[3], const mjtNum b1[3], mjtNum normal[3]) {
  // clear normal if given
  if (normal) mju_zero3(normal);

  // dif = v[i] - lpnt
  mjtNum dif[3][3];
  for (int i=0; i < 3; i++) {
    for (int j=0; j < 3; j++) {
      dif[i][j] = v[i][j] - lpnt[j];
    }
  }

  // project difference vectors in normal plane
  mjtNum planar[3][2];
  for (int i=0; i < 3; i++) {
    planar[i][0] = mju_dot3(b0, dif[i]);
    planar[i][1] = mju_dot3(b1, dif[i]);
  }

  // reject if on the same side of any coordinate axis
  if ((planar[0][0] > 0 && planar[1][0] > 0 && planar[2][0] > 0) ||
      (planar[0][0] < 0 && planar[1][0] < 0 && planar[2][0] < 0) ||
      (planar[0][1] > 0 && planar[1][1] > 0 && planar[2][1] > 0) ||
      (planar[0][1] < 0 && planar[1][1] < 0 && planar[2][1] < 0)) {
    return -1;
  }

  // determine if origin is inside planar projection of triangle
  // A = (p0-p2, p1-p2), b = -p2, solve A*t = b
  mjtNum A[4] = {planar[0][0]-planar[2][0], planar[1][0]-planar[2][0],
                 planar[0][1]-planar[2][1], planar[1][1]-planar[2][1]};
  mjtNum b[2] = {-planar[2][0], -planar[2][1]};
  mjtNum det = A[0]*A[3] - A[1]*A[2];
  if (mju_abs(det) < mjMINVAL) {
    return -1;
  }
  mjtNum t0 = ( A[3]*b[0] - A[1]*b[1]) / det;
  mjtNum t1 = (-A[2]*b[0] + A[0]*b[1]) / det;

  // check if outside
  if (t0 < 0 || t1 < 0|| t0+t1 > 1) {
    return -1;
  }

  // intersect ray with plane of triangle
  mju_sub3(dif[0], v[0], v[2]);       // v0-v2
  mju_sub3(dif[1], v[1], v[2]);       // v1-v2
  mju_sub3(dif[2], lpnt, v[2]);       // lp-v2
  mjtNum nrm[3];
  mju_cross(nrm, dif[0], dif[1]);     // normal to triangle plane
  mjtNum denom = mju_dot3(lvec, nrm);
  if (mju_abs(denom) < mjMINVAL) {
    return -1;
  }

  // compute distance
  mjtNum x = -mju_dot3(dif[2], nrm) / denom;
  if (x < 0) {
    return -1;
  }

  // compute normal if given
  if (normal) {
    mju_normalize3(nrm);
    mju_copy3(normal, nrm);
  }

  return x;
}


// intersect ray with triangle
mjtNum mju_rayTriangle(mjtNum v[][3], const mjtNum lpnt[3], const mjtNum lvec[3],
                       const mjtNum b0[3], const mjtNum b1[3], mjtNum normal[3]) {
  return ray_triangle(v, lpnt, lvec, b0, b1, normal);
}


//---------------------------- geom-specific intersection functions --------------------------------

// plane
static mjtNum ray_plane(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                        const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // clear normal if given
  if (normal) mju_zero3(normal);

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // z-vec not pointing towards front face: reject
  if (lvec[2] > -mjMINVAL) {
    return -1;
  }

  // intersection with plane
  const mjtNum x = -lpnt[2]/lvec[2];
  if (x < 0) {
    return -1;
  }
  mjtNum p0 = lpnt[0] + x*lvec[0];
  mjtNum p1 = lpnt[1] + x*lvec[1];

  // accept only within rendered rectangle
  if ((size[0] <= 0 || mju_abs(p0) <= size[0]) &&
      (size[1] <= 0 || mju_abs(p1) <= size[1])) {
    if (normal) {
      normal[0] = mat[2];
      normal[1] = mat[5];
      normal[2] = mat[8];
    }
    return x;
  } else {
    return -1;
  }
}


// sphere
static mjtNum ray_sphere(const mjtNum pos[3], const mjtNum mat[9], mjtNum dist_sqr,
                         const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // (x*vec+pnt-pos)'*(x*vec+pnt-pos) = size[0]*size[0]
  mjtNum dif[3] = {pnt[0]-pos[0], pnt[1]-pos[1], pnt[2]-pos[2]};
  mjtNum a = vec[0]*vec[0] + vec[1]*vec[1] + vec[2]*vec[2];
  mjtNum b = vec[0]*dif[0] + vec[1]*dif[1] + vec[2]*dif[2];
  mjtNum c = dif[0]*dif[0] + dif[1]*dif[1] + dif[2]*dif[2] - dist_sqr;

  // solve a*x^2 + 2*b*x + c = 0
  mjtNum xx[2];
  mjtNum x = ray_quad(a, b, c, xx);

  // compute normal if required
  if (normal) {
    if (x < 0) {
      mju_zero3(normal);
    } else {
      // normal at surface intersection s (global frame)
      mjtNum s[3];
      mju_addScl3(s, pnt, vec, x);
      mju_sub3(normal, s, pos);
      mju_normalize3(normal);
    }
  }

  return x;
}


// capsule
static mjtNum ray_capsule(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                          const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // bounding sphere test
  mjtNum ssz = size[0] + size[1];
  if (ray_sphere(pos, NULL, ssz * ssz, pnt, vec, NULL) < 0) {
    if (normal) mju_zero3(normal);
    return -1;
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // init solution
  mjtNum x = -1, sol, xx[2];
  int type;  // -1: bottom, 0: cylinder, 1: top

  // cylinder round side: (x*lvec+lpnt)'*(x*lvec+lpnt) = size[0]*size[0]
  mjtNum a = lvec[0]*lvec[0] + lvec[1]*lvec[1];
  mjtNum b = lvec[0]*lpnt[0] + lvec[1]*lpnt[1];
  mjtNum c = lpnt[0]*lpnt[0] + lpnt[1]*lpnt[1] - size[0]*size[0];

  // solve a*x^2 + 2*b*x + c = 0
  sol = ray_quad(a, b, c, xx);

  // make sure round solution is between flat sides
  if (sol >= 0 && mju_abs(lpnt[2]+sol*lvec[2]) <= size[1]) {
    if (x < 0 || sol < x) {
      x = sol;
      type = 0;
    }
  }

  // top cap
  mjtNum ldif[3] = {lpnt[0], lpnt[1], lpnt[2]-size[1]};
  a = lvec[0]*lvec[0] + lvec[1]*lvec[1] + lvec[2]*lvec[2];
  b = lvec[0]*ldif[0] + lvec[1]*ldif[1] + lvec[2]*ldif[2];
  c = ldif[0]*ldif[0] + ldif[1]*ldif[1] + ldif[2]*ldif[2] - size[0]*size[0];
  ray_quad(a, b, c, xx);

  // accept only top half of sphere
  for (int i=0; i < 2; i++) {
    if (xx[i] >= 0 && lpnt[2]+xx[i]*lvec[2] >= size[1]) {
      if (x < 0 || xx[i] < x) {
        x = xx[i];
        type = 1;
      }
    }
  }

  // bottom cap
  ldif[2] = lpnt[2]+size[1];
  b = lvec[0]*ldif[0] + lvec[1]*ldif[1] + lvec[2]*ldif[2];
  c = ldif[0]*ldif[0] + ldif[1]*ldif[1] + ldif[2]*ldif[2] - size[0]*size[0];
  ray_quad(a, b, c, xx);

  // accept only bottom half of sphere
  for (int i=0; i < 2; i++) {
    if (xx[i] >= 0 && lpnt[2]+xx[i]*lvec[2] <= -size[1]) {
      if (x < 0 || xx[i] < x) {
        x = xx[i];
        type = -1;
      }
    }
  }

  // compute normal if required
  if (normal) {
    if (x < 0) {
      mju_zero3(normal);
    } else {
      normal[0] = lpnt[0] + lvec[0] * x;
      normal[1] = lpnt[1] + lvec[1] * x;
      normal[2] = (type == 0) ? 0 : lpnt[2] + lvec[2] * x - size[1] * type;

      // normalize, rotate into global frame
      mju_normalize3(normal);
      mju_mulMatVec3(normal, mat, normal);
    }
  }

  return x;
}


// ellipsoid
static mjtNum ray_ellipsoid(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                            const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // invert size^2
  mjtNum s[3] = {1/(size[0]*size[0]), 1/(size[1]*size[1]), 1/(size[2]*size[2])};

  // (x*lvec+lpnt)' * diag(1./size^2) * (x*lvec+lpnt) = 1
  mjtNum a = s[0]*lvec[0]*lvec[0] + s[1]*lvec[1]*lvec[1] + s[2]*lvec[2]*lvec[2];
  mjtNum b = s[0]*lvec[0]*lpnt[0] + s[1]*lvec[1]*lpnt[1] + s[2]*lvec[2]*lpnt[2];
  mjtNum c = s[0]*lpnt[0]*lpnt[0] + s[1]*lpnt[1]*lpnt[1] + s[2]*lpnt[2]*lpnt[2] - 1;

  // solve a*x^2 + 2*b*x + c = 0
  mjtNum xx[2];
  mjtNum x = ray_quad(a, b, c, xx);

  // compute normal if required
  if (normal) {
    if (x < 0) {
      mju_zero3(normal);
    } else {
      // surface intersection (local frame)
      mjtNum l[3];
      mju_addScl3(l, lpnt, lvec, x);

      // gradient of ellipsoid function
      normal[0] = s[0] * l[0];
      normal[1] = s[1] * l[1];
      normal[2] = s[2] * l[2];

      // normalize, rotate into global frame
      mju_normalize3(normal);
      mju_mulMatVec3(normal, mat, normal);
    }
  }

  return x;
}


// cone or conical frustum: radius size[0] at -z, size[2] at +z
static mjtNum ray_cone(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                       const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  mjtNum radius[2] = {size[0], size[2]};  // radius at bottom, top
  mjtNum rmax = mju_max(radius[0], radius[1]);

  // bounding sphere test
  mjtNum ssz = rmax*rmax + size[1]*size[1];
  if (ray_sphere(pos, NULL, ssz, pnt, vec, NULL) < 0) {
    if (normal) mju_zero3(normal);
    return -1;
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // init solution
  mjtNum x = -1, sol;
  int type = 0;  // -1: bottom, 0: round, 1: top

  // flat sides
  if (mju_abs(lvec[2]) > mjMINVAL) {
    for (int side=-1; side <= 1; side+=2) {
      // solution of: lpnt[2] + x*lvec[2] = side*height_size
      sol = (side*size[1]-lpnt[2])/lvec[2];

      // process if non-negative
      if (sol >= 0) {
        // intersection with horizontal face
        mjtNum p0 = lpnt[0] + sol*lvec[0];
        mjtNum p1 = lpnt[1] + sol*lvec[1];

        // accept within radius of this side
        mjtNum r = radius[(side+1)/2];
        if (p0*p0 + p1*p1 <= r*r) {
          if (x < 0 || sol < x) {
            x = sol;
            type = side;
          }
        }
      }
    }
  }

  // round side: radius r(z) = ra + rb*z, x^2 + y^2 = r(z)^2
  mjtNum ra = 0.5*(radius[1] + radius[0]);
  mjtNum rb = 0.5*(radius[1] - radius[0]) / size[1];
  mjtNum r0 = ra + rb*lpnt[2];
  mjtNum a = lvec[0]*lvec[0] + lvec[1]*lvec[1] - rb*rb*lvec[2]*lvec[2];
  mjtNum b = lvec[0]*lpnt[0] + lvec[1]*lpnt[1] - rb*lvec[2]*r0;
  mjtNum c = lpnt[0]*lpnt[0] + lpnt[1]*lpnt[1] - r0*r0;

  // solve a*x^2 + 2*b*x + c = 0, a can be negative or zero
  mjtNum xx[2] = {-1, -1};
  if (mju_abs(a) < mjMINVAL) {
    if (mju_abs(b) > mjMINVAL) {
      xx[0] = -c / (2*b);
    }
  } else {
    mjtNum det = b*b - a*c;
    if (det >= 0) {
      det = mju_sqrt(det);
      xx[0] = (-b-det)/a;
      xx[1] = (-b+det)/a;
    }
  }

  // accept solutions between flat sides, on the nappe of the cone with non-negative radius
  for (int i=0; i < 2; i++) {
    mjtNum z = lpnt[2] + xx[i]*lvec[2];
    if (xx[i] >= 0 && mju_abs(z) <= size[1] && ra + rb*z >= 0) {
      if (x < 0 || xx[i] < x) {
        x = xx[i];
        type = 0;
      }
    }
  }

  // compute normal if required
  if (normal) {
    if (x < 0) {
      mju_zero3(normal);
    } else {
      // round side: gradient of x^2 + y^2 - r(z)^2
      if (type == 0) {
        mjtNum z = lpnt[2] + lvec[2] * x;
        normal[0] = lpnt[0] + lvec[0] * x;
        normal[1] = lpnt[1] + lvec[1] * x;
        normal[2] = -rb * (ra + rb*z);
        mju_normalize3(normal);
      }

      // flat sides
      else {
        normal[0] = 0;
        normal[1] = 0;
        normal[2] = type;
      }

      // rotate into global frame
      mju_mulMatVec3(normal, mat, normal);
    }
  }

  return x;
}


// cylinder
static mjtNum ray_cylinder(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                           const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // bounding sphere test
  mjtNum ssz = size[0]*size[0] + size[1]*size[1];
  if (ray_sphere(pos, NULL, ssz, pnt, vec, NULL) < 0) {
    if (normal) mju_zero3(normal);
    return -1;
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // init solution
  mjtNum x = -1, sol;
  int type = 0;  // -1: bottom, 0: round, 1: top

  // flat sides
  int side;
  if (mju_abs(lvec[2]) > mjMINVAL) {
    for (side=-1; side <= 1; side+=2) {
      // solution of: lpnt[2] + x*lvec[2] = side*height_size
      sol = (side*size[1]-lpnt[2])/lvec[2];

      // process if non-negative
      if (sol >= 0) {
        // intersection with horizontal face
        mjtNum p0 = lpnt[0] + sol*lvec[0];
        mjtNum p1 = lpnt[1] + sol*lvec[1];

        // accept within radius
        if (p0*p0 + p1*p1 <= size[0]*size[0]) {
          if (x < 0 || sol < x) {
            x = sol;
            type = side;
          }
        }
      }
    }
  }

  // round side: (x*lvec+lpnt)'*(x*lvec+lpnt) = size[0]*size[0]
  mjtNum a = lvec[0]*lvec[0] + lvec[1]*lvec[1];
  mjtNum b = lvec[0]*lpnt[0] + lvec[1]*lpnt[1];
  mjtNum c = lpnt[0]*lpnt[0] + lpnt[1]*lpnt[1] - size[0]*size[0];

  // solve a*x^2 + 2*b*x + c = 0
  mjtNum xx[2];
  sol = ray_quad(a, b, c, xx);

  // make sure round solution is between flat sides
  if (sol >= 0 && mju_abs(lpnt[2]+sol*lvec[2]) <= size[1]) {
    if (x < 0 || sol < x) {
      x = sol;
      type = 0;
    }
  }

  // compute normal if required
  if (normal) {
    if (x < 0) {
      mju_zero3(normal);
    } else {
      // round side
      if (type == 0) {
        // normal at surface intersection (local frame)
        normal[0] = lpnt[0] + lvec[0] * x;
        normal[1] = lpnt[1] + lvec[1] * x;
        normal[2] = 0;
        mju_normalize3(normal);
      }

      // flat sides
      else {
        normal[0] = 0;
        normal[1] = 0;
        normal[2] = type;
      }

      // rotate into global frame
      mju_mulMatVec3(normal, mat, normal);
    }
  }

  return x;
}


// box
static mjtNum ray_box(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                      const mjtNum pnt[3], const mjtNum vec[3], mjtNum all[6], mjtNum normal[3]) {
  // clear outputs
  if (all) all[0] = all[1] = all[2] = all[3] = all[4] = all[5] = -1;
  if (normal) mju_zero3(normal);

  // bounding sphere test
  mjtNum ssz = size[0]*size[0] + size[1]*size[1] + size[2]*size[2];
  if (ray_sphere(pos, NULL, ssz, pnt, vec, NULL) < 0) {
    return -1;
  }

  // faces
  const int iface[3][2] = {
    {1, 2},
    {0, 2},
    {0, 1}
  };

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);

  // init solution
  mjtNum x = -1, sol;
  int face_side, face_axis = -1;

  // loop over axes with non-zero vec
  for (int i=0; i < 3; i++) {
    if (mju_abs(lvec[i]) > mjMINVAL) {
      for (int side=-1; side <= 1; side+=2) {
        // solution of: lpnt[i] + x*lvec[i] = side*size[i]
        sol = (side*size[i]-lpnt[i])/lvec[i];

        // process if non-negative
        if (sol >= 0) {
          // intersection with face
          mjtNum p0 = lpnt[iface[i][0]] + sol*lvec[iface[i][0]];
          mjtNum p1 = lpnt[iface[i][1]] + sol*lvec[iface[i][1]];

          // accept within rectangle
          if (mju_abs(p0) <= size[iface[i][0]] &&
              mju_abs(p1) <= size[iface[i][1]]) {
            // update
            if (x < 0 || sol < x) {
              x = sol;
              face_axis = i;
              face_side = side;
            }

            // save in all
            if (all) {
              all[2*i+(side+1)/2] = sol;
            }
          }
        }
      }
    }
  }

  // compute normal if required
  if (normal && x >= 0) {
    mjtNum n_local[3] = {0, 0, 0};
    n_local[face_axis] = face_side;
    mju_mulMatVec3(normal, mat, n_local);
  }

  return x;
}


// ray/hfield invariants shared across cell traversal in mj_rayHfield
typedef struct {
  const float* data;
  int ncol;
  const mjtNum* size;
  mjtNum d[2];
  mjtNum inv_d[2];
  const mjtNum* lpnt;
  const mjtNum* lvec;
  const mjtNum* b0;
  const mjtNum* b1;
  mjtNum pad;
} mjRayHfield;


// intersect ray with both triangles of hfield cell (r, c), updating x and normal_local
static inline void ray_hfieldCell(const mjRayHfield* hf, int r, int c,
                                  mjtNum zmin, mjtNum zmax,
                                  mjtNum* x, mjtNum* normal_local) {
  int ncol = hf->ncol;
  const float* data = hf->data;
  const mjtNum* size = hf->size;
  float f00 = data[r*ncol+c];
  float f01 = data[r*ncol+c+1];
  float f10 = data[(r+1)*ncol+c];
  float f11 = data[(r+1)*ncol+c+1];

  // quick vertical reject against cell elevation range
  float fmin = f00 < f01 ? f00 : f01;
  float fmax = f00 > f01 ? f00 : f01;
  if (f10 < fmin) fmin = f10;
  if (f10 > fmax) fmax = f10;
  if (f11 < fmin) fmin = f11;
  if (f11 > fmax) fmax = f11;
  if (zmin > (mjtNum)fmax*size[2] || zmax < (mjtNum)fmin*size[2]) {
    return;
  }

  mjtNum x0 = hf->d[0]*c - size[0];
  mjtNum x1 = hf->d[0]*(c+1) - size[0];
  mjtNum y0 = hf->d[1]*r - size[1];
  mjtNum y1 = hf->d[1]*(r+1) - size[1];
  mjtNum z00 = f00*size[2];
  mjtNum z01 = f01*size[2];
  mjtNum z10 = f10*size[2];
  mjtNum z11 = f11*size[2];
  mjtNum normal_tri[3];
  mjtNum* p_norm = normal_local ? normal_tri : NULL;

  // first triangle: swap v1 and v2 for consistent CCW winding (normals point up)
  mjtNum va[3][3] = {
    {x0, y0, z00},
    {x1, y0, z01},
    {x1, y1, z11}
  };
  mjtNum sol = ray_triangle(va, hf->lpnt, hf->lvec, hf->b0, hf->b1, p_norm);
  if (sol >= 0 && (*x < 0 || sol < *x)) {
    *x = sol;
    if (normal_local) mju_copy3(normal_local, normal_tri);
  }

  // second triangle
  mjtNum vb[3][3] = {
    {x0, y0, z00},
    {x1, y1, z11},
    {x0, y1, z10}
  };
  sol = ray_triangle(vb, hf->lpnt, hf->lvec, hf->b0, hf->b1, p_norm);
  if (sol >= 0 && (*x < 0 || sol < *x)) {
    *x = sol;
    if (normal_local) mju_copy3(normal_local, normal_tri);
  }
}


// clamp floor(u) to [lo, hi] without float-to-int overflow or NaN UB
static inline int ray_clampFloor(mjtNum u, int lo, int hi) {
  if (!(u > lo)) {
    return lo;
  }
  if (u >= hi) {
    return hi;
  }
  return (int)mju_floor(u);
}


// walk heightfield cells along major axis (0 = column/x, 1 = row/y) with early exit
static inline void ray_hfieldSweep(const mjRayHfield* hf, int major,
                                   const int lo[2], const int hi[2],
                                   mjtNum t_start, mjtNum t_bound,
                                   mjtNum* x, mjtNum* normal_local) {
  int minor = 1 - major;
  mjtNum dmaj = hf->d[major];
  mjtNum smaj = hf->size[major];
  mjtNum smin = hf->size[minor];
  mjtNum inv_lmaj = 1 / hf->lvec[major];
  mjtNum pad = hf->pad;
  int step = hf->lvec[major] > 0 ? 1 : -1;
  int i_start = step > 0 ? lo[major] : hi[major];
  int i_end = step > 0 ? hi[major] : lo[major];
  int cell[2];

  for (int k=i_start; ; k += step) {
    mjtNum p_lo = step > 0 ? dmaj*k - smaj - pad : dmaj*(k+1) - smaj + pad;
    mjtNum p_hi = step > 0 ? dmaj*(k+1) - smaj + pad : dmaj*k - smaj - pad;
    mjtNum t_lo = (p_lo - hf->lpnt[major])*inv_lmaj;
    mjtNum t_hi = (p_hi - hf->lpnt[major])*inv_lmaj;
    if (t_lo < t_start) t_lo = t_start;
    if (t_hi > t_bound) t_hi = t_bound;

    // cells are ordered along the ray: stop once past best hit or side wall
    if (t_lo > t_bound || (*x >= 0 && t_lo > *x)) {
      break;
    }

    if (t_lo <= t_hi) {
      mjtNum ua = hf->lpnt[minor] + t_lo*hf->lvec[minor];
      mjtNum ub = hf->lpnt[minor] + t_hi*hf->lvec[minor];
      int j_lo = ray_clampFloor((mjMIN(ua, ub) - pad + smin)*hf->inv_d[minor],
                                lo[minor], hi[minor]);
      int j_hi = ray_clampFloor((mjMAX(ua, ub) + pad + smin)*hf->inv_d[minor],
                                lo[minor], hi[minor]);
      mjtNum za = hf->lpnt[2] + t_lo*hf->lvec[2];
      mjtNum zb = hf->lpnt[2] + t_hi*hf->lvec[2];
      mjtNum zmin = mjMIN(za, zb) - pad;
      mjtNum zmax = mjMAX(za, zb) + pad;
      cell[major] = k;
      for (int j=j_lo; j <= j_hi; j++) {
        cell[minor] = j;
        ray_hfieldCell(hf, cell[1], cell[0], zmin, zmax, x, normal_local);
      }
    }

    if (k == i_end) {
      break;
    }
  }
}


// compute ray slab entry/exit [t_lo, t_hi] against axis-aligned box [lo, hi] in local frame
static inline int ray_slabRange(const mjtNum lpnt[3], const mjtNum lvec[3],
                                const mjtNum lo[3], const mjtNum hi[3],
                                mjtNum* t_lo, mjtNum* t_hi) {
  mjtNum tmin = 0, tmax = INFINITY;
  for (int i=0; i < 3; i++) {
    if (lvec[i] == 0) {
      if (lpnt[i] < lo[i] || lpnt[i] > hi[i]) {
        return 0;
      }
      continue;
    }
    mjtNum t1 = (lo[i] - lpnt[i]) / lvec[i];
    mjtNum t2 = (hi[i] - lpnt[i]) / lvec[i];
    if (t1 > t2) {
      mjtNum tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tmin) tmin = t1;
    if (t2 < tmax) tmax = t2;
  }
  if (!isfinite(tmax) || tmin > tmax) {
    return 0;
  }
  *t_lo = tmin;
  *t_hi = tmax;
  return 1;
}


// intersect ray with hfield, compute normal if given
mjtNum mj_rayHfield(const mjModel* m, const mjData* d, int geomid,
                    const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  // clear normal if given
  if (normal) mju_zero3(normal);

  // check geom type
  if (m->geom_type[geomid] != mjGEOM_HFIELD) {
    mjERROR("geom with hfield type expected");
  }

  // hfield id and dimensions
  int hid = m->geom_dataid[geomid];
  int nrow = m->hfield_nrow[hid];
  int ncol = m->hfield_ncol[hid];
  const mjtNum* size = m->hfield_size + 4*hid;
  const float* data = m->hfield_data + m->hfield_adr[hid];

  const mjtNum* xmat = d->geom_xmat + 9*geomid;
  const mjtNum* xpos = d->geom_xpos + 3*geomid;

  // compute size and pos of base box
  mjtNum base_size[3] = {size[0], size[1], size[3]*(mjtNum)0.5};
  mjtNum base_pos[3] = {
    xpos[0] - xmat[2]*base_size[2],
    xpos[1] - xmat[5]*base_size[2],
    xpos[2] - xmat[8]*base_size[2]
  };

  // compute size and pos of top box
  mjtNum top_size[3] = {size[0], size[1], size[2]*(mjtNum)0.5};
  mjtNum top_pos[3] = {
    xpos[0] + xmat[2]*top_size[2],
    xpos[1] + xmat[5]*top_size[2],
    xpos[2] + xmat[8]*top_size[2]
  };

  // check top box: fall back to base box alone if no intersection or degenerate dimensions
  mjtNum all[6];
  mjtNum top_intersect = ray_box(top_pos, xmat, top_size, pnt, vec, all, NULL);
  if (top_intersect < 0 || nrow < 2 || ncol < 2) {
    return ray_box(base_pos, xmat, base_size, pnt, vec, NULL, normal);
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(xpos, xmat, pnt, vec, lpnt, lvec);

  // find ray segment intersecting top box using slab bounds
  const mjtNum box_lo[3] = {-size[0], -size[1], 0};
  const mjtNum box_hi[3] = {size[0], size[1], size[2]};
  mjtNum tmin = 0, tmax = 0;
  if (!ray_slabRange(lpnt, lvec, box_lo, box_hi, &tmin, &tmax)) {
    tmin = top_intersect;
    tmax = top_intersect;
    for (int i=0; i < 6; i++) {
      if (all[i] > tmax) tmax = all[i];
    }
    if (mju_abs(lpnt[0]) <= size[0] && mju_abs(lpnt[1]) <= size[1] &&
        lpnt[2] >= 0 && lpnt[2] <= size[2]) {
      tmin = 0;
    }
  }

  // coordinate tolerance to keep cell bounds and vertical rejection watertight
#ifdef mjUSESINGLE
  const mjtNum eps = 1e-4f;
#else
  const mjtNum eps = 1e-11;
#endif
  mjtNum scale = mju_abs(lpnt[0]) + mju_abs(lpnt[1]) + mju_abs(lpnt[2]) +
                 tmax*(mju_abs(lvec[0]) + mju_abs(lvec[1]) + mju_abs(lvec[2])) +
                 size[0] + size[1] + size[2];
  mjtNum pad = eps*scale;

  // widen segment for triangles right on z=0 or z=size[2]
  const mjtNum pad_lo[3] = {-size[0] - pad, -size[1] - pad, -pad};
  const mjtNum pad_hi[3] = {size[0] + pad, size[1] + pad, size[2] + pad};
  mjtNum t_start = tmin, t_end = tmax;
  ray_slabRange(lpnt, lvec, pad_lo, pad_hi, &t_start, &t_end);

  // defer base box check if ray starts strictly above base (z > pad)
  mjtNum x = -1;
  mjtNum normal_base[3];
  mjtNum normal_local[3] = {0, 0, 0};
  int base_checked = 0;
  if (lpnt[2] <= pad) {
    base_checked = 1;
    x = ray_box(base_pos, xmat, base_size, pnt, vec, NULL, normal ? normal_base : NULL);
    if (normal && x >= 0) {
      mju_mulMatTVec3(normal_local, xmat, normal_base);
    }
  }

  // cell spacing
  int nc = ncol - 1;
  int nr = nrow - 1;
  mjtNum dx = (2*size[0]) / nc;
  mjtNum dy = (2*size[1]) / nr;
  mjtNum inv_dx = 1 / dx;
  mjtNum inv_dy = 1 / dy;

  // check viable sides of top box first to tighten early-exit distance bound
  mjtNum x_side = -1;
  int side_id = -1;
  for (int i=0; i < 4; i++) {
    if (all[i] >= 0 && (x < 0 || all[i] < x) && (x_side < 0 || all[i] < x_side)) {
      // normalized height of intersection point
      mjtNum z = (lpnt[2] + all[i]*lvec[2]) / size[2];

      // rectangle points
      mjtNum y, y0, z0, z1;

      // side normal to x-axis
      if (i < 2) {
        y = (lpnt[1] + all[i]*lvec[1] + size[1]) / dy;
        y0 = mjMAX(0, mjMIN(nrow-2, mju_floor(y)));
        z0 = (mjtNum)data[mju_round(y0+0)*ncol + (i == 1 ? ncol-1 : 0)];
        z1 = (mjtNum)data[mju_round(y0+1)*ncol + (i == 1 ? ncol-1 : 0)];
      }

      // side normal to y-axis
      else {
        y = (lpnt[0] + all[i]*lvec[0] + size[0]) / dx;
        y0 = mjMAX(0, mjMIN(ncol-2, mju_floor(y)));
        z0 = (mjtNum)data[mju_round(y0+0) + (i == 3 ? (nrow-1)*ncol : 0)];
        z1 = (mjtNum)data[mju_round(y0+1) + (i == 3 ? (nrow-1)*ncol : 0)];
      }

      // check if point is below line segment
      if (z < z0*(y0+1-y) + z1*(y-y0)) {
        x_side = all[i];
        side_id = i;
      }
    }
  }

  // clamp traversal stop at closest known base/side hit
  mjtNum t_bound = t_end;
  if (x >= 0 && x < t_bound) t_bound = x;
  if (x_side >= 0 && x_side < t_bound) t_bound = x_side;

  // walk heightfield cells intersected by [t_start, t_bound]
  if (t_start <= t_bound) {
    // construct basis vectors of normal plane
    mjtNum b0[3] = {1, 1, 1}, b1[3];
    if (mju_abs(lvec[0]) >= mju_abs(lvec[1]) &&
        mju_abs(lvec[0]) >= mju_abs(lvec[2])) {
      b0[0] = 0;
    } else if (mju_abs(lvec[1]) >= mju_abs(lvec[2])) {
      b0[1] = 0;
    } else {
      b0[2] = 0;
    }
    mju_addScl3(b1, b0, lvec, -mju_dot3(lvec, b0)/mju_dot3(lvec, lvec));
    mju_normalize3(b1);
    mju_cross(b0, b1, lvec);
    mju_normalize3(b0);

    mjtNum px0 = lpnt[0] + t_start*lvec[0];
    mjtNum px1 = lpnt[0] + t_bound*lvec[0];
    mjtNum py0 = lpnt[1] + t_start*lvec[1];
    mjtNum py1 = lpnt[1] + t_bound*lvec[1];
    int cmin = ray_clampFloor((mjMIN(px0, px1) - pad + size[0])*inv_dx, 0, nc-1);
    int cmax = ray_clampFloor((mjMAX(px0, px1) + pad + size[0])*inv_dx, 0, nc-1);
    int rmin = ray_clampFloor((mjMIN(py0, py1) - pad + size[1])*inv_dy, 0, nr-1);
    int rmax = ray_clampFloor((mjMAX(py0, py1) + pad + size[1])*inv_dy, 0, nr-1);

    mjRayHfield hf = {data, ncol, size, {dx, dy}, {inv_dx, inv_dy}, lpnt, lvec, b0, b1, pad};
    int lo[2] = {cmin, rmin};
    int hi[2] = {cmax, rmax};
    mjtNum* p_norm = normal ? normal_local : NULL;
    mjtNum adx = mju_abs(lvec[0])*inv_dx;
    mjtNum ady = mju_abs(lvec[1])*inv_dy;
    int multi_cell = (cmax - cmin > 1 || rmax - rmin > 1) && (lvec[0] != 0 || lvec[1] != 0);

    // walk along major horizontal axis when span exceeds 2x2; otherwise check all cells directly
    if (multi_cell && adx >= ady && isfinite(1 / lvec[0])) {
      ray_hfieldSweep(&hf, 0, lo, hi, t_start, t_bound, &x, p_norm);
    } else if (multi_cell && lvec[1] != 0 && isfinite(1 / lvec[1])) {
      ray_hfieldSweep(&hf, 1, lo, hi, t_start, t_bound, &x, p_norm);
    } else {
      mjtNum za = lpnt[2] + t_start*lvec[2];
      mjtNum zb = lpnt[2] + t_bound*lvec[2];
      mjtNum zmin = mjMIN(za, zb) - pad;
      mjtNum zmax = mjMAX(za, zb) + pad;
      for (int r=rmin; r <= rmax; r++) {
        for (int c=cmin; c <= cmax; c++) {
          ray_hfieldCell(&hf, r, c, zmin, zmax, &x, p_norm);
        }
      }
    }
  }

  // check deferred base box only if a downward ray can hit it before or at x
  if (!base_checked && lvec[2] < 0 && (x < 0 || lpnt[2] + x*lvec[2] <= pad)) {
    mjtNum x_base = ray_box(base_pos, xmat, base_size, pnt, vec,
                            NULL, normal ? normal_base : NULL);
    if (x_base >= 0 && (x < 0 || x_base <= x)) {
      x = x_base;
      if (normal) mju_mulMatTVec3(normal_local, xmat, normal_base);
    }
  }

  // accept closest side-wall hit if closer than base box and surface triangles
  if (x_side >= 0 && (x < 0 || x_side < x)) {
    x = x_side;
    if (normal) {
      mju_zero3(normal_local);
      if (side_id == 0) normal_local[0] = -1;
      else if (side_id == 1) normal_local[0] = 1;
      else if (side_id == 2) normal_local[1] = -1;
      else if (side_id == 3) normal_local[1] = 1;
    }
  }

  // rotate normal to global frame
  if (normal && x >= 0) {
    mju_mulMatVec3(normal, xmat, normal_local);
  }

  return x;
}


// ray vs local axis-aligned bounding box with precomputed inverse direction and entry distance;
// src_near/src_far may be offset by +/-pad around src to conservatively widen boxes in position
// space; returns 1 if ray intersects box within [0, tmax] and writes entry distance to tmin_out
static inline int raySlabDist(const mjtNum aabb[6], const mjtNum src_near[3],
                              const mjtNum src_far[3], const mjtNum invdir[3],
                              const int neg[3], mjtNum tmax, mjtNum* tmin_out) {
  mjtNum tmin = 0;

  // test each slab; neg[d] selects the near/far face without a compare-swap and avoids NaN
  // propagation from 0 * INF when a ray grazes a box face parallel to a coordinate axis
  for (int d=0; d < 3; d++) {
    mjtNum bmin = aabb[d] - aabb[3+d];
    mjtNum bmax = aabb[d] + aabb[3+d];
    mjtNum tlo = ((neg[d] ? bmax : bmin) - src_near[d]) * invdir[d];
    mjtNum thi = ((neg[d] ? bmin : bmax) - src_far[d]) * invdir[d];
    tmin = tlo > tmin ? tlo : tmin;
    tmax = thi < tmax ? thi : tmax;
  }

  *tmin_out = tmin;
  return tmin <= tmax && tmin < INFINITY;
}


// ray vs axis-aligned bounding box using slab method
// see Ericson, Real-time Collision Detection section 5.3.3.
int mju_raySlab(const mjtNum aabb[6], const mjtNum xpos[3],
                const mjtNum xmat[9], const mjtNum pnt[3], const mjtNum vec[3]) {
  // compute ray in local coordinates
  mjtNum src[3], dir[3];
  ray_map(xpos, xmat, pnt, vec, src, dir);

  // check intersections
  mjtNum invdir[3] = {1 / dir[0], 1 / dir[1], 1 / dir[2]};
  int neg[3] = {invdir[0] < 0, invdir[1] < 0, invdir[2] < 0};
  mjtNum tmin;
  return raySlabDist(aabb, src, src, invdir, neg, INFINITY, &tmin);
}


// ray vs tree intersection, mesh meshid posed at (pos, mat)
static mjtNum ray_meshTree(const mjModel* m, const mjData* d, int meshid, const mjtNum pos[3],
                           const mjtNum mat[9], const mjtNum pnt[3], const mjtNum vec[3],
                           mjtNum normal[3]) {
  // clear normal if given
  if (normal) mju_zero3(normal);

  const int bvhadr = m->mesh_bvhadr[meshid];
  if (bvhadr < 0) {
    return -1;
  }

  // slab pruning tolerances: widen BVH faces in position space before dividing by lvec so
  // float-narrowed mesh_vert (mjCMesh::Compile), AABB c +/- h rounding, and lpnt subtraction error
  // cannot amplify via 1 / |lvec[d]|; slab_pad absorbs residual t rounding
#ifdef mjUSESINGLE
  const mjtNum slab_pad = 1.0f + 1e-4f;
  const mjtNum aabb_eps = 4.0f*FLT_EPSILON;
  const mjtNum src_eps  = 4.0f*FLT_EPSILON;
#else
  const mjtNum slab_pad = 1.0 + 1e-11;
  const mjtNum aabb_eps = 4.0*(mjtNum)FLT_EPSILON;
  const mjtNum src_eps  = 4.0*DBL_EPSILON;
#endif

  int mark_active = m->vis.global.bvactive;
  const int* faceid = m->bvh_nodeid + bvhadr;
  const mjtNum* bvh = m->bvh_aabb + 6*bvhadr;
  const int* child = m->bvh_child + 2*bvhadr;

  // map to local frame, precompute inverse direction and outward-padded slab origins:
  // shifting near/far origin by +/-pad[d] widens every node box outward in position space using
  // root bounds (every BVH node lies within root) with zero extra arithmetic per node
  mjtNum lpnt[3], lvec[3];
  ray_map(pos, mat, pnt, vec, lpnt, lvec);
  mjtNum invdir[3] = {1 / lvec[0], 1 / lvec[1], 1 / lvec[2]};
  int neg[3] = {invdir[0] < 0, invdir[1] < 0, invdir[2] < 0};
  mjtNum src_near[3], src_far[3];
  for (int k=0; k < 3; k++) {
    mjtNum pad = aabb_eps*(mju_abs(bvh[k]) + bvh[3+k]) + src_eps*mju_abs(lpnt[k]);
    pad += (mjtNum)FLT_MIN;
    src_near[k] = neg[k] ? lpnt[k] - pad : lpnt[k] + pad;
    src_far[k]  = neg[k] ? lpnt[k] + pad : lpnt[k] - pad;
  }

  // test root bounding box before constructing normal-plane basis
  mjtNum max_t = INFINITY;
  mjtNum node_tmin = 0;
  if (!raySlabDist(bvh, src_near, src_far, invdir, neg, max_t, &node_tmin)) {
    return -1;
  }

  // reject zero, underflowing, overflowing/infinite, or NaN ray inputs before basis setup
  mjtNum lvec2 = mju_dot3(lvec, lvec);
  if (!(lvec2 >= mjMINVAL*mjMINVAL && lvec2 < INFINITY) ||
      !isfinite(lpnt[0]) || !isfinite(lpnt[1]) || !isfinite(lpnt[2])) {
    return -1;
  }

  // construct basis vectors of normal plane
  mjtNum b0[3] = {1, 1, 1}, b1[3];
  if (mju_abs(lvec[0]) >= mju_abs(lvec[1]) && mju_abs(lvec[0]) >= mju_abs(lvec[2])) {
    b0[0] = 0;
  } else if (mju_abs(lvec[1]) >= mju_abs(lvec[2])) {
    b0[1] = 0;
  } else {
    b0[2] = 0;
  }
  mju_addScl3(b1, b0, lvec, -mju_dot3(lvec, b0)/lvec2);
  mju_normalize3(b1);
  mju_cross(b0, b1, lvec);
  mju_normalize3(b0);

  // init traversal stack (deferred nodes paired with entry distance for lazy pruning)
  int stack_node[mjMAXTREEDEPTH];
  mjtNum stack_tmin[mjMAXTREEDEPTH];
  int nstack = 0;
  int node = 0;

  // init solution
  mjtNum x = -1;
  mjtNum normal_local[3];
  const int faceadr = m->mesh_faceadr[meshid];
  const int vertadr = m->mesh_vertadr[meshid];

  while (1) {
    if (node_tmin <= max_t) {
      // node is a leaf
      if (faceid[node] != -1) {
        int face = faceid[node] + faceadr;

        // get float vertices
        const float* vf[3];
        vf[0] = m->mesh_vert + 3*(m->mesh_face[3*face+0] + vertadr);
        vf[1] = m->mesh_vert + 3*(m->mesh_face[3*face+1] + vertadr);
        vf[2] = m->mesh_vert + 3*(m->mesh_face[3*face+2] + vertadr);

        // convert to mjtNum
        mjtNum v[3][3];
        for (int i=0; i < 3; i++) {
          for (int j=0; j < 3; j++) {
            v[i][j] = (mjtNum)vf[i][j];
          }
        }

        // solve
        mjtNum sol = mju_rayTriangle(v, lpnt, lvec, b0, b1, normal ? normal_local : NULL);

        // update closest hit and tighten slab prune bound
        if (sol >= 0 && (x < 0 || sol < x)) {
          x = sol;
          max_t = x*slab_pad + mjMINVAL;
          if (normal) mju_copy3(normal, normal_local);
          if (mark_active) d->bvh_active[node + bvhadr] = true;
        }
      } else {
        // used for rendering
        if (mark_active) {
          d->bvh_active[node + bvhadr] = true;
        }

        // test both children, push far child and descend into near child first
        int c0 = child[2*node+0];
        int c1 = child[2*node+1];
        mjtNum t0 = 0, t1 = 0;
        int h0 = c0 != -1 && raySlabDist(bvh+6*c0, src_near, src_far, invdir, neg, max_t, &t0);
        int h1 = c1 != -1 && raySlabDist(bvh+6*c1, src_near, src_far, invdir, neg, max_t, &t1);
        if (h0 && h1) {
          if (nstack >= mjMAXTREEDEPTH) {
            mjERROR("BVH stack depth exceeded in mesh %d.", meshid);
          }
          if (t0 <= t1) {
            stack_node[nstack] = c1;
            stack_tmin[nstack] = t1;
            nstack++;
            node = c0;
            node_tmin = t0;
          } else {
            stack_node[nstack] = c0;
            stack_tmin[nstack] = t0;
            nstack++;
            node = c1;
            node_tmin = t1;
          }
          continue;
        } else if (h0) {
          node = c0;
          node_tmin = t0;
          continue;
        } else if (h1) {
          node = c1;
          node_tmin = t1;
          continue;
        }
      }
    }

    // pop next candidate
    if (nstack == 0) {
      break;
    }
    nstack--;
    node = stack_node[nstack];
    node_tmin = stack_tmin[nstack];
  }

  // rotate normal to global frame
  if (normal && x >= 0) {
    mju_mulMatVec3(normal, mat, normal);
  }

  return x;
}


// ray vs tree intersection
mjtNum mju_rayTree(const mjModel* m, const mjData* d, int id, const mjtNum pnt[3],
                   const mjtNum vec[3], mjtNum normal[3]) {
  const int meshid = m->geom_dataid[id];
  if (meshid == -1) {
    mjERROR("mesh id of geom %d is -1", id);  // SHOULD NOT OCCUR
  }
  return ray_meshTree(m, d, meshid, d->geom_xpos+3*id, d->geom_xmat+9*id, pnt, vec, normal);
}


// intersect ray with mesh site, compute normal if given
mjtNum mj_raySiteMesh(const mjModel* m, const mjData* d, int siteid, const mjtNum pnt[3],
                      const mjtNum vec[3], mjtNum normal[3]) {
  const int meshid = m->site_dataid[siteid];
  if (m->site_type[siteid] != mjGEOM_MESH || meshid == -1) {
    mjERROR("site %d is not a mesh site", siteid);
  }

  // compose site frame with canonical mesh frame
  mjtNum pos[3], mat[9], meshmat[9];
  mju_quat2Mat(meshmat, m->mesh_quat+4*meshid);
  mju_mulMatMat3(mat, d->site_xmat+9*siteid, meshmat);
  mju_mulMatVec3(pos, d->site_xmat+9*siteid, m->mesh_pos+3*meshid);
  mju_addTo3(pos, d->site_xpos+3*siteid);

  return ray_meshTree(m, d, meshid, pos, mat, pnt, vec, normal);
}


// intersect ray with signed distance field, compute normal if given
static mjtNum mj_raySdf(const mjModel* m, const mjData* d, int g,
                        const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]) {
  if (normal) mju_zero3(normal);

  mjtNum distance_total = 0;
  mjtNum p[3];
  mjtNum kMinDist = 1e-7;

  // exclude using bounding box
  if (ray_box(d->geom_xpos+3*g, d->geom_xmat+9*g, m->geom_size+3*g, pnt, vec, NULL, NULL) < 0) {
    return -1;
  }

  // get sdf plugin
  int instance = m->geom_plugin[g];
  const mjpPlugin* sdf_ptr = instance == -1 ? NULL : mjc_getSDF(m, g);
  instance = instance == -1 ? m->geom_dataid[g] : instance;
  mjtGeom geomtype = mjGEOM_SDF;

  // construct sdf struct
  mjSDF sdf;
  sdf.id = &instance;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.plugin = &sdf_ptr;
  sdf.geomtype = &geomtype;

  // reset counter
  if (sdf_ptr) {
    sdf_ptr->reset(m, NULL, (void*)(d->plugin_data[instance]), instance);
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  ray_map(d->geom_xpos + 3*g, d->geom_xmat + 9*g, pnt, vec, lpnt, lvec);

  // unit direction
  mjtNum norm = mju_normalize3(lvec);
  if (norm < mjMINVAL) {
    if (sdf_ptr) {
      sdf_ptr->reset(m, NULL, (void*)(d->plugin_data[instance]), instance);
    }
    return -1;
  }

  // ray marching, see e.g. https://en.wikipedia.org/wiki/Ray_marching
  for (int i=0; i < 40; i++) {
    mju_addScl3(p, lpnt, lvec, distance_total);
    mjtNum distance = mju_abs(mjc_distance(m, d, &sdf, p));
    distance_total += distance;
    if (mju_abs(distance) < kMinDist) {
      if (normal) {
        mju_addScl3(p, lpnt, lvec, distance_total);
        mjc_gradient(m, d, &sdf, normal, p);
        mju_normalize3(normal);
        mju_mulMatVec3(normal, d->geom_xmat + 9*g, normal);
      }
      return distance_total / norm;
    }
    if (distance > 1e6) {
      // no intersection
      break;
    }
  }

  // reset counter
  if (sdf_ptr) {
    sdf_ptr->reset(m, NULL, (void*)(d->plugin_data[instance]), instance);
  }

  return -1;
}

// intersect ray with mesh, compute normal if given
mjtNum mj_rayMesh(const mjModel* m, const mjData* d, int id, const mjtNum pnt[3],
                  const mjtNum vec[3], mjtNum normal[3]) {
  // check geom type
  if (m->geom_type[id] != mjGEOM_MESH) {
    mjERROR("geom with mesh type expected");
  }

  return mju_rayTree(m, d, id, pnt, vec, normal);
}


// intersect ray with primitive geom, no meshes or hfields, compute normal if given
mjtNum mju_rayGeom(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                   const mjtNum pnt[3], const mjtNum vec[3], int geomtype,
                   mjtNum normal[3]) {
  switch ((mjtGeom) geomtype) {
  case mjGEOM_PLANE:
    return ray_plane(pos, mat, size, pnt, vec, normal);

  case mjGEOM_SPHERE:
    return ray_sphere(pos, mat, size[0] * size[0], pnt, vec, normal);

  case mjGEOM_CAPSULE:
    return ray_capsule(pos, mat, size, pnt, vec, normal);

  case mjGEOM_ELLIPSOID:
    return ray_ellipsoid(pos, mat, size, pnt, vec, normal);

  case mjGEOM_CYLINDER:
    return ray_cylinder(pos, mat, size, pnt, vec, normal);

  case mjGEOM_CONE:
    return ray_cone(pos, mat, size, pnt, vec, normal);

  case mjGEOM_BOX:
    return ray_box(pos, mat, size, pnt, vec, NULL, normal);

  default:
    mjERROR("unexpected geom type %d", geomtype);
    return -1;
  }
}


// intersect ray with flex, return nearest vertex id, compute normal if given
mjtNum mj_rayFlex(const mjModel* m, const mjData* d, int flex_layer,
                  mjtBool flg_vert, mjtBool flg_edge, mjtBool flg_face,
                  mjtBool flg_skin, int flexid, const mjtNum pnt[3],
                  const mjtNum vec[3], int vertid[1], mjtNum normal[3]) {
  int dim = m->flex_dim[flexid];

  // clear normal and vertid if given
  if (normal) mju_zero3(normal);
  if (vertid) *vertid = -1;

  // compute bounding box
  mjtNum box[3][2] = {{0, 0}, {0, 0}, {0, 0}};
  mjtNum* vert = d->flexvert_xpos + 3*m->flex_vertadr[flexid];
  for (int i=0; i < m->flex_vertnum[flexid]; i++) {
    for (int j=0; j < 3; j++) {
      // update minimum along side j
      if (box[j][0] > vert[3*i+j] || i == 0) {
        box[j][0] = vert[3*i+j];
      }

      // update maximum along side j
      if (box[j][1] < vert[3*i+j] || i == 0) {
        box[j][1] = vert[3*i+j];
      }
    }
  }

  // adjust box for radius
  mjtNum radius = m->flex_radius[flexid];
  for (int j=0; j < 3; j++) {
    box[j][0] -= radius;
    box[j][1] += radius;
  }

  // construct box geom
  mjtNum pos[3], size[3], mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (int j=0; j < 3; j++) {
    pos[j] = 0.5*(box[j][0]+box[j][1]);
    size[j] = 0.5*(box[j][1]-box[j][0]);
  }

  // apply bounding-box filter
  if (ray_box(pos, mat, size, pnt, vec, NULL, NULL) < 0) {
    return -1;
  }

  // construct basis vectors of normal plane
  mjtNum b0[3] = {1, 1, 1}, b1[3];
  if (mju_abs(vec[0]) >= mju_abs(vec[1]) && mju_abs(vec[0]) >= mju_abs(vec[2])) {
    b0[0] = 0;
  } else if (mju_abs(vec[1]) >= mju_abs(vec[2])) {
    b0[1] = 0;
  } else {
    b0[2] = 0;
  }
  mju_addScl3(b1, b0, vec, -mju_dot3(vec, b0)/mju_dot3(vec, vec));
  mju_normalize3(b1);
  mju_cross(b0, b1, vec);
  mju_normalize3(b0);

  // init solution
  mjtNum x = -1;
  mjtNum normal_local[3];

  // check edges if rendered, or if skin
  if ((flg_edge || (dim > 1 && flg_skin)) && m->flex_edgenum[flexid] > 0) {
    int edge_end = m->flex_edgeadr[flexid]+m->flex_edgenum[flexid];
    for (int e=m->flex_edgeadr[flexid]; e < edge_end; e++) {
      // get vertices for this edge
      mjtNum* v1 = d->flexvert_xpos + 3*(m->flex_vertadr[flexid]+m->flex_edge[2*e]);
      mjtNum* v2 = d->flexvert_xpos + 3*(m->flex_vertadr[flexid]+m->flex_edge[2*e+1]);

      // construct capsule geom
      mju_add3(pos, v1, v2);
      mju_scl3(pos, pos, 0.5);
      mjtNum dif[3] = {v2[0]-v1[0], v2[1]-v1[1], v2[2]-v1[2]};
      size[0] = radius;
      size[1] = 0.5*mju_normalize3(dif);
      mjtNum quat[4];
      mju_quatZ2Vec(quat, dif);
      mju_quat2Mat(mat, quat);

      // intersect ray with capsule
      mjtNum sol = mju_rayGeom(pos, mat, size, pnt, vec, mjGEOM_CAPSULE,
                               normal ? normal_local : NULL);

      // update
      if (sol >= 0 && (x < 0 || sol < x)) {
        x = sol;
        if (normal) mju_copy3(normal, normal_local);

        // construct intersection point
        mjtNum intersect[3];
        mju_addScl3(intersect, pnt, vec, sol);

        // find nearest vertex
        if (vertid) {
          if (mju_dist3(v1, intersect) < mju_dist3(v2, intersect)) {
            *vertid = m->flex_edge[2*e];
          } else {
            *vertid = m->flex_edge[2*e+1];
          }
        }
      }
    }
  }

  // check vertices if rendered (and edges not checked)
  else if (flg_vert && !(dim > 1 && flg_skin)) {
    for (int v=0; v < m->flex_vertnum[flexid]; v++) {
      // get vertex
      mjtNum* vpos = d->flexvert_xpos + 3*(m->flex_vertadr[flexid] + v);

      // construct sphere geom
      size[0] = radius;

      // intersect ray with sphere
      mjtNum sol = mju_rayGeom(vpos, NULL, size, pnt, vec, mjGEOM_SPHERE,
                               normal ? normal_local : NULL);

      // update
      if (sol >= 0 && (x < 0 || sol < x)) {
        x = sol;
        if (normal) mju_copy3(normal, normal_local);
        if (vertid) *vertid = v;
      }
    }
  }

  // check faces if rendered
  if (dim > 1 && (flg_face || flg_skin)) {
    for (int e=0; e < m->flex_elemnum[flexid]; e++) {
      // skip if 3D element is not visible
      int elayer = m->flex_elemlayer[m->flex_elemadr[flexid]+e];
      if (dim == 3 && ((flg_skin && elayer > 0) || (!flg_skin && elayer != flex_layer))) {
        continue;
      }

      // get element data
      const int* edata = m->flex_elem + m->flex_elemdataadr[flexid] + e*(dim+1);
      mjtNum* v1 = d->flexvert_xpos + 3*(m->flex_vertadr[flexid] + edata[0]);
      mjtNum* v2 = d->flexvert_xpos + 3*(m->flex_vertadr[flexid] + edata[1]);
      mjtNum* v3 = d->flexvert_xpos + 3*(m->flex_vertadr[flexid] + edata[2]);
      mjtNum* v4 = dim == 2 ? NULL : d->flexvert_xpos + 3*(m->flex_vertadr[flexid] + edata[3]);
      mjtNum* vptr[4][3] = {{v1, v2, v3}, {v1, v2, v4}, {v1, v3, v4}, {v2, v3, v4}};
      int vid[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};

      // process triangles of this element
      for (int i = 0; i < (dim == 2 ? 1 : 4); i++) {
        // copy vertices into triangle representation
        mjtNum v[3][3];
        for (int j=0; j < 3; j++)
          mju_copy3(v[j], vptr[i][j]);

        // intersect ray with triangle
        mjtNum sol = mju_rayTriangle(v, pnt, vec, b0, b1, normal ? normal_local : NULL);

        // update
        if (sol >= 0 && (x < 0 || sol < x)) {
          x = sol;
          if (normal) mju_copy3(normal, normal_local);

          // construct intersection point
          mjtNum intersect[3];
          mju_addScl3(intersect, pnt, vec, sol);

          // find nearest vertex
          mjtNum dist[3] = {
            mju_dist3(v[0], intersect),
            mju_dist3(v[1], intersect),
            mju_dist3(v[2], intersect)
          };
          if (vertid) {
            if (dist[0] <= dist[1] && dist[0] <= dist[2]) {
              *vertid = edata[vid[i][0]];
            } else if (dist[1] <= dist[2]){
              *vertid = edata[vid[i][1]];
            } else {
              *vertid = edata[vid[i][2]];
            }
          }
        }
      }
    }
  }

  return x;
}

// intersect ray with skin, return nearest vertex id
mjtNum mju_raySkin(int nface, int nvert, const int* face, const float* vert,
                   const mjtNum pnt[3], const mjtNum vec[3], int vertid[1]) {
  // clear vertid if given
  if (vertid) *vertid = -1;

  // compute bounding box
  mjtNum box[3][2] = {{0, 0}, {0, 0}, {0, 0}};
  for (int i=0; i < nvert; i++) {
    for (int j=0; j < 3; j++) {
      // update minimum along side j
      if (box[j][0] > vert[3*i+j] || i == 0) {
        box[j][0] = vert[3*i+j];
      }

      // update maximum along side j
      if (box[j][1] < vert[3*i+j] || i == 0) {
        box[j][1] = vert[3*i+j];
      }
    }
  }

  // construct box geom
  mjtNum pos[3], size[3], mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (int j=0; j < 3; j++) {
    pos[j] = 0.5*(box[j][0]+box[j][1]);
    size[j] = 0.5*(box[j][1]-box[j][0]);
  }

  // apply bounding-box filter
  if (ray_box(pos, mat, size, pnt, vec, NULL, NULL) < 0) {
    return -1;
  }

  // construct basis vectors of normal plane
  mjtNum b0[3] = {1, 1, 1}, b1[3];
  if (mju_abs(vec[0]) >= mju_abs(vec[1]) && mju_abs(vec[0]) >= mju_abs(vec[2])) {
    b0[0] = 0;
  } else if (mju_abs(vec[1]) >= mju_abs(vec[2])) {
    b0[1] = 0;
  } else {
    b0[2] = 0;
  }
  mju_addScl3(b1, b0, vec, -mju_dot3(vec, b0)/mju_dot3(vec, vec));
  mju_normalize3(b1);
  mju_cross(b0, b1, vec);
  mju_normalize3(b0);

  // init solution
  mjtNum x = -1;

  // process all faces
  for (int i=0; i < nface; i++) {
    // get float vertices
    const float* vf[3];
    vf[0] = vert + 3*(face[3*i]);
    vf[1] = vert + 3*(face[3*i+1]);
    vf[2] = vert + 3*(face[3*i+2]);

    // convert to mjtNum
    mjtNum v[3][3];
    for (int j=0; j < 3; j++) {
      for (int k=0; k < 3; k++) {
        v[j][k] = (mjtNum)vf[j][k];
      }
    }

    // solve
    mjtNum sol = mju_rayTriangle(v, pnt, vec, b0, b1, NULL);

    // update
    if (sol >= 0 && (x < 0 || sol < x)) {
      x = sol;

      // construct intersection point
      mjtNum intersect[3];
      mju_addScl3(intersect, pnt, vec, sol);

      // find nearest vertex
      mjtNum dist = mju_dist3(intersect, v[0]);
      if (vertid) *vertid = face[3*i];
      for (int j=1; j < 3; j++) {
        mjtNum newdist = mju_dist3(intersect, v[j]);
        if (newdist < dist) {
          dist = newdist;
          if (vertid) *vertid = face[3*i+j];
        }
      }
    }
  }

  return x;
}


//---------------------------- main entry point ----------------------------------------------------

// intersect ray (pnt+x*vec, x>=0) with visible geoms, except geoms on bodyexclude
//  return geomid and distance (x) to nearest surface, or -1 if no intersection
//  geomgroup, flg_static are as in mjvOption; geomgroup==NULL skips group exclusion
mjtNum mj_ray(const mjModel* m, const mjData* d, const mjtNum pnt[3], const mjtNum vec[3],
              const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude,
              int geomid[1], mjtNum normal[3]) {
  int ngeom = m->ngeom;
  mjtNum dist, newdist;
  mjtNum normal_local[3];
  mjtNum* p_normal = normal ? normal_local : NULL;

  // check vector length
  mjtNum vec_len = mju_norm3(vec);
  if (vec_len < mjMINVAL) {
    mjERROR("vector length is too small");
  }

  // normalize ray direction
  mjtNum dir[3];
  mju_scl3(dir, vec, 1/vec_len);

  // clear result
  dist = -1;
  if (geomid) *geomid = -1;
  if (normal) mju_zero3(normal);

  // loop over geoms not eliminated by mask and bodyexclude
  for (int i=0; i < ngeom; i++) {
    if (!ray_eliminate(m, d, i, geomgroup, flg_static, bodyexclude)) {
      // cull by bounding sphere
      if (ray_cull(m, d, i, pnt, dir, vec_len, dist)) {
        continue;
      }

      int type = m->geom_type[i];
      if (type == mjGEOM_MESH) {
        newdist = mj_rayMesh(m, d, i, pnt, vec, p_normal);
      } else if (type == mjGEOM_HFIELD) {
        newdist = mj_rayHfield(m, d, i, pnt, vec, p_normal);
      } else if (type == mjGEOM_SDF) {
        newdist = mj_raySdf(m, d, i, pnt, vec, p_normal);
      } else {
        newdist = mju_rayGeom(d->geom_xpos+3*i, d->geom_xmat+9*i,
                                    m->geom_size+3*i, pnt, vec, type, p_normal);
      }

      // update if closer intersection found
      if (newdist >= 0 && (newdist < dist || dist < 0)) {
        dist = newdist;
        if (geomid) *geomid = i;
        if (normal) mju_copy3(normal, normal_local);
      }
    }
  }

  return dist;
}


// entry for sorting bounded geoms front-to-back from ray source
typedef struct {
  mjtNum dmin;
  mjtNum clen;
  mjtNum rpad;
  int gid;
} raySortEntry;


// compare bounded geoms by minimum distance to ray origin (tie-break by geom id)
static inline int raySortCmp(const raySortEntry* a, const raySortEntry* b, void* context) {
  (void)context;
  if (a->dmin < b->dmin) {
    return -1;
  }
  if (a->dmin > b->dmin) {
    return 1;
  }
  return a->gid - b->gid;
}
mjSORT(rayGeomSort, raySortEntry, raySortCmp);


// intersect geom g with ray (pnt, rvec) and update closest hit if closer (tie-break by geom id)
static inline void ray_updateGeom(const mjModel* m, const mjData* d, int g,
                                  const mjtNum pnt[3], const mjtNum rvec[3], mjtNum len_pad,
                                  mjtNum* rd, mjtNum* best_w, int* best_gid, mjtNum* n_out) {
  mjtNum normal_local[3];
  mjtNum* p_normal = n_out ? normal_local : NULL;
  int type = m->geom_type[g];
  mjtNum newdist;
  if (type == mjGEOM_MESH) {
    newdist = mj_rayMesh(m, d, g, pnt, rvec, p_normal);
  } else if (type == mjGEOM_HFIELD) {
    newdist = mj_rayHfield(m, d, g, pnt, rvec, p_normal);
  } else if (type == mjGEOM_SDF) {
    newdist = mj_raySdf(m, d, g, pnt, rvec, p_normal);
  } else {
    newdist = mju_rayGeom(d->geom_xpos+3*g, d->geom_xmat+9*g,
                          m->geom_size+3*g, pnt, rvec, type, p_normal);
  }
  if (newdist >= 0 && (*rd < 0 || newdist < *rd || (newdist == *rd && g < *best_gid))) {
    *rd = newdist;
    *best_gid = g;
    *best_w = newdist*len_pad;
    if (n_out) mju_copy3(n_out, normal_local);
  }
}


// performs multiple ray intersections, compute normals if given
void mj_multiRay(const mjModel* m, mjData* d, const mjtNum pnt[3], const mjtNum* vec,
                 const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude,
                 int* geomid, mjtNum* dist, mjtNum* normal, int nray, mjtNum cutoff) {
  if (nray <= 0) {
    return;
  }

  const int ngeom = m->ngeom;
  if (ngeom == 0) {
    for (int i=0; i < nray; i++) {
      dist[i] = -1;
      if (geomid) geomid[i] = -1;
      if (normal) mju_zero3(normal+3*i);
    }
    return;
  }

  // tolerance (~1e3 * machine epsilon) for rounding in projection, cone threshold, and distance
#ifdef mjUSESINGLE
  const mjtNum bound_eps = 1e-4f;
#else
  const mjtNum bound_eps = 1e-12;
#endif

  mj_markStack(d);

  // collect visible unbounded geoms and visible bounded geoms within cutoff
  int* unb_gid = mjSTACKALLOC(d, ngeom, int);
  raySortEntry* order = mjSTACKALLOC(d, ngeom, raySortEntry);
  int nunb = 0;
  int nbnd = 0;

  for (int g=0; g < ngeom; g++) {
    if (ray_eliminate(m, d, g, geomgroup, flg_static, bodyexclude)) {
      continue;
    }
    mjtNum rbound = m->geom_rbound[g];
    if (rbound <= 0 || m->geom_type[g] == mjGEOM_SDF) {
      unb_gid[nunb++] = g;
      continue;
    }

    // drop bounded geom whose bounding sphere lies strictly beyond cutoff
    const mjtNum* gpos = d->geom_xpos + 3*g;
    mjtNum dx = gpos[0] - pnt[0];
    mjtNum dy = gpos[1] - pnt[1];
    mjtNum dz = gpos[2] - pnt[2];
    mjtNum clen = mju_sqrt(dx*dx + dy*dy + dz*dz);
    if (clen > cutoff + rbound) {
      continue;
    }

    mjtNum rpad = rbound + bound_eps*(clen + rbound);
    order[nbnd].dmin = clen > rpad ? clen - rpad : 0;
    order[nbnd].clen = clen;
    order[nbnd].rpad = rpad;
    order[nbnd].gid = g;
    nbnd++;
  }

  // sort bounded geoms front-to-back so near hits prune far blocks early;
  // use a nested stack frame so tmp is reclaimed before allocating SoA arrays
  int sorted = (nbnd > 1 && nray >= 4);
  if (sorted) {
    mj_markStack(d);
    raySortEntry* tmp = mjSTACKALLOC(d, nbnd, raySortEntry);
    rayGeomSort(order, tmp, nbnd, NULL);
    mj_freeStack(d);
  }

  // pack bounded geoms into 4-wide SoA cone-cull arrays relative to pnt
  int nbnd4 = (nbnd + 3) & ~3;
  int nblk = nbnd4 / 4;
  mjtNum* cx = NULL;
  mjtNum* cy = NULL;
  mjtNum* cz = NULL;
  mjtNum* thresh = NULL;
  mjtNum* rpad_arr = NULL;
  mjtNum* blk_dmin = NULL;
  int* bnd_gid = NULL;
  if (nbnd > 0) {
    cx = mjSTACKALLOC(d, nbnd4, mjtNum);
    cy = mjSTACKALLOC(d, nbnd4, mjtNum);
    cz = mjSTACKALLOC(d, nbnd4, mjtNum);
    thresh = mjSTACKALLOC(d, nbnd4, mjtNum);
    rpad_arr = mjSTACKALLOC(d, nbnd4, mjtNum);
    bnd_gid = mjSTACKALLOC(d, nbnd4, int);

    for (int k=0; k < nbnd; k++) {
      int g = order[k].gid;
      const mjtNum* gpos = d->geom_xpos + 3*g;
      mjtNum clen = order[k].clen;
      mjtNum rpad = order[k].rpad;
      cx[k] = gpos[0] - pnt[0];
      cy[k] = gpos[1] - pnt[1];
      cz[k] = gpos[2] - pnt[2];
      rpad_arr[k] = rpad;
      bnd_gid[k] = g;

      // unit ray hits sphere (c, rpad) iff dot(dir, c) >= sqrt(clen^2 - rpad^2)
      if (clen > rpad) {
        mjtNum ratio = rpad / clen;
        thresh[k] = clen*mju_sqrt((1 - ratio)*(1 + ratio)) - bound_eps*clen;
      } else {
        thresh[k] = -INFINITY;
      }
    }

    // pad tail lanes with impossible threshold so SIMD loop needs no tail branch
    for (int k=nbnd; k < nbnd4; k++) {
      cx[k] = 0;
      cy[k] = 0;
      cz[k] = 0;
      thresh[k] = INFINITY;
      rpad_arr[k] = 0;
      bnd_gid[k] = -1;
    }

    if (sorted) {
      blk_dmin = mjSTACKALLOC(d, nblk, mjtNum);
      for (int b=0; b < nblk; b++) {
        blk_dmin[b] = order[4*b].dmin;
      }
    }
  }

  // loop over rays
  for (int i=0; i < nray; i++) {
    const mjtNum* rvec = vec + 3*i;
    mjtNum vec_len = mju_norm3(rvec);
    if (!(vec_len >= mjMINVAL)) {
      dist[i] = -1;
      if (geomid) geomid[i] = -1;
      if (normal) mju_zero3(normal+3*i);
      continue;
    }

    mjtNum rd = -1;
    mjtNum best_w = INFINITY;
    mjtNum len_pad = vec_len*(1 + bound_eps);
    int best_gid = -1;
    mjtNum* n_out = normal ? normal + 3*i : NULL;
    if (n_out) mju_zero3(n_out);

    // unbounded geoms (planes and SDFs) first to establish a distance bound
    for (int k=0; k < nunb; k++) {
      ray_updateGeom(m, d, unb_gid[k], pnt, rvec, len_pad, &rd, &best_w, &best_gid, n_out);
    }

    // unit direction splatted for 4-wide bounding-cone dot products
    mjtNum inv_len = 1 / vec_len;
    mjtNum4 dx4 = v4_splat(rvec[0]*inv_len);
    mjtNum4 dy4 = v4_splat(rvec[1]*inv_len);
    mjtNum4 dz4 = v4_splat(rvec[2]*inv_len);

    // scalar equivalent per geom k:
    //   proj = dir[0]*cx[k] + dir[1]*cy[k] + dir[2]*cz[k];
    //   if (proj >= thresh[k] && proj - rpad[k] <= best_w) dispatch(bnd_gid[k]);
    for (int b=0; b < nblk; b++) {
      if (sorted && best_w < blk_dmin[b]) {
        break;
      }
      int k = 4*b;
      mjtNum4 proj = v4_add(v4_add(v4_mul(dx4, v4_load(cx+k)),
                                   v4_mul(dy4, v4_load(cy+k))),
                            v4_mul(dz4, v4_load(cz+k)));
      int mask = v4_movemask(v4_cmpge(proj, v4_load(thresh+k)));
      if (!mask) {
        continue;
      }
      mjtNum p4[4];
      v4_store(p4, proj);
      for (int j=0; j < 4; j++) {
        if (!(mask & (1 << j))) {
          continue;
        }
        int idx = k + j;
        if (p4[j] - rpad_arr[idx] <= best_w) {
          ray_updateGeom(m, d, bnd_gid[idx], pnt, rvec, len_pad, &rd, &best_w, &best_gid, n_out);
        }
      }
    }

    dist[i] = rd;
    if (geomid) geomid[i] = best_gid;
  }

  mj_freeStack(d);
}

