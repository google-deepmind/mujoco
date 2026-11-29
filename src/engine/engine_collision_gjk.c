// Copyright 2024 DeepMind Technologies Limited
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

#include "engine/engine_collision_gjk.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include <mujoco/mjtype.h>
#include "engine/engine_collision_convex.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"

#define mjMINVAL2 (mjMINVAL * mjMINVAL)

// cap EPA iterations to stay within the 10-bit vertex index packing (0x3FF) of EPA_VERT_EXPAND
#define mjEPA_MAXITER 1000

// numerical limits for single and double precision
#ifdef mjUSESINGLE
  // minimal distance squared for origin inside hexahedron in polytope2
  #define mjMINDIST2 1e-17f
  // minimal distance squared for origin inside hexahedron in polytope3
  #define mjMINDIST3 1e-17f
  // minimal distance squared for origin inside tetrahedron in polytope4
  #define mjMINDIST4 1e-17f
  // minimal tolerance for EPA
  #define mjMINEPATOL 1e-7f
  #define mjMINEPATOL2 (mjMINEPATOL * mjMINEPATOL)
  // relative squared tolerance for coincident clipped endpoints
  #define mjCLIPTOL2 1e-12f
  // safe norm range for unnormalized directions passed to discrete support maps;
  // avoids underflow/overflow in squared direction and dot products
  #define mjDIR_MIN 1e-8f
  #define mjDIR_MAX 1e8f
  // skip full-polytope ray-exit scan when barycentric noise stays inside this margin
  #define mjWITNESSTOL 1e-6f
  // squared sine tolerances and safe edge-product bounds for projectOriginPlane
  #define mjPLANETOL2 1e-12f
  #define mjPLANEFAST2 1e-2f
  #define mjPLANEMIN2 1e-24f
  #define mjPLANEMAX2 1e36f
#else
  #define mjMINDIST2 mjMINVAL2
  #define mjMINDIST3 mjMINVAL2
  #define mjMINDIST4 mjMINVAL2
  #define mjMINEPATOL mjMINVAL
  #define mjMINEPATOL2 (mjMINEPATOL * mjMINEPATOL)
  #define mjCLIPTOL2 1e-24
  #define mjDIR_MIN mjMINVAL
  #define mjDIR_MAX 1e30
  #define mjWITNESSTOL 1e-12
  #define mjPLANETOL2 1e-24
  #define mjPLANEFAST2 1e-6
  #define mjPLANEMIN2 1e-280
  #define mjPLANEMAX2 1e300
#endif  // mjUSESINGLE

// align memory size on 8-byte boundary; needed for single precision
static inline size_t align8(size_t size) {
  return ((size + 7) / 8) * 8;
}


// vertex in a polytope
typedef struct {
  mjtNum vert[3];   // v1 - v2; vertex in Minkowski difference making up polytope
  mjtNum vert1[3];  // vertex of polytope in obj1
  mjtNum vert2[3];  // vertex of polytope in obj2
  int index1;       // vertex index in mesh 1
  int index2;       // vertex index in mesh 2
} Vertex;

// subdistance algorithm for GJK that computes the barycentric coordinates of the point in a
// simplex closest to the origin; writes the affine-hull projection to p_out and returns its
// vertex count (2 or 3) when valid, or 0 otherwise
// implementation adapted from Montanari et al, ToG 2017
static inline int subdistance(mjtNum lambda[4], mjtNum p_out[3], int n, const mjtNum simplex[12]);

// compute the barycentric coordinates of the closest point to the origin in the n-simplex,
// for n = 3, 2, 1 respectively; write affine-hull projection to p_out and return its vertex count
static int S3D(mjtNum lambda[4], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3],
               const mjtNum s3[3], const mjtNum s4[3]);
static int S2D(mjtNum lambda[3], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3],
               const mjtNum s3[3]);
static inline int S1D(mjtNum lambda[2], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3]);

// compute the support point for GJK (negative x_norm skips normalization)
static inline void gjkSupport(mjtNum vert[3], mjtNum vert1[3], mjtNum vert2[3],
                              int* index1, int* index2, mjCCDObj* obj1, mjCCDObj* obj2,
                              const mjtNum x_k[3], mjtNum x_norm);

// compute the linear combination of up to 4 3D vectors
static inline void lincomb(mjtNum res[3], const mjtNum* coef, int n, const mjtNum v1[3],
                           const mjtNum v2[3], const mjtNum v3[3], const mjtNum v4[3]);

// res = origin projected onto plane defined by v1, v2, v3
static inline int projectOriginPlane(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3],
                                     const mjtNum v3[3]);

// res = origin projected onto line defined by v1, v2
static inline int projectOriginLine(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3]);

// one face in a polytope
typedef struct {
  int verts;         // indices of the three vertices of the face in the polytope
  int adj[3];        // adjacent faces, one for each edge: [v1,v2], [v2,v3], [v3,v1]
  mjtNum v[3];       // projection of the origin on face, oriented outward from polytope
  mjtNum dist2;      // signed squared norm of v; negative if origin is outside face
  int index;         // index in map; -1: not in map, -2: deleted from polytope
} Face;

// return int[3] with lower 30 bits split between three int
#define EPA_VERT_EXPAND(n)                     \
  { (n) & 0x3FF,                               \
    (n) >> 10 & 0x3FF,                         \
    (n) >> 20 & 0x3FF }


// polytope used in the Expanding Polytope Algorithm (EPA)
typedef struct {
  Vertex* verts;      // list of vertices that make up the polytope
  int nverts;         // number of vertices
  Face* faces;        // list of faces that make up the polytope
  int nfaces;         // number of faces
  int maxfaces;       // max number of faces that can be stored in polytope
  mjtNum center[3];   // center of the polytope
  Face** map;         // linear map storing faces
  int nmap;           // number of faces in map
  struct Horizon {    // polytope boundary edges that can be seen from w
    int* indices;     // indices of faces on horizon
    int* edges;       // corresponding edge of each face on the horizon
    int nedges;       // number of edges in horizon
    int maxedges;     // max number of edges in horizon
    const mjtNum* w;  // point where horizon is created
  } horizon;
} Polytope;

// compute the support point for EPA (negative dnorm skips normalization)
static int epaSupport(Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2,
                      const mjtNum d[3], mjtNum dnorm);

// copy support vertex i from obj1 and obj2 into polytope and return its index
static int insertVertex(Polytope* pt, const mjCCDObj* obj1, const mjCCDObj* obj2, int i);

// attach a face to the polytope with the given vertex indices; return squared distance to origin
static mjtNum attachFace(Polytope* pt, int v1, int v2, int v3, int adj1, int adj2, int adj3);

// create initial polytope for EPA for a 2, 3, or 4-simplex
static int polytope2(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2);
static int polytope3(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2,
                     int allow_p2);
static int polytope4(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2);

static int walkHorizonEdges(Polytope* pt, Face* face, int start, int count, int ok_ret);

// return a face of the expanded polytope that best approximates the penetration depth
// witness points are in status->{x1, x2}
static Face* epa(mjCCDStatus* status, Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2);

//------------------------------------ inlined 3D vector utils -------------------------------------

// res = v1 + v2
static inline void add3(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3]) {
  res[0] = v1[0] + v2[0], res[1] = v1[1] + v2[1], res[2] = v1[2] + v2[2];
}


// res = v1 - v2
static inline void sub3(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3]) {
  res[0] = v1[0] - v2[0], res[1] = v1[1] - v2[1], res[2] = v1[2] - v2[2];
}


// dot product
static inline mjtNum dot3(const mjtNum v1[3], const mjtNum v2[3]) {
  return v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2];
}


// norm of v
static inline mjtNum norm3(const mjtNum v[3]) {
  return mju_sqrt(dot3(v, v));
}


// res = v
static inline void copy3(mjtNum res[3], const mjtNum v[3]) {
  res[0] = v[0], res[1] = v[1], res[2] = v[2];
}


// scalar product: res = s*v
static inline void scl3(mjtNum res[3], const mjtNum v[3], mjtNum s) {
  res[0] = s*v[0], res[1] = s*v[1], res[2] = s*v[2];
}


// res = v1 + s*v2
static inline void addScl3(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3], mjtNum s) {
  res[0] = v1[0] + s*v2[0], res[1] = v1[1] + s*v2[1], res[2] = v1[2] + s*v2[2];
}


// cross product: res = v1 x v2
static inline void cross3(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3]) {
  res[0] = v1[1]*v2[2] - v1[2]*v2[1];
  res[1] = v1[2]*v2[0] - v1[0]*v2[2];
  res[2] = v1[0]*v2[1] - v1[1]*v2[0];
}


// return determinant of the 3x3 matrix with columns v1, v2, v3
static inline mjtNum det3(const mjtNum v1[3], const mjtNum v2[3], const mjtNum v3[3]) {
  // v1 * (v2 x v3)
  return v1[0]*(v2[1]*v3[2] - v2[2]*v3[1])
       + v1[1]*(v2[2]*v3[0] - v2[0]*v3[2])
       + v1[2]*(v2[0]*v3[1] - v2[1]*v3[0]);
}

//---------------------------------------------- GJK -----------------------------------------------


// return true if object is a discrete shape or shrunk to a point/line with no margin
static int discreteGeom(const mjCCDObj* obj) {
  // non-zero margin makes geoms smooth
  if (obj->margin != 0) return 0;

  // point and line supports are discrete
  if (obj->support == mjc_pointSupport || obj->support == mjc_lineSupport) return 1;

  // mesh, box, and hfield supports are discrete
  int g = obj->geom_type;
  return (g == mjGEOM_MESH || g == mjGEOM_BOX || g == mjGEOM_HFIELD);
}


// return 1 if norm is in the safe range for unnormalized discrete support
static inline int safeDirNorm(mjtNum n) {
  return n > mjDIR_MIN && n <= mjDIR_MAX;
}


// GJK algorithm
static void gjk(mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2) {
  int get_dist = status->dist_cutoff > 0;  // need to recover geom distances if not in contact
  mjtNum simplex[12];                      // Minkowski difference vertices in the simplex
  mjtNum* simplex1 = obj1->suppvert;       // obj1 support vertices in the simplex
  mjtNum* simplex2 = obj2->suppvert;       // obj2 support vertices in the simplex
  int* index1 = obj1->suppind;             // obj1 support vertex indices
  int* index2 = obj2->suppind;             // obj2 support vertex indices
  int n = 0;                               // number of vertices in the simplex
  int k = 0;                               // current iteration
  int kmax = status->max_iterations;       // max number of iterations
  mjtNum* x1_k = status->x1;               // the kth approximation point for obj1
  mjtNum* x2_k = status->x2;               // the kth approximation point for obj2
  mjtNum x_k[3];                           // the kth approximation point in Minkowski difference
  mjtNum lambda[4];                        // barycentric coordinates for x_k
  mjtNum tol2 = status->tolerance * status->tolerance;
  status->separated = 0;
  obj1->nsupp = 0;
  obj2->nsupp = 0;

  // no iterations: report no contact
  if (kmax <= 0) {
    status->gjk_iterations = 0;
    status->nx = 0;
    status->dist[0] = mjMAX_LIMIT;
    return;
  }

  // if both geoms are discrete, finite convergence is guaranteed; set tolerance to 0
  int discrete = discreteGeom(obj1) && discreteGeom(obj2);
  mjtNum epsilon = discrete ? 0 : tol2/2;

  // minimum norm of x_k; resolve distances below tolerance for discrete shapes or distance queries
  mjtNum min_norm = (discrete || get_dist) ? mjMINVAL : status->tolerance;

  // set initial guess
  sub3(x_k, x1_k, x2_k);
  mjtNum x_norm = norm3(x_k);
  if (x_norm < mjMINVAL) {
    x_k[0] = 1, x_k[1] = 0, x_k[2] = 0;
    x_norm = 1;
  }

  for (; k < kmax; k++) {
    // compute the kth support point (skip normalization for discrete geoms in safe range)
    mjtNum* s_k = simplex + 3*n;
    mjtNum dnorm = (discrete && safeDirNorm(x_norm)) ? -1 : x_norm;
    gjkSupport(s_k, simplex1 + 3*n, simplex2 + 3*n, index1 + n, index2 + n,
               obj1, obj2, x_k, dnorm);

    // the lower bound on distance between the two geoms is (lower / x_norm)
    // if lower > 0, then the geoms are separated
    mjtNum lower = dot3(x_k, s_k);
    if (!get_dist) {
      if (lower > 0) {
        status->separated = 1;
        status->gjk_iterations = k;
        status->nx = 0;
        status->dist[0] = mjMAX_LIMIT;
        return;
      }
    } else if (lower > 0) {
      status->separated = 1;
      if (status->dist_cutoff < mjMAX_LIMIT && lower >= status->dist_cutoff * x_norm) {
        status->gjk_iterations = k;
        status->nx = 0;
        status->dist[0] = mjMAX_LIMIT;
        return;
      }
    }

    // first iteration (0-simplex): x_next = s_k
    if (n == 0) {
      n = 1;
      lambda[0] = 1;
      mjtNum x_next_norm = norm3(s_k);
      copy3(x_k, s_k);
      x_norm = x_next_norm;
      if (x_next_norm < mjMINVAL) {
        break;
      }
      continue;
    }

    // stopping criteria using the Frank-Wolfe duality gap given by
    //  |f(x_k) - f(x_min)|^2 <= < grad f(x_k), (x_k - s_k) >
    mjtNum diff[3] = {x_k[0] - s_k[0], x_k[1] - s_k[1], x_k[2] - s_k[2]};
    if (dot3(x_k, diff) < epsilon) {
      break;
    }

    // run the distance subalgorithm to compute the barycentric coordinates
    // of the closest point to the origin in the simplex
    int m = n + 1;
    mjtNum p_out[3];
    int p_dim = subdistance(lambda, p_out, m, simplex);

    // remove vertices from the simplex no longer needed
    n = 0;
    for (int i = 0; i < m; i++) {
      if (!lambda[i]) continue;
      if (n != i) {
        copy3(simplex + 3*n, simplex + 3*i);
        copy3(simplex1 + 3*n, simplex1 + 3*i);
        copy3(simplex2 + 3*n, simplex2 + 3*i);
        index1[n] = index1[i];
        index2[n] = index2[i];
      }
      lambda[n++] = lambda[i];
    }

    // SHOULD NOT OCCUR
    if (n < 1) {
      status->gjk_iterations = k;
      status->nx = 0;
      status->dist[0] = mjMAX_LIMIT;
      status->separated = 1;
      return;
    }

    // we have a tetrahedron containing the origin so return early
    if (n == 4) {
      if (!status->separated) {
        x_norm = 0;
      }
      break;
    }

    // get the next iteration of x_k
    mjtNum x_next[3];
    if (p_dim == n) {
      // reuse affine-hull projection computed in subdistance
      copy3(x_next, p_out);
    } else {
      // recompute projection if simplex shrunk via underflow or subdistance did not project
      int fallback = 1;
      if (n == 3) {
        fallback = projectOriginPlane(x_next, simplex + 0, simplex + 3, simplex + 6);
      } else if (n == 2) {
        fallback = projectOriginLine(x_next, simplex + 0, simplex + 3);
      }
      if (fallback) {
        lincomb(x_next, lambda, n, simplex + 0, simplex + 3, simplex + 6, simplex + 9);
      }
    }

    // x_k has converged to minimum or is within tolerance for contact
    // a 0-simplex can't seed EPA, only stop if it's at the origin
    mjtNum x_next_norm = norm3(x_next);
    mjtNum tol = n > 1 ? min_norm : mjMINVAL;
    if (x_next_norm < tol || mju_abs(x_next_norm - x_norm) < mjMINVAL) {
      copy3(x_k, x_next);
      x_norm = x_next_norm;
      break;
    }
    copy3(x_k, x_next);
    x_norm = x_next_norm;
  }

  // compute the approximate witness points
  if (n > 0) {
    lincomb(x1_k, lambda, n, simplex1 + 0, simplex1 + 3, simplex1 + 6, simplex1 + 9);
    lincomb(x2_k, lambda, n, simplex2 + 0, simplex2 + 3, simplex2 + 6, simplex2 + 9);
  }

  // GJK exited early; do a final separation check
  if (!status->separated && n < 4 && x_norm >= mjMINVAL) {
    mjtNum tmp_v[3], tmp_v1[3], tmp_v2[3];
    int tmp_i1, tmp_i2;
    mjtNum dnorm = (discrete && safeDirNorm(x_norm)) ? -1 : x_norm;
    gjkSupport(tmp_v, tmp_v1, tmp_v2, &tmp_i1, &tmp_i2, obj1, obj2, x_k, dnorm);
    if (dot3(x_k, tmp_v) > 0) {
      status->separated = 1;
    }
  }

  status->nx = 1;
  status->gjk_iterations = k;
  obj1->nsupp = n;
  obj2->nsupp = n;
  status->dist[0] = x_norm;
}


// return 1 if CCD object is a geom or site (which can carry a shape margin)
static inline int hasShapeMargin(const mjCCDObj* obj) {
  return obj->geom >= 0 || obj->site >= 0;
}


// compute the support point in obj1 and obj2 for Minkowski difference
static inline void support(mjtNum vert[3], mjtNum vert1[3], mjtNum vert2[3],
                           int* index1, int* index2, mjCCDObj* obj1, mjCCDObj* obj2,
                           const mjtNum dir[3], const mjtNum dir_neg[3]) {
  // obj1
  obj1->support(vert1, obj1, dir);
  if (obj1->margin > 0 && hasShapeMargin(obj1)) {
    mjtNum margin = obj1->margin/2;
    vert1[0] += dir[0] * margin;
    vert1[1] += dir[1] * margin;
    vert1[2] += dir[2] * margin;
  }

  // obj2
  obj2->support(vert2, obj2, dir_neg);
  if (obj2->margin > 0 && hasShapeMargin(obj2)) {
    mjtNum margin = obj2->margin/2;
    vert2[0] += dir_neg[0] * margin;
    vert2[1] += dir_neg[1] * margin;
    vert2[2] += dir_neg[2] * margin;
  }

  // compute S_{A-B}(dir) = S_A(dir) - S_B(-dir)
  sub3(vert, vert1, vert2);

  // copy vertex indices of discrete geoms
  *index1 = obj1->vertindex;
  *index2 = obj2->vertindex;
}


// compute the support points in obj1 and obj2 for the kth approximation point;
// negative x_norm skips normalization for discrete shapes in safe range
static inline void gjkSupport(mjtNum vert[3], mjtNum vert1[3], mjtNum vert2[3],
                              int* index1, int* index2, mjCCDObj* obj1, mjCCDObj* obj2,
                              const mjtNum x_k[3], mjtNum x_norm) {
  mjtNum dir[3], dir_neg[3];

  // mjc_support requires a normalized direction unless skipped for discrete shapes
  if (x_norm < 0) {
    copy3(dir_neg, x_k);
  } else {
    scl3(dir_neg, x_k, 1 / x_norm);
  }
  scl3(dir, dir_neg, -1);
  support(vert, vert1, vert2, index1, index2, obj1, obj2, dir, dir_neg);
}


// compute support points in Minkowski difference, return index of new vertex in polytope;
// negative dnorm skips normalization for discrete shapes in safe range
static int epaSupport(Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2,
                     const mjtNum d[3], mjtNum dnorm) {
  mjtNum dir[3] = {1, 0, 0}, dir_neg[3] = {-1, 0, 0};

  // mjc_support assumes a normalized direction unless skipped for discrete shapes
  if (dnorm > mjMINVAL) {
    dir[0] = d[0] / dnorm;
    dir[1] = d[1] / dnorm;
    dir[2] = d[2] / dnorm;
    scl3(dir_neg, dir, -1);
  } else if (dnorm < 0) {
    copy3(dir, d);
    scl3(dir_neg, d, -1);
  }

  int n = pt->nverts++;
  Vertex* v = pt->verts + n;
  support(v->vert, v->vert1, v->vert2, &v->index1, &v->index2, obj1, obj2, dir, dir_neg);
  return n;
}


// compute the linear combination of up to 4 3D vectors
static inline void lincomb(mjtNum res[3], const mjtNum* coef, int n, const mjtNum v1[3],
                           const mjtNum v2[3], const mjtNum v3[3], const mjtNum v4[3]) {
  switch (n) {
    case 0:
      res[0] = res[1] = res[2] = 0;
      break;
    case 1:
      res[0] = coef[0]*v1[0];
      res[1] = coef[0]*v1[1];
      res[2] = coef[0]*v1[2];
      break;
    case 2:
      res[0] = coef[0]*v1[0] + coef[1]*v2[0];
      res[1] = coef[0]*v1[1] + coef[1]*v2[1];
      res[2] = coef[0]*v1[2] + coef[1]*v2[2];
      break;
    case 3:
      res[0] = coef[0]*v1[0] + coef[1]*v2[0] + coef[2]*v3[0];
      res[1] = coef[0]*v1[1] + coef[1]*v2[1] + coef[2]*v3[1];
      res[2] = coef[0]*v1[2] + coef[1]*v2[2] + coef[2]*v3[2];
      break;
    case 4:
      res[0] = coef[0]*v1[0] + coef[1]*v2[0] + coef[2]*v3[0] + coef[3]*v4[0];
      res[1] = coef[0]*v1[1] + coef[1]*v2[1] + coef[2]*v3[1] + coef[3]*v4[1];
      res[2] = coef[0]*v1[2] + coef[1]*v2[2] + coef[2]*v3[2] + coef[3]*v4[2];
      break;
  }
}


// return the two shortest edges of triangle (v1, v2, v3) oriented like (v2-v1) x (v3-v1)
static inline void shortestEdges(mjtNum ea[3], mjtNum eb[3], mjtNum* la, mjtNum* lb,
                                 const mjtNum v1[3], const mjtNum v2[3], const mjtNum v3[3]) {
  mjtNum d21[3], d31[3], d32[3];
  sub3(d21, v2, v1);
  sub3(d31, v3, v1);
  sub3(d32, v3, v2);
  mjtNum l21 = dot3(d21, d21);
  mjtNum l31 = dot3(d31, d31);
  mjtNum l32 = dot3(d32, d32);
  if (l32 >= l21 && l32 >= l31) {
    copy3(ea, d21);
    copy3(eb, d31);
    *la = l21;
    *lb = l31;
  } else if (l31 >= l21) {
    copy3(ea, d21);
    copy3(eb, d32);
    *la = l21;
    *lb = l32;
  } else {
    copy3(ea, d31);
    copy3(eb, d32);
    *la = l31;
    *lb = l32;
  }
}


// cold fallback for ill-conditioned, extreme-scale, or degenerate triangles;
// when n_out is non-NULL, also store a normal oriented like (v2 - v1) x (v3 - v1)
static mjNOINLINE int projectOriginPlaneSlow(mjtNum res[3], mjtNum n_out[3],
                                             const mjtNum v1[3], const mjtNum v2[3],
                                             const mjtNum v3[3]) {
  // cross the two shortest edges to avoid needle-triangle cancellation
  mjtNum ea[3], eb[3], la, lb;
  shortestEdges(ea, eb, &la, &lb, v1, v2, v3);
  if (!(la > 0 && lb > 0)) {  // also rejects NaN
    return 1;
  }

  mjtNum lalb = la * lb;
  mjtNum tol2 = mjPLANETOL2;
  if (lalb > mjPLANEMIN2 && lalb < mjPLANEMAX2) {
    tol2 *= lalb;
  } else {
    // rescale to unit edges when edge product leaves safe floating-point range
    scl3(ea, ea, 1 / mju_sqrt(la));
    scl3(eb, eb, 1 / mju_sqrt(lb));
  }

  mjtNum n[3];
  cross3(n, ea, eb);
  mjtNum nn = dot3(n, n);
  if (!(nn > tol2)) {  // also rejects NaN
    return 1;
  }

  // pick vertex closest to the origin to minimize cancellation in dot(n, v)
  mjtNum d1 = dot3(v1, v1), d2 = dot3(v2, v2), d3 = dot3(v3, v3);
  const mjtNum* vmin = (d1 <= d2 && d1 <= d3) ? v1 : (d2 <= d3 ? v2 : v3);
  scl3(res, n, dot3(n, vmin) / nn);
  if (n_out) copy3(n_out, n);
  return 0;
}


// res = origin projected onto plane defined by v1, v2, v3;
// when n_out is non-NULL, also store a normal oriented like (v2 - v1) x (v3 - v1)
static inline int projectOriginPlaneCore(mjtNum res[3], mjtNum n_out[3],
                                         const mjtNum v1[3], const mjtNum v2[3],
                                         const mjtNum v3[3]) {
  mjtNum diff21[3], diff32[3], n[3];
  sub3(diff21, v2, v1);
  sub3(diff32, v3, v2);
  cross3(n, diff32, diff21);
  mjtNum nn = dot3(n, n);
  mjtNum lalb = dot3(diff21, diff21) * dot3(diff32, diff32);
  // fast path for well-conditioned triangles (also rejects NaN and Inf)
  if (lalb > mjPLANEMIN2 && lalb < mjPLANEMAX2 && nn > mjPLANEFAST2 * lalb) {
    // pick vertex closest to the origin to minimize cancellation in dot(n, v)
    mjtNum d1 = dot3(v1, v1), d2 = dot3(v2, v2), d3 = dot3(v3, v3);
    const mjtNum* vmin = (d1 <= d2 && d1 <= d3) ? v1 : (d2 <= d3 ? v2 : v3);
    scl3(res, n, dot3(n, vmin) / nn);
    if (n_out) {
      // diff32 x diff21 == -((v2 - v1) x (v3 - v1))
      n_out[0] = -n[0];
      n_out[1] = -n[1];
      n_out[2] = -n[2];
    }
    return 0;
  }
  return projectOriginPlaneSlow(res, n_out, v1, v2, v3);
}


// res = origin projected onto plane defined by v1, v2, v3
static inline int projectOriginPlane(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3],
                                     const mjtNum v3[3]) {
  return projectOriginPlaneCore(res, NULL, v1, v2, v3);
}


// res = origin projected onto line defined by v1, v2
static inline int projectOriginLine(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3]) {
  // res = diff x ((vmin x diff) / <diff, diff>)
  mjtNum diff[3], temp[3];
  sub3(diff, v2, v1);
  mjtNum dd = dot3(diff, diff);
  if (dd < mjMINVAL2) return 1;
  const mjtNum* vmin = dot3(v1, v1) <= dot3(v2, v2) ? v1 : v2;
  cross3(temp, vmin, diff);
  scl3(temp, temp, 1 / dd);
  cross3(res, diff, temp);
  return 0;
}


// return 1 if both numbers are positive, -1 if both negative and 0 otherwise
static inline int sameSign2(mjtNum a, mjtNum b) {
  if (a > 0 && b > 0) return 1;
  if (a < 0 && b < 0) return -1;
  return 0;
}


// subdistance algorithm for GJK that computes the barycentric coordinates of the point in a
// simplex closest to the origin; writes the affine-hull projection to p_out and returns its
// vertex count (2 or 3) when valid, or 0 otherwise
// implementation adapted from Montanari et al, ToG 2017
static inline int subdistance(mjtNum lambda[4], mjtNum p_out[3], int n, const mjtNum simplex[12]) {
  lambda[0] = lambda[1] = lambda[2] = lambda[3] = 0;
  const mjtNum* s1 = simplex + 0;
  const mjtNum* s2 = simplex + 3;
  const mjtNum* s3 = simplex + 6;
  const mjtNum* s4 = simplex + 9;

  switch (n) {
  case 4:
    return S3D(lambda, p_out, s1, s2, s3, s4);
  case 3:
    return S2D(lambda, p_out, s1, s2, s3);
  case 2:
    return S1D(lambda, p_out, s1, s2);
  default:
    lambda[0] = 1;
    return 0;
  }
}


// compute barycentric coordinates of closest point to origin in a 3-simplex; return p_out dim
static int S3D(mjtNum lambda[4], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3],
               const mjtNum s3[3], const mjtNum s4[3]) {
  // the matrix M is given by
  //  [[ s1_x, s2_x, s3_x, s4_x ],
  //   [ s1_y, s2_y, s3_y, s4_y ],
  //   [ s1_z, s2_z, s3_z, s4_z ],
  //   [ 1,    1,    1,    1    ]]
  // we want to solve M*lambda = P, where P = [p_x, p_y, p_z, 1] with [p_x, p_y, p_z] is the
  // origin projected onto the simplex

  // compute cofactors to find det(M)
  mjtNum C41 = -det3(s2, s3, s4);
  mjtNum C42 =  det3(s1, s3, s4);
  mjtNum C43 = -det3(s1, s2, s4);
  mjtNum C44 =  det3(s1, s2, s3);

  // note that m_det = 6*SignVol(simplex) with C4i corresponding to the volume of the 3-simplex
  // with vertices {s1, s2, s3, 0} - si
  mjtNum m_det = C41 + C42 + C43 + C44;

  int comp1 = sameSign2(m_det, C41),
      comp2 = sameSign2(m_det, C42),
      comp3 = sameSign2(m_det, C43),
      comp4 = sameSign2(m_det, C44);

  // if all signs are the same then the origin is inside the simplex
  if (comp1 && comp2 && comp3 && comp4) {
    lambda[0] = C41 / m_det;
    lambda[1] = C42 / m_det;
    lambda[2] = C43 / m_det;
    lambda[3] = C44 / m_det;
    return 0;
  }

  // find the smallest distance, and use the corresponding barycentric coordinates
  mjtNum dmin = mjMAX_LIMIT;
  int best_dim = 0;
  mjtNum best_p[3] = {0, 0, 0};

  if (!comp1) {
    mjtNum lambda_2d[3], p_2d[3], x[3];
    int p_dim = S2D(lambda_2d, p_2d, s2, s3, s4);
    lincomb(x, lambda_2d, 3, s2, s3, s4, NULL);
    mjtNum d = dot3(x, x);
    lambda[0] = 0;
    lambda[1] = lambda_2d[0];
    lambda[2] = lambda_2d[1];
    lambda[3] = lambda_2d[2];
    dmin = d;
    best_dim = p_dim;
    if (p_dim) copy3(best_p, p_2d);
  }

  if (!comp2) {
    mjtNum lambda_2d[3], p_2d[3], x[3];
    int p_dim = S2D(lambda_2d, p_2d, s1, s3, s4);
    lincomb(x, lambda_2d, 3, s1, s3, s4, NULL);
    mjtNum d = dot3(x, x);
    if (d < dmin) {
      lambda[0] = lambda_2d[0];
      lambda[1] = 0;
      lambda[2] = lambda_2d[1];
      lambda[3] = lambda_2d[2];
      dmin = d;
      best_dim = p_dim;
      if (p_dim) copy3(best_p, p_2d);
    }
  }

  if (!comp3) {
    mjtNum lambda_2d[3], p_2d[3], x[3];
    int p_dim = S2D(lambda_2d, p_2d, s1, s2, s4);
    lincomb(x, lambda_2d, 3, s1, s2, s4, NULL);
    mjtNum d = dot3(x, x);
    if (d < dmin) {
      lambda[0] = lambda_2d[0];
      lambda[1] = lambda_2d[1];
      lambda[2] = 0;
      lambda[3] = lambda_2d[2];
      dmin = d;
      best_dim = p_dim;
      if (p_dim) copy3(best_p, p_2d);
    }
  }

  if (!comp4) {
    mjtNum lambda_2d[3], p_2d[3], x[3];
    int p_dim = S2D(lambda_2d, p_2d, s1, s2, s3);
    lincomb(x, lambda_2d, 3, s1, s2, s3, NULL);
    mjtNum d = dot3(x, x);
    if (d < dmin) {
      lambda[0] = lambda_2d[0];
      lambda[1] = lambda_2d[1];
      lambda[2] = lambda_2d[2];
      lambda[3] = 0;
      best_dim = p_dim;
      if (p_dim) copy3(best_p, p_2d);
    }
  }

  if (best_dim) copy3(p_out, best_p);
  return best_dim;
}


// compute barycentric coordinates of closest point to origin in a 2-simplex; return p_out dim
static int S2D(mjtNum lambda[3], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3],
               const mjtNum s3[3]) {
  int comp1 = 0, comp2 = 0, comp3 = 0;

  // project origin onto affine hull of the simplex (plane)
  mjtNum p_o[3], n[3];
  int proj_err = projectOriginPlaneCore(p_o, n, s1, s2, s3);

  if (!proj_err) {
    // Below are the minors M_i4 of the matrix M given by
    // [[ s1_x, s2_x, s3_x, s4_x ],
    //  [ s1_y, s2_y, s3_y, s4_y ],
    //  [ s1_z, s2_z, s3_z, s4_z ],
    //  [ 1,    1,    1,    1    ]]
    mjtNum M_14 = n[0];
    mjtNum M_24 = -n[1];
    mjtNum M_34 = n[2];

    // exclude the axis with the largest projection of the simplex using the computed minors
    mjtNum M_max = 0;
    mjtNum s1_2D[2], s2_2D[2], s3_2D[2], p_o_2D[2];
    mjtNum mu1 = mju_abs(M_14), mu2 = mju_abs(M_24), mu3 = mju_abs(M_34);
    if (mu1 >= mu2 && mu1 >= mu3) {
      M_max = M_14;
      s1_2D[0] = s1[1];
      s1_2D[1] = s1[2];

      s2_2D[0] = s2[1];
      s2_2D[1] = s2[2];

      s3_2D[0] = s3[1];
      s3_2D[1] = s3[2];

      p_o_2D[0] = p_o[1];
      p_o_2D[1] = p_o[2];
    } else if (mu2 >= mu3) {
      M_max = M_24;
      s1_2D[0] = s1[0];
      s1_2D[1] = s1[2];

      s2_2D[0] = s2[0];
      s2_2D[1] = s2[2];

      s3_2D[0] = s3[0];
      s3_2D[1] = s3[2];

      p_o_2D[0] = p_o[0];
      p_o_2D[1] = p_o[2];
    } else {
      M_max = M_34;
      s1_2D[0] = s1[0];
      s1_2D[1] = s1[1];

      s2_2D[0] = s2[0];
      s2_2D[1] = s2[1];

      s3_2D[0] = s3[0];
      s3_2D[1] = s3[1];

      p_o_2D[0] = p_o[0];
      p_o_2D[1] = p_o[1];
    }

    // compute the cofactors C3i of the following matrix:
    // [[ s1_2D[0] - p_o_2D[0], s2_2D[0] - p_o_2D[0], s3_2D[0] - p_o_2D[0] ],
    //  [ s1_2D[1] - p_o_2D[1], s2_2D[1] - p_o_2D[1], s3_2D[1] - p_o_2D[1] ],
    //  [ 1,                    1,                    1                    ]]
    mjtNum d1[2] = {s1_2D[0] - p_o_2D[0], s1_2D[1] - p_o_2D[1]};
    mjtNum d2[2] = {s2_2D[0] - p_o_2D[0], s2_2D[1] - p_o_2D[1]};
    mjtNum d3[2] = {s3_2D[0] - p_o_2D[0], s3_2D[1] - p_o_2D[1]};

    // C31 corresponds to the signed area of 2-simplex: (p_o_2D, s2_2D, s3_2D)
    mjtNum C31 = d2[0]*d3[1] - d3[0]*d2[1];

    // C32 corresponds to the signed area of 2-simplex: (p_o_2D, s1_2D, s3_2D)
    mjtNum C32 = d3[0]*d1[1] - d1[0]*d3[1];

    // C33 corresponds to the signed area of 2-simplex: (p_o_2D, s1_2D, s2_2D)
    mjtNum C33 = d1[0]*d2[1] - d2[0]*d1[1];

    comp1 = sameSign2(M_max, C31);
    comp2 = sameSign2(M_max, C32);
    comp3 = sameSign2(M_max, C33);

    // all the same sign, p_o is inside the 2-simplex
    if (comp1 && comp2 && comp3) {
      mjtNum m_det = C31 + C32 + C33;
      lambda[0] = C31 / m_det;
      lambda[1] = C32 / m_det;
      lambda[2] = C33 / m_det;
      copy3(p_out, p_o);
      return 3;
    }
  }

  // find the smallest distance, and use the corresponding barycentric coordinates
  mjtNum dmin = mjMAX_LIMIT;
  int best_dim = 0;
  mjtNum best_p[3] = {0, 0, 0};

  if (!comp1) {
    mjtNum lambda_1d[2], p_1d[3], x[3];
    int p_dim = S1D(lambda_1d, p_1d, s2, s3);
    lincomb(x, lambda_1d, 2, s2, s3, NULL, NULL);
    mjtNum d = dot3(x, x);
    lambda[0] = 0;
    lambda[1] = lambda_1d[0];
    lambda[2] = lambda_1d[1];
    dmin = d;
    best_dim = p_dim;
    if (p_dim) copy3(best_p, p_1d);
  }

  if (!comp2) {
    mjtNum lambda_1d[2], p_1d[3], x[3];
    int p_dim = S1D(lambda_1d, p_1d, s1, s3);
    lincomb(x, lambda_1d, 2, s1, s3, NULL, NULL);
    mjtNum d = dot3(x, x);
    if (d < dmin) {
      lambda[0] = lambda_1d[0];
      lambda[1] = 0;
      lambda[2] = lambda_1d[1];
      dmin = d;
      best_dim = p_dim;
      if (p_dim) copy3(best_p, p_1d);
    }
  }

  if (!comp3) {
    mjtNum lambda_1d[2], p_1d[3], x[3];
    int p_dim = S1D(lambda_1d, p_1d, s1, s2);
    lincomb(x, lambda_1d, 2, s1, s2, NULL, NULL);
    mjtNum d = dot3(x, x);
    if (d < dmin) {
      lambda[0] = lambda_1d[0];
      lambda[1] = lambda_1d[1];
      lambda[2] = 0;
      best_dim = p_dim;
      if (p_dim) copy3(best_p, p_1d);
    }
  }

  if (best_dim) copy3(p_out, best_p);
  return best_dim;
}


// compute barycentric coordinates of closest point to origin in a 1-simplex; return p_out dim
static inline int S1D(mjtNum lambda[2], mjtNum p_out[3], const mjtNum s1[3], const mjtNum s2[3]) {
  // find projection of origin onto the 1-simplex:
  mjtNum p_o[3];
  if (projectOriginLine(p_o, s1, s2)) {
    lambda[0] = 0;
    lambda[1] = 1;
    return 0;
  }

  // find the axis with the largest projection "shadow" of the simplex
  mjtNum mu = s1[0] - s2[0];
  mjtNum mu_max = mu;
  int index = 0;

  mu = s1[1] - s2[1];
  if (mju_abs(mu) >= mju_abs(mu_max)) {
    mu_max = mu;
    index = 1;
  }

  mu = s1[2] - s2[2];
  if (mju_abs(mu) >= mju_abs(mu_max)) {
    mu_max = mu;
    index = 2;
  }

  mjtNum C1 = p_o[index] - s2[index];
  mjtNum C2 = s1[index] - p_o[index];

  // determine if projection of origin lies inside 1-simplex
  int comp1 = sameSign2(mu_max, C1);
  int comp2 = sameSign2(mu_max, C2);
  if (comp1 && comp2) {
    lambda[0] = C1 / mu_max;
    lambda[1] = C2 / mu_max;
    copy3(p_out, p_o);
    return 2;
  } else if (comp1) {
    lambda[0] = 1;
    lambda[1] = 0;
  } else {
    lambda[0] = 0;
    lambda[1] = 1;
  }
  return 0;
}


//---------------------------------------------- EPA -----------------------------------------------

// copy n vertices indexed by v from polytope pt into obj1/obj2 simplex buffers
static inline void copySimplex(const Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2,
                               const int* v, int n) {
  obj1->nsupp = n;
  obj2->nsupp = n;
  for (int i=0; i < n; i++) {
    copy3(obj1->suppvert + 3*i, pt->verts[v[i]].vert1);
    copy3(obj2->suppvert + 3*i, pt->verts[v[i]].vert2);
    obj1->suppind[i] = pt->verts[v[i]].index1;
    obj2->suppind[i] = pt->verts[v[i]].index2;
  }
}


// reset polytope face, vertex, and map counts to zero
static inline void resetPolytope(Polytope* pt) {
  pt->nfaces = 0;
  pt->nverts = 0;
  pt->nmap = 0;
}


// populate polytope candidate map with the first n faces
static inline void initFaceMap(Polytope* pt, int n) {
  for (int i=0; i < n; i++) {
    pt->map[i] = pt->faces + i;
    pt->faces[i].index = i;
  }
  pt->nmap = n;
}


// replace a simplex with one of its edges
static inline void replaceSimplex2(Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2, int v1, int v2) {
  int v[2] = {v1, v2};
  copySimplex(pt, obj1, obj2, v, 2);
  resetPolytope(pt);
}


// return 1 if the origin lies strictly between v1 and v2 within mjMINEPATOL
static inline int originOnEdge(const mjtNum v1[3], const mjtNum v2[3]) {
  mjtNum p[3];
  if (dot3(v1, v2) < 0 && !projectOriginLine(p, v1, v2)) {
    return dot3(p, p) < mjMINEPATOL2;
  }
  return 0;
}


// replace a 3-simplex with one of its faces
static inline void replaceSimplex3(Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2,
                                   int v1, int v2, int v3) {
  int v[3] = {v1, v2, v3};
  copySimplex(pt, obj1, obj2, v, 3);
  resetPolytope(pt);
}


// replace a 2-simplex with the better of (v1, va, vb) or (v2, vb, va) for polytope3
static inline void replaceBestSimplex3(Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2,
                                       int v1i, int v2i, int vai, int vbi) {
  const mjtNum* v1 = pt->verts[v1i].vert;
  const mjtNum* v2 = pt->verts[v2i].vert;
  const mjtNum* va = pt->verts[vai].vert;
  const mjtNum* vb = pt->verts[vbi].vert;

  mjtNum e1a[3], e1b[3], n1[3], e2a[3], e2b[3], n2[3];
  sub3(e1a, va, v1);
  sub3(e1b, vb, v1);
  cross3(n1, e1a, e1b);
  mjtNum nn1 = dot3(n1, n1);

  sub3(e2a, vb, v2);
  sub3(e2b, va, v2);
  cross3(n2, e2a, e2b);
  mjtNum nn2 = dot3(n2, n2);

  if (nn1 < mjMINVAL && nn2 >= mjMINVAL) {
    replaceSimplex3(pt, obj1, obj2, v2i, vbi, vai);
    return;
  }
  if (nn2 < mjMINVAL && nn1 >= mjMINVAL) {
    replaceSimplex3(pt, obj1, obj2, v1i, vai, vbi);
    return;
  }

  mjtNum l1[3], l2[3], p1[3], p2[3], p_o[3];
  S2D(l1, p_o, v1, va, vb);
  lincomb(p1, l1, 3, v1, va, vb, NULL);
  mjtNum d1 = dot3(p1, p1);

  S2D(l2, p_o, v2, vb, va);
  lincomb(p2, l2, 3, v2, vb, va, NULL);
  mjtNum d2 = dot3(p2, p2);

  if (d2 < d1) {
    replaceSimplex3(pt, obj1, obj2, v2i, vbi, vai);
  } else {
    replaceSimplex3(pt, obj1, obj2, v1i, vai, vbi);
  }
}


// return 1 if the origin and p3 are on the same side of the plane defined by p0, p1, p2
static int sameSide(const mjtNum p0[3], const mjtNum p1[3],
                    const mjtNum p2[3], const mjtNum p3[3]) {
    mjtNum diff1[3], diff2[3], diff3[3], diff4[3], n[3];
    sub3(diff1, p1, p0);
    sub3(diff2, p2, p0);
    cross3(n, diff1, diff2);

    sub3(diff3, p3, p0);
    mjtNum dot1 = dot3(n, diff3);

    scl3(diff4, p0, -1);
    mjtNum dot2 = dot3(n, diff4);
    if (dot1 > 0 && dot2 > 0) return 1;
    if (dot1 < 0 && dot2 < 0) return 1;
    return 0;
}


// return 1 if the origin is contained in the tetrahedron, 0 otherwise
static int testTetra(const mjtNum p0[3], const mjtNum p1[3],
                     const mjtNum p2[3], const mjtNum p3[3]) {
  return sameSide(p0, p1, p2, p3)
      && sameSide(p1, p2, p3, p0)
      && sameSide(p2, p3, p0, p1)
      && sameSide(p3, p0, p1, p2);
}


// matrix for 120 degrees rotation around given axis
static void rotmat(mjtNum R[9], const mjtNum axis[3]) {
  mjtNum n = norm3(axis);
  mjtNum u1 = axis[0] / n, u2 = axis[1] / n, u3 = axis[2] / n;
  const mjtNum sin = 0.86602540378;  // sin(120 deg)
  const mjtNum cos = -0.5;           // cos(120 deg)
  R[0] = cos + u1*u1*(1 - cos);
  R[1] = u1*u2*(1 - cos) - u3*sin;
  R[2] = u1*u3*(1 - cos) + u2*sin;
  R[3] = u2*u1*(1 - cos) + u3*sin;
  R[4] = cos + u2*u2*(1 - cos);
  R[5] = u2*u3*(1 - cos) - u1*sin;
  R[6] = u1*u3*(1 - cos) - u2*sin;
  R[7] = u2*u3*(1 - cos) + u1*sin;
  R[8] = cos + u3*u3*(1 - cos);
}


// return nonzero if the ray v1v2 intersects the triangle v3v4v5 within tolerance
static inline int rayTriangle(mjtNum det[3], const mjtNum v1[3], const mjtNum v2[3],
                              const mjtNum v3[3], const mjtNum v4[3], const mjtNum v5[3],
                              mjtNum tol) {
  mjtNum tmp[3], diff12[3], diff13[3], diff14[3], diff15[3];
  sub3(diff12, v2, v1);
  sub3(diff13, v3, v1);
  sub3(diff14, v4, v1);
  sub3(diff15, v5, v1);

  if (!det) det = tmp;
  det[0] = det3(diff13, diff14, diff12);
  det[1] = det3(diff14, diff15, diff12);
  det[2] = det3(diff15, diff13, diff12);

  if (det[0] >= tol && det[1] >= tol && det[2] >= tol) return 1;
  if (det[0] <= -tol && det[1] <= -tol && det[2] <= -tol) return -1;
  return 0;
}


// create a polytope from a 1-simplex (returns 0 on success)
static int polytope2(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2) {
  int v1i = insertVertex(pt, obj1, obj2, 0);
  int v2i = insertVertex(pt, obj1, obj2, 1);
  mjtNum *v1 = pt->verts[v1i].vert, *v2 = pt->verts[v2i].vert;

  mjtNum diff[3];
  sub3(diff, v2, v1);

  // find component with smallest magnitude (so cross product is largest)
  mjtNum value = mjMAX_LIMIT;
  int index = 0;
  for (int i = 0; i < 3; i++) {
    if (mju_abs(diff[i]) < value) {
      value = mju_abs(diff[i]);
      index = i;
    }
  }

  // cross product with best coordinate axis
  mjtNum e[3] = {0, 0, 0};
  e[index] = 1;
  mjtNum d1[3], d2[3], d3[3];
  cross3(d1, e, diff);

  // rotate around the line segment to get three more points spaced 120 degrees apart
  mjtNum R[9];
  rotmat(R, diff);

  mju_mulMatVec3(d2, R, d1);
  mju_mulMatVec3(d3, R, d2);

  // save vertices and get indices for each one
  int v3i = epaSupport(pt, obj1, obj2, d1, norm3(d1));
  int v4i = epaSupport(pt, obj1, obj2, d2, norm3(d2));
  int v5i = epaSupport(pt, obj1, obj2, d3, norm3(d3));

  mjtNum* v3 = pt->verts[v3i].vert;
  mjtNum* v4 = pt->verts[v4i].vert;
  mjtNum* v5 = pt->verts[v5i].vert;

  // if equator (v3, v4, v5) does not enclose [v1, v2], expand across the non-enclosing edge
  mjtNum det[3], diff2 = dot3(diff, diff);
  mjtNum tol = mjMINVAL * diff2 * mju_sqrt(diff2);
  if (!rayTriangle(det, v1, v2, v3, v4, v5, tol)) {
    // find equator edge (va, vb) with smallest signed volume; [v1, v2] lies on or outside it
    int vai = v5i, vbi = v3i, vci = v4i;
    if (det[0] <= det[1] && det[0] <= det[2]) {
      vai = v3i, vbi = v4i, vci = v5i;
    } else if (det[1] <= det[0] && det[1] <= det[2]) {
      vai = v4i, vbi = v5i, vci = v3i;
    }

    // outward normal d4 of plane (v1, v2, va, vb) pointing away from vc; a small 1e-3 tilt
    // along [v1, v2] toward vc's pole breaks axis-aligned support ties without shifting the
    // equatorial search direction
    mjtNum *va = pt->verts[vai].vert, *vb = pt->verts[vbi].vert, *vc = pt->verts[vci].vert;
    mjtNum edge[3], d4[3], d1c[3];
    sub3(edge, vb, va);
    sub3(d1c, vc, v1);
    cross3(d4, edge, diff);
    mjtNum sign = dot3(d1c, diff) >= diff2/2 ? (mjtNum)1e-3 : -(mjtNum)1e-3;
    addScl3(d4, d4, diff, sign * norm3(edge));

    // query new support vertex v6 and pop it so it can overwrite a vertex in-place
    int v6i = epaSupport(pt, obj1, obj2, d4, norm3(d4));
    pt->nverts--;
    Vertex v6 = pt->verts[v6i];

    // replace whichever equator vertex allows the new triangle to enclose [v1, v2]
    if (rayTriangle(NULL, v1, v2, v6.vert, vb, vc, tol)) {
      pt->verts[vai] = v6;
    } else if (rayTriangle(NULL, v1, v2, va, v6.vert, vc, tol)) {
      pt->verts[vbi] = v6;
    } else if (rayTriangle(NULL, v1, v2, va, vb, v6.vert, tol)) {
      pt->verts[vci] = v6;
    }
  }

  // set the polytope center
  for (int i = 0; i < 3; i++) {
    pt->center[i] = (mjtNum)0.2 * (v1[i] + v2[i] + v3[i] + v4[i] + v5[i]);
  }

  // build hexahedron
  if (attachFace(pt, v1i, v3i, v4i, 1, 3, 2) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v3i, v4i);
    return polytope3(pt, status, obj1, obj2, 0);
  }
  if (attachFace(pt, v1i, v5i, v3i, 2, 4, 0) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v5i, v3i);
    return polytope3(pt, status, obj1, obj2, 0);
  }
  if (attachFace(pt, v1i, v4i, v5i, 0, 5, 1) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v4i, v5i);
    return polytope3(pt, status, obj1, obj2, 0);
  }
  if (attachFace(pt, v2i, v4i, v3i, 5, 0, 4) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v3i, v4i);
    return polytope3(pt, status, obj1, obj2, 0);
  }
  if (attachFace(pt, v2i, v3i, v5i, 3, 1, 5) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v5i, v3i);
    return polytope3(pt, status, obj1, obj2, 0);
  }
  if (attachFace(pt, v2i, v5i, v4i, 4, 2, 3) < mjMINDIST2) {
    replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, v4i, v5i);
    return polytope3(pt, status, obj1, obj2, 0);
  }

  // check hexahedron is convex
  if (!rayTriangle(NULL, v1, v2, v3, v4, v5, 0)) {
    for (int i = 0; i < 6; i++) {
      if (mju_abs(pt->faces[i].dist2) < mjMINEPATOL2) {
        int vai = (i % 3 == 0) ? v3i : ((i % 3 == 1) ? v5i : v4i);
        int vbi = (i % 3 == 0) ? v4i : ((i % 3 == 1) ? v3i : v5i);
        replaceBestSimplex3(pt, obj1, obj2, v1i, v2i, vai, vbi);
        return polytope3(pt, status, obj1, obj2, 0);
      }
    }
    return mjEPA_P2_NONCONVEX;
  }

  // populate face map
  initFaceMap(pt, 6);
  return 0;
}


// compute the affine coordinates of p on the triangle v1v2v3
static void triAffineCoord(mjtNum lambda[3], const mjtNum v1[3], const mjtNum v2[3],
                           const mjtNum v3[3], const mjtNum p[3]) {
  // compute minors as in S2D
  mjtNum d21[3] = {v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]};
  mjtNum d31[3] = {v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]};
  mjtNum M_14 = d21[1]*d31[2] - d21[2]*d31[1];
  mjtNum M_24 = d21[0]*d31[2] - d21[2]*d31[0];
  mjtNum M_34 = d21[0]*d31[1] - d21[1]*d31[0];

  // exclude one of the axes with the largest projection of the simplex using the computed minors
  int x, y;
  mjtNum mu1 = mju_abs(M_14), mu2 = mju_abs(M_24), mu3 = mju_abs(M_34);
  if (mu1 >= mu2 && mu1 >= mu3) {
    x = 1;
    y = 2;
  } else if (mu2 >= mu3) {
    x = 0;
    y = 2;
  } else {
    x = 0;
    y = 1;
  }

  mjtNum d1[2] = {v1[x] - p[x], v1[y] - p[y]};
  mjtNum d2[2] = {v2[x] - p[x], v2[y] - p[y]};
  mjtNum d3[2] = {v3[x] - p[x], v3[y] - p[y]};

  // C31 corresponds to the signed area of 2-simplex: (p, v2, v3)
  mjtNum C31 = d2[0]*d3[1] - d3[0]*d2[1];

  // C32 corresponds to the signed area of 2-simplex: (p, v1, v3)
  mjtNum C32 = d3[0]*d1[1] - d1[0]*d3[1];

  // C33 corresponds to the signed area of 2-simplex: (p, v1, v2)
  mjtNum C33 = d1[0]*d2[1] - d2[0]*d1[1];

  // compute affine coordinates
  mjtNum m_det = C31 + C32 + C33;
  if (m_det == 0) {
    lambda[0] = lambda[1] = lambda[2] = -1;
    return;
  }
  lambda[0] = C31 / m_det;
  lambda[1] = C32 / m_det;
  lambda[2] = C33 / m_det;
}


// return true if point p and triangle v1v2v3 intersect
static int triPointIntersect(const mjtNum v1[3], const mjtNum v2[3], const mjtNum v3[3],
                             const mjtNum p[3]) {
  mjtNum lambda[3];
  triAffineCoord(lambda, v1, v2, v3, p);
  if (lambda[0] < 0 || lambda[1] < 0 || lambda[2] < 0) {
    return 0;
  }
  mjtNum pr[3], diff[3];
  pr[0] = v1[0]*lambda[0] + v2[0]*lambda[1] + v3[0]*lambda[2];
  pr[1] = v1[1]*lambda[0] + v2[1]*lambda[1] + v3[1]*lambda[2];
  pr[2] = v1[2]*lambda[0] + v2[2]*lambda[1] + v3[2]*lambda[2];
  sub3(diff, pr, p);
  return norm3(diff) < mjMINVAL;
}


// recover hexahedron or tetrahedron when ray v4v5 misses interior of triangle v1v2v3;
// return 1 if hexahedron, 0 if tetrahedron
static inline int recoverHexa(int idx[5], const mjtNum det[3]) {
  int i1 = idx[0], i2 = idx[1], i3 = idx[2], i4 = idx[3], i5 = idx[4];

  // if [v4, v5] crosses outside a single equator edge, that edge pierces the triangle
  // formed by the remaining equator vertex and (v4, v5); swap poles and equator
  if (det[0] > 0 && det[1] < -mjMINVAL && det[2] < -mjMINVAL) {
    idx[0] = i3, idx[1] = i5, idx[2] = i4, idx[3] = i1, idx[4] = i2;
    return 1;
  }
  if (det[1] > 0 && det[2] < -mjMINVAL && det[0] < -mjMINVAL) {
    idx[0] = i1, idx[1] = i5, idx[2] = i4, idx[3] = i2, idx[4] = i3;
    return 1;
  }
  if (det[2] > 0 && det[0] < -mjMINVAL && det[1] < -mjMINVAL) {
    idx[0] = i2, idx[1] = i5, idx[2] = i4, idx[3] = i3, idx[4] = i1;
    return 1;
  }

  // since det[0] + det[1] + det[2] < 0, when two volumes are positive the remaining negative
  // volume selects the outer tetrahedron containing the 5th vertex in its interior
  // (or the non-degenerate tetrahedron when a volume is near zero)
  if (det[0] <= det[1] && det[0] <= det[2]) {
    idx[0] = i1, idx[1] = i2;
  } else if (det[1] <= det[0] && det[1] <= det[2]) {
    idx[0] = i2, idx[1] = i3;
  } else {
    idx[0] = i3, idx[1] = i1;
  }
  return 0;
}


// create a polytope from a 2-simplex (returns 0 on success)
static int polytope3(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2,
                     int allow_p2) {
  // save vertices and get indices for each one
  int v1i = insertVertex(pt, obj1, obj2, 0);
  int v2i = insertVertex(pt, obj1, obj2, 1);
  int v3i = insertVertex(pt, obj1, obj2, 2);
  const mjtNum* v1 = pt->verts[v1i].vert,
               *v2 = pt->verts[v2i].vert,
               *v3 = pt->verts[v3i].vert;

  // get normals in both directions
  mjtNum diff1[3], diff2[3], n[3], n_neg[3];
  sub3(diff1, v2, v1);
  sub3(diff2, v3, v1);
  cross3(n, diff1, diff2);
  mjtNum n_norm = norm3(n);
  if (n_norm < mjMINVAL) {
    return mjEPA_P3_BAD_NORMAL;
  }

  // negative of triangle normal n
  scl3(n_neg, n, -1);

  int v5i = epaSupport(pt, obj1, obj2, n_neg, n_norm);
  int v4i = epaSupport(pt, obj1, obj2, n, n_norm);
  const mjtNum* v4 = pt->verts[v4i].vert;
  const mjtNum* v5 = pt->verts[v5i].vert;

  // check that v4 is not contained in the 2-simplex
  if (triPointIntersect(v1, v2, v3, v4)) {
    return mjEPA_P3_INVALID_V4;
  }

  // check that v5 is not contained in the 2-simplex
  if (triPointIntersect(v1, v2, v3, v5)) {
    return mjEPA_P3_INVALID_V5;
  }

  // check that v4 and v5 are not coplanar with the 2-simplex
  mjtNum d4[3], d5[3];
  sub3(d4, v4, v1);
  sub3(d5, v5, v1);
  if (dot3(n, d4) < mjMINEPATOL*n_norm || dot3(n_neg, d5) < mjMINEPATOL*n_norm) {
    return mjEPA_P3_ORIGIN_ON_FACE;
  }

  // check convexity of the hexahedron formed by poles (v4, v5) and equator (v1, v2, v3)
  mjtNum det[3];
  int idx[5] = {v1i, v2i, v3i, v4i, v5i}, is_hexa = 1;

  // if hexahedron is not convex, try to recover a new hexahedron or a tetrahedron
  // from convex hull
  if (!rayTriangle(det, v4, v5, v1, v2, v3, 0)) {
    is_hexa = recoverHexa(idx, det);
    v1 = pt->verts[idx[0]].vert;
    v2 = pt->verts[idx[1]].vert;
    v3 = pt->verts[idx[2]].vert;
    v4 = pt->verts[idx[3]].vert;
    v5 = pt->verts[idx[4]].vert;
  }

  mjtNum dist0, dist1, dist2, dist3, dist4 = mjMAX_LIMIT, dist5 = mjMAX_LIMIT;
  if (is_hexa) {
    // set the polytope center
    for (int i = 0; i < 3; i++) {
      pt->center[i] = (mjtNum)0.2 * (v1[i] + v2[i] + v3[i] + v4[i] + v5[i]);
    }

    // create hexahedron for EPA
    dist0 = attachFace(pt, idx[3], idx[0], idx[1], 1, 3, 2);
    dist1 = attachFace(pt, idx[3], idx[2], idx[0], 2, 4, 0);
    dist2 = attachFace(pt, idx[3], idx[1], idx[2], 0, 5, 1);
    dist3 = attachFace(pt, idx[4], idx[1], idx[0], 5, 0, 4);
    dist4 = attachFace(pt, idx[4], idx[0], idx[2], 3, 1, 5);
    dist5 = attachFace(pt, idx[4], idx[2], idx[1], 4, 2, 3);
  } else {
    // set the polytope center
    add3(pt->center, v1, v2);
    add3(pt->center, pt->center, v4);
    add3(pt->center, pt->center, v5);
    scl3(pt->center, pt->center, 0.25);

    // create tetrahedron for EPA
    dist0 = attachFace(pt, idx[0], idx[1], idx[3], 1, 3, 2);
    dist1 = attachFace(pt, idx[0], idx[4], idx[1], 2, 3, 0);
    dist2 = attachFace(pt, idx[0], idx[3], idx[4], 0, 3, 1);
    dist3 = attachFace(pt, idx[4], idx[3], idx[1], 2, 0, 1);
  }

  if (dist0 < mjMINDIST3 || dist1 < mjMINDIST3 || dist2 < mjMINDIST3 ||
      dist3 < mjMINDIST3 || dist4 < mjMINDIST3 || dist5 < mjMINDIST3) {
    if (allow_p2) {
      if (originOnEdge(pt->verts[v1i].vert, pt->verts[v2i].vert)) {
        replaceSimplex2(pt, obj1, obj2, v1i, v2i);
        return polytope2(pt, status, obj1, obj2);
      }
      if (originOnEdge(pt->verts[v2i].vert, pt->verts[v3i].vert)) {
        replaceSimplex2(pt, obj1, obj2, v2i, v3i);
        return polytope2(pt, status, obj1, obj2);
      }
      if (originOnEdge(pt->verts[v3i].vert, pt->verts[v1i].vert)) {
        replaceSimplex2(pt, obj1, obj2, v3i, v1i);
        return polytope2(pt, status, obj1, obj2);
      }
    }
    return mjEPA_P3_ORIGIN_ON_FACE;
  }

  // verify that the polytope contains the origin
  mjtNum tol2 = status->tolerance * status->tolerance;
  if (is_hexa) {
    if ((!sameSide(v4, v1, v2, v3) && dist0 >= tol2) ||
        (!sameSide(v4, v3, v1, v2) && dist1 >= tol2) ||
        (!sameSide(v4, v2, v3, v1) && dist2 >= tol2) ||
        (!sameSide(v5, v2, v1, v3) && dist3 >= tol2) ||
        (!sameSide(v5, v1, v3, v2) && dist4 >= tol2) ||
        (!sameSide(v5, v3, v2, v1) && dist5 >= tol2)) {
      return mjEPA_P3_MISSING_ORIGIN;
    }
  } else {
    if ((!sameSide(v1, v2, v4, v5) && dist0 >= tol2) ||
        (!sameSide(v1, v5, v2, v4) && dist1 >= tol2) ||
        (!sameSide(v1, v4, v5, v2) && dist2 >= tol2) ||
        (!sameSide(v5, v4, v2, v1) && dist3 >= tol2)) {
      return mjEPA_P3_MISSING_ORIGIN;
    }
  }

  // populate face map
  initFaceMap(pt, pt->nfaces);
  return 0;
}


// create a polytope from a 3-simplex (returns 0 on success)
static int polytope4(Polytope* pt, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2) {
  int v1 = insertVertex(pt, obj1, obj2, 0);
  int v2 = insertVertex(pt, obj1, obj2, 1);
  int v3 = insertVertex(pt, obj1, obj2, 2);
  int v4 = insertVertex(pt, obj1, obj2, 3);

  // set the polytope center
  add3(pt->center, pt->verts[v1].vert, pt->verts[v2].vert);
  add3(pt->center, pt->center, pt->verts[v3].vert);
  add3(pt->center, pt->center, pt->verts[v4].vert);
  scl3(pt->center, pt->center, 0.25);

  // if the origin is on a face, replace the 3-simplex with a 2-simplex
  mjtNum dist0 = attachFace(pt, v1, v2, v3, 1, 3, 2);
  if (dist0 < mjMINDIST4) {
    replaceSimplex3(pt, obj1, obj2, v1, v2, v3);
    return polytope3(pt, status, obj1, obj2, 1);
  }
  mjtNum dist1 = attachFace(pt, v1, v4, v2, 2, 3, 0);
  if (dist1 < mjMINDIST4) {
    replaceSimplex3(pt, obj1, obj2, v1, v4, v2);
    return polytope3(pt, status, obj1, obj2, 1);
  }
  mjtNum dist2 = attachFace(pt, v1, v3, v4, 0, 3, 1);
  if (dist2 < mjMINDIST4) {
    replaceSimplex3(pt, obj1, obj2, v1, v3, v4);
    return polytope3(pt, status, obj1, obj2, 1);
  }
  mjtNum dist3 = attachFace(pt, v4, v3, v2, 2, 0, 1);
  if (dist3 < mjMINDIST4) {
    replaceSimplex3(pt, obj1, obj2, v4, v3, v2);
    return polytope3(pt, status, obj1, obj2, 1);
  }

  // numerically verify that the origin lies in the tetrahedron interior
  if (!testTetra(pt->verts[v1].vert, pt->verts[v2].vert, pt->verts[v3].vert, pt->verts[v4].vert)) {
    mjtNum dmin = dist0;
    int t1 = v1, t2 = v2, t3 = v3;
    if (dist1 < dmin) dmin = dist1, t1 = v1, t2 = v4, t3 = v2;
    if (dist2 < dmin) dmin = dist2, t1 = v1, t2 = v3, t3 = v4;
    if (dist3 < dmin) dmin = dist3, t1 = v4, t2 = v3, t3 = v2;
    if (dmin < mjMINEPATOL2) {
      replaceSimplex3(pt, obj1, obj2, t1, t2, t3);
      return polytope3(pt, status, obj1, obj2, 1);
    }
    return mjEPA_P4_MISSING_ORIGIN;
  }

  // populate face map
  initFaceMap(pt, 4);
  return 0;
}


// copy support vertex i from obj1 and obj2 into polytope and return its index
static inline int insertVertex(Polytope* pt, const mjCCDObj* obj1, const mjCCDObj* obj2, int i) {
  int n = pt->nverts++;
  Vertex* v = &pt->verts[n];
  copy3(v->vert1, obj1->suppvert + 3*i);
  copy3(v->vert2, obj2->suppvert + 3*i);
  sub3(v->vert, v->vert1, v->vert2);
  v->index1 = obj1->suppind[i];
  v->index2 = obj2->suppind[i];
  return n;
}


// delete face from map and mark it deleted from polytope
static void deleteFace(Polytope* pt, Face* face) {
  if (face->index >= 0) {
    pt->map[face->index] = pt->map[--pt->nmap];
    pt->map[face->index]->index = face->index;
  }
  face->index = -2;  // mark face as deleted from map and polytope
}


// return max number of faces that can be stored in polytope
static inline int maxFaces(const Polytope* pt) {
  return pt->maxfaces - pt->nfaces;
}


// attach a face to the polytope with the given vertex indices; return squared distance to origin
static inline mjtNum attachFace(Polytope* pt, int v1, int v2, int v3,
                                int adj1, int adj2, int adj3) {
  Face* face = &pt->faces[pt->nfaces++];
  face->verts = v1 + (v2 << 10) + (v3 << 20);

  // adjacent faces
  face->adj[0] = adj1;
  face->adj[1] = adj2;
  face->adj[2] = adj3;

  // compute witness point v
  int ret = projectOriginPlane(face->v, pt->verts[v3].vert, pt->verts[v2].vert, pt->verts[v1].vert);
  if (ret) {
    face->dist2 = 0;
    face->index = -2;
    return 0;
  }

  mjtNum dist2 = dot3(face->v, face->v);

  // ensure projection points outward from the polytope; negate dist2 if origin is outside face
  mjtNum outward[3];
  sub3(outward, pt->verts[v1].vert, pt->center);
  if (dot3(face->v, outward) < 0) {
    scl3(face->v, face->v, -1);
    face->dist2 = -dist2;
  } else {
    face->dist2 = dist2;
  }
  face->index = -1;

  return dist2;
}


// add an edge to the horizon; return number of edges added
static inline int addEdge(Polytope* pt, int index, int edge) {
  // always increment nedges so we can produce a useful warning if threshold is exceeded
  int i = pt->horizon.nedges++;
  if (i < pt->horizon.maxedges) {
    pt->horizon.edges[i] = edge;
    pt->horizon.indices[i] = index;
    return 1;
  }
  return 0;
}


// get edge index where vertex lies
static inline int getEdge(const Face* face, int vertex) {
  int verts[3] = EPA_VERT_EXPAND(face->verts);
  if (verts[0] == vertex) return 0;
  if (verts[1] == vertex) return 1;
  return 2;
}


// recursive call to build horizon; return 1 if face is visible from w otherwise 0
static int horizonRec(Polytope* pt, Face* face, int e) {
  // v is visible from w so it is deleted and adjacent faces are checked
  mjtNum diff = dot3(face->v, pt->horizon.w) - face->dist2;
  if (diff > mjMINVAL) {
    // vis_tol = max(mjMINEPATOL * sqrt(|dist2|), mjMINVAL); in f64 mjMINEPATOL == mjMINVAL,
    // so sqrt is only needed when |dist2| > 1
    mjtNum abs_dist2 = mju_abs(face->dist2);
#ifndef mjUSESINGLE
    if (abs_dist2 > 1)
#endif
    {
      mjtNum tol = mjMINEPATOL * mju_sqrt(abs_dist2);
      if (diff <= (tol > mjMINVAL ? tol : mjMINVAL)) {
        return 0;
      }
    }

    // recursively search the adjacent faces on the next two edges
    return walkHorizonEdges(pt, face, e + 1, 2, 1);
  }
  return 0;
}


// delete face and recurse over count adjacent edges starting at start; return ok_ret or -1
static int walkHorizonEdges(Polytope* pt, Face* face, int start, int count, int ok_ret) {
  int verts[3] = EPA_VERT_EXPAND(face->verts);
  deleteFace(pt, face);
  int ret = ok_ret;
  for (int k=0; k < count; k++) {
    int i = (start + k) % 3;
    Face* adjFace = &pt->faces[face->adj[i]];
    if (adjFace->index > -2) {
      int adjEdge = getEdge(adjFace, verts[(i + 1) % 3]);
      int r = horizonRec(pt, adjFace, adjEdge);
      if (r < 0 || (!r && !addEdge(pt, face->adj[i], adjEdge))) {
        ret = -1;
      }
    }
  }
  return ret;
}


// create horizon given the face as starting point; return 0 on success
static int horizon(Polytope* pt, Face* face) {
  return walkHorizonEdges(pt, face, 0, 3, 0);
}


// scan live faces for the positive ray exit along unit outward normal dir (Moller-Trumbore);
// returns replacement face, updating lambda and dist when a hit within mjWITNESSTOL is found
static Face* rayExitFace(const Polytope* pt, const Face* orig, const mjtNum dir[3],
                         mjtNum lambda[3], mjtNum* dist) {
  Face* best = NULL;
  mjtNum best_lambda[3] = {0, 0, 0};
  mjtNum best_min = -mjWITNESSTOL;
  mjtNum best_t = 0;

  // scan active map faces newest-first (coplanar ties), then remaining live faces newest-first;
  // when nmap == 0 (e.g. aborted attachFace), map indices may be stale so scan all live faces
  int nmap = pt->nmap;
  for (int i=-nmap; i < pt->nfaces; i++) {
    Face* fi = i < 0 ? pt->map[-1-i] : pt->faces + (pt->nfaces - 1 - i);
    if (fi == orig || fi->index <= -2 || (i >= 0 && nmap > 0 && fi->index >= 0)) {
      continue;
    }
    int fv[3] = EPA_VERT_EXPAND(fi->verts);
    const mjtNum* u0 = pt->verts[fv[0]].vert;
    const mjtNum* u1 = pt->verts[fv[1]].vert;
    const mjtNum* u2 = pt->verts[fv[2]].vert;
    mjtNum e1[3], e2[3], pvec[3], tvec[3], qvec[3];
    sub3(e1, u1, u0);
    sub3(e2, u2, u0);
    cross3(pvec, dir, e2);
    mjtNum det = dot3(e1, pvec);

    // flip tvec with det so det > 0, keeping num_u, num_v, and num_t consistently signed
    if (det < 0) {
      det = -det;
      copy3(tvec, u0);
    } else if (det > 0) {
      scl3(tvec, u0, -1);
    } else {
      continue;
    }

    // reject out-of-bounds barycentric numerators before dividing (2x slack guards rounding)
    mjtNum tol = 2 * mjWITNESSTOL * det;
    mjtNum num_u = dot3(tvec, pvec);
    if (!(num_u >= -tol && num_u <= det + 2*tol)) {
      continue;
    }
    cross3(qvec, tvec, e1);
    mjtNum num_v = dot3(dir, qvec);
    if (!(num_v >= -tol && num_u + num_v <= det + tol)) {
      continue;
    }

    // allow t == 0 only when the origin lies on the original face plane; reject infinite det
    mjtNum num_t = dot3(e2, qvec);
    if (!(num_t > 0 || (num_t == 0 && orig->dist2 == 0)) || !isfinite(det)) {
      continue;
    }

    // divide directly (avoid 1/det overflow on subnormal det) and reject non-finite hits
    mjtNum t = num_t / det;
    mjtNum lu = num_u / det;
    mjtNum lv = num_v / det;
    mjtNum lw = 1 - lu - lv;
    mjtNum chk = t + lu + lv + lw;
    if (!isfinite(chk)) {
      continue;
    }
    mjtNum lmin = lw < lu ? lw : lu;
    if (lv < lmin) lmin = lv;
    if (lmin >= -mjWITNESSTOL && (!best || lmin > best_min)) {
      best_min = lmin;
      best = fi;
      best_lambda[0] = lw;
      best_lambda[1] = lu;
      best_lambda[2] = lv;
      best_t = t;
      if (lmin >= 0) {
        break;
      }
    }
  }
  if (best) {
    copy3(lambda, best_lambda);

    // deepen distance to the coplanar ray exit if the hit stays inside the face within rounding
    if (best_min >= -mjMINEPATOL && best_t > -(*dist)) {
      *dist = -best_t;
    }
  }
  return best;
}


// recover witness points from EPA polytope; updates *face_out when the witness exits outside
// along unit outward normal dir (if non-NULL), avoiding extrapolation outside convex hulls
static mjtNum epaWitness(const Polytope* pt, Face** face_out, const mjtNum* dir, mjtNum dist,
                         mjtNum x1[3], mjtNum x2[3]) {
  // compute affine coordinates for witness points on plane defined by face
  Face* face = *face_out;
  mjtNum lambda[3];
  int verts[3] = EPA_VERT_EXPAND(face->verts);
  Vertex* v1 = pt->verts + verts[0];
  Vertex* v2 = pt->verts + verts[1];
  Vertex* v3 = pt->verts + verts[2];
  triAffineCoord(lambda, v1->vert, v2->vert, v3->vert, face->v);

  if (!(lambda[0] >= 0 && lambda[1] >= 0 && lambda[2] >= 0)) {
    // scan live faces only when witness falls noticeably outside (skip minor rounding noise)
    if (dir && !(lambda[0] >= -mjWITNESSTOL && lambda[1] >= -mjWITNESSTOL &&
                 lambda[2] >= -mjWITNESSTOL)) {
      Face* hit = rayExitFace(pt, face, dir, lambda, &dist);
      if (hit) {
        *face_out = hit;
        int bv[3] = EPA_VERT_EXPAND(hit->verts);
        v1 = pt->verts + bv[0];
        v2 = pt->verts + bv[1];
        v3 = pt->verts + bv[2];
      }
    }

    // clamp any residual negative or NaN weights so witness points stay inside both convex hulls
    if (!(lambda[0] >= 0 && lambda[1] >= 0 && lambda[2] >= 0)) {
      mjtNum sum = 0;
      for (int i=0; i < 3; i++) {
        lambda[i] = lambda[i] > 0 ? lambda[i] : 0;
        sum += lambda[i];
      }
      if (sum > 0 && isfinite(sum)) {
        scl3(lambda, lambda, 1 / sum);
      } else {
        lambda[0] = lambda[1] = lambda[2] = (mjtNum)1/3;
      }
    }
  }

  // witness point on geom 1
  lincomb(x1, lambda, 3, v1->vert1, v2->vert1, v3->vert1, NULL);

  // witness point on geom 2
  lincomb(x2, lambda, 3, v1->vert2, v2->vert2, v3->vert2, NULL);

  return dist;
}


// return a face of the expanded polytope that best approximates the penetration depth
// witness points are in status->{x1, x2}
static Face* epa(mjCCDStatus* status, Polytope* pt, mjCCDObj* obj1, mjCCDObj* obj2) {
  mjtNum upper = mjMAX_LIMIT, upper2 = mjMAX_LIMIT, best_upper = mjMAX_LIMIT, lower2;
  Face* face = NULL, *best_face = NULL;  // face closest to origin
  int discrete = discreteGeom(obj1) && discreteGeom(obj2);

  // discrete geoms return in a finite number of iterations, a non-zero tolerance avoids
  // absurdly small lower and upper bounds
  mjtNum tolerance = discrete ? mjMINEPATOL : status->tolerance;
  mjtNum sqrt_max = mju_sqrt(mjMAX_LIMIT);

  int k, kmax = status->max_iterations < mjEPA_MAXITER ? status->max_iterations : mjEPA_MAXITER;
  for (k = 0; k < kmax; k++) {
    // find the face closest to the origin (lower bound for penetration depth)
    face = NULL;
    lower2 = mjMAX_LIMIT;
    for (int i = 0; i < pt->nmap; i++) {
      if (pt->map[i]->dist2 < lower2) {
        face = pt->map[i];
        lower2 = face->dist2;
      }
    }

    // face not valid, return best face found so far
    if (lower2 > upper2 || !face) {
      face = best_face;
      if (!face) {
        status->epa_status = mjEPA_NOCONTACT;
      }
      break;
    }

    // check if lower bound is 0
    if (lower2 == 0) {
      mju_warning("EPA: origin lies on affine hull of face");
      break;
    }

    // compute support point w from the closest face's normal
    mjtNum vnorm = mju_sqrt(mju_abs(lower2));
    mjtNum lower = lower2 >= 0 ? vnorm : -vnorm;
    int wi = epaSupport(pt, obj1, obj2, face->v,
                        (discrete && safeDirNorm(vnorm)) ? -1 : vnorm);
    const Vertex* w = pt->verts + wi;
    mjtNum upper_k = dot3(face->v, w->vert) / vnorm;  // upper bound for kth iteration
    if (upper_k < upper) {
      upper = upper_k;
      if (upper > 0) {
        mjtNum upper_max = upper + mjMINEPATOL * (1 + upper);
        upper2 = upper_max < sqrt_max ? upper_max * upper_max : mjMAX_LIMIT;
      }
    }
    if (lower >= 0 && (!best_face || upper_k < best_upper)) {
      best_upper = upper_k;
      best_face = face;
    }
    if (upper <= 0) {
      face = NULL;
      status->epa_status = mjEPA_NOCONTACT;
      break;
    }
    if (lower >= 0 && upper_k - lower < tolerance) {
      break;
    }

    // check if vertex w is a repeated support point
    if (discrete) {
      int i = 0, nverts = pt->nverts - 1;
      for (; i < nverts; i++) {
        if (w->index1 == pt->verts[i].index1 && w->index2 == pt->verts[i].index2) {
          break;
        }
      }
      if (i != nverts) {
        break;
      }
    }

    pt->horizon.w = w->vert;
    if (horizon(pt, face) < 0) {
      mju_warning(
          "EPA: out of memory for horizon edges on expanding polytope, "
          "set ccd_iterations to at least %d",
          pt->horizon.nedges + 11);
      face = NULL;
      break;
    }

    // unrecoverable numerical issue; at least one face was deleted so nedges is 3 or more
    if (pt->horizon.nedges < 3) {
      face = NULL;
      break;
    }

    // insert w as new vertex and attach faces along the horizon
    int nfaces = pt->nfaces, nedges = pt->horizon.nedges;

    // check if there's enough memory to store new faces
    if (nedges > maxFaces(pt)) {
      mju_warning("EPA: out of memory for faces on expanding polytope");
      break;
    }

    // allow small numerical slack on lower2 so rounding in projectOriginPlane does not drop faces
    mjtNum lower_min = lower - mjMINEPATOL * (1 + vnorm);
    mjtNum lower2_min = lower_min > 0 ? lower_min * lower_min : 0;

    // attach new faces around the horizon
    for (int i=0; i < nedges; i++) {
      int prev = nfaces + (i == 0 ? nedges - 1 : i - 1);
      int cur = nfaces + i;
      int next = nfaces + (i + 1) % nedges;

      int hznIndex = pt->horizon.indices[i], hznEdge = pt->horizon.edges[i];
      Face* hznFace = &pt->faces[hznIndex];
      int hznVerts[3] = EPA_VERT_EXPAND(hznFace->verts);
      int v1 = hznVerts[hznEdge];
      int v2 = hznVerts[(hznEdge + 1) % 3];
      hznFace->adj[hznEdge] = cur;
      if (attachFace(pt, wi, v2, v1, prev, hznIndex, next) == 0) {
        pt->nmap = 0;
        break;
      }

      // store face in map
      Face* newFace = &pt->faces[pt->nfaces - 1];
      if (newFace->dist2 <= upper2 && (lower2 < 0 || newFace->dist2 >= lower2_min)) {
        int idx = pt->nmap++;
        pt->map[idx] = newFace;
        pt->map[idx]->index = idx;
      }
    }
    pt->horizon.nedges = 0;  // clear horizon

    // no face candidates left
    if (!pt->nmap) {
      face = best_face;
      if (!face) {
        status->epa_status = mjEPA_NOCONTACT;
      }
      break;
    }
  }

  status->epa_iterations = k;
  if (face && face->dist2 < 0) {
    face = NULL;
    status->epa_status = mjEPA_NOCONTACT;
  }
  if (face) {
    const mjtNum* dir_ptr = NULL;
    mjtNum d = face->dist2 > 0 ? mju_sqrt(face->dist2) : 0;
    if (d > 0) {
      scl3(status->normal, face->v, 1 / d);
      dir_ptr = status->normal;
    }
    status->dist[0] = epaWitness(pt, &face, dir_ptr, -d, status->x1, status->x2);
    status->nx = 1;
    int verts[3] = EPA_VERT_EXPAND(face->verts);
    copySimplex(pt, obj1, obj2, verts, 3);
  } else {
    status->nx = 0;
    status->dist[0] = 0;
  }
  return face;
}


//-------------------------------------------- MultiCCD --------------------------------------------

// compute area of a quadrilateral (helper for hull4)
static inline mjtNum area4(const mjtNum* hull, int a, int b, int c, int d) {
  mjtNum ca[3], db[3], cross[3];
  sub3(ca, hull + 3*a, hull + 3*c);
  sub3(db, hull + 3*b, hull + 3*d);
  cross3(cross, ca, db);
  return norm3(cross)/2;
}


// prune a convex hull to a maximum area convex quadrilateral
static inline void hull4(int res[4], const mjtNum* hull, int nhull) {
  int a = 0, b = 1, c = 2, d = 3;
  res[0] = 0, res[1] = 1, res[2] = 2, res[3] = 3;
  mjtNum m = area4(hull, a, b, c, d), m_next;
  for (; a < nhull; a++) {
    // keep a, b, c, d distinct and in cyclic order
    if (b == a) {
      b = (b + 1) % nhull;
      if (c == b) {
        c = (c + 1) % nhull;
        if (d == c) {
          d = (d + 1) % nhull;
        }
      }
    }
    while (1) {
      int d_next = (d + 1) % nhull;
      if (d_next == a) {
        break;
      }
      m_next = area4(hull, a, b, c, d_next);
      if (m_next <= m) {
        break;
      }
      d = d_next, m = m_next;
      res[0] = a, res[1] = b, res[2] = c, res[3] = d;
      while (1) {
        int c_next = (c + 1) % nhull;
        if (c_next == d) {
          break;
        }
        m_next = area4(hull, a, b, c_next, d);
        if (m_next <= m) {
          break;
        }
        c = c_next, m = m_next;
        res[0] = a, res[1] = b, res[2] = c, res[3] = d;
      }
      while (1) {
        int b_next = (b + 1) % nhull;
        if (b_next == c) {
          break;
        }
        m_next = area4(hull, a, b_next, c, d);
        if (m_next <= m) {
          break;
        }
        b = b_next, m = m_next;
        res[0] = a, res[1] = b, res[2] = c, res[3] = d;
      }
    }
  }
}


// find the normal of a plane perpendicular to the face (given by its normal n) and intersecting the
// face edge (v1, v2)
static mjtNum planeNormal(mjtNum res[3], const mjtNum v1[3], const mjtNum v2[3],
                          const mjtNum n[3]) {
  mjtNum v3[3], diff1[3], diff2[3];
  add3(v3, v1, n);
  sub3(diff1, v2, v1);
  sub3(diff2, v3, v1);
  cross3(res, diff1, diff2);

  // normalize isn't needed (cancelled out), but done to avoid asymmetric rounding later on
  mju_normalize3(res);
  return dot3(res, v1);
}


// find what side of a plane a point p lies
static int halfspace(const mjtNum a[3], const mjtNum n[3], const mjtNum p[3]) {
  mjtNum diff[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
  return dot3(diff, n) > -mjMINVAL;
}


// compute witness points on face (given by point p and normal n) from clipped vertex
static inline mjtNum witnessOnFace(mjtNum* restrict w1, mjtNum* restrict w2,
                                   const mjtNum* restrict v, const mjtNum* restrict p,
                                   const mjtNum* restrict n, const mjtNum* restrict dir) {
  mjtNum d[3] = {v[0] - p[0], v[1] - p[1], v[2] - p[2]};
  mjtNum dn = dot3(d, n);
  addScl3(w1, v, n, -dn);
  mjtNum dist = -dn * dot3(n, dir);
  addScl3(w2, w1, dir, -dist);
  return dist;
}


// return parameter t in [0, 1] where segment PQ intersects plane (p, pn), or mjMAXVAL if parallel
static inline mjtNum planeIntersect(const mjtNum p[3], const mjtNum pn[3],
                                    const mjtNum P[3], const mjtNum Q[3]) {
  mjtNum dP[3], dQ[3];
  sub3(dP, P, p);
  sub3(dQ, Q, p);
  mjtNum distP = dot3(dP, pn);
  mjtNum distQ = dot3(dQ, pn);
  mjtNum denom = distP - distQ;
  if (denom == 0) {
    return mjMAXVAL;
  }
  mjtNum t = distP / denom;
  // clamp t to [0, 1]
  return t < 0 ? 0 : (t > 1 ? 1 : t);
}


// prune vertices with distance from face1 exceeding margin in place, return count kept
static inline int pruneMargin(mjtNum* verts, int nverts, const mjtNum face1[3],
                              const mjtNum n[3], mjtNum margin) {
  int cnt = 0;
  for (int i = 0; i < nverts; i++) {
    mjtNum diff[3];
    sub3(diff, verts + 3*i, face1);
    if (dot3(diff, n) <= margin) {
      if (cnt != i) {
        copy3(verts + 3*cnt, verts + 3*i);
      }
      cnt++;
    }
  }
  return cnt;
}


// clip a 2-vertex edge against a convex polygon (or plane if nface1 == 0),
// return number of contacts written
static inline int edgeClip(mjtNum* x1, mjtNum* x2, mjtNum* dist, int nconmax,
                           const mjtNum* face1, int nface1, const mjtNum* edge,
                           const mjtNum n[3], const mjtNum dir[3], mjtNum margin) {
  if (nface1 != 0 && nface1 < 3) {
    return 0;
  }
  mjtNum clipped[6];
  copy3(clipped + 0, edge + 0);
  copy3(clipped + 3, edge + 3);

  // loop over each edge of the face
  for (int i = 0; i < nface1; i++) {
    const mjtNum* P = face1 + 3*i;
    const mjtNum* Q = face1 + 3*((i + 1 < nface1) ? i + 1 : 0);
    mjtNum pn[3];
    planeNormal(pn, P, Q, n);

    // determine if clipped endpoints are in the halfspace of the clipping edge
    int inside1 = halfspace(P, pn, clipped + 0);
    int inside2 = halfspace(P, pn, clipped + 3);

    // edge entirely outside the clipping edge, no contacts
    if (!inside1 && !inside2) {
      return 0;
    }

    // edge entirely inside the clipping edge, keep as is
    if (inside1 && inside2) {
      continue;
    }

    // replace the outside endpoint with the intersection with the clipping edge
    mjtNum t = planeIntersect(P, pn, clipped + 0, clipped + 3);
    if (t != mjMAXVAL) {
      mjtNum PQ[3];
      sub3(PQ, clipped + 3, clipped + 0);
      addScl3(inside1 ? clipped + 3 : clipped + 0, clipped + 0, PQ, t);
    }
  }

  // prune endpoints beyond margin
  int nclipped = pruneMargin(clipped, 2, face1, n, margin);

  // collapse coincident endpoints to one contact
  if (nclipped == 2) {
    mjtNum diff[3];

    // bound ULP scale by max of edge length and world coordinate magnitudes
    mjtNum s0 = dot3(clipped + 0, clipped + 0);
    mjtNum s1 = dot3(clipped + 3, clipped + 3);
    sub3(diff, edge + 3, edge + 0);
    mjtNum len2 = dot3(diff, diff);

    // take max of s0, s1, and edge length
    mjtNum scale2 = s0 > s1 ? s0 : s1;
    scale2 = scale2 > len2 ? scale2 : len2;

    sub3(diff, clipped + 3, clipped + 0);
    if (dot3(diff, diff) <= mjCLIPTOL2 * scale2) {
      nclipped = 1;
    }
  }

  // write witness points and distances
  nclipped = (nclipped < nconmax) ? nclipped : nconmax;
  for (int i = 0; i < nclipped; i++) {
    mjtNum d = witnessOnFace(x1 + 3*i, x2 + 3*i, clipped + 3*i, face1, n, dir);
    if (dist) dist[i] = d;
  }
  return nclipped;
}


// clip a polygon against another polygon, return number of contacts written
static inline int polygonClip(mjtNum* restrict x1, mjtNum* restrict x2, mjtNum* restrict dist,
                              int nconmax, const mjtNum* restrict face1, int nface1,
                              const mjtNum* restrict face2, int nface2, const mjtNum* restrict n,
                              const mjtNum* restrict dir, mjtNum* restrict buffer, int npolygonmax,
                              mjtNum margin) {
  // clipping face needs to be at least a triangle, or a plane (nface1 == 0)
  if (nface1 != 0 && nface1 < 3) {
    return 0;
  }
  mjtNum* polygon = buffer;
  mjtNum* clipped = polygon + 6 * npolygonmax;
  mjtNum* pn = clipped + 6 * npolygonmax;
  mjtNum* pd = pn + 3 * npolygonmax;

  // compute plane normal and distance to plane for each vertex
  if (nface1 > 0) {
    for (int i = 0; i < nface1 - 1; i++) {
      pd[i] = planeNormal(&pn[3*i], &face1[3*i], &face1[3*i + 3], n);
    }
    pd[nface1 - 1] = planeNormal(&pn[3*(nface1 - 1)], &face1[3*(nface1 - 1)], &face1[0], n);
  }

  // reserve 2 * max_sides as max sides for a clipped polygon
  int npolygon = nface2, nclipped = 0;

  for (int i = 0; i < nface2; i++) {
    copy3(polygon + 3*i, face2 + 3*i);
  }

  // clip the polygon by one edge e at a time
  for (int e = 0; e < (3 * nface1); e += 3) {
    for (int i = 0; i < npolygon; i++) {
      // get edge PQ of the polygon
      const mjtNum* P = polygon + 3*i;
      const mjtNum* Q = (i < npolygon - 1) ? polygon + 3*(i+1) : polygon;

      // determine if P and Q are in the halfspace of the clipping edge
      int inside1 = halfspace(face1 + e, pn + e, P);
      int inside2 = halfspace(face1 + e, pn + e, Q);

      // PQ entirely outside the clipping edge, skip
      if (!inside1 && !inside2) {
        continue;
      }

      // edge PQ is inside the clipping edge, add Q
      if (inside1 && inside2) {
        copy3(clipped + 3*nclipped++, Q);
        continue;
      }

      // add new vertex to clipped polygon where PQ intersects the clipping edge
      mjtNum t = planeIntersect(face1 + e, pn + e, P, Q);
      if (inside1 ? (t > 0 && t <= 1) : (t >= 0 && t < 1)) {
        mjtNum PQ[3];
        sub3(PQ, Q, P);
        addScl3(clipped + 3*nclipped++, P, PQ, t);
      }

      // add Q as PQ is now back inside the clipping edge
      if (inside2) {
        copy3(clipped + 3*nclipped++, Q);
      }
    }

    // swap clipped and polygon
    mjtNum* tmp = polygon;
    polygon = clipped;
    clipped = tmp;
    npolygon = nclipped;
    nclipped = 0;
  }

  // prune out vertices with distance from the face exceeding margin
  npolygon = pruneMargin(polygon, npolygon, face1, n, margin);

  if (npolygon < 1) {
    return 0;
  }

  // copy final clipped polygon
  if (nconmax < 5 && npolygon > 4) {
    int idx[4];
    hull4(idx, polygon, npolygon);
    for (int i = 0; i < nconmax; i++) {
      mjtNum d = witnessOnFace(x1 + 3*i, x2 + 3*i, polygon + 3*idx[i], face1, n, dir);
      if (dist) dist[i] = d;
    }
    return nconmax;
  }

  // no pruning needed (cap to max contacts)
  npolygon = (npolygon < nconmax) ? npolygon : nconmax;
  for (int i = 0; i < npolygon; i++) {
    mjtNum d = witnessOnFace(x1 + 3*i, x2 + 3*i, polygon + 3*i, face1, n, dir);
    if (dist) dist[i] = d;
  }
  return npolygon;
}


// compute global coordinates of a local point (l1, l2, l3)
static inline void globalcoord(mjtNum res[3], const mjtNum mat[9], const mjtNum pos[3],
                              mjtNum l1, mjtNum l2, mjtNum l3) {
  // perform mat * (l1, l2, l3) + pos
  mjtNum r0 = mat[0]*l1 + mat[1]*l2 + mat[2]*l3;
  mjtNum r1 = mat[3]*l1 + mat[4]*l2 + mat[5]*l3;
  mjtNum r2 = mat[6]*l1 + mat[7]*l2 + mat[8]*l3;
  if (pos) {
    r0 += pos[0];
    r1 += pos[1];
    r2 += pos[2];
  }
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// find up to n <= 2 common integers of two arrays, return n
static int intersect(int res[2], const int* arr1, const int* arr2, int n, int m) {
  int count = 0;
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < m; j++) {
      if (arr1[i] == arr2[j]) {
        res[count++] = arr1[i];
        if (count == 2) return 2;
      }
    }
  }
  return count;
}


// compute possible polygon normals of a mesh given up to 3 vertices
static int meshNormals(mjtNum* res, int resind[3], int dim, const mjCCDObj* obj, const int vi[3]) {
  int v1 = vi[0], v2 = vi[1], v3 = vi[2];
  const int* polymap = obj->data.mesh.polymap;
  const mjtNum* polynormal = obj->data.mesh.polynormal;

  if (dim == 3) {
    int v1_adr = obj->data.mesh.mpolymapadr[v1];
    int v1_num = obj->data.mesh.mpolymapnum[v1];

    int v2_adr = obj->data.mesh.mpolymapadr[v2];
    int v2_num = obj->data.mesh.mpolymapnum[v2];

    int v3_adr = obj->data.mesh.mpolymapadr[v3];
    int v3_num = obj->data.mesh.mpolymapnum[v3];

    int edgeset[2], faceset[2];
    int n = intersect(edgeset, polymap + v1_adr, polymap + v2_adr, v1_num, v2_num);
    if (n == 0) return 0;
    n = intersect(faceset, edgeset, polymap + v3_adr, n, v3_num);
    if (n == 0) return 0;

    // three vertices on mesh define a unique face
    const mjtNum* normal = polynormal + 3*faceset[0];
    globalcoord(res, obj->mat, NULL, normal[0], normal[1], normal[2]);
    resind[0] = faceset[0];
    return 1;
  }

  if (dim == 2) {
    int v1_adr = obj->data.mesh.mpolymapadr[v1];
    int v1_num = obj->data.mesh.mpolymapnum[v1];

    int v2_adr = obj->data.mesh.mpolymapadr[v2];
    int v2_num = obj->data.mesh.mpolymapnum[v2];

    // up to two faces as vertices on mesh define an edge
    int edgeset[2];
    int n = intersect(edgeset, polymap + v1_adr, polymap + v2_adr, v1_num, v2_num);
    if (n == 0) return 0;
    for (int i = 0; i < n; i++) {
      const mjtNum* normal = polynormal + 3*edgeset[i];
      globalcoord(res + 3*i, obj->mat, NULL, normal[0], normal[1], normal[2]);
      resind[i] = edgeset[i];
    }
    return n;
  }

  if (dim == 1) {
    int v1_adr = obj->data.mesh.mpolymapadr[v1];
    int v1_num = obj->data.mesh.mpolymapnum[v1];

    // cap number of possible faces intersecting at a vertex
    for (int i = 0; i < v1_num; i++) {
      int index = polymap[v1_adr+i];
      const mjtNum* normal = polynormal + 3*index;
      globalcoord(res + 3*i, obj->mat, NULL, normal[0], normal[1], normal[2]);
      resind[i] = index;
    }
    return v1_num;
  }
  return 0;
}


// compute normal directional vectors along possible edges given by up to two vertices
static int meshEdgeNormals(mjtNum* res, mjtNum* endverts, int dim, const mjCCDObj* obj,
                           mjtNum v[9], const int vi[3]) {
  mjtNum* v1 = v;
  mjtNum* v2 = v + 3;
  int v1i = vi[0], v2i = vi[1];
  // mesh data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const float* vert = obj->data.mesh.vert;
  const int* polyvert = obj->data.mesh.polyvert;
  globalcoord(v1, mat, pos, vert[3*v1i+0], vert[3*v1i+1], vert[3*v1i+2]);

  // only one edge
  if (dim == 2) {
    globalcoord(v2, mat, pos, vert[3*v2i+0], vert[3*v2i+1], vert[3*v2i+2]);
    copy3(endverts, v2);
    sub3(res, v2, v1);
    mju_normalize3(res);
    return 1;
  }

  if (dim == 1) {
    int v1_adr = obj->data.mesh.mpolymapadr[v1i];
    int v1_num = obj->data.mesh.mpolymapnum[v1i];

    // loop through all faces with vertex v1
    for (int i = 0; i < v1_num; i++) {
      int idx = obj->data.mesh.polymap[v1_adr + i];
      int adr = obj->data.mesh.polyvertadr[idx];
      int nvert = obj->data.mesh.polyvertnum[idx];
      // find previous vertex in polygon to form edge
      for (int j = 0; j < nvert; j++) {
        if (polyvert[adr + j] == v1i) {
          int k = (j == 0) ? nvert - 1 : j - 1;
          const float* vert_k = vert + 3*polyvert[adr + k];
          globalcoord(endverts + 3*i, mat, pos, vert_k[0], vert_k[1], vert_k[2]);
          sub3(res + 3*i, endverts + 3*i, v1);
          mju_normalize3(res + 3*i);
          break;
        }
      }
    }
    return v1_num;
  }
  return 0;
}


// true if the geom is a cylinder or a cone, whose faces are handled together
static inline int isCylindrical(int type) {
  return type == mjGEOM_CYLINDER || type == mjGEOM_CONE;
}


// radius of a cylinder or cone at its top (+z) or bottom (-z) end
static inline mjtNum cylindricalRadius(const mjCCDObj* obj, int bottom) {
  if (obj->geom_type == mjGEOM_CONE) {
    return bottom ? obj->size[0] : obj->size[2];
  }
  return obj->size[0];
}


// try recovering the cylinder normal from vertex index
static int cylinderNormals(mjtNum res[9], int resind[3], int dim, const mjCCDObj* obj,
                           const int vi[3]) {
  // apex of a cone: no face
  if (cylindricalRadius(obj, vi[0]) <= 0) {
    return 0;
  }

  if (dim == 1) {
    globalcoord(res, obj->mat, NULL, 0, 0, vi[0] ? -1.0 : 1.0);
    resind[0] = vi[0];
    return 1;
  }
  return 0;
}


// try recovering box normal from collision normal
static int boxNormals2(mjtNum res[9], int resind[3], const mjtNum mat[9], const mjtNum n[3]) {
  // list of box face normals
  static const mjtNum normals[18] = {1, 0, 0,    -1,  0,  0,
                                     0, 1, 0,     0, -1,  0,
                                     0, 0, 1,     0,  0, -1};

  // get local coordinates of the normal
  mjtNum local_n[3];
  local_n[0] = mat[0]*n[0] + mat[3]*n[1] + mat[6]*n[2];
  local_n[1] = mat[1]*n[0] + mat[4]*n[1] + mat[7]*n[2];
  local_n[2] = mat[2]*n[0] + mat[5]*n[1] + mat[8]*n[2];
  scl3(local_n, local_n, 1/mju_sqrt(dot3(local_n, local_n)));

  // determine if there is a side close to the normal
  for (int i = 0; i < 6; i++) {
    if (dot3(local_n, normals + 3*i) > mjFACE_TOL) {
      globalcoord(res, mat, NULL, normals[3*i], normals[3*i+1], normals[3*i+2]);
      resind[0] = i;
      return 1;
    }
  }
  return 0;
}


// compute possible face normals of a box given up to 3 vertices
static int boxNormals(mjtNum res[9], int resind[3], int dim, const mjCCDObj* obj,
                      const int vi[3], const mjtNum dir[3]) {
  int v1 = vi[0], v2 = vi[1], v3 = vi[2];
  const mjtNum* mat = obj->mat;
  if (dim == 3) {
    int c = 0;
    int x = ((v1 & 1) && (v2 & 1) && (v3 & 1)) - (!(v1 & 1) && !(v2 & 1) && !(v3 & 1));
    int y = ((v1 & 2) && (v2 & 2) && (v3 & 2)) - (!(v1 & 2) && !(v2 & 2) && !(v3 & 2));
    int z = ((v1 & 4) && (v2 & 4) && (v3 & 4)) - (!(v1 & 4) && !(v2 & 4) && !(v3 & 4));
    globalcoord(res, mat, NULL, x, y, z);
    int sgn = x + y + z;
    if (x) resind[c++] = 0;
    if (y) resind[c++] = 2;
    if (z) resind[c++] = 4;
    if (sgn == -1) resind[0]++;
    return c == 1 ? 1 : boxNormals2(res, resind, mat, dir);
  }

  // 2 distinct vertices: box edge (c == 2), face diagonal (c == 1), or space diagonal (c == 0)
  if (dim == 2) {
    int c = 0;
    int x = ((v1 & 1) && (v2 & 1)) - (!(v1 & 1) && !(v2 & 1));
    int y = ((v1 & 2) && (v2 & 2)) - (!(v1 & 2) && !(v2 & 2));
    int z = ((v1 & 4) && (v2 & 4)) - (!(v1 & 4) && !(v2 & 4));
    if (x) {
      globalcoord(res, mat, NULL, x, 0, 0);
      resind[c++] = (x > 0) ? 0 : 1;
    }
    if (y) {
      globalcoord(res + 3*c, mat, NULL, 0, y, 0);
      resind[c++] = (y > 0) ? 2 : 3;
    }
    if (z) {
      globalcoord(res + 3*c, mat, NULL, 0, 0, z);
      resind[c++] = (z > 0) ? 4 : 5;
    }
    return c ? c : boxNormals2(res, resind, mat, dir);
  }

  if (dim == 1) {
    mjtNum x = (v1 & 1) ? 1 : -1;
    mjtNum y = (v1 & 2) ? 1 : -1;
    mjtNum z = (v1 & 4) ? 1 : -1;
    globalcoord(res + 0, mat, NULL, x, 0, 0);
    globalcoord(res + 3, mat, NULL, 0, y, 0);
    globalcoord(res + 6, mat, NULL, 0, 0, z);
    resind[0] = (x > 0) ? 0 : 1;
    resind[1] = (y > 0) ? 2 : 3;
    resind[2] = (z > 0) ? 4 : 5;
    return 3;
  }
  return 0;
}


// compute possible edge normals for box for edge collisions
static int boxEdgeNormals(mjtNum res[9], mjtNum endverts[9], int dim, const mjCCDObj* obj,
                          mjtNum v[9], const int vi[3]) {
  mjtNum* v1 = v;
  mjtNum* v2 = v + 3;
  int v1i = vi[0], v2i = vi[1];
  // box data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;
  mjtNum x = (v1i & 1) ? size[0] : -size[0];
  mjtNum y = (v1i & 2) ? size[1] : -size[1];
  mjtNum z = (v1i & 4) ? size[2] : -size[2];
  globalcoord(v1, mat, pos, x, y, z);

  if (dim == 2) {
    mjtNum x2 = (v2i & 1) ? size[0] : -size[0];
    mjtNum y2 = (v2i & 2) ? size[1] : -size[1];
    mjtNum z2 = (v2i & 4) ? size[2] : -size[2];
    globalcoord(v2, mat, pos, x2, y2, z2);
    copy3(endverts, v2);
    sub3(res, v2, v1);
    mju_normalize3(res);
    return 1;
  }

  // return 3 adjacent vertices
  if (dim == 1) {
    globalcoord(endverts, mat, pos, -x, y, z);
    sub3(res, endverts, v1);
    mju_normalize3(res);

    globalcoord(endverts + 3, mat, pos, x, -y, z);
    sub3(res + 3, endverts + 3, v1);
    mju_normalize3(res + 3);

    globalcoord(endverts + 6, mat, pos, x, y, -z);
    sub3(res + 6, endverts + 6, v1);
    mju_normalize3(res + 6);
    return 3;
  }
  return 0;
}


// recover edge normal of a cylinder or cone
static inline int cylinderEdgeNormals(mjtNum res[3], int dim, const mjCCDObj* obj,
                                      const mjtNum x[3]) {
  if (dim == 1 || dim == 2) {
    res[0] = obj->mat[2];
    res[1] = obj->mat[5];
    res[2] = obj->mat[8];

    // cone: edge through the witness point, from the bottom rim to the top rim
    if (obj->geom_type == mjGEOM_CONE) {
      mjtNum u[3];
      sub3(u, x, obj->pos);
      addScl3(u, u, res, -dot3(u, res));
      mjtNum n = norm3(u);
      if (n < mjMINVAL) {
        return 0;
      }
      scl3(u, u, (obj->size[2] - obj->size[0]) / n);
      scl3(res, res, 2*obj->size[1]);
      add3(res, res, u);
      mju_normalize3(res);
    }
    return 1;
  }
  return 0;
}


// recover contact edge of a cylinder from a colliding geom face normal
static inline int cylinderEdge(mjtNum res[6], const mjCCDObj* obj, const mjtNum normal[3]) {
  // cylinder size data
  mjtNum radius = obj->size[0];
  mjtNum halflen = obj->size[1];

  // project the face normal onto a vector perpendicular to the cylinder axis
  mjtNum n, proj[3], axis[3] = {obj->mat[2], obj->mat[5], obj->mat[8]};
  addScl3(proj, normal, axis, -dot3(normal, axis));
  if ((n = norm3(proj)) < mjMINVAL) {
    return 0;
  }

  // scale the projected vector to cylinder radius pointing towards the face
  mjtNum scl = -radius / n;

  // cone: compute endpoints of the edge on the bottom and top rims
  mjtNum center[3];
  if (obj->geom_type == mjGEOM_CONE) {
    addScl3(center, obj->pos, proj, -obj->size[0] / n);
    addScl3(res + 0, center, axis, -halflen);
    addScl3(center, obj->pos, proj, -obj->size[2] / n);
    addScl3(res + 3, center, axis, halflen);
    return 2;
  }

  // compute endpoints of cylinder edge parallel to the cylinder axis
  addScl3(center, obj->pos, proj, scl);
  addScl3(res + 0, center, axis, -halflen);
  addScl3(res + 3, center, axis, halflen);
  return 2;
}


// recover axis normal of a capsule
static inline int capsuleEdgeNormals(mjtNum res[3], const mjCCDObj* obj) {
  res[0] = obj->mat[2];
  res[1] = obj->mat[5];
  res[2] = obj->mat[8];
  return 1;
}


// recover contact edge of a capsule from a colliding geom face normal
static inline int capsuleEdge(mjtNum res[6], const mjCCDObj* obj, const mjtNum normal[3]) {
  mjtNum radius = obj->size[0];
  mjtNum halflen = obj->size[1];
  mjtNum axis[3] = {obj->mat[2], obj->mat[5], obj->mat[8]};

  // offset capsule axis along -normal by radius so endpoints lie on the capsule surface
  // facing the colliding plane and exert zero axial torque along axis
  mjtNum center[3];
  addScl3(center, obj->pos, normal, -radius);
  addScl3(res + 0, center, axis, -halflen);
  addScl3(res + 3, center, axis, halflen);
  return 2;
}


// recover face of a cylinder (approximated as a 16-gon) from its index
static int cylinderFace(mjtNum* restrict res, const mjCCDObj* restrict obj, int idx) {
  static const mjtNum cos_16[16] = {
    1.000000000000000,  0.923879532511287,  0.707106781186548,  0.382683432365090,
    0.000000000000000, -0.382683432365090, -0.707106781186547, -0.923879532511287,
   -1.000000000000000, -0.923879532511287, -0.707106781186548, -0.382683432365090,
    0.000000000000000,  0.382683432365090,  0.707106781186547,  0.923879532511287
  };
  static const mjtNum sin_16[16] = {
    0.000000000000000,  0.382683432365090,  0.707106781186547,  0.923879532511287,
    1.000000000000000,  0.923879532511287,  0.707106781186548,  0.382683432365090,
    0.000000000000000, -0.382683432365090, -0.707106781186547, -0.923879532511287,
   -1.000000000000000, -0.923879532511287, -0.707106781186548, -0.382683432365090
  };

  // compute 16-gon cylinder face (size[1]: half-length), with the radius of the cap
  const mjtNum* restrict mat = obj->mat;
  const mjtNum* restrict pos = obj->pos;
  mjtNum r = cylindricalRadius(obj, idx);
  mjtNum sgn = idx ? -1.0 : 1.0;
  mjtNum hz = sgn * obj->size[1];
  for (int i = 0; i < 16; i++) {
    mjtNum x = cos_16[i] * r;
    mjtNum y = -sin_16[i] * r * sgn;  // use sgn for correct orientation
    globalcoord(res + 3*i, mat, pos, x, y, hz);
  }
  return 16;
}


// recover face of a box from its index
static int boxFace(mjtNum res[12], const mjCCDObj* obj, int idx) {
  // box data
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;
  const mjtNum* size = obj->size;

  // compute global coordinates of the box face and face normal
  switch (idx) {
    case 0:  // right
      globalcoord(res + 0, mat, pos,  size[0],  size[1],  size[2]);
      globalcoord(res + 3, mat, pos,  size[0],  size[1], -size[2]);
      globalcoord(res + 6, mat, pos,  size[0], -size[1], -size[2]);
      globalcoord(res + 9, mat, pos,  size[0], -size[1],  size[2]);
      return 4;
     case 1:  // left
      globalcoord(res + 0, mat, pos, -size[0],  size[1], -size[2]);
      globalcoord(res + 3, mat, pos, -size[0],  size[1],  size[2]);
      globalcoord(res + 6, mat, pos, -size[0], -size[1],  size[2]);
      globalcoord(res + 9, mat, pos, -size[0], -size[1], -size[2]);
      return 4;
    case 2:  // top
      globalcoord(res + 0, mat, pos, -size[0],  size[1], -size[2]);
      globalcoord(res + 3, mat, pos,  size[0],  size[1], -size[2]);
      globalcoord(res + 6, mat, pos,  size[0],  size[1],  size[2]);
      globalcoord(res + 9, mat, pos, -size[0],  size[1],  size[2]);
      return 4;
    case 3:  // bottom
      globalcoord(res + 0, mat, pos, -size[0], -size[1],  size[2]);
      globalcoord(res + 3, mat, pos,  size[0], -size[1],  size[2]);
      globalcoord(res + 6, mat, pos,  size[0], -size[1], -size[2]);
      globalcoord(res + 9, mat, pos, -size[0], -size[1], -size[2]);
      return 4;
    case 4:  // front
      globalcoord(res + 0, mat, pos, -size[0],  size[1],  size[2]);
      globalcoord(res + 3, mat, pos,  size[0],  size[1],  size[2]);
      globalcoord(res + 6, mat, pos,  size[0], -size[1],  size[2]);
      globalcoord(res + 9, mat, pos, -size[0], -size[1],  size[2]);
      return 4;
    case 5:  // back
      globalcoord(res + 0, mat, pos,  size[0],  size[1], -size[2]);
      globalcoord(res + 3, mat, pos, -size[0],  size[1], -size[2]);
      globalcoord(res + 6, mat, pos, -size[0], -size[1], -size[2]);
      globalcoord(res + 9, mat, pos,  size[0], -size[1], -size[2]);
      return 4;
  }
  return 0;
}


// recover mesh polygon from its index, return number of edges
static int meshFace(mjtNum* res, const mjCCDObj* obj, int idx) {
  const mjtNum* mat = obj->mat;
  const mjtNum* pos = obj->pos;

  int adr = obj->data.mesh.polyvertadr[idx], j = 0;
  int nvert = obj->data.mesh.polyvertnum[idx];
  const float* vert = obj->data.mesh.vert;
  const int* polyvert = obj->data.mesh.polyvert + adr;
  for (int i = nvert - 1; i >= 0; i--) {
    const float* v = vert + 3*polyvert[i];
    globalcoord(res + 3*j++, mat, pos, v[0], v[1], v[2]);
  }
  return nvert;
}


// recover plane normal
static int planeNormals(mjtNum res[3], int resind[1], const mjCCDObj* obj) {
  res[0] = obj->mat[2];
  res[1] = obj->mat[5];
  res[2] = obj->mat[8];
  resind[0] = 0;
  return 1;
}


// recover plane point (0 edges as infinite plane needs no edge clipping)
static int planeFace(mjtNum res[3], const mjCCDObj* obj) {
  copy3(res, obj->pos);
  return 0;
}


// find two normals that are facing each other within a tolerance, return 1 if found
static inline int alignedFaces(int res[2], const mjtNum* v, int nv,
                               const mjtNum* w, int nw, const mjtNum dir[3],
                               mjtNum face_tol) {
  int found = 0;
  mjtNum best = -face_tol;
  mjtNum dir_tol = mjEDGE_TOL * norm3(dir);
  for (int i = 0; i < nv; i++) {
    if (dot3(v + 3*i, dir) >= -dir_tol) {
      continue;
    }
    for (int j = 0; j < nw; j++) {
      if (dot3(w + 3*j, dir) <= dir_tol) {
        continue;
      }
      mjtNum tmp = dot3(v + 3*i, w + 3*j);
      if (tmp < best) {
        best = tmp;
        res[0] = i;
        res[1] = j;
        found = 1;
      }
    }
  }
  return found;
}


// find a face normal aligned with dir (within face_tol) and an edge perpendicular to it
static inline int alignedFaceEdge(int res[2], const mjtNum* edge, int nedge,
                                  const mjtNum* face, int nface, const mjtNum dir[3],
                                  mjtNum face_tol) {
  mjtNum dir_tol = face_tol * norm3(dir);
  mjtNum best = dir_tol > mjMINVAL ? dir_tol : mjMINVAL;
  int found = 0;
  for (int i = 0; i < nface; i++) {
    // ignore faces not aligned with the collision direction
    mjtNum d = dot3(face + 3*i, dir);
    if (d <= best) {
      continue;
    }

    for (int j = 0; j < nedge; j++) {
      if (mju_abs(dot3(edge + 3*j, face + 3*i)) < mjEDGE_TOL) {
        best = d;
        res[0] = j;
        res[1] = i;
        found = 1;
        break;
      }
    }
  }
  return found;
}


// return number (1, 2 or 3) of dimensions of a simplex; reorder vertices if necessary
static inline int simplexDim(int vi[3], mjtNum v[9]) {
  if (vi[0] != vi[1]) {
    return (vi[2] == vi[0] || vi[2] == vi[1]) ? 2 : 3;
  }
  if (vi[0] != vi[2]) {
    vi[1] = vi[2];
    copy3(v + 3, v + 6);
    return 2;
  }
  return 1;
}


// inflate contacts by margin along normal (computed from witness points if normal is NULL)
static inline void inflate(int nx, mjtNum* x1, mjtNum* x2, mjtNum* dist,
                           mjtNum margin1, mjtNum margin2, const mjtNum normal[3]) {
  if (!margin1 && !margin2) {
    return;
  }
  mjtNum n[3];
  if (normal) {
    copy3(n, normal);
  } else {
    sub3(n, x2, x1);
    mju_normalize3(n);
  }
  for (int i = 0; i < nx; i++) {
    if (margin1) addScl3(x1 + 3*i, x1 + 3*i, n, margin1);
    if (margin2) addScl3(x2 + 3*i, x2 + 3*i, n, -margin2);
    if (dist) dist[i] -= (margin1 + margin2);
  }
}


// compute possible face normal of an hfield prism given up to 3 vertices;
// only top/bottom faces are handled (vertical side walls, including hfield perimeter skirts,
// fall back to a single contact)
static int hfieldNormals(mjtNum* res, int resind[3], int dim, const mjCCDObj* obj,
                         const int vi[3]) {
  const mjtNum* prism = obj->data.hfield.prism;

  int top = 1, bottom = 1;
  for (int i = 0; i < dim; i++) {
    if (vi[i] < 3 || vi[i] > 5) top = 0;
    if (vi[i] < 0 || vi[i] > 2) bottom = 0;
  }
  if (top) {
    mjtNum e1[3], e2[3], local[3];
    sub3(e1, prism + 12, prism + 9);
    sub3(e2, prism + 15, prism + 9);
    cross3(local, e1, e2);
    mju_normalize3(local);
    globalcoord(res, obj->mat, NULL, local[0], local[1], local[2]);
    resind[0] = 0;
    return 1;
  }
  if (bottom) {
    globalcoord(res, obj->mat, NULL, 0, 0, -1);
    resind[0] = 1;
    return 1;
  }
  return 0;
}


// compute possible edge normals of an hfield prism top or bottom triangle
static int hfieldEdgeNormals(mjtNum* res, mjtNum* endverts, int dim, const mjCCDObj* obj,
                             mjtNum v[9], const int vi[3]) {
  const mjtNum* prism = obj->data.hfield.prism;
  int v1i = vi[0];
  if (v1i < 0 || v1i > 5) {
    return 0;
  }

  int base = (v1i >= 3) ? 3 : 0;
  globalcoord(v, obj->mat, obj->pos, prism[3*v1i+0], prism[3*v1i+1], prism[3*v1i+2]);
  if (dim == 2) {
    int v2i = vi[1];
    if (v2i < base || v2i > base + 2 || v2i == v1i) {
      return 0;
    }
    globalcoord(v + 3, obj->mat, obj->pos, prism[3*v2i+0], prism[3*v2i+1], prism[3*v2i+2]);
    copy3(endverts, v + 3);
    sub3(res, v + 3, v);
    mju_normalize3(res);
    return 1;
  }
  if (dim == 1) {
    int cnt = 0;
    for (int k = base; k < base + 3; k++) {
      if (k == v1i) continue;
      globalcoord(endverts + 3*cnt, obj->mat, obj->pos,
                  prism[3*k+0], prism[3*k+1], prism[3*k+2]);
      sub3(res + 3*cnt, endverts + 3*cnt, v);
      mju_normalize3(res + 3*cnt);
      cnt++;
    }
    return cnt;
  }
  return 0;
}


// recover top (ind == 0) or bottom (ind == 1) triangle vertices of an hfield prism in global frame
static int hfieldFace(mjtNum* res, const mjCCDObj* obj, int ind) {
  const mjtNum* prism = obj->data.hfield.prism;
  if (ind == 0) {
    globalcoord(res + 0, obj->mat, obj->pos, prism[9], prism[10], prism[11]);
    globalcoord(res + 3, obj->mat, obj->pos, prism[15], prism[16], prism[17]);
    globalcoord(res + 6, obj->mat, obj->pos, prism[12], prism[13], prism[14]);
    return 3;
  }
  if (ind == 1) {
    globalcoord(res + 0, obj->mat, obj->pos, prism[0], prism[1], prism[2]);
    globalcoord(res + 3, obj->mat, obj->pos, prism[3], prism[4], prism[5]);
    globalcoord(res + 6, obj->mat, obj->pos, prism[6], prism[7], prism[8]);
    return 3;
  }
  return 0;
}


// compute possible edge normals of a geom
static inline int geomEdgeNormals(mjtNum* res, mjtNum* endverts, int dim, const mjCCDObj* obj,
                                  mjtNum* triface, const int* trifacei, const mjtNum* x) {
  if (obj->geom_type == mjGEOM_BOX) {
    return boxEdgeNormals(res, endverts, dim, obj, triface, trifacei);
  } else if (obj->geom_type == mjGEOM_MESH) {
    return meshEdgeNormals(res, endverts, dim, obj, triface, trifacei);
  } else if (obj->geom_type == mjGEOM_HFIELD) {
    return hfieldEdgeNormals(res, endverts, dim, obj, triface, trifacei);
  } else if (isCylindrical(obj->geom_type)) {
    return cylinderEdgeNormals(res, dim, obj, x);
  } else if (obj->geom_type == mjGEOM_CAPSULE) {
    return capsuleEdgeNormals(res, obj);
  }
  return 0;
}


// compute multiple contacts from GJK/EPA support vertices, assuming 1 initial contact in x1, x2
// return number of contacts; if normal_out is non-NULL, uses it as initial direction and updates it
int mjc_multicontact(mjCCDObj* obj1, mjCCDObj* obj2, mjtNum* x1, mjtNum* x2, mjtNum* dist,
                     mjtNum* normal_out, int nconmax, int nmeshdegmax, int npolygonmax,
                     uint8_t* buffer) {
  if (nconmax <= 0) {
    return 0;
  }
  if ((obj1->geom_type != mjGEOM_PLANE && obj1->nsupp < 1) ||
      (obj2->geom_type != mjGEOM_PLANE && obj2->nsupp < 1)) {
    return 1;
  }
  if (obj1->geom_type == mjGEOM_MESH && !obj1->data.mesh.mesh_polynum) {
    return 1;
  }
  if (obj2->geom_type == mjGEOM_MESH && !obj2->data.mesh.mesh_polynum) {
    return 1;
  }
  if (obj1->geom_type == mjGEOM_PLANE || obj2->geom_type == mjGEOM_PLANE) {
    nmeshdegmax = nmeshdegmax < 1 ? 1 : nmeshdegmax;
    npolygonmax = npolygonmax < 1 ? 1 : npolygonmax;
  }
  if (isCylindrical(obj1->geom_type) || isCylindrical(obj2->geom_type)) {
    nmeshdegmax = nmeshdegmax < 2 ? 2 : nmeshdegmax;
    npolygonmax = npolygonmax < 16 ? 16 : npolygonmax;
  }
  if (obj1->geom_type == mjGEOM_BOX || obj2->geom_type == mjGEOM_BOX) {
    nmeshdegmax = nmeshdegmax < 3 ? 3 : nmeshdegmax;
    npolygonmax = npolygonmax < 4 ? 4 : npolygonmax;
  }
  if (obj1->geom_type == mjGEOM_CAPSULE || obj2->geom_type == mjGEOM_CAPSULE) {
    nmeshdegmax = nmeshdegmax < 2 ? 2 : nmeshdegmax;
    npolygonmax = npolygonmax < 2 ? 2 : npolygonmax;
  }
  if (obj1->geom_type == mjGEOM_HFIELD || obj2->geom_type == mjGEOM_HFIELD) {
    nmeshdegmax = nmeshdegmax < 2 ? 2 : nmeshdegmax;
    npolygonmax = npolygonmax < 3 ? 3 : npolygonmax;
  }

  int triface1i[3] = {0}, triface2i[3] = {0};
  mjtNum triface1[9] = {0}, triface2[9] = {0};
  int nface1 = 3, nface2 = 3;
  if (obj1->geom_type != mjGEOM_PLANE) {
    int s1_1 = obj1->nsupp > 1 ? 1 : 0, s1_2 = obj1->nsupp > 2 ? 2 : 0;
    triface1i[0] = obj1->suppind[0];
    triface1i[1] = obj1->suppind[s1_1];
    triface1i[2] = obj1->suppind[s1_2];
    copy3(triface1 + 0, obj1->suppvert + 0);
    copy3(triface1 + 3, obj1->suppvert + 3*s1_1);
    copy3(triface1 + 6, obj1->suppvert + 3*s1_2);
    nface1 = simplexDim(triface1i, triface1);
  }
  if (obj2->geom_type != mjGEOM_PLANE) {
    int s2_1 = obj2->nsupp > 1 ? 1 : 0, s2_2 = obj2->nsupp > 2 ? 2 : 0;
    triface2i[0] = obj2->suppind[0];
    triface2i[1] = obj2->suppind[s2_1];
    triface2i[2] = obj2->suppind[s2_2];
    copy3(triface2 + 0, obj2->suppvert + 0);
    copy3(triface2 + 3, obj2->suppvert + 3*s2_1);
    copy3(triface2 + 6, obj2->suppvert + 3*s2_2);
    nface2 = simplexDim(triface2i, triface2);
  }

  uint8_t* ptr = buffer;
  int* idx1 = (int*)ptr;           ptr += align8(sizeof(int) * nmeshdegmax);
  int* idx2 = (int*)ptr;           ptr += align8(sizeof(int) * nmeshdegmax);
  mjtNum* n1 = (mjtNum*)ptr;       ptr += align8(sizeof(mjtNum) * 3 * nmeshdegmax);
  mjtNum* n2 = (mjtNum*)ptr;       ptr += align8(sizeof(mjtNum) * 3 * nmeshdegmax);
  mjtNum* edge = (mjtNum*)ptr;     ptr += align8(sizeof(mjtNum) * 3 * nmeshdegmax);
  mjtNum* endverts = (mjtNum*)ptr; ptr += align8(sizeof(mjtNum) * 3 * nmeshdegmax);
  mjtNum* face1 = (mjtNum*)ptr;    ptr += align8(sizeof(mjtNum) * 3 * npolygonmax);
  mjtNum* face2 = (mjtNum*)ptr;    ptr += align8(sizeof(mjtNum) * 3 * npolygonmax);
  mjtNum* polygon = (mjtNum*)ptr;  // buffer for polygonClip

  int nnorms1 = 0, nnorms2 = 0;

  mjtNum dir[3], dir_neg[3];
  if (obj1->geom_type == mjGEOM_PLANE) {
    dir_neg[0] = obj1->mat[2];
    dir_neg[1] = obj1->mat[5];
    dir_neg[2] = obj1->mat[8];
    scl3(dir, dir_neg, -1.0);
  } else if (obj2->geom_type == mjGEOM_PLANE) {
    dir[0] = obj2->mat[2];
    dir[1] = obj2->mat[5];
    dir[2] = obj2->mat[8];
    scl3(dir_neg, dir, -1.0);
  } else if (normal_out) {
    copy3(dir_neg, normal_out);
    scl3(dir, normal_out, -1.0);
  } else {
    sub3(dir, x2, x1);
    sub3(dir_neg, x1, x2);
  }

  // get all possible face normals for each geom
  if (obj1->geom_type == mjGEOM_BOX) {
    nnorms1 = boxNormals(n1, idx1, nface1, obj1, triface1i, dir_neg);
  } else if (obj1->geom_type == mjGEOM_MESH) {
    nnorms1 = meshNormals(n1, idx1, nface1, obj1, triface1i);
  } else if (obj1->geom_type == mjGEOM_HFIELD) {
    nnorms1 = hfieldNormals(n1, idx1, nface1, obj1, triface1i);
  } else if (isCylindrical(obj1->geom_type)) {
    nnorms1 = cylinderNormals(n1, idx1, nface1, obj1, triface1i);
  } else if (obj1->geom_type == mjGEOM_PLANE) {
    nnorms1 = planeNormals(n1, idx1, obj1);
  }
  if (obj2->geom_type == mjGEOM_BOX) {
    nnorms2 = boxNormals(n2, idx2, nface2, obj2, triface2i, dir);
  } else if (obj2->geom_type == mjGEOM_MESH) {
    nnorms2 = meshNormals(n2, idx2, nface2, obj2, triface2i);
  } else if (obj2->geom_type == mjGEOM_HFIELD) {
    nnorms2 = hfieldNormals(n2, idx2, nface2, obj2, triface2i);
  } else if (isCylindrical(obj2->geom_type)) {
    nnorms2 = cylinderNormals(n2, idx2, nface2, obj2, triface2i);
  } else if (obj2->geom_type == mjGEOM_PLANE) {
    nnorms2 = planeNormals(n2, idx2, obj2);
  }

  // determine if any two face normals match (planes skip face tolerance)
  int res[2], edgecon1 = 0, edgecon2 = 0;
  mjtNum face_tol = (obj1->geom_type == mjGEOM_PLANE || obj2->geom_type == mjGEOM_PLANE)
                    ? 0 : mjFACE_TOL;
  int af = alignedFaces(res, n1, nnorms1, n2, nnorms2, dir, face_tol);
  if (!af) {
    int order[2] = {1, 2};
    if ((nface2 < nface1 || !nnorms2) && nface2 < 3 && nnorms1) {
      order[0] = 2;
      order[1] = 1;
    }
    for (int k = 0; k < 2; k++) {
      if (order[k] == 1 && nface1 < 3 && nnorms2) {
        int nedge = geomEdgeNormals(edge, endverts, nface1, obj1, triface1, triface1i, x1);
        if (alignedFaceEdge(res, edge, nedge, n2, nnorms2, dir, face_tol)) {
          edgecon1 = 1;
          break;
        }
      } else if (order[k] == 2 && nface2 < 3 && nnorms1) {
        int nedge = geomEdgeNormals(edge, endverts, nface2, obj2, triface2, triface2i, x2);
        if (alignedFaceEdge(res, edge, nedge, n1, nnorms1, dir_neg, face_tol)) {
          edgecon2 = 1;
          break;
        }
      }
    }
    if (!edgecon1 && !edgecon2) {
      return 1;
    }
  }
  int i = res[0], j = res[1];

  // recover geom1 matching edge or face
  if (edgecon1) {
    if (isCylindrical(obj1->geom_type)) {
      nface1 = cylinderEdge(face1, obj1, n2 + 3*j);
      if (!nface1) {
        return 1;
      }
    } else if (obj1->geom_type == mjGEOM_CAPSULE) {
      nface1 = capsuleEdge(face1, obj1, n2 + 3*j);
    } else {
      copy3(face1, triface1);
      copy3(face1 + 3, endverts + 3*i);
      nface1 = 2;
    }
  } else {
    if (obj1->geom_type == mjGEOM_BOX) {
      int ind = (edgecon2 ? idx1[j] : idx1[i]);
      nface1 = boxFace(face1, obj1, ind);
    } else if (obj1->geom_type == mjGEOM_MESH) {
      int ind = (edgecon2 ? idx1[j] : idx1[i]);
      nface1 = meshFace(face1, obj1, ind);
    } else if (obj1->geom_type == mjGEOM_HFIELD) {
      int ind = (edgecon2 ? idx1[j] : idx1[i]);
      nface1 = hfieldFace(face1, obj1, ind);
    } else if (isCylindrical(obj1->geom_type)) {
      int ind = (edgecon2 ? idx1[j] : idx1[i]);
      nface1 = cylinderFace(face1, obj1, ind);
    } else if (obj1->geom_type == mjGEOM_PLANE) {
      nface1 = planeFace(face1, obj1);
    }
  }

  // recover geom2 matching edge or face
  if (edgecon2) {
    if (isCylindrical(obj2->geom_type)) {
      nface2 = cylinderEdge(face2, obj2, n1 + 3*j);
      if (!nface2) {
        return 1;
      }
    } else if (obj2->geom_type == mjGEOM_CAPSULE) {
      nface2 = capsuleEdge(face2, obj2, n1 + 3*j);
    } else {
      copy3(face2, triface2);
      copy3(face2 + 3, endverts + 3*i);
      nface2 = 2;
    }
  } else {
    if (obj2->geom_type == mjGEOM_BOX) {
      nface2 = boxFace(face2, obj2, idx2[j]);
    } else if (obj2->geom_type == mjGEOM_MESH) {
      nface2 = meshFace(face2, obj2, idx2[j]);
    } else if (obj2->geom_type == mjGEOM_HFIELD) {
      nface2 = hfieldFace(face2, obj2, idx2[j]);
    } else if (isCylindrical(obj2->geom_type)) {
      nface2 = cylinderFace(face2, obj2, idx2[j]);
    } else if (obj2->geom_type == mjGEOM_PLANE) {
      nface2 = planeFace(face2, obj2);
    }
  }

  // normal direction for witness recovery and contact inflation
  mjtNum wit_dir[3], normal[3];

  // remaining uninflated margins
  mjtNum margin1 = hasShapeMargin(obj1) ? obj1->margin/2 : 0;
  mjtNum margin2 = hasShapeMargin(obj2) ? obj2->margin/2 : 0;
  mjtNum margin = margin1 + margin2;

  int swap = 0;  // whether to swap geom1 and geom2 for polygonClip
  const mjtNum* clip_n;  // normal of the clipping plane

  if (edgecon1 || obj2->geom_type == mjGEOM_PLANE) {
    // face1 is an edge or face2 is a plane; clip face1 against face2
    scl3(wit_dir, n2 + 3*j, -1.0);
    copy3(normal, wit_dir);
    swap = 1;
    clip_n = n2 + 3*j;
  } else if (edgecon2 || obj1->geom_type == mjGEOM_PLANE) {
    // face2 is an edge or face1 is a plane; clip face2 against face1
    int ind = edgecon2 ? j : i;
    scl3(wit_dir, n1 + 3*ind, -1.0);
    copy3(normal, n1 + 3*ind);
    clip_n = n1 + 3*ind;
  } else {
    // face-face collision
    copy3(wit_dir, n2 + 3*j);
    scl3(normal, n2 + 3*j, -1.0);
    clip_n = n1 + 3*i;
  }

  mjtNum* clip_x1 = swap ? x2 : x1;
  mjtNum* clip_x2 = swap ? x1 : x2;
  const mjtNum* clip_face1 = swap ? face2 : face1;
  const mjtNum* clip_face2 = swap ? face1 : face2;
  int clip_nface1 = swap ? nface2 : nface1;
  int clip_nface2 = swap ? nface1 : nface2;
  int nx;
  if (clip_nface2 == 2) {
    nx = edgeClip(clip_x1, clip_x2, dist, nconmax, clip_face1, clip_nface1, clip_face2,
                  clip_n, wit_dir, margin);
  } else {
    nx = polygonClip(clip_x1, clip_x2, dist, nconmax, clip_face1, clip_nface1, clip_face2,
                     clip_nface2, clip_n, wit_dir, polygon, npolygonmax, margin);
  }

  if (nx > 0) {
    inflate(nx, x1, x2, dist, margin1, margin2, normal);
    if (normal_out) {
      copy3(normal_out, normal);
    }
    return nx;
  }
  return 1;
}


// return byte size for EPA polytope buffers; if pt and buffer are non-NULL, populate slice pointers
static size_t epaBufferLayout(Polytope* pt, uint8_t* buffer, int iterations) {
  // clip iterations to [0, mjEPA_MAXITER]
  iterations = (iterations < 0) ? 0 : ((iterations > mjEPA_MAXITER) ? mjEPA_MAXITER : iterations);
  int maxfaces = 6 * iterations;
  int maxedges = 24 + (iterations > 35 ? iterations - 35 : 0);
  size_t off_verts = 0;
  size_t off_faces = off_verts + align8(sizeof(Vertex) * (5 + iterations));
  size_t off_map = off_faces + align8(sizeof(Face) * maxfaces);
  size_t off_indices = off_map + align8(sizeof(Face*) * maxfaces);
  size_t off_edges = off_indices + align8(sizeof(int) * maxedges);
  size_t total = off_edges + align8(sizeof(int) * maxedges);
  if (pt && buffer) {
    pt->maxfaces = maxfaces;
    pt->horizon.maxedges = maxedges;
    pt->verts = (Vertex*)(buffer + off_verts);
    pt->faces = (Face*)(buffer + off_faces);
    pt->map = (Face**)(buffer + off_map);
    pt->horizon.indices = (int*)(buffer + off_indices);
    pt->horizon.edges = (int*)(buffer + off_edges);
  }
  return total;
}
// return size in bytes of the buffer needed for mjc_ccd for a given number of iterations
size_t mjc_ccdSize(int npolygonmax, int nmeshdegmax, int iterations) {
  size_t epa_size = epaBufferLayout(NULL, NULL, iterations);

  // allocate room for primitive geoms (multicontact is hardwired for primitive collisions)
  npolygonmax = npolygonmax < 16 ? 16 : npolygonmax;
  nmeshdegmax = nmeshdegmax < 3 ? 3 : nmeshdegmax;
  size_t multiccd_size = align8(sizeof(mjtNum) * 3 * 2 * npolygonmax)
                       + align8(sizeof(mjtNum) * 3 * 2 * npolygonmax)
                       + align8(sizeof(mjtNum) * 3 * npolygonmax)
                       + align8(sizeof(mjtNum) * npolygonmax)
                       + align8(sizeof(int) * nmeshdegmax)
                       + align8(sizeof(int) * nmeshdegmax)
                       + align8(sizeof(mjtNum) * 3 * nmeshdegmax)
                       + align8(sizeof(mjtNum) * 3 * nmeshdegmax)
                       + align8(sizeof(mjtNum) * 3 * nmeshdegmax)
                       + align8(sizeof(mjtNum) * 3 * nmeshdegmax)
                       + align8(sizeof(mjtNum) * 3 * npolygonmax)
                       + align8(sizeof(mjtNum) * 3 * npolygonmax);

  return epa_size > multiccd_size ? epa_size : multiccd_size;
}


// general convex collision detection
mjtNum mjc_ccd(const mjCCDConfig* config, mjCCDStatus* status, mjCCDObj* obj1, mjCCDObj* obj2) {
  // setup
  obj1->center(status->x1, obj1);
  obj2->center(status->x2, obj2);
  status->normal[0] = status->normal[1] = status->normal[2] = 0;
  status->gjk_iterations = 0;
  status->epa_iterations = 0;
  status->epa_status = mjEPA_NOCONTACT;
  status->tolerance = config->tolerance;
  status->max_iterations = config->max_iterations;
  int maxcon = sizeof(status->dist) / sizeof(status->dist[0]);
  status->max_contacts = config->max_contacts;
  if (status->max_contacts < 0) status->max_contacts = 0;
  if (status->max_contacts > maxcon) status->max_contacts = maxcon;
  status->dist_cutoff = config->dist_cutoff;

  // no iterations: skip shrink and EPA passes so status->normal stays zeroed
  if (config->max_iterations <= 0) {
    status->separated = 0;
    status->nx = 0;
    status->dist[0] = mjMAX_LIMIT;
    obj1->nsupp = 0;
    obj2->nsupp = 0;
    return mjMAX_LIMIT;
  }

  // special handling for sphere, capsule, and margin (shrink to underlying geom)
  if (obj1->geom_type == mjGEOM_SPHERE || obj2->geom_type == mjGEOM_SPHERE ||
      obj1->geom_type == mjGEOM_CAPSULE || obj2->geom_type == mjGEOM_CAPSULE ||
      (hasShapeMargin(obj1) && hasShapeMargin(obj2) && (obj1->margin > 0 || obj2->margin > 0))) {
    void (*support1)(mjtNum*, struct _mjCCDObj*, const mjtNum*) = obj1->support;
    void (*support2)(mjtNum*, struct _mjCCDObj*, const mjtNum*) = obj2->support;
    mjtNum full_margin1 = 0, full_margin2 = 0;
    mjtNum margin1 = obj1->margin, margin2 = obj2->margin;

    if (hasShapeMargin(obj1)) {
      full_margin1 = margin1/2;
      obj1->margin = 0;
    }
    if (obj1->geom_type == mjGEOM_SPHERE) {
      full_margin1 += obj1->size[0];
      obj1->support = mjc_pointSupport;
    } else if (obj1->geom_type == mjGEOM_CAPSULE) {
      full_margin1 += obj1->size[0];
      obj1->support = mjc_lineSupport;
    }

    if (hasShapeMargin(obj2)) {
      full_margin2 = margin2/2;
      obj2->margin = 0;
    }
    if (obj2->geom_type == mjGEOM_SPHERE) {
      full_margin2 += obj2->size[0];
      obj2->support = mjc_pointSupport;
    } else if (obj2->geom_type == mjGEOM_CAPSULE) {
      full_margin2 += obj2->size[0];
      obj2->support = mjc_lineSupport;
    }

    status->dist_cutoff += full_margin1 + full_margin2;
    gjk(status, obj1, obj2);
    status->dist_cutoff = config->dist_cutoff;

    // restore original margin and support
    obj1->margin = margin1;
    obj2->margin = margin2;
    obj1->support = support1;
    obj2->support = support2;

    // shallow penetration, inflate contact
    if (status->dist[0] > status->tolerance) {
      sub3(status->normal, status->x2, status->x1);
      mju_normalize3(status->normal);
      inflate(status->nx, status->x1, status->x2, status->dist,
              full_margin1, full_margin2, status->normal);
      if (status->dist[0] > status->dist_cutoff) {
        status->dist[0] = mjMAX_LIMIT;
      } else if (status->max_contacts > 1 && status->dist[0] < 0
                 && config->buffer && obj1->nsupp > 0) {
        status->nx = mjc_multicontact(obj1, obj2, status->x1, status->x2, status->dist,
                                      status->normal, status->max_contacts, config->nmeshdegmax,
                                      config->npolygonmax, config->buffer);
        mjtNum min_dist = status->dist[0];
        for (int i = 1; i < status->nx; i++) {
          if (status->dist[i] < min_dist) {
            min_dist = status->dist[i];
          }
        }
        return min_dist;
      }
      return status->dist[0];
    }

    // contact not needed
    if (!status->max_contacts) {
      status->nx = 0;
      status->dist[0] = 0;
      return 0;
    }

    // deep penetration, reset initial conditions and rerun GJK + EPA
    status->gjk_iterations = 0;
    obj1->center(status->x1, obj1);
    obj2->center(status->x2, obj2);
  }
  gjk(status, obj1, obj2);

  // penetration recovery for contacts not needed
  if (!status->max_contacts) {
    return status->dist[0];
  }

  if (status->dist[0] <= config->tolerance && obj1->nsupp > 1
      && config->buffer && !status->separated) {
    mjtNum gjk_dist = status->dist[0];
    status->dist[0] = 0;  // assume touching
    Polytope pt;
    pt.nfaces = pt.nmap = pt.nverts = pt.horizon.nedges = 0;

    // allocate memory for polytope
    epaBufferLayout(&pt, config->buffer, config->max_iterations);

    int ret;
    if (obj1->nsupp == 2) {
      ret = polytope2(&pt, status, obj1, obj2);
    } else if (obj1->nsupp == 3) {
      ret = polytope3(&pt, status, obj1, obj2, 1);
    } else {
      ret = polytope4(&pt, status, obj1, obj2);
    }
    status->epa_status = ret;

    // simplex not on boundary (objects are penetrating)
    if (!ret) {
      Face* face = epa(status, &pt, obj1, obj2);

      // get multiple contacts if requested
      if (status->max_contacts > 1 && face) {
        status->nx = mjc_multicontact(obj1, obj2, status->x1, status->x2, status->dist,
                                      status->normal, status->max_contacts, config->nmeshdegmax,
                                      config->npolygonmax, config->buffer);
      }

      // if EPA found no contact during a distance query, restore GJK distance and witness count
      if (!face && config->dist_cutoff > 0 && status->epa_status == mjEPA_NOCONTACT) {
        status->nx = 1;
        status->dist[0] = gjk_dist;
      }
    }
  }
  mjtNum min_dist = status->dist[0];
  for (int i = 1; i < status->nx; i++) {
    if (status->dist[i] < min_dist) {
      min_dist = status->dist[i];
    }
  }
  return min_dist;
}


// warm-started GJK distance query (no EPA), returns positive distance or 0 if penetrating
mjtNum mjc_gjk(mjCCDObj* obj1, mjCCDObj* obj2, mjtNum x1[3], mjtNum x2[3],
               mjtNum dist_cutoff, mjtNum tolerance, int max_iterations) {
  mjCCDStatus status;
  mju_copy3(status.x1, x1);
  mju_copy3(status.x2, x2);
  status.dist_cutoff = dist_cutoff;
  status.tolerance = tolerance;
  status.max_iterations = max_iterations;

  gjk(&status, obj1, obj2);
  mju_copy3(x1, status.x1);
  mju_copy3(x2, status.x2);
  return status.dist[0];
}

#undef EPA_VERT_EXPAND
