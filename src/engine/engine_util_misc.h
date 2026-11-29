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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_UTIL_MISC_H_
#define MUJOCO_SRC_ENGINE_ENGINE_UTIL_MISC_H_

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjexport.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjtype.h>
#include "engine/engine_util_blas.h"

#ifdef __cplusplus
extern "C" {
#endif

//------------------------------ tendons and actuators ---------------------------------------------

// wrap tendons around spheres and cylinders
MJAPI mjtNum mju_wrap(mjtNum wpnt[6], const mjtNum x0[3], const mjtNum x1[3], const mjtNum xpos[3],
                      const mjtNum xmat[9], mjtNum radius, int type, const mjtNum side[3]);

// wrap tendons around spheres and cylinders; if theta != NULL, writes geodesic turning angle
mjtNum mju_wrapGeom(mjtNum wpnt[6], mjtNum* theta, const mjtNum x0[3], const mjtNum x1[3],
                    const mjtNum xpos[3], const mjtNum xmat[9], mjtNum radius, int type,
                    const mjtNum side[3]);

// planar wrap over a chain of m circles: the shortest path from end0 to end1 that is homotopic, in
// the plane minus the circles, to the polyline through the sidesites projected onto their circles;
// circles are visited in order, and lifted off when the path does not touch them; returns length
//  input:  end[4]: endpoints, center[2*m], radius[m]: circles, side[2*m]: sidesites
//  output: pnt[4*m]: entry and exit points on each circle,
//          angle[m]: signed arc angle on each circle
//          (counterclockwise is positive), active[m]: 1 if the path touches the circle,
//          dir[2*(m+1)]: unit directions of the straight segments of the path, in order
//  scratch: 6*(2*m+2)^2 mjtNums, iscratch: 4*(2*m+2)^2 ints
MJAPI mjtNum mju_wrapChain(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir,
                           const mjtNum end[4], int m, const mjtNum* center, const mjtNum* radius,
                           const mjtNum* side, mjtNum* scratch, int* iscratch);

// planar wrap over a chain of m circles that starts on a circle: as mju_wrapChain, but the
// polyline through the side sites starts at center0, and the path leaves the start circle with
// center end[0..1] and radius r0 in orientation o0 (1: counterclockwise, -1: clockwise), writing
// the point where it leaves it to start[2]; if r0 is 0, the path starts at the point end[0..1]
// and nonzero o0 only resolves antiparallel sweep ties on the first polyline segment
MJAPI mjtNum mju_wrapChainCircle(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir,
                                 mjtNum start[2], const mjtNum end[4], const mjtNum center0[2],
                                 mjtNum r0, int o0, int m, const mjtNum* center,
                                 const mjtNum* radius, const mjtNum* side, mjtNum* scratch,
                                 int* iscratch);

// normalized muscle length-gain curve
MJAPI mjtNum mju_muscleGainLength(mjtNum length, mjtNum lmin, mjtNum lmax);

// muscle active force, prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax)
MJAPI mjtNum mju_muscleGain(mjtNum len, mjtNum vel, const mjtNum lengthrange[2],
                            mjtNum acc0, const mjtNum prm[9]);

// muscle passive force, prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax)
MJAPI mjtNum mju_muscleBias(mjtNum len, const mjtNum lengthrange[2],
                            mjtNum acc0, const mjtNum prm[9]);

// muscle time constant with optional smoothing
MJAPI mjtNum mju_muscleDynamicsTimescale(mjtNum dctrl, mjtNum tau_act, mjtNum tau_deact,
                                         mjtNum smoothing_width);

// muscle activation dynamics, prm = (tau_act, tau_deact, smoothing_width)
MJAPI mjtNum mju_muscleDynamics(mjtNum ctrl, mjtNum act, const mjtNum prm[3]);

// LuGre Stribeck function: g(v) = F_C + (F_S - F_C) * exp(-(v/v_S)^2)
mjtNum mj_lugreStribeck(mjtNum velocity, mjtNum F_C, mjtNum F_S, mjtNum v_S);

// DC motor activation slot indices (-1 = slot not active)
typedef struct {
  int slew;         // slew rate state
  int integral;     // integral state
  int temperature;  // temperature state
  int bristle;      // LuGre bristle state
  int current;      // current state
  int num_slots;    // number of DC motor states
} mjDCMotorSlots;

// compute activation slot indices for a DC motor actuator
// dynprm = actuator_dynprm row, gainprm = actuator_gainprm row
mjDCMotorSlots mj_dcmotorSlots(const mjtNum* dynprm, const mjtNum* gainprm);

// all 3 semi-axes of a geom
void mju_geomSemiAxes(mjtNum semiaxes[3], const mjtNum size[3], mjtGeom type);

// return 1 if geom type is a compact convex shape (sphere through mesh, or cone), 0 otherwise
static inline int mju_isCompactConvexGeom(int type) {
  return (type >= mjGEOM_SPHERE && type <= mjGEOM_MESH) || type == mjGEOM_CONE;
}


// return 1 if point is inside a primitive geom, 0 otherwise
int mju_insidePrimitive(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                        mjtGeom type, const mjtNum point[3]);

// compute ray origin and direction for pixel (col, row) in camera image
// directions are normalized so ray functions return actual 3D distance
void mju_camPixelRay(mjtNum origin[3], mjtNum direction[3],
                     const mjtNum cam_xpos[3], const mjtNum cam_xmat[9],
                     int col, int row, mjtNum fx, mjtNum fy, mjtNum cx, mjtNum cy,
                     int projection, mjtNum ortho_extent);

//------------------------------ Flex interpolation ------------------------------------------------

// evaluate the deformation gradient at p using the nodal dof values
MJAPI void mju_defGradient(mjtNum res[9], const mjtNum p[3], const mjtNum* dof, int order);

// evaluate the basis functions at x for all nodes in the cell
MJAPI void mju_evalBasisArray(mjtNum* basis, const mjtNum x[3], int order);

// map global parametric coord to cell-local coord and build node indices
MJAPI int mju_cellLookup(const mjtNum coord[3], const int cellnum[3], int order,
                         int cell, mjtNum local[3], int* nodeindices);

// active cell of a point at [0,1]^3 parametric coordinates coord: its (clamped) natural cell if
// that cell is not empty, otherwise the nearest non-empty cell; cellempty can be NULL
MJAPI int mju_flexActiveCell(const mjtNum coord[3], const int cellnum[3], const mjtBool* cellempty);

// gather cell-local quantities and optionally compute rotation
MJAPI void mju_flexGatherCellState(int order, int cy, int cz, int ci, int cj, int ck,
                                   const mjtNum* xpos_g, const mjtNum* vel_g,
                                   const mjtNum* xpos0_g, mjtNum* xpos_c, mjtNum* vel_c,
                                   mjtNum* xpos0_c, int* nodeindices, mjtNum* quat);

// gather face-element-local quantities and optionally compute rotation (shell mode)
MJAPI void mju_flexGatherFaceState(int order, int cx, int cy, int cz,
                                   int face_elem_idx,
                                   const mjtNum* xpos_g, const mjtNum* vel_g,
                                   const mjtNum* xpos0_g,
                                   mjtNum* xpos_f, mjtNum* vel_f, mjtNum* xpos0_f,
                                   int* nodeindices, mjtNum* quat);

// compute corotational rotation from 2D deformation gradient on a flat face
MJAPI void mju_flexInterpRotation2D(int order, const mjtNum* xpos_f, int npe,
                                    int axis0, int axis1, int normal_axis,
                                    const mjtNum local[2], mjtNum* quat);

// compute unnormalized surface normal and tangent vectors at a parametric point
// on a 2D face element; normal = t1 x t2 (unnormalized)
MJAPI void mju_flexFaceNormal2D(mjtNum normal[3], mjtNum t1[3], mjtNum t2[3],
                                int order, const mjtNum* xpos_f,
                                const mjtNum local[2]);


// 1D shape function: order 1 (linear) or 2 (quadratic), node index i
static inline mjtNum mju_flexPhi(mjtNum s, int i, int order) {
  if (order == 1) return i == 0 ? 1 - s : s;
  switch (i) {
    case 0: return 2*s*s - 3*s + 1;
    case 1: return 4*(s - s*s);
    case 2: return 2*s*s - s;
    default: return 0;
  }
}


// 1D shape function gradient
static inline mjtNum mju_flexDphi(mjtNum s, int i, int order) {
  if (order == 1) return i == 0 ? -1 : 1;
  switch (i) {
    case 0: return 4*s - 3;
    case 1: return 4*(1 - 2*s);
    case 2: return 4*s - 1;
    default: return 0;
  }
}


// clip x to [min, max], preserving x if NaN
static inline mjtNum mju_flexClip(mjtNum x, mjtNum min, mjtNum max) {
  return x < min ? min : (x > max ? max : x);
}


// cell indices ijk and cell-local coordinates of parametric point coord in a flex lattice:
//   the natural (clamped) cell of coord, or cell if cell >= 0 and differs from it, in which case
//   local is extrapolated within [-0.02, 1.02]^3; shared by mju_cellLookup and inlined kernels
static inline void mju_flexCellLocal(int ijk[3], mjtNum local[3], const mjtNum coord[3],
                                     const int cellnum[3], int cell) {
  int cx = cellnum[0], cy = cellnum[1], cz = cellnum[2];

  // find containing cell
  int ci = (int)mju_floor(coord[0] * cx);
  int cj = (int)mju_floor(coord[1] * cy);
  int ck = (int)mju_floor(coord[2] * cz);
  ci = mjMIN(ci, cx - 1); ci = mjMAX(ci, 0);
  cj = mjMIN(cj, cy - 1); cj = mjMAX(cj, 0);
  ck = mjMIN(ck, cz - 1); ck = mjMAX(ck, 0);

  // if precomputed cell differs from natural cell, redirect and extrapolate within [-0.02, 1.02]
  if (cell >= 0 && cell != ci * cy * cz + cj * cz + ck) {
    ck = cell % cz;
    cj = (cell / cz) % cy;
    ci = cell / (cy * cz);
    const mjtNum kMaxExtrap = 0.02;  // must match kSliverMargin in user_flexcomp.cc
    local[0] = mju_flexClip(coord[0] * cx - ci, -kMaxExtrap, 1 + kMaxExtrap);
    local[1] = mju_flexClip(coord[1] * cy - cj, -kMaxExtrap, 1 + kMaxExtrap);
    local[2] = mju_flexClip(coord[2] * cz - ck, -kMaxExtrap, 1 + kMaxExtrap);
  } else {
    local[0] = mju_flexClip(coord[0] * cx - ci, 0, 1);
    local[1] = mju_flexClip(coord[1] * cy - cj, 0, 1);
    local[2] = mju_flexClip(coord[2] * cz - ck, 0, 1);
  }
  ijk[0] = ci;
  ijk[1] = cj;
  ijk[2] = ck;
}


// evaluate 2D face tangent vectors (t1, t2) at face center (0.5, 0.5)
static inline void mju_flexFaceCenterTangents(mjtNum t1[3], mjtNum t2[3],
                                              const mjtNum* xpos_f, int order) {
  if (order == 1) {
    for (int c=0; c < 3; c++) {
      t1[c] = ((-xpos_f[0+c]/2 - xpos_f[3+c]/2) +
               xpos_f[6+c]/2) + xpos_f[9+c]/2;
      t2[c] = ((-xpos_f[0+c]/2 + xpos_f[3+c]/2) -
               xpos_f[6+c]/2) + xpos_f[9+c]/2;
    }
    return;
  }
  t1[0] = t1[1] = t1[2] = 0;
  t2[0] = t2[1] = t2[2] = 0;
  int idx = 0;
  for (int l0=0; l0 <= order; l0++) {
    for (int l1=0; l1 <= order; l1++) {
      mjtNum grad0 = mju_flexDphi(0.5, l0, order) * mju_flexPhi(0.5, l1, order);
      mjtNum grad1 = mju_flexPhi(0.5, l0, order) * mju_flexDphi(0.5, l1, order);
      for (int c=0; c < 3; c++) {
        t1[c] += xpos_f[3*idx+c] * grad0;
        t2[c] += xpos_f[3*idx+c] * grad1;
      }
      idx++;
    }
  }
}
//------------------------------ Base64 ------------------------------------------------------------

// encode data as Base64 into buf (including padding and null char)
// returns number of chars written in buf: 4 * [(ndata + 2) / 3] + 1
MJAPI size_t mju_encodeBase64(char* buf, const uint8_t* data, size_t ndata);

// return size in decoded bytes if s is a valid Base64 encoding
// return 0 if s is empty or invalid Base64 encoding
MJAPI size_t mju_isValidBase64(const char* s);

// decode valid Base64 in string s into buf, undefined behavior if s is not valid Base64
// returns number of bytes decoded (upper limit of 3 * (strlen(s) / 4))
MJAPI size_t mju_decodeBase64(uint8_t* buf, const char* s);

//------------------------------ history buffers ---------------------------------------------------

// buffer layout: [user(1), cursor(1), times(n), values(n*dim)]
// - user: 1 mjtNum reserved for user data (ignored by these functions)
// - cursor: 1 mjtNum for circular buffer index (integer stored as mjtNum)
// - times: n timestamps, contiguous at buf[2..n+1]
// - values: n*dim values, contiguous at buf[n+2..n+2+n*dim-1]
// total buffer size: 2 + n*(1 + dim)

// initialize history buffer with given times and values; times must be strictly increasing
// values is size n x dim
MJAPI void mju_historyInit(mjtNum* buf, int n, int dim, const mjtNum* times,
                           const mjtNum* values, mjtNum user);

// find insertion slot for sample at time t, maintaining sorted order
// returns pointer to value slot (size dim) where caller should write
MJAPI mjtNum* mju_historyInsert(mjtNum* buf, int n, int dim, mjtNum t);

// read vector value at time t; interp: 0=zero-order-hold, 1=linear, 2=cubic spline
// returns pointer to sample on exact match, before oldest, after newest, or ZOH (res untouched)
// returns NULL and writes interpolated result to res on interpolation
MJAPI const mjtNum* mju_historyRead(const mjtNum* buf, int n, int dim,
                                    mjtNum* res, mjtNum t, int interp);

//------------------------------ miscellaneous -----------------------------------------------------

// convert contact force to pyramid representation
MJAPI void mju_encodePyramid(mjtNum* pyramid, const mjtNum* force,
                             const mjtNum* mu, int dim);

// convert pyramid representation to contact force
MJAPI void mju_decodePyramid(mjtNum* force, const mjtNum* pyramid,
                             const mjtNum* mu, int dim);

// integrate spring-damper analytically, return pos(dt)
MJAPI mjtNum mju_springDamper(mjtNum pos0, mjtNum vel0, mjtNum Kp, mjtNum Kv, mjtNum dt);

// return 1 if point is outside box given by pos, mat, size * inflate
// return -1 if point is inside box given by pos, mat, size / inflate
// return 0 if point is between the inflated and deflated boxes
MJAPI int mju_outsideBox(const mjtNum point[3], const mjtNum pos[3], const mjtNum mat[9],
                         const mjtNum size[3], mjtNum inflate);

// print matrix
MJAPI void mju_printMat(const mjtNum* mat, int nr, int nc);

// print sparse matrix to screen
MJAPI void mju_printMatSparse(const mjtNum* mat, int nr,
                              const int* rownnz, const int* rowadr,
                              const int* colind);

// min function, single evaluation of a and b
MJAPI mjtNum mju_min(mjtNum a, mjtNum b);

// max function, single evaluation of a and b
MJAPI mjtNum mju_max(mjtNum a, mjtNum b);

// clip x to the range [min, max]
MJAPI mjtNum mju_clip(mjtNum x, mjtNum min, mjtNum max);

// sign function
MJAPI mjtNum mju_sign(mjtNum x);

// round to nearest integer; return 0 if x is NaN
MJAPI int mju_round(mjtNum x);

// convert type id (mjtObj) to type name
MJAPI const char* mju_type2Str(int type);

// convert type name to type id (mjtObj)
MJAPI int mju_str2Type(const char* str);

// return human readable number of bytes using standard letter suffix
MJAPI const char* mju_writeNumBytes(size_t nbytes);

// warning text
MJAPI const char* mju_warningText(int warning, size_t info);

// return 1 if nan or abs(x)>mjMAXVAL, 0 otherwise
MJAPI int mju_isBad(mjtNum x);

// return 1 if all elements are numerically 0 (-0.0 treated as zero)
MJAPI int mju_isZero(const mjtNum* vec, int n);

// return 1 if all elements are 0x00, faster than mju_isZero
MJAPI int mju_isZeroByte(const unsigned char* vec, int n);

// set integer vector to 0
MJAPI void mju_zeroInt(int* res, int n);

// copy int vector vec into res
void mju_copyInt(int* res, const int* vec, int n);

// fill int vector with val
void mju_fillInt(int* res, int val, int n);

// standard normal random number generator (optional second number)
MJAPI mjtNum mju_standardNormal(mjtNum* num2);

// convert from float to mjtNum
MJAPI void mju_f2n(mjtNum* res, const float* vec, int n);

// convert from mjtNum to float
MJAPI void mju_n2f(float* res, const mjtNum* vec, int n);

// convert from double to mjtNum
MJAPI void mju_d2n(mjtNum* res, const double* vec, int n);

// convert from mjtNum to double
MJAPI void mju_n2d(double* res, const mjtNum* vec, int n);

// gather mjtNums: res[i] = vec[ind[i]], or copy if ind is NULL
MJAPI void mju_gather(mjtNum* res, const mjtNum* vec, const int* ind, int n);

// gather mjtNums, set to 0 at negative indices
MJAPI void mju_gatherMasked(mjtNum* res, const mjtNum* vec, const int* ind, int n);

// scatter mjtNums: res[ind[i]] = vec[i], or copy if ind is NULL
void mju_scatter(mjtNum* res, const mjtNum* vec, const int* ind, int n);

// gather integers
void mju_gatherInt(int* res, const int* vec, const int* ind, int n);

// scatter integers
void mju_scatterInt(int* res, const int* vec, const int* ind, int n);

// insertion sort, increasing order
MJAPI void mju_insertionSort(mjtNum* list, int n);

// integer insertion sort, increasing order
MJAPI void mju_insertionSortInt(int* list, int n);

// Halton sequence
MJAPI mjtNum mju_Halton(int index, int base);

// call strncpy, then set dst[n-1] = 0
MJAPI char* mju_strncpy(char *dst, const char *src, int n);

// polynomial force coefficient: force = -mju_polyForce(...) * x
//   flg_odd=0: linear + poly[0]*x   + poly[1]*x^2 + ...
//   flg_odd=1: linear + poly[0]*|x| + poly[1]*x^2 + ...
MJAPI mjtNum mju_polyForce(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd);

// derivative of (mju_polyForce * x) w.r.t. x
MJAPI mjtNum mjd_xPolyForce(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd);

// potential energy: integral from 0 to x of mju_polyForce * t dt
mjtNum mju_polyPotential(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd);

// sigmoid function over 0<=x<=1 using quintic polynomial
MJAPI mjtNum mju_sigmoid(mjtNum x);

// compute the barycentric weights w of the closest point on triangle ABC to p
void mjc_triWeights(mjtNum w[3], const mjtNum p[3], const mjtNum a[3], const mjtNum b[3],
                    const mjtNum c[3]);

// compute the barycentric weights w = {s1, t1, s2, t2} in [0, 1] of the closest points
// A + s*(B - A) on segment AB and C + t*(D - C) on segment CD;
// return the number of closest point pairs (1, or 2 if parallel)
int mjc_segWeights(mjtNum w[4], const mjtNum a[3], const mjtNum b[3], const mjtNum c[3],
                   const mjtNum d[3]);

// compute centered weights w = {u1, v1, u2, v2} in [-1, 1] of the closest points
// u*a1 and rel + v*a2 on two centered segments; return pair count (1, or 2 if parallel)
int mjc_segWeightsCentered(mjtNum w[4], const mjtNum a1[3], const mjtNum a2[3],
                           const mjtNum rel[3]);


// return 1 if vec1==vec2, 0 otherwise
static inline
int mju_compare(const int* vec1, const int* vec2, int n) {
  if (n <= 0) {
    return 1;
  }
  return !memcmp(vec1, vec2, (size_t)n*sizeof(int));
}


// merge unique sorted integers, merge array must be large enough (not checked for)
static inline
int mj_mergeSorted(int* merge, const int* chain1, int n1, const int* chain2, int n2) {
  // special case: one or both empty
  if (n1 == 0) {
    if (n2 == 0) {
      return 0;
    }
    memcpy(merge, chain2, n2 * sizeof(int));
    return n2;
  } else if (n2 == 0) {
    memcpy(merge, chain1, n1 * sizeof(int));
    return n1;
  }

  // special case: identical pattern
  if (n1 == n2 && mju_compare(chain1, chain2, n1)) {
    memcpy(merge, chain1, n1 * sizeof(int));
    return n1;
  }

  // merge while both chains are non-empty
  int i = 0, j = 0, k = 0;
  while (i < n1 && j < n2) {
    int c1 = chain1[i];
    int c2 = chain2[j];

    if (c1 < c2) {
      merge[k++] = c1;
      i++;
    } else if (c1 > c2) {
      merge[k++] = c2;
      j++;
    } else {  // c1 == c2
      merge[k++] = c1;
      i++;
      j++;
    }
  }

  // copy remaining
  if (i < n1) {
    memcpy(merge + k, chain1 + i, (n1 - i)*sizeof(int));
    k += n1 - i;
  } else if (j < n2) {
    memcpy(merge + k, chain2 + j, (n2 - j)*sizeof(int));
    k += n2 - j;
  }

  return k;
}

#ifdef __cplusplus
}
#endif
#endif  // MUJOCO_SRC_ENGINE_ENGINE_UTIL_MISC_H_
