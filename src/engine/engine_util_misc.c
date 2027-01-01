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

#include "engine/engine_util_misc.h"

#include <ctype.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <mujoco/mjmacro.h>
#include <mujoco/mjtype.h>
#include "engine/engine_array_safety.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_spatial.h"

//------------------------------ tendon wrapping ---------------------------------------------------

// check for intersection of two 2D line segments
static mjtBool is_intersect(const mjtNum* p1, const mjtNum* p2,
                            const mjtNum* p3, const mjtNum* p4) {
  mjtNum u[2] = {p2[0] - p1[0], p2[1] - p1[1]};
  mjtNum v[2] = {p4[0] - p3[0], p4[1] - p3[1]};

  // compute determinant, check
  mjtNum det = v[1]*u[0] - v[0]*u[1];
  if (mju_abs(det) < mjMINVAL) {
    return false;
  }

  // compute intersection point on each line
  mjtNum s = (det > 0 ? 1 : -1);
  mjtNum w[2] = {p1[0] - p3[0], p1[1] - p3[1]};
  mjtNum d[2] = {p2[0] - p4[0], p2[1] - p4[1]};
  mjtNum a0 = (v[0]*w[1] - v[1]*w[0]) * s;
  mjtNum a1 = (v[0]*d[1] - v[1]*d[0]) * s;
  mjtNum b0 = (u[0]*w[1] - u[1]*w[0]) * s;
  mjtNum b1 = (u[0]*d[1] - u[1]*d[0]) * s;

  return (a0 >= 0 && a1 < 0 && b0 >= 0 && b1 < 0);
}


// 2D determinant det([p, q])
static inline mjtNum det2(const mjtNum p[2], const mjtNum q[2]) {
  return p[0]*q[1] - p[1]*q[0];
}


// 2D dot product p . q
static inline mjtNum dot2(const mjtNum p[2], const mjtNum q[2]) {
  return p[0]*q[0] + p[1]*q[1];
}


// curve length along circle
static mjtNum length_circle(const mjtNum* p0, const mjtNum* p1, int ind, mjtNum radius) {
  // compute angle between 0 and pi
  mjtNum cross = det2(p1, p0);
  mjtNum angle = mju_atan2(mju_abs(cross), dot2(p0, p1));

  // flip if necessary
  if (angle > (mjtNum)1e-6 && ((cross > 0 && ind) || (cross < 0 && !ind))) {
    angle = 2*(mjtNum)mjPI - angle;
  }

  return radius*angle;
}


// signed angle swept from p to q around the origin, in (-pi, pi]
static mjtNum winding_angle(const mjtNum p[2], const mjtNum q[2]) {
  return mju_atan2(det2(p, q), dot2(p, q));
}


// set *oct in [-4, 3] bounding atan2(y, x) inside [oct*pi/4, (oct+1)*pi/4];
// returns 1 if valid, 0 for (y == 0 && x <= 0) or NaN so callers fall back to atan2
static inline int winding_octant(mjtNum y, mjtNum x, int* oct) {
  if (y > 0) {
    if (x >= 0) {
      *oct = y <= x ? 0 : 1;
      return 1;
    } else if (x < 0) {  // explicit test so NaN falls through to return 0
      *oct = y >= -x ? 2 : 3;
      return 1;
    }
  } else if (y < 0) {
    if (x >= 0) {
      *oct = -y <= x ? -1 : -2;
      return 1;
    } else if (x < 0) {  // explicit test so NaN falls through to return 0
      *oct = -y >= -x ? -3 : -4;
      return 1;
    }
  } else if (y == 0 && x > 0) {
    *oct = 0;
    return 1;
  }
  return 0;
}


// return 1 and set *wside = winding(end0->side->end1) if sidesite wraps, else return 0
static inline int wrap_side_winding(mjtNum* wside, const mjtNum end[4],
                                    const mjtNum side[2], int clear) {
  mjtNum y1 = det2(end, side), x1 = dot2(end, side);
  mjtNum y2 = det2(side, end+2), x2 = dot2(side, end+2);

  // clear segment: compare |w1 + w2 - w3| against pi using w_i in [o_i, o_i+1]*pi/4
  // gives w1 + w2 - w3 in [diff-1, diff+2]*pi/4 where diff = o1 + o2 - o3:
  //   diff in [-2, 1]     => |sum| <= 3*pi/4 < pi (no wrap; pi/4 margin)
  //   diff >= 6 or <= -7  => |sum| >= 5*pi/4 > pi (wrap; extra octant keeps atan2 rounding at
  //                          diff = 5/-6 away from +-pi; triangles hit {-1,0} or {-9,-8,7,8})
  if (clear) {
    mjtNum y3 = det2(end, end+2), x3 = dot2(end, end+2);
    int o1, o2, o3, diff = 0;
    int ok = winding_octant(y1, x1, &o1) &&
             winding_octant(y2, x2, &o2) &&
             winding_octant(y3, x3, &o3);
    if (ok) {
      diff = o1 + o2 - o3;
      if (diff >= -2 && diff <= 1) {
        return 0;
      }
    }
    *wside = mju_atan2(y1, x1) + mju_atan2(y2, x2);
    if ((!ok || (diff < 6 && diff > -7)) &&
        mju_abs(*wside - mju_atan2(y3, x3)) < (mjtNum)mjPI) {
      return 0;
    }
    return 1;
  }

  *wside = mju_atan2(y1, x1) + mju_atan2(y2, x2);
  return 1;
}


// 2D circle wrap
//  input:  pair of 2D endpoints in end[4], optional 2D side point in side[2], radius
//  output: return length of circular wrap or -1
//          pair of 2D points in pnt[4]
static mjtNum wrap_circle(mjtNum pnt[4], const mjtNum end[4], const mjtNum* side, mjtNum radius) {
  mjtNum sqlen0 = end[0]*end[0] + end[1]*end[1];
  mjtNum sqlen1 = end[2]*end[2] + end[3]*end[3];
  mjtNum sqrad = radius*radius;

  // either point inside circle or circle too small: no wrap
  if (sqlen0 < sqrad || sqlen1 < sqrad || radius < mjMINVAL) {
    return -1;
  }

  // points too close: no wrap
  mjtNum dif[2] = {end[2]-end[0], end[3]-end[1]};
  mjtNum dd = dif[0]*dif[0] + dif[1]*dif[1];
  if (dd < mjMINVAL) {
    return -1;
  }

  // find nearest point on line segment to origin: a*dif + d0
  mjtNum a = -(dif[0]*end[0]+dif[1]*end[1])/dd;
  if (a < 0) {
    a = 0;
  } else if (a > 1) {
    a = 1;
  }

  // check for intersection
  mjtNum tmp[2] = {a*dif[0] + end[0], a*dif[1] + end[1]};
  int clear = tmp[0]*tmp[0] + tmp[1]*tmp[1] > sqrad;

  // side: the path is homotopic to the polyline end0 -> side -> end1, whose winding angle around
  // the center determines the wrap orientation; the segment end0 -> end1 is in the same homotopy
  // class iff its winding angle is the same (they differ by multiples of 2*pi)
  if (side) {
    mjtNum wside;
    if (!wrap_side_winding(&wside, end, side, clear)) {
      return -1;
    }

    // construct sol[wside > 0] (matches i=0/1 in the no-side loop below)
    mjtNum sqrt0 = mju_sqrt(sqlen0 - sqrad);
    mjtNum sqrt1 = mju_sqrt(sqlen1 - sqrad);
    int sgn = wside > 0 ? -1 : 1;
    pnt[0] = (end[0]*sqrad + sgn*radius*end[1]*sqrt0)/sqlen0;
    pnt[1] = (end[1]*sqrad - sgn*radius*end[0]*sqrt0)/sqlen0;
    pnt[2] = (end[2]*sqrad - sgn*radius*end[3]*sqrt1)/sqlen1;
    pnt[3] = (end[3]*sqrad + sgn*radius*end[2]*sqrt1)/sqlen1;

    // check for intersection
    if (is_intersect(end, pnt, end+2, pnt+2)) {
      return -1;
    }

    // side: the path winds like the polyline, so the arc angle is its winding minus that of the
    // tangent segments; unlike length_circle, this is accurate for wraps close to 2*pi
    mjtNum arc = wside - winding_angle(end, pnt) - winding_angle(pnt+2, end+2);
    return radius*mju_abs(arc);
  }

  // clear segment without side: no wrap
  if (clear) {
    return -1;
  }

  // construct the two solutions, compute goodness
  mjtNum sqrt0 = mju_sqrt(sqlen0 - sqrad);
  mjtNum sqrt1 = mju_sqrt(sqlen1 - sqrad);
  mjtNum sol[2][2][2], good[2];
  mjtBool isect[2];
  for (int i=0; i < 2; i++) {
    int sgn = (i == 0 ? 1 : -1);

    sol[i][0][0] = (end[0]*sqrad + sgn*radius*end[1]*sqrt0)/sqlen0;
    sol[i][0][1] = (end[1]*sqrad - sgn*radius*end[0]*sqrt0)/sqlen0;
    sol[i][1][0] = (end[2]*sqrad - sgn*radius*end[3]*sqrt1)/sqlen1;
    sol[i][1][1] = (end[3]*sqrad + sgn*radius*end[2]*sqrt1)/sqlen1;

    // goodness: shorter path
    mjtNum tx = sol[i][0][0] - sol[i][1][0];
    mjtNum ty = sol[i][0][1] - sol[i][1][1];
    good[i] = -(tx*tx + ty*ty);

    // penalize for intersection
    isect[i] = is_intersect(end, sol[i][0], end+2, sol[i][1]);
    if (isect[i]) {
      good[i] = -10000;
    }
  }

  // select the better solution
  int i = (good[0] > good[1] ? 0 : 1);
  if (isect[i]) {
    return -1;
  }
  pnt[0] = sol[i][0][0];
  pnt[1] = sol[i][0][1];
  pnt[2] = sol[i][1][0];
  pnt[3] = sol[i][1][1];

  // return curve length
  return length_circle(pnt, pnt+2, i, radius);
}


// 2D inside wrap
//  input: pair of 2D endpoints in end[4], radius
//  output: pair of 2D points in pnt[4]; return 0 if wrap, -1 if no wrap
static mjtNum wrap_inside(mjtNum pnt[4], const mjtNum end[4], mjtNum radius) {
  // algorithm parameters
  const int maxiter = 20;
  const mjtNum tolerance = 1e-6;

  // constants
  mjtNum len0 = mju_norm(end, 2);
  mjtNum len1 = mju_norm(end+2, 2);
  mjtNum dif[2] = {end[2]-end[0], end[3]-end[1]};
  mjtNum dd = dif[0]*dif[0] + dif[1]*dif[1];

  // either point inside circle or circle too small: no wrap
  if (len0 <= radius || len1 <= radius || radius < mjMINVAL || len0 < mjMINVAL || len1 < mjMINVAL) {
    return -1;
  }

  // segment-circle intersection: no wrap
  if (dd > mjMINVAL) {
    // find nearest point on line segment to origin: d0 + a*dif
    mjtNum a = -(dif[0]*end[0] + dif[1]*end[1]) / dd;

    // in segment
    if (a > 0 && a < 1) {
      mjtNum tmp[2];
      mju_addScl(tmp, end, dif, a, 2);
      if (mju_norm(tmp, 2) <= radius) {
        return -1;
      }
    }
  }

  // prepare default in case of numerical failure: average
  pnt[0] = (end[0] + end[2])/2;
  pnt[1] = (end[1] + end[3])/2;
  mju_normalize(pnt, 2);
  mju_scl(pnt, pnt, radius, 2);
  pnt[2] = pnt[0];
  pnt[3] = pnt[1];

  // compute function parameters: asin(A*z) + asin(B*z) - 2*asin(z) + G = 0
  mjtNum A = radius/len0;
  mjtNum B = radius/len1;
  mjtNum cosG = (len0*len0 + len1*len1 - dd) / (2*len0*len1);
  if (cosG < -1+mjMINVAL) {
    return -1;
  } else if (cosG > 1-mjMINVAL) {
    return 0;
  }
  mjtNum G = mju_acos(cosG);

  // init
  mjtNum phi = mjPI/2;
  mjtNum z = mju_sin(phi);
  mjtNum f = mju_asin(A*z) + mju_asin(B*z) - 2*phi + G;

  // make sure init is not on the other side
  if (f > 0) {
    return 0;
  }

  // Newton method
  int iter;
  for (iter=0; iter < maxiter && mju_abs(f) > tolerance; iter++) {
    // derivative
    mjtNum df = mju_cos(phi)*(A/mju_max(mjMINVAL, mju_sqrt(1-z*z*A*A)) +
                              B/mju_max(mjMINVAL, mju_sqrt(1-z*z*B*B))) - 2;

    // check sign; SHOULD NOT OCCUR
    if (df > -mjMINVAL) {
      return 0;
    }

    // new point
    mjtNum phi1 = phi - f/df;

    // make sure we are moving to the left; SHOULD NOT OCCUR
    if (phi1 > phi) {
      return 0;
    }

    // update solution
    phi = phi1;
    z = mju_sin(phi);
    f = mju_asin(A*z) + mju_asin(B*z) - 2*phi + G;

    // exit if positive; SHOULD NOT OCCUR
    if (f > tolerance) {
      return 0;
    }
  }

  // check convergence
  if (iter >= maxiter) {
    return 0;
  }

  // finalize: rotation by ang from vec = a or b, depending on cross(a,b) sign
  mjtNum vec[2];
  mjtNum ang;
  if (end[0]*end[3] - end[1]*end[2] > 0) {
    mju_copy(vec, end, 2);
    ang = phi - mju_asin(A*z);
  } else {
    mju_copy(vec, end+2, 2);
    ang = phi - mju_asin(B*z);
  }
  mju_normalize(vec, 2);
  pnt[0] = radius*(mju_cos(ang)*vec[0] - mju_sin(ang)*vec[1]);
  pnt[1] = radius*(mju_sin(ang)*vec[0] + mju_cos(ang)*vec[1]);
  pnt[2] = pnt[0];
  pnt[3] = pnt[1];

  return 0;
}


// wrap tendons around spheres and cylinders; if theta != NULL, writes geodesic turning angle
//  input:  x0, x1: pair of 3D endpoints
//          xpos, xmat, radius: position, orientation and radius of geom
//          type: wrap type (mjtWrap)
//          side: 3D position of sidesite
//  output: return wrap length, -1 if no wrap
//          wpnt: pair of 3D wrap points
//          theta: turning angle delta_phi*cos(pitch) when positive wrap, 0 otherwise
mjtNum mju_wrapGeom(mjtNum wpnt[6], mjtNum* theta, const mjtNum x0[3], const mjtNum x1[3],
                    const mjtNum xpos[3], const mjtNum xmat[9], mjtNum radius,
                    int type, const mjtNum side[3]) {
  if (theta) {
    *theta = 0;
  }

  // check object type;  SHOULD NOT OCCUR
  if (type != mjWRAP_SPHERE && type != mjWRAP_CYLINDER) {
    mjERROR("unknown wrapping object type %d", type);
  }

  // map sites to wrap object's local frame
  mjtNum tmp[3];
  mju_sub3(tmp, x0, xpos);
  mjtNum p[2][3];
  mju_mulMatTVec3(p[0], xmat, tmp);
  mju_sub3(tmp, x1, xpos);
  mju_mulMatTVec3(p[1], xmat, tmp);

  // too close to origin: return
  mjtNum minsq = mjMINVAL*mjMINVAL;
  if (mju_dot3(p[0], p[0]) < minsq || mju_dot3(p[1], p[1]) < minsq) {
    return -1;
  }

  // construct 2D frame for circle wrap
  mjtNum axis[2][3];
  if (type == mjWRAP_SPHERE) {
    // 1st axis = p0
    mju_copy3(axis[0], p[0]);
    mju_normalize3(axis[0]);

    // normal to p0-0-p1 plane = cross(p0, p1)
    mjtNum normal[3];
    mju_cross(normal, p[0], p[1]);
    mjtNum nrm = mju_normalize3(normal);

    // if (p0, p1) parallel: different normal
    if (nrm < mjMINVAL) {
      // find max component of axis0
      int i = 0;
      if (mju_abs(axis[0][1]) > mju_abs(axis[0][0]) &&
          mju_abs(axis[0][1]) > mju_abs(axis[0][2])) {
        i = 1;
      }
      if (mju_abs(axis[0][2]) > mju_abs(axis[0][0]) &&
          mju_abs(axis[0][2]) > mju_abs(axis[0][1])) {
        i = 2;
      }

      // init second axis: 0 at i; 1 elsewhere
      axis[1][0] = 1;
      axis[1][1] = 1;
      axis[1][2] = 1;
      axis[1][i] = 0;

      // recompute normal
      mju_cross(normal, axis[0], axis[1]);
      mju_normalize3(normal);
    }

    // 2nd axis = cross(normal, p0)
    mju_cross(axis[1], normal, axis[0]);
    mju_normalize3(axis[1]);
  } else {
    // 1st axis = x
    axis[0][0] = 1;
    axis[0][1] = axis[0][2] = 0;

    // 2nd axis = y
    axis[1][1] = 1;
    axis[1][0] = axis[1][2] = 0;
  }

  // project points in 2D frame: p => d
  mjtNum s[3], d[4], sd[2];
  d[0] = mju_dot3(p[0], axis[0]);
  d[1] = mju_dot3(p[0], axis[1]);
  d[2] = mju_dot3(p[1], axis[0]);
  d[3] = mju_dot3(p[1], axis[1]);

  // handle sidesite and apply wrap
  mjtNum wlen;
  mjtNum pnt[4];
  if (side) {
    // side point: apply same projection as x0, x1
    mju_sub3(tmp, side, xpos);
    mju_mulMatTVec3(s, xmat, tmp);

    // apply inside wrap
    if (radius > 0 && mju_dot3(s, s) < radius*radius) {
      wlen = wrap_inside(pnt, d, radius);
    }

    // apply circle wrap
    else {
      // side point: project and rescale
      sd[0] = mju_dot3(s, axis[0]);
      sd[1] = mju_dot3(s, axis[1]);
      mju_normalize(sd, 2);
      mju_scl(sd, sd, radius, 2);
      wlen = wrap_circle(pnt, d, sd, radius);
    }
  } else {
    wlen = wrap_circle(pnt, d, NULL, radius);
  }

  // no wrap: return
  if (wlen < 0) {
    return -1;
  }

  // reconstruct 3D points in local frame: res
  mjtNum res[6];
  for (int i=0; i < 2; i++) {
    // res = axis0*d0 + axis1*d1
    mju_scl3(res+3*i, axis[0], pnt[2*i]);
    mju_scl3(tmp, axis[1], pnt[2*i+1]);
    mju_addTo3(res+3*i, tmp);
  }

  // cylinder: correct along z
  if (type == mjWRAP_CYLINDER) {
    // set vertical coordinates
    mjtNum L0 = mju_sqrt((p[0][0]-res[0])*(p[0][0]-res[0]) + (p[0][1]-res[1])*(p[0][1]-res[1]));
    mjtNum L1 = mju_sqrt((p[1][0]-res[3])*(p[1][0]-res[3]) + (p[1][1]-res[4])*(p[1][1]-res[4]));
    res[2] = p[0][2] + (p[1][2] - p[0][2])*L0 / (L0+wlen+L1);
    res[5] = p[0][2] + (p[1][2] - p[0][2])*(L0+wlen) / (L0+wlen+L1);

    // geodesic turning angle delta_phi * cos(pitch) from local planar lengths
    if (theta && wlen > 0 && radius > mjMINVAL) {
      mjtNum tot = L0 + wlen + L1;
      mjtNum dz = p[1][2] - p[0][2];
      mjtNum adz = mju_abs(dz);
      mjtNum cosg;
      if (adz <= tot) {
        mjtNum slope = dz / tot;
        cosg = 1 / mju_sqrt(1 + slope*slope);
      } else {
        mjtNum ratio = tot / adz;
        cosg = ratio / mju_sqrt(1 + ratio*ratio);
      }
      *theta = (wlen / radius) * cosg;
    }

    // correct wlen for height
    mjtNum height = mju_abs(res[5] - res[2]);
    wlen = mju_sqrt(wlen*wlen + height*height);
  } else if (theta && wlen > 0 && radius > mjMINVAL) {
    *theta = wlen / radius;
  }

  // map back to global frame: wpnt
  mju_mulMatVec3(wpnt, xmat, res);
  mju_mulMatVec3(wpnt+3, xmat, res+3);
  mju_addTo3(wpnt, xpos);
  mju_addTo3(wpnt+3, xpos);

  return wlen;
}


// wrap tendons around spheres and cylinders
mjtNum mju_wrap(mjtNum wpnt[6], const mjtNum x0[3], const mjtNum x1[3],
                const mjtNum xpos[3], const mjtNum xmat[9], mjtNum radius,
                int type, const mjtNum side[3]) {
  return mju_wrapGeom(wpnt, NULL, x0, x1, xpos, xmat, radius, type, side);
}



//------------------------------ chain wrapping ----------------------------------------------------

// planar chain: element 0 is the start point, or a start circle that the path leaves with a given
// orientation, elements 1..m are the circles, element m+1 is the end point; the polyline passes
// through the start point (or center), the sidesites projected onto their circles and the end point
typedef struct {
  int m;                 // number of circles
  const mjtNum* end;     // endpoints (4)
  const mjtNum* center;  // circle centers (2*m)
  const mjtNum* radius;  // circle radii (m)
  mjtNum* poly;          // polyline points (2*(m+2))
  mjtNum* pre;           // prefix sums of polyline winding angles around each center (m*(m+2))
  int* keep;             // 1 if the circle can be touched (m)
  int* orient;           // local turn sign of the polyline at each sidesite (m)
  mjtNum r0;             // radius of the start circle, 0 for a start point
  int o0;                // orientation in which the path leaves the start circle
  mjtNum* start;         // point where the path leaves the start circle (2, optional)
} WrapChain;


// center of chain element i
static const mjtNum* chain_center(const WrapChain* c, int i) {
  return i == 0 ? c->end : (i > c->m ? c->end+2 : c->center+2*(i-1));
}


// radius of chain element i, 0 for endpoints
static mjtNum chain_radius(const WrapChain* c, int i) {
  return i == 0 ? c->r0 : (i > c->m ? 0 : c->radius[i-1]);
}


// local orientation of chain element i, 0 for endpoints, that of the start circle for element 0
static int chain_orient(const WrapChain* c, int i) {
  return i == 0 ? c->o0 : (i > c->m ? 0 : c->orient[i-1]);
}


// signed angle swept by the segment a -> b around c, in (-pi, pi]
static mjtNum sweep(const mjtNum c[2], const mjtNum a[2], const mjtNum b[2]) {
  mjtNum p[2] = {a[0]-c[0], a[1]-c[1]};
  mjtNum q[2] = {b[0]-c[0], b[1]-c[1]};
  return winding_angle(p, q);
}


// signed angle swept by the segment a -> b around c, breaking antiparallel ties to side o0*pi
static mjtNum sweepSpool(const mjtNum c[2], const mjtNum a[2], const mjtNum b[2], int o0) {
  mjtNum p[2] = {a[0]-c[0], a[1]-c[1]};
  mjtNum q[2] = {b[0]-c[0], b[1]-c[1]};
  mjtNum cross = p[0]*q[1] - p[1]*q[0];
  mjtNum dot = p[0]*q[0] + p[1]*q[1];
  mjtNum ang = mju_atan2(cross, dot);
#ifdef mjUSESINGLE
  const mjtNum tol = 128 * FLT_EPSILON;
#else
  const mjtNum tol = 128 * DBL_EPSILON;
#endif
  if (dot < 0 && mju_abs(cross) <= tol * (-dot)) {
    if (o0 > 0 && ang < 0) {
      ang += 2*mjPI;
    } else if (o0 < 0 && ang > 0) {
      ang -= 2*mjPI;
    }
  }
  return ang;
}


// winding angle of the polyline from element i to element j around the center of circle k
static mjtNum chain_winding(const WrapChain* c, int k, int i, int j) {
  const mjtNum* pre = c->pre + (k-1)*(c->m+2);
  return pre[j] - pre[i];
}


// distance between 2D points
static mjtNum dist2d(const mjtNum a[2], const mjtNum b[2]) {
  return mju_sqrt((b[0]-a[0])*(b[0]-a[0]) + (b[1]-a[1])*(b[1]-a[1]));
}


// squared distance from point p to segment a-b
static mjtNum seg_dist2(const mjtNum p[2], const mjtNum a[2], const mjtNum b[2]) {
  mjtNum ab[2] = {b[0]-a[0], b[1]-a[1]};
  mjtNum ap[2] = {p[0]-a[0], p[1]-a[1]};
  mjtNum dd = ab[0]*ab[0] + ab[1]*ab[1];
  mjtNum t = dd > 0 ? mju_clip((ap[0]*ab[0] + ap[1]*ab[1]) / dd, 0, 1) : 0;
  mjtNum e[2] = {ap[0] - t*ab[0], ap[1] - t*ab[1]};
  return e[0]*e[0] + e[1]*e[1];
}


// common tangent leaving element i with orientation oi and arriving at element j with orientation
// oj (1: counterclockwise, -1: clockwise, ignored for endpoints): tangent points ti, tj and unit
// direction u; overlapping circles on opposite sides are pinched at a common point
static void chain_tangent(mjtNum ti[2], mjtNum tj[2], mjtNum u[2], const WrapChain* c,
                          int i, int oi, int j, int oj) {
  const mjtNum* ci = chain_center(c, i);
  const mjtNum* cj = chain_center(c, j);
  mjtNum ri = chain_radius(c, i), rj = chain_radius(c, j);
  mjtNum dif[2] = {cj[0]-ci[0], cj[1]-ci[1]};
  mjtNum dist = mju_sqrt(dif[0]*dif[0] + dif[1]*dif[1]);

  // tangent line: dot(dif, w) = oi*ri - oj*rj, with w the right perpendicular of u
  mjtNum rho = oi*ri - oj*rj;
  mjtNum x = dist > mjMINVAL ? rho/dist : (rho < 0 ? -2 : 2);
  mjtNum phi = mju_atan2(dif[1], dif[0]) + mju_asin(mju_clip(x, -1, 1));
  u[0] = mju_cos(phi);
  u[1] = mju_sin(phi);

  // tangent points: the outward normal is o*w at both ends
  ti[0] = ci[0] + oi*ri*u[1];
  ti[1] = ci[1] - oi*ri*u[0];
  tj[0] = cj[0] + oj*rj*u[1];
  tj[1] = cj[1] - oj*rj*u[0];

  // no cross tangent (overlapping circles, opposite sides): pinch at the radius-weighted point
  if (mju_abs(x) >= 1 && oi*oj < 0 && ri > 0 && rj > 0) {
    mjtNum rsum = ri + rj;
    ti[0] = tj[0] = (rj*ci[0] + ri*cj[0]) / rsum;
    ti[1] = tj[1] = (rj*ci[1] + ri*cj[1]) / rsum;
  }
}


// check the straight piece from element i (point ti) to element j (point tj) against circle k: the
// piece must clear k, and when closed onto the polyline points of i and j, it must have the same
// winding angle around the center of k as the polyline (same homotopy class)
static int chain_check(const WrapChain* c, int k, int i, const mjtNum ti[2],
                       int j, const mjtNum tj[2]) {
  const mjtNum* ck = chain_center(c, k);
  mjtNum rk = c->radius[k-1];
  if (seg_dist2(ck, ti, tj) < rk*rk) {
    return 0;
  }
  mjtNum w = sweep(ck, c->poly+2*i, ti) + sweep(ck, ti, tj) + sweep(ck, tj, c->poly+2*j);
  return mju_abs(w - chain_winding(c, k, i, j)) < (mjtNum)mjPI;
}


// check a straight piece against the touchable circles other than its ends: all, or between them
static int chain_valid(const WrapChain* c, int i, const mjtNum ti[2], int j, const mjtNum tj[2],
                       int all) {
  for (int k=1; k <= c->m; k++) {
    if (!c->keep[k-1] || k == i || k == j || (!all && (k < i || k > j))) {
      continue;
    }
    if (!chain_check(c, k, i, ti, j, tj)) {
      return 0;
    }
  }
  return 1;
}


// signed arc angle on circle a, entered from element h and left towards element b: the winding
// angle of the polyline from h to b around the center of a, minus that of the rest of the path
// closed onto the polyline (tangent pieces h -> a and a -> b, arcs on h and b)
static mjtNum chain_angle(const WrapChain* c, int h, const mjtNum th[2], const mjtNum tin[2],
                          int a, const mjtNum tout[2], const mjtNum tb[2], int b) {
  const mjtNum* ca = chain_center(c, a);
  mjtNum rest = sweep(ca, c->poly+2*h, th) + sweep(ca, th, tin) +
                sweep(ca, tout, tb) + sweep(ca, tb, c->poly+2*b);
  return chain_winding(c, a, h, b) - rest;
}


// 1 if circle k is lifted off by the tangent from element i to element j, local orientations
static int chain_lifted(const WrapChain* c, int k, int i, int j) {
  mjtNum ti[2], tj[2], u[2];
  chain_tangent(ti, tj, u, c, i, chain_orient(c, i), j, chain_orient(c, j));
  return chain_check(c, k, i, ti, j, tj);
}


// two-chain funnel over the touchable circles with local orientations: the circles on each side of
// the path form a chain beyond the apex; each element is pushed once and popped or passed by the
// apex at most once; returns the number of path elements, written to elem
static int chain_funnel(int* elem, int* left, int* right, const WrapChain* c) {
  int npath = 0, nleft = 0, nright = 0, hleft = 0, hright = 0;
  elem[npath++] = 0;

  // add elements, the end point to the left chain
  for (int v=1; v <= c->m+1; v++) {
    if (v <= c->m && !c->keep[v-1]) {
      continue;
    }
    int ccw = chain_orient(c, v) >= 0;
    int* same = ccw ? left : right;
    int* other = ccw ? right : left;
    int* nsame = ccw ? &nleft : &nright;
    int* hsame = ccw ? &hleft : &hright;
    int* nother = ccw ? &nright : &nleft;
    int* hother = ccw ? &hright : &hleft;

    // pop the own chain while its tail is lifted off
    while (*nsame > *hsame) {
      int prev = *nsame - *hsame > 1 ? same[*nsame-2] : elem[npath-1];
      if (!chain_lifted(c, same[*nsame-1], prev, v)) {
        break;
      }
      (*nsame)--;
    }

    // own chain emptied: advance the apex along the other chain while its head is touched
    if (*nsame == *hsame) {
      while (*nother > *hother && !chain_lifted(c, other[*hother], elem[npath-1], v)) {
        elem[npath++] = other[(*hother)++];
      }
    }

    // push
    same[(*nsame)++] = v;
  }

  // path: apex chain followed by the left chain, which ends with the end point
  for (int q=hleft; q < nleft; q++) {
    elem[npath++] = left[q];
  }
  return npath;
}


// shortest path through the DAG of valid tangent pieces between the nodes start, (circle,
// orientation) for both orientations of each touchable circle, and end, with arc angles that agree
// with their orientations; returns the number of path elements (0 if none), written to elem, ori
static int chain_dp(int* elem, int* ori, const WrapChain* c, int all,
                    mjtNum* scratch, int* iscratch) {
  int m = c->m;

  // nodes
  int n = 0;
  int* nelem = iscratch;
  int* nori = iscratch + 2*m+2;
  nelem[n] = 0;
  nori[n++] = c->o0;
  for (int k=1; k <= m; k++) {
    if (c->keep[k-1]) {
      nelem[n] = k;
      nori[n++] = 1;
      nelem[n] = k;
      nori[n++] = -1;
    }
  }
  nelem[n] = m+1;
  nori[n++] = 0;

  // tangent pieces and their validity
  int* valid = nori + 2*m+2;
  int* arg = valid + n*n;
  mjtNum* tan = scratch;
  mjtNum* best = scratch + 4*n*n;
  for (int a=0; a < n; a++) {
    for (int b=0; b < n; b++) {
      int ab = a*n + b;
      best[ab] = mjMAXVAL;
      arg[ab] = -1;
      valid[ab] = 0;
      if (nelem[a] < nelem[b]) {
        mjtNum u[2];
        chain_tangent(tan+4*ab, tan+4*ab+2, u, c, nelem[a], nori[a], nelem[b], nori[b]);
        valid[ab] = chain_valid(c, nelem[a], tan+4*ab, nelem[b], tan+4*ab+2, all);
      }
    }
  }

  // first piece from the start point
  for (int b=1; b < n; b++) {
    if (valid[b]) {
      best[b] = dist2d(tan+4*b, tan+4*b+2);
    }
  }

  // shortest path ending with piece a -> b, over the previous element h
  for (int a=1; a < n-1; a++) {
    mjtNum ra = chain_radius(c, nelem[a]);
    for (int b=a+1; b < n; b++) {
      int ab = a*n + b;
      if (!valid[ab]) {
        continue;
      }
      mjtNum len = dist2d(tan+4*ab, tan+4*ab+2);
      for (int h=0; h < a; h++) {
        int ha = h*n + a;
        if (nelem[h] >= nelem[a] || best[ha] >= mjMAXVAL) {
          continue;
        }
        mjtNum alpha = chain_angle(c, nelem[h], tan+4*ha, tan+4*ha+2,
                                   nelem[a], tan+4*ab, tan+4*ab+2, nelem[b]);
        if (nori[a]*alpha < -mjMINVAL) {
          continue;
        }
        mjtNum cand = best[ha] + ra*mju_abs(alpha) + len;
        if (cand < best[ab]) {
          best[ab] = cand;
          arg[ab] = h;
        }
      }
    }
  }

  // shortest last piece
  int last = -1;
  mjtNum bestlen = mjMAXVAL;
  for (int a=0; a < n-1; a++) {
    if (best[a*n+n-1] < bestlen) {
      bestlen = best[a*n+n-1];
      last = a;
    }
  }
  if (last < 0) {
    return 0;
  }

  // backtrack, reverse
  int npath = 0;
  elem[npath] = m+1;
  ori[npath++] = 0;
  for (int a=last, b=n-1; a >= 0;) {
    elem[npath] = nelem[a];
    ori[npath++] = nori[a];
    int h = arg[a*n+b];
    b = a;
    a = h;
  }
  for (int q=0; q < npath/2; q++) {
    int tmp = elem[q];
    elem[q] = elem[npath-1-q];
    elem[npath-1-q] = tmp;
    tmp = ori[q];
    ori[q] = ori[npath-1-q];
    ori[npath-1-q] = tmp;
  }
  return npath;
}


// tangent points, arc angles and segment directions of the path through npath elements with
// orientations ori; returns the length, sets consistent to 1 if every arc angle agrees with its
// orientation and every piece is valid against all touchable circles
static mjtNum chain_path(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir, int* consistent,
                         const WrapChain* c, const int* elem, const int* ori, int npath) {
  if (c->m) {
    mju_zero(pnt, 4*c->m);
    mju_zero(angle, c->m);
    for (int k=0; k < c->m; k++) {
      active[k] = 0;
    }
  }

  mjtNum len = 0, prev[4] = {0};
  *consistent = 1;
  for (int q=0; q < npath-1; q++) {
    // straight piece
    mjtNum cur[4];
    chain_tangent(cur, cur+2, dir+2*q, c, elem[q], ori[q], elem[q+1], ori[q+1]);
    len += dist2d(cur, cur+2);
    if (q == 0 && c->start) {
      mju_copy(c->start, cur, 2);
    }
    if (*consistent && !chain_valid(c, elem[q], cur, elem[q+1], cur+2, 1)) {
      *consistent = 0;
    }

    // arc on the circle where the piece starts
    if (q > 0) {
      int a = elem[q];
      mjtNum alpha = chain_angle(c, elem[q-1], prev, prev+2, a, cur, cur+2, elem[q+1]);
      if (ori[q]*alpha < -mjMINVAL) {
        *consistent = 0;
      }
      len += c->radius[a-1] * mju_abs(alpha);
      angle[a-1] = alpha;
      active[a-1] = 1;
      mju_copy(pnt+4*(a-1), prev+2, 2);
      mju_copy(pnt+4*(a-1)+2, cur, 2);
    }
    mju_copy(prev, cur, 4);
  }

  return len;
}


// planar wrap over a chain of circles, see mju_wrapChain; the start is a circle of radius r0 with
// center end[0..1] that the path leaves with orientation o0 at the point written to start, or a
// point if r0 is 0; the polyline through the side sites starts at poly0, or at end[0..1] if NULL
static mjtNum wrapChain(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir,
                        const mjtNum end[4], int m, const mjtNum* center, const mjtNum* radius,
                        const mjtNum* side, mjtNum r0, int o0, mjtNum start[2],
                        const mjtNum poly0[2], mjtNum* scratch, int* iscratch) {
  WrapChain c = {m, end, center, radius, scratch, scratch + 2*(m+2), iscratch, iscratch + m,
                 r0, r0 > 0 ? o0 : 0, start};
  mjtNum* dpscratch = c.pre + m*(m+2);
  int* elem = iscratch + 2*m;
  int* ori = elem + m+2;
  int* left = ori + m+2;
  int* right = left + m+2;
  int* dpiscratch = right + m+2;

  // polyline: endpoints, sidesites projected onto their circles (direction only)
  mju_copy(c.poly, poly0 ? poly0 : end, 2);
  mju_copy(c.poly+2*(m+1), end+2, 2);
  for (int k=0; k < m; k++) {
    mjtNum dif[2] = {side[2*k]-center[2*k], side[2*k+1]-center[2*k+1]};
    mju_normalize(dif, 2);
    c.poly[2*k+2] = center[2*k] + radius[k]*dif[0];
    c.poly[2*k+3] = center[2*k+1] + radius[k]*dif[1];
  }

  // prefix windings, local turn signs
  for (int k=0; k < m; k++) {
    mjtNum* pre = c.pre + k*(m+2);
    pre[0] = 0;
    for (int q=0; q < m+1; q++) {
      pre[q+1] = pre[q] + (q == 0 && o0 ? sweepSpool(center+2*k, c.poly, c.poly+2, o0)
                                        : sweep(center+2*k, c.poly+2*q, c.poly+2*q+2));
    }
    c.orient[k] = pre[k+2] - pre[k] > 0 ? 1 : -1;
  }

  // touchable circles: positive radius, no endpoint inside, not contained in another circle
  for (int k=0; k < m; k++) {
    const mjtNum* ck = center+2*k;
    mjtNum rk = radius[k];
    c.keep[k] = rk >= mjMINVAL &&
                dist2d(end, ck) >= rk &&
                dist2d(end+2, ck) >= rk;
    for (int j=0; j < m && c.keep[k]; j++) {
      if (j != k && dist2d(ck, center+2*j) + rk <= radius[j] && (rk < radius[j] || j < k)) {
        c.keep[k] = 0;
      }
    }
  }

  // funnel with local orientations, verified
  int consistent;
  int npath = chain_funnel(elem, left, right, &c);
  for (int q=0; q < npath; q++) {
    ori[q] = chain_orient(&c, elem[q]);
  }
  mjtNum len = chain_path(pnt, angle, active, dir, &consistent, &c, elem, ori, npath);
  if (consistent) {
    return len;
  }

  // fallback: shortest valid path, checked against all circles or only those it passes
  for (int all=1; all >= 0; all--) {
    npath = chain_dp(elem, ori, &c, all, dpscratch, dpiscratch);
    if (npath) {
      return chain_path(pnt, angle, active, dir, &consistent, &c, elem, ori, npath);
    }
  }

  // no valid path (out-of-order geodesic or overlapping circles): touch all circles
  npath = 0;
  elem[npath++] = 0;
  for (int k=1; k <= m; k++) {
    if (c.keep[k-1]) {
      elem[npath++] = k;
    }
  }
  elem[npath++] = m+1;
  for (int q=0; q < npath; q++) {
    ori[q] = chain_orient(&c, elem[q]);
  }
  return chain_path(pnt, angle, active, dir, &consistent, &c, elem, ori, npath);
}


// planar wrap over a chain of circles, see header
mjtNum mju_wrapChain(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir,
                     const mjtNum end[4], int m, const mjtNum* center, const mjtNum* radius,
                     const mjtNum* side, mjtNum* scratch, int* iscratch) {
  return wrapChain(pnt, angle, active, dir, end, m, center, radius, side, 0, 0, NULL, NULL,
                   scratch, iscratch);
}


// planar wrap over a chain of circles that starts on a circle, see header
mjtNum mju_wrapChainCircle(mjtNum* pnt, mjtNum* angle, int* active, mjtNum* dir, mjtNum start[2],
                           const mjtNum end[4], const mjtNum center0[2], mjtNum r0, int o0, int m,
                           const mjtNum* center, const mjtNum* radius, const mjtNum* side,
                           mjtNum* scratch, int* iscratch) {
  return wrapChain(pnt, angle, active, dir, end, m, center, radius, side, r0, o0, start, center0,
                   scratch, iscratch);
}


//------------------------------ misc geometry -----------------------------------------------------

// all 3 semi-axes of a geom
void mju_geomSemiAxes(mjtNum semiaxes[3], const mjtNum size[3], mjtGeom type) {
  switch (type) {
  case mjGEOM_SPHERE:
    semiaxes[0] = size[0];
    semiaxes[1] = size[0];
    semiaxes[2] = size[0];
    break;

  case mjGEOM_CAPSULE:
    semiaxes[0] = size[0];
    semiaxes[1] = size[0];
    semiaxes[2] = size[1] + size[0];
    break;

  case mjGEOM_CYLINDER:
    semiaxes[0] = size[0];
    semiaxes[1] = size[0];
    semiaxes[2] = size[1];
    break;

  case mjGEOM_CONE:
    // mean of the radii at the two ends
    semiaxes[0] = 0.5*(size[0] + size[2]);
    semiaxes[1] = semiaxes[0];
    semiaxes[2] = size[1];
    break;

  default:
    semiaxes[0] = size[0];
    semiaxes[1] = size[1];
    semiaxes[2] = size[2];
  }
}


// return 1 if point is inside a primitive geom, 0 otherwise
int mju_insidePrimitive(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                        mjtGeom type, const mjtNum point[3]) {
  // vector from geom to point
  mjtNum vec[3];
  mju_sub3(vec, point, pos);

  // quick return for spheres, frame rotation not required
  if (type == mjGEOM_SPHERE) {
    return mju_dot3(vec, vec) < size[0]*size[0];
  }

  // rotate into local frame
  mjtNum plocal[3];
  mju_mulMatTVec3(plocal, mat, vec);

  // handle other geom types
  switch (type) {
  case mjGEOM_CAPSULE: {
    mjtNum z = plocal[2];
    mjtNum z_clamped = mju_clip(z, -size[1], size[1]);
    mjtNum z_dist_sq = (z - z_clamped) * (z - z_clamped);
    return (plocal[0]*plocal[0] + plocal[1]*plocal[1] + z_dist_sq < size[0]*size[0]);
  }

  case mjGEOM_ELLIPSOID:
    return (plocal[0]*plocal[0]/(size[0]*size[0]) +
            plocal[1]*plocal[1]/(size[1]*size[1]) +
            plocal[2]*plocal[2]/(size[2]*size[2]) < 1);

  case mjGEOM_CYLINDER:
    return (mju_abs(plocal[2]) < size[1] &&
            plocal[0]*plocal[0] + plocal[1]*plocal[1] < size[0]*size[0]);

  case mjGEOM_CONE: {
    // radius at the height of the point: size[0] at -z, size[2] at +z
    mjtNum r = size[0] + (size[2] - size[0]) * (plocal[2] + size[1]) / (2*size[1]);
    return (mju_abs(plocal[2]) < size[1] &&
            plocal[0]*plocal[0] + plocal[1]*plocal[1] < r*r);
  }

  case mjGEOM_BOX:
    return (mju_abs(plocal[0]) < size[0] &&
            mju_abs(plocal[1]) < size[1] &&
            mju_abs(plocal[2]) < size[2]);

  case mjGEOM_PLANE:
    return plocal[2] < 0;

  default:
    return 0;
  }
}


// return 1 if point is outside box given by pos, mat, size * inflate
// return -1 if point is inside box given by pos, mat, size / inflate
// return 0 if point is between the inflated and deflated boxes
int mju_outsideBox(const mjtNum point[3], const mjtNum pos[3], const mjtNum mat[9],
                   const mjtNum size[3], mjtNum inflate) {
  // check inflation coefficient
  if (inflate < 1) {
    mjERROR("inflation coefficient must be >= 1");
  }

  // vector from pos to point, projected to box frame
  mjtNum vec[3] = {point[0]-pos[0], point[1]-pos[1], point[2]-pos[2]};
  mju_mulMatTVec3(vec, mat, vec);

  // big: inflated box
  mjtNum big[3] = {size[0], size[1], size[2]};
  if (inflate > 1) {
    mju_scl3(big, big, inflate);
  }

  // check if outside big box
  if (vec[0] > big[0] || vec[0] < -big[0] ||
      vec[1] > big[1] || vec[1] < -big[1] ||
      vec[2] > big[2] || vec[2] < -big[2]) {
    return 1;
  }

  // quick return if no inflation
  if (inflate == 1) {
    return -1;
  }

  // check if inside small (deflated) box
  mjtNum small[3] = {size[0]/inflate, size[1]/inflate, size[2]/inflate};
  if (vec[0] < small[0] && vec[0] > -small[0] &&
      vec[1] < small[1] && vec[1] > -small[1] &&
      vec[2] < small[2] && vec[2] > -small[2]) {
    return -1;
  }

  // within margin between small and big box
  return 0;
}


// compute ray origin and direction for pixel (col, row) in camera image
// for perspective: origin is unchanged, direction is computed
// for orthographic: direction is -Z in camera frame, origin is offset from camera center
void mju_camPixelRay(mjtNum origin[3], mjtNum direction[3],
                     const mjtNum cam_xpos[3], const mjtNum cam_xmat[9],
                     int col, int row, mjtNum fx, mjtNum fy, mjtNum cx, mjtNum cy,
                     int projection, mjtNum ortho_extent) {
  // pixel center (row 0 = top of image)
  mjtNum px = (mjtNum)col + 0.5f - cx;
  mjtNum py = (mjtNum)row + 0.5f - cy;

  if (projection == mjPROJ_PERSPECTIVE) {
    // origin is camera position
    mju_copy3(origin, cam_xpos);

    // direction in camera frame: (x/fx, -y/fy, -1), then normalized
    mjtNum dir_cam[3] = {px / fx, -py / fy, -1.0};
    mju_mulMatVec3(direction, cam_xmat, dir_cam);
    mju_normalize3(direction);
  } else {
    // orthographic: parallel rays, direction is -Z in camera frame
    direction[0] = -cam_xmat[2];
    direction[1] = -cam_xmat[5];
    direction[2] = -cam_xmat[8];

    // origin offset in camera frame (ortho_extent is full height, use half for each side)
    mjtNum half_extent = ortho_extent / 2;
    mjtNum offset_cam[3] = {px / fx * half_extent, -py / fy * half_extent, 0};
    mjtNum offset_world[3];
    mju_mulMatVec3(offset_world, cam_xmat, offset_cam);
    mju_add3(origin, cam_xpos, offset_world);
  }
}


//------------------------------ flex interpolation ------------------------------------------------

// use shared shape functions from engine_util_misc.h
#define phi mju_flexPhi
#define dphi mju_flexDphi

// evaluate the deformation gradient at p using the nodal dof values
void mju_defGradient(mjtNum res[9], const mjtNum p[3], const mjtNum* dof, int order) {
  mju_zero(res, 9);
  if (order == 1) {
    mjtNum p0[2] = {1 - p[0], p[0]};
    mjtNum p1[2] = {1 - p[1], p[1]};
    mjtNum p2[2] = {1 - p[2], p[2]};
    const mjtNum dp[2] = {-1, 1};
    int idx = 0;
    for (int i=0; i < 2; i++) {
      for (int j=0; j < 2; j++) {
        for (int k=0; k < 2; k++) {
          mjtNum g0 = dp[i] * p1[j] * p2[k];
          mjtNum g1 = p0[i] * dp[j] * p2[k];
          mjtNum g2 = p0[i] * p1[j] * dp[k];
          const mjtNum* x = dof + 3*idx;
          res[0] += x[0] * g0;  res[1] += x[0] * g1;  res[2] += x[0] * g2;
          res[3] += x[1] * g0;  res[4] += x[1] * g1;  res[5] += x[1] * g2;
          res[6] += x[2] * g0;  res[7] += x[2] * g1;  res[8] += x[2] * g2;
          idx++;
        }
      }
    }
    return;
  }
  int idx = 0;
  mjtNum gradient[3];
  for (int i = 0; i <= order; i++) {
    for (int j = 0; j <= order; j++) {
      for (int k = 0; k <= order; k++) {
        gradient[0] = dphi(p[0], i, order) *  phi(p[1], j, order) *  phi(p[2], k, order);
        gradient[1] =  phi(p[0], i, order) * dphi(p[1], j, order) *  phi(p[2], k, order);
        gradient[2] =  phi(p[0], i, order) *  phi(p[1], j, order) * dphi(p[2], k, order);
        res[0] += dof[3*idx+0] * gradient[0];
        res[1] += dof[3*idx+0] * gradient[1];
        res[2] += dof[3*idx+0] * gradient[2];
        res[3] += dof[3*idx+1] * gradient[0];
        res[4] += dof[3*idx+1] * gradient[1];
        res[5] += dof[3*idx+1] * gradient[2];
        res[6] += dof[3*idx+2] * gradient[0];
        res[7] += dof[3*idx+2] * gradient[1];
        res[8] += dof[3*idx+2] * gradient[2];
        idx++;
      }
    }
  }
}


// evaluate the basis function at x for the i-th node
static mjtNum mju_evalBasis(const mjtNum x[3], int i, int order) {
  if (order == 1) {
    return phi(x[2], i&1, order) * phi(x[1], i&2, order) * phi(x[0], i&4, order);
  } else if (order == 2) {
    return phi(x[2], i % 3, order) * phi(x[1], (i / 3) % 3, order) * phi(x[0], i / 9, order);
  } else {
    return -1;
  }
}


// evaluate the basis functions at x for all nodes in the cell
void mju_evalBasisArray(mjtNum* basis, const mjtNum x[3], int order) {
  if (order == 1) {
    mjtNum p[3][2] = {
      {1 - x[0], x[0]},
      {1 - x[1], x[1]},
      {1 - x[2], x[2]}
    };
    int j = 0;
    for (int i0=0; i0<2; i0++) {
      mjtNum w0 = p[0][i0];
      for (int i1=0; i1<2; i1++) {
        mjtNum w01 = w0 * p[1][i1];
        for (int i2=0; i2<2; i2++) {
          basis[j++] = w01 * p[2][i2];
        }
      }
    }
  } else if (order == 2) {
    mjtNum p[3][3];
    for (int d=0; d<3; d++) {
      for (int i=0; i<3; i++) {
        p[d][i] = phi(x[d], i, 2);
      }
    }
    int j = 0;
    for (int i0=0; i0<3; i0++) {
      mjtNum w0 = p[0][i0];
      for (int i1=0; i1<3; i1++) {
        mjtNum w01 = w0 * p[1][i1];
        for (int i2=0; i2<3; i2++) {
          basis[j++] = w01 * p[2][i2];
        }
      }
    }
  } else {
    int npoint = (order + 1) * (order + 1) * (order + 1);
    for (int j=0; j < npoint; j++) {
      basis[j] = mju_evalBasis(x, j, order);
    }
  }
}


// map global parametric coord to cell-local coord and build node indices
//   coord: [0,1]^3 parametric coordinates
//   cellnum: cell counts (cx, cy, cz)
//   order: interpolation order (1=trilinear, 2=triquadratic)
//   cell: flat cell index (ci*cy*cz + cj*cz + ck), or -1 to compute from coord
//   local: output local parametric coordinates within cell (extrapolated within [-0.02, 1.02]^3 if
//          cell differs from the natural cell of coord)
//   nodeindices: output array of global node indices for the cell (size (order+1)^3, may be NULL)
//   returns: number of nodes per cell (order+1)^3
int mju_cellLookup(const mjtNum coord[3], const int cellnum[3], int order, int cell,
                   mjtNum local[3], int* nodeindices) {
  int cy = cellnum[1], cz = cellnum[2];

  // find containing cell and local coordinates
  int ijk[3];
  mju_flexCellLocal(ijk, local, coord, cellnum, cell);
  int ci = ijk[0], cj = ijk[1], ck = ijk[2];

  // build node indices for this cell
  if (nodeindices) {
    int gi_base = ci * order;
    int gj_base = cj * order;
    int gk_base = ck * order;
    int ny_g = cy * order + 1;
    int nz_g = cz * order + 1;
    int ni = 0;
    for (int li = 0; li <= order; li++) {
      int gi = gi_base + li;
      int gi_stride = gi * ny_g * nz_g;
      for (int lj = 0; lj <= order; lj++) {
        int gj = gj_base + lj;
        int gj_stride = gi_stride + gj * nz_g;
        for (int lk = 0; lk <= order; lk++) {
          int gk = gk_base + lk;
          nodeindices[ni++] = gj_stride + gk;
        }
      }
    }
  }

  int npc = (order + 1) * (order + 1) * (order + 1);
  return npc;
}


// active cell of a point at [0,1]^3 parametric coordinates coord: its (clamped) natural cell if
// that cell is not empty, otherwise the nearest non-empty cell (distance to the cell box in cell
// units, first minimum in cell order); cellempty can be NULL (no empty cells)
int mju_flexActiveCell(const mjtNum coord[3], const int cellnum[3], const mjtBool* cellempty) {
  int cx = cellnum[0], cy = cellnum[1], cz = cellnum[2];
  if (cx == 1 && cy == 1 && cz == 1) {
    return 0;
  }
  int ci = mjMAX(0, mjMIN(cx - 1, (int)mju_floor(coord[0] * cx)));
  int cj = mjMAX(0, mjMIN(cy - 1, (int)mju_floor(coord[1] * cy)));
  int ck = mjMAX(0, mjMIN(cz - 1, (int)mju_floor(coord[2] * cz)));
  int cell = ci*cy*cz + cj*cz + ck;
  if (!cellempty || !cellempty[cell]) {
    return cell;
  }

  // nearest non-empty cell
  mjtNum u[3] = {coord[0] * cx, coord[1] * cy, coord[2] * cz};
  mjtNum best = mjMAXVAL;
  for (int i=0; i < cx; i++) {
    mjtNum dx = u[0] - mju_clip(u[0], i, i + 1);
    for (int j=0; j < cy; j++) {
      mjtNum dy = u[1] - mju_clip(u[1], j, j + 1);
      for (int k=0; k < cz; k++) {
        int c = i*cy*cz + j*cz + k;
        if (cellempty[c]) {
          continue;
        }
        mjtNum dz = u[2] - mju_clip(u[2], k, k + 1);
        mjtNum dist2 = dx*dx + dy*dy + dz*dz;
        if (dist2 < best) {
          best = dist2;
          cell = c;
        }
      }
    }
  }
  return cell;
}


// extract interpolated 3D corotational frame quaternion from flex cell nodes
static void flexInterpRotation(int order, const mjtNum* xpos_c,
                               const mjtNum dref[3], const mjtNum local[3],
                               mjtNum* quat) {
  mjtNum mat[9] = {0};

  if (order > 0) {
    mju_defGradient(mat, local, xpos_c, order);
    for (int col = 0; col < 3; col++) {
      if (dref[col] > mjMINVAL) {
        mjtNum inv = 1 / dref[col];
        mat[0*3+col] *= inv;
        mat[1*3+col] *= inv;
        mat[2*3+col] *= inv;
      }
    }
  } else {
    // order 0: fallback to identity matrix
    mat[0] = 1;
    mat[4] = 1;
    mat[8] = 1;
  }

  // find rotation
  mju_unit4(quat);
  mju_mat2Rot(quat, mat);
  mju_negQuat(quat, quat);
}


// gather cell-local quantities and optionally compute rotation
void mju_flexGatherCellState(int order, int cy, int cz, int ci, int cj, int ck,
                             const mjtNum* xpos_g, const mjtNum* vel_g, const mjtNum* xpos0_g,
                             mjtNum* xpos_c, mjtNum* vel_c, mjtNum* xpos0_c,
                             int* nodeindices, mjtNum* quat) {
  int ny_g = cy * order + 1;
  int nz_g = cz * order + 1;

  int local = 0;
  for (int li = 0; li <= order; li++) {
    for (int lj = 0; lj <= order; lj++) {
      for (int lk = 0; lk <= order; lk++) {
        int gi = ci*order + li;
        int gj = cj*order + lj;
        int gk = ck*order + lk;
        int gidx = gi*ny_g*nz_g + gj*nz_g + gk;

        if (xpos_c && xpos_g) mju_copy3(xpos_c + 3*local, xpos_g + 3*gidx);
        if (vel_c && vel_g) mju_copy3(vel_c + 3*local, vel_g + 3*gidx);
        if (xpos0_c && xpos0_g) mju_copy3(xpos0_c + 3*local, xpos0_g + 3*gidx);
        if (nodeindices) nodeindices[local] = gidx;

        local++;
      }
    }
  }

  if (quat && xpos_c) {
    mjtNum p[3] = {.5, .5, .5};
    mjtNum dref[3] = {1, 1, 1};
    if (xpos0_g && order > 0) {
      int gidx0 = (ci*order)*ny_g*nz_g + (cj*order)*nz_g + (ck*order);
      int gidx1 = ((ci+1)*order)*ny_g*nz_g + ((cj+1)*order)*nz_g + ((ck+1)*order);
      mju_sub3(dref, xpos0_g + 3*gidx1, xpos0_g + 3*gidx0);
    }
    flexInterpRotation(order, xpos_c, dref, p, quat);
  }
}


// compute corotational rotation from 2D deformation gradient on a flat face
void mju_flexInterpRotation2D(int order, const mjtNum* xpos_f, int npe,
                              int axis0, int axis1, int normal_axis,
                              const mjtNum local[2], mjtNum* quat) {
  // compute 3x2 deformation gradient F at parametric point local
  mjtNum t1[3] = {0, 0, 0};  // tangent along axis0
  mjtNum t2[3] = {0, 0, 0};  // tangent along axis1
  int idx = 0;
  for (int l0 = 0; l0 <= order; l0++) {
    for (int l1 = 0; l1 <= order; l1++) {
      mjtNum grad0 = dphi(local[0], l0, order) * phi(local[1], l1, order);
      mjtNum grad1 = phi(local[0], l0, order) * dphi(local[1], l1, order);
      for (int d = 0; d < 3; d++) {
        t1[d] += xpos_f[3*idx+d] * grad0;
        t2[d] += xpos_f[3*idx+d] * grad1;
      }
      idx++;
    }
  }

  // normal = t1 x t2
  mjtNum normal[3];
  mju_cross(normal, t1, t2);

  // build 3x3 matrix with columns assigned to canonical axes (row-major)
  // axis0 → t1, axis1 → t2, normal_axis → normal
  // this ensures identity rotation for axis-aligned grids
  mjtNum mat[9] = {0};
  mjtNum* vecs[3];
  vecs[axis0] = t1;
  vecs[axis1] = t2;
  vecs[normal_axis] = normal;

  for (int col = 0; col < 3; col++) {
    mat[0*3+col] = vecs[col][0];
    mat[1*3+col] = vecs[col][1];
    mat[2*3+col] = vecs[col][2];
  }

  // extract rotation via polar decomposition
  mju_unit4(quat);
  mju_mat2Rot(quat, mat);
  mju_negQuat(quat, quat);
}


// gather face-element-local quantities and optionally compute rotation (shell mode)
//
// face element enumeration for a grid with cell counts (cx, cy, cz):
//   face 0: x=0     cy*cz quads (normal=0)
//   face 1: x=max   cy*cz quads (normal=0)
//   face 2: y=0     cx*cz quads (normal=1)
//   face 3: y=max   cx*cz quads (normal=1)
//   face 4: z=0     cx*cy quads (normal=2)
//   face 5: z=max   cx*cy quads (normal=2)
void mju_flexGatherFaceState(int order, int cx, int cy, int cz,
                             int face_elem_idx,
                             const mjtNum* xpos_g, const mjtNum* vel_g,
                             const mjtNum* xpos0_g,
                             mjtNum* xpos_f, mjtNum* vel_f, mjtNum* xpos0_f,
                             int* nodeindices, mjtNum* quat) {
  int ny_g = cy * order + 1;
  int nz_g = cz * order + 1;
  int npe = (order + 1) * (order + 1);

  // face sizes and properties
  int face_sizes[6] = {cy*cz, cy*cz, cx*cz, cx*cz, cx*cy, cx*cy};
  int face_normal[6] = {0, 0, 1, 1, 2, 2};
  int face_count1[6] = {cz, cz, cx, cx, cy, cy};
  int face_fixed_vals[6];
  face_fixed_vals[0] = 0;
  face_fixed_vals[1] = cx * order;
  face_fixed_vals[2] = 0;
  face_fixed_vals[3] = cy * order;
  face_fixed_vals[4] = 0;
  face_fixed_vals[5] = cz * order;

  // determine which face and quad within face
  int face_id = 0;
  int within_face = face_elem_idx;
  int cumul = 0;
  for (int f = 0; f < 6; f++) {
    if (face_elem_idx < cumul + face_sizes[f]) {
      face_id = f;
      within_face = face_elem_idx - cumul;
      break;
    }
    cumul += face_sizes[f];
  }

  int normal_axis = face_normal[face_id];
  int na0 = (normal_axis + 1) % 3;  // slow in-plane axis
  int na1 = (normal_axis + 2) % 3;  // fast in-plane axis
  int c1 = face_count1[face_id];
  int g_fixed = face_fixed_vals[face_id];
  int q0 = within_face / c1;
  int q1 = within_face % c1;

  // gather nodes
  int local = 0;
  int gidx0 = 0, gidx1 = 0;
  for (int l0 = 0; l0 <= order; l0++) {
    for (int l1 = 0; l1 <= order; l1++) {
      int g[3];
      g[normal_axis] = g_fixed;
      g[na0] = q0 * order + l0;
      g[na1] = q1 * order + l1;
      int gidx = g[0] * ny_g * nz_g + g[1] * nz_g + g[2];
      if (local == 0) gidx0 = gidx;
      gidx1 = gidx;

      if (xpos_f && xpos_g) mju_copy3(xpos_f + 3*local, xpos_g + 3*gidx);
      if (vel_f && vel_g) mju_copy3(vel_f + 3*local, vel_g + 3*gidx);
      if (xpos0_f && xpos0_g) mju_copy3(xpos0_f + 3*local, xpos0_g + 3*gidx);
      if (nodeindices) nodeindices[local] = gidx;

      local++;
    }
  }

  if (quat && xpos_f) {
    if (xpos0_g && order > 0) {
      mjtNum d0 = xpos0_g[3*gidx1+na0] - xpos0_g[3*gidx0+na0];
      mjtNum d1 = xpos0_g[3*gidx1+na1] - xpos0_g[3*gidx0+na1];
      mjtNum t1[3], t2[3];
      mju_flexFaceCenterTangents(t1, t2, xpos_f, order);
      if (d0 > mjMINVAL) mju_scl3(t1, t1, 1 / d0);
      if (d1 > mjMINVAL) mju_scl3(t2, t2, 1 / d1);
      mjtNum normal[3];
      mju_cross(normal, t1, t2);
      mjtNum mat[9] = {0};
      mjtNum* vecs[3];
      vecs[na0] = t1;
      vecs[na1] = t2;
      vecs[normal_axis] = normal;
      for (int col = 0; col < 3; col++) {
        mat[0*3+col] = vecs[col][0];
        mat[1*3+col] = vecs[col][1];
        mat[2*3+col] = vecs[col][2];
      }
      mju_unit4(quat);
      mju_mat2Rot(quat, mat);
      mju_negQuat(quat, quat);
    } else {
      mjtNum p[2] = {.5, .5};
      mju_flexInterpRotation2D(order, xpos_f, npe, na0, na1, normal_axis, p, quat);
    }
  }
}


// compute unnormalized surface normal and tangent vectors at a parametric point
// on a 2D face element; normal = t1 x t2 (unnormalized)
void mju_flexFaceNormal2D(mjtNum normal[3], mjtNum t1[3], mjtNum t2[3],
                          int order, const mjtNum* xpos_f,
                          const mjtNum local[2]) {
  mju_zero3(t1);
  mju_zero3(t2);
  int idx = 0;
  for (int l0 = 0; l0 <= order; l0++) {
    for (int l1 = 0; l1 <= order; l1++) {
      mjtNum grad0 = dphi(local[0], l0, order) *  phi(local[1], l1, order);
      mjtNum grad1 =  phi(local[0], l0, order) * dphi(local[1], l1, order);
      for (int d = 0; d < 3; d++) {
        t1[d] += xpos_f[3*idx + d] * grad0;
        t2[d] += xpos_f[3*idx + d] * grad1;
      }
      idx++;
    }
  }
  mju_cross(normal, t1, t2);
}


//------------------------------ actuator models ---------------------------------------------------

// normalized muscle length-gain curve
mjtNum mju_muscleGainLength(mjtNum length, mjtNum lmin, mjtNum lmax) {
  if (lmin <= length && length <= lmax) {
    // mid-ranges (maximum is at 1.0)
    mjtNum a = (lmin+1)/2;
    mjtNum b = (1+lmax)/2;

    if (length <= a) {
      mjtNum x = (length-lmin) / mjMAX(mjMINVAL, a-lmin);
      return x*x/2;
    } else if (length <= 1) {
      mjtNum x = (1-length) / mjMAX(mjMINVAL, 1-a);
      return 1 - x*x/2;
    } else if (length <= b) {
      mjtNum x = (length-1) / mjMAX(mjMINVAL, b-1);
      return 1 - x*x/2;
    } else {
      mjtNum x = (lmax-length) / mjMAX(mjMINVAL, lmax-b);
      return x*x/2;
    }
  }

  return 0.0;
}


// muscle active force, prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax)
mjtNum mju_muscleGain(mjtNum len, mjtNum vel, const mjtNum lengthrange[2],
                      mjtNum acc0, const mjtNum prm[9]) {
  // unpack parameters
  mjtNum range[2] = {prm[0], prm[1]};
  mjtNum force    = prm[2];
  mjtNum scale    = prm[3];
  mjtNum lmin     = prm[4];
  mjtNum lmax     = prm[5];
  mjtNum vmax     = prm[6];
  mjtNum fvmax    = prm[8];

  // scale force if negative
  if (force < 0) {
    force = scale / mjMAX(mjMINVAL, acc0);
  }

  // optimum length
  mjtNum L0 = (lengthrange[1]-lengthrange[0]) / mjMAX(mjMINVAL, range[1]-range[0]);

  // normalized length and velocity
  mjtNum L = range[0] + (len-lengthrange[0]) / mjMAX(mjMINVAL, L0);
  mjtNum V = vel / mjMAX(mjMINVAL, L0*vmax);

  // length curve
  mjtNum FL = mju_muscleGainLength(L, lmin, lmax);

  // velocity curve
  mjtNum FV;
  mjtNum y = fvmax-1;
  if (V <= -1) {
    FV = 0;
  } else if (V <= 0) {
    FV = (V+1)*(V+1);
  } else if (V <= y) {
    FV = fvmax - (y-V)*(y-V) / mjMAX(mjMINVAL, y);
  } else {
    FV = fvmax;
  }

  // compute FVL and scale, make it negative
  return -force*FL*FV;
}


// muscle passive force, prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax)
mjtNum mju_muscleBias(mjtNum len, const mjtNum lengthrange[2],
                      mjtNum acc0, const mjtNum prm[9]) {
  // unpack parameters
  mjtNum range[2] = {prm[0], prm[1]};
  mjtNum force    = prm[2];
  mjtNum scale    = prm[3];
  mjtNum lmax     = prm[5];
  mjtNum fpmax    = prm[7];

  // scale force if negative
  if (force < 0) {
    force = scale / mjMAX(mjMINVAL, acc0);
  }

  // optimum length
  mjtNum L0 = (lengthrange[1]-lengthrange[0]) / mjMAX(mjMINVAL, range[1]-range[0]);

  // normalized length
  mjtNum L = range[0] + (len-lengthrange[0]) / mjMAX(mjMINVAL, L0);

  // half-quadratic to (L0+lmax)/2, linear beyond
  mjtNum b = (1+lmax)/2;
  if (L <= 1) {
    return 0;
  } else if (L <= b) {
    mjtNum x = (L-1) / mjMAX(mjMINVAL, b-1);
    return -force*fpmax*x*x/2;
  } else {
    mjtNum x = (L-b) / mjMAX(mjMINVAL, b-1);
    return -force*fpmax*(0.5f + x);
  }
}


// muscle time constant with optional smoothing
mjtNum mju_muscleDynamicsTimescale(mjtNum dctrl, mjtNum tau_act, mjtNum tau_deact,
                                   mjtNum smoothing_width) {
  mjtNum tau;

  // hard switching
  if (smoothing_width < mjMINVAL) {
    tau = dctrl > 0 ? tau_act : tau_deact;
  }

  // smooth switching
  else {
    // scale by width, center around 0.5 midpoint, rescale to bounds
    tau = tau_deact + (tau_act-tau_deact)*mju_sigmoid(dctrl/smoothing_width + 0.5f);
  }
  return tau;
}


// muscle activation dynamics, prm = (tau_act, tau_deact, smoothing_width)
mjtNum mju_muscleDynamics(mjtNum ctrl, mjtNum act, const mjtNum prm[3]) {
  // clamp control
  mjtNum ctrlclamp = mju_clip(ctrl, 0, 1);

  // clamp activation
  mjtNum actclamp = mju_clip(act, 0, 1);

  // compute timescales as in Millard et al. (2013) https://doi.org/10.1115/1.4023390
  mjtNum tau_act = prm[0] * (0.5f + 1.5f*actclamp);    // activation timescale
  mjtNum tau_deact = prm[1] / (0.5f + 1.5f*actclamp);  // deactivation timescale
  mjtNum smoothing_width = prm[2];                     // width of smoothing sigmoid
  mjtNum dctrl = ctrlclamp - act;                      // excess excitation

  mjtNum tau = mju_muscleDynamicsTimescale(dctrl, tau_act, tau_deact, smoothing_width);

  // filter output
  return dctrl / mjMAX(mjMINVAL, tau);
}


// LuGre Stribeck function: g(v) = F_C + (F_S - F_C) * exp(-(v/v_S)^2)
mjtNum mj_lugreStribeck(mjtNum velocity, mjtNum F_C, mjtNum F_S, mjtNum v_S) {
  mjtNum ratio = velocity / mju_max(mjMINVAL, v_S);
  return F_C + (F_S - F_C) * mju_exp(-ratio*ratio);
}


// compute DC motor activation slot indices from parameter arrays
mjDCMotorSlots mj_dcmotorSlots(const mjtNum* dynprm, const mjtNum* gainprm) {
  mjDCMotorSlots s = {-1, -1, -1, -1, -1, 0};
  if (dynprm[7] > 0)  s.slew        = s.num_slots++;  // slew rate limiting
  if (gainprm[5] > 0) s.integral    = s.num_slots++;  // PI integral
  if (dynprm[2] > 0)  s.temperature = s.num_slots++;  // thermal model
  if (dynprm[5] > 0)  s.bristle     = s.num_slots++;  // LuGre bristle
  if (dynprm[0] > 0)  s.current     = s.num_slots++;  // current filter

  return s;
}


//---------------------------------------- Base64 --------------------------------------------------

// decoding function for Base64
static uint32_t decodeBase64Char(char ch) {
  if (ch >= 'A' && ch <= 'Z') {
    return ch - 'A';
  }

  if (ch >= 'a' && ch <= 'z') {
    return (ch - 'a') + 26;
  }

  if (ch >= '0' && ch <= '9') {
    return (ch - '0') + 52;
  }

  if (ch == '+') {
    return 62;
  }

  if (ch == '/') {
    return 63;
  }

  return 0;
}


// encode data as Base64 into buf (including padding and null char)
// returns number of chars written in buf: 4 * [(ndata + 2) / 3] + 1
size_t mju_encodeBase64(char* buf, const uint8_t* data, size_t ndata) {
  static const char *table =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  size_t i = 0, j = 0;

  // loop over 24 bit chunks
  while (ndata - i >= 3) {
    // take next 24 bit chunk (3 bytes)
    uint32_t byte_1 = data[i++];
    uint32_t byte_2 = data[i++];
    uint32_t byte_3 = data[i++];

    // merge bytes into one 32 bit int
    uint32_t k = (byte_1 << 16) | (byte_2 << 8) | byte_3;

    // encode 6 bit chunks into four chars
    buf[j++] = table[(k >> 18) & 63];
    buf[j++] = table[(k >> 12) & 63];
    buf[j++] = table[(k >>  6) & 63];
    buf[j++] = table[(k >>  0) & 63];
  }

  // one byte left
  if (ndata - i == 1) {
    uint32_t byte_1 = data[i];
    uint32_t k = byte_1 << 16;
    buf[j++] = table[(k >> 18) & 63];
    buf[j++] = table[(k >> 12) & 63];
    buf[j++] = '=';  // padding
    buf[j++] = '=';  // padding
  }

  // two bytes left
  if (ndata - i == 2) {
    uint32_t byte_1 = data[i++];
    uint32_t byte_2 = data[i];

    uint32_t k = (byte_1 << 16) + (byte_2 << 8);

    buf[j++] = table[(k >> 18) & 63];
    buf[j++] = table[(k >> 12) & 63];
    buf[j++] = table[(k >>  6) & 63];
    buf[j++] = '=';  // padding
  }

  buf[j] = '\0';
  return 4 * ((ndata + 2) / 3) + 1;
}


// return size in decoded bytes if s is a valid Base64 encoding
// return 0 if s is empty or invalid Base64 encoding
size_t mju_isValidBase64(const char* s) {
  size_t i = 0;
  int pad = 0;  // 0, 1, or 2 zero padding at the end of s

  // validate chars
  for (; s[i] && s[i] != '='; i++) {
    if (!isalnum((unsigned char) s[i]) && s[i] != '/' && s[i] != '+') {
      return 0;
    }
  }

  // padding at end
  if (s[i] == '=') {
    if (!s[i+1]) {
      pad = 1;  // one '=' padding at end
    } else if (s[i+1] == '=' && !s[i+2]) {
      pad = 2;  // two '=' padding at end
    } else {
      return 0;
    }
  }

  // strlen(s) must be a multiple of 4
  size_t len = i + pad;
  return len % 4 ? 0 : 3 * (len / 4) - pad;
}


// decode valid Base64 in string s into buf, undefined behavior if s is not valid Base64
// returns number of bytes decoded (upper limit of 3 * (strlen(s) / 4))
size_t mju_decodeBase64(uint8_t* buf, const char* s) {
  size_t i = 0, j = 0;

  // loop over 24 bit chunks
  while (s[i] != '\0') {
    // take next 24 bit chunk (4 chars; 6 bits each)
    uint32_t char_1 = decodeBase64Char(s[i++]);
    uint32_t char_2 = decodeBase64Char(s[i++]);
    uint32_t char_3 = decodeBase64Char(s[i++]);
    uint32_t char_4 = decodeBase64Char(s[i++]);

    // merge into 32 bit int
    uint32_t k = (char_1 << 18) | (char_2 << 12) | (char_3 << 6) | char_4;


    // write up to three bytes (exclude padding at end)
    buf[j++] = (k >> 16) & 0xFF;
    if (s[i-2] != '=') {
      buf[j++] = (k >> 8) & 0xFF;
    }
    if (s[i-1] != '=') {
      buf[j++] =  k & 0xFF;
    }
  }
  return j;
}


//------------------------------ history buffers ---------------------------------------------------

// convert logical index (0=oldest, n-1=newest) to physical index
// cursor points to the newest element (logical index n-1)
static inline int historyPhysicalIndex(int cursor, int n, int logical) {
  return (cursor + 1 + logical) % n;
}


// find logical index i such that times[i-1] < t <= times[i], using circular binary search
// returns 0 if t <= times[oldest], n if t > times[newest]
// cursor points to the newest element (logical index n-1)
static int historyFindIndex(const mjtNum* times, int n, int cursor, mjtNum t) {
  // get oldest and newest timestamps
  int oldest_phys = historyPhysicalIndex(cursor, n, 0);
  int newest_phys = historyPhysicalIndex(cursor, n, n-1);
  mjtNum t_oldest = times[oldest_phys];
  mjtNum t_newest = times[newest_phys];

  // before or at first element
  if (t <= t_oldest) {
    return 0;
  }

  // after last element
  if (t > t_newest) {
    return n;
  }

  // circular binary search: find smallest logical i such that times[phys(i)] >= t
  int lo = 0;
  int hi = n - 1;
  while (hi - lo > 1) {
    int mid = (lo + hi) / 2;
    int mid_phys = historyPhysicalIndex(cursor, n, mid);
    if (times[mid_phys] < t) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  return hi;
}


// initialize history buffer with given times and values; times must be strictly increasing
// buffer layout: [user(1), cursor(1), times(n), values(n*dim)]
void mju_historyInit(mjtNum* buf, int n, int dim, const mjtNum* times, const mjtNum* values,
                     mjtNum user) {
  mjtNum* buf_times = buf + 2;
  mjtNum* buf_values = buf + 2 + n;
  int cursor = (times == buf_times) ? (int)buf[1] : n - 1;
  if (cursor < 0 || cursor >= n) {
    cursor = n - 1;
  }

  // check strict monotonicity of times
  for (int i=0; i < n-1; i++) {
    int idx0 = (times == buf_times) ? historyPhysicalIndex(cursor, n, i) : i;
    int idx1 = (times == buf_times) ? historyPhysicalIndex(cursor, n, i+1) : i+1;
    if (times[idx1] - times[idx0] < mjMINVAL) {
      mjERROR("times must be strictly increasing, got times[%d]=%g >= times[%d]=%g",
              i, times[idx0], i+1, times[idx1]);
    }
  }

  // buf layout: [user(1), cursor(1), times(n), values(n*dim)]
  buf[0] = user;            // user value
  buf[1] = (mjtNum)cursor;  // cursor points to newest (logical index n-1)

  if (times != buf_times) {
    mju_copy(buf_times, times, n);
    if (values) {
      mju_copy(buf_values, values, n*dim);
    }
  } else if (values) {
    for (int i=0; i < n; i++) {
      int phys = historyPhysicalIndex(cursor, n, i);
      mju_copy(buf_values + phys*dim, values + i*dim, dim);
    }
  }
}


// find insertion slot for time t, maintaining sorted order
// if t matches an existing timestamp, returns pointer to that slot
// if a new sample is inserted, the oldest sample is dropped
// returns pointer to value slot where caller should write dim values
mjtNum* mju_historyInsert(mjtNum* buf, int n, int dim, mjtNum t) {
  int cursor = (int)buf[1];
  mjtNum* times = buf + 2;
  mjtNum* values = buf + 2 + n;

  // find logical insertion index: times[i-1] < t <= times[i]
  int i = historyFindIndex(times, n, cursor, t);

  // exact match at logical i: return pointer to existing slot
  if (i < n) {
    int phys_i = historyPhysicalIndex(cursor, n, i);
    if (mju_abs(t - times[phys_i]) < mjMINVAL) {
      return values + phys_i*dim;
    }
  }

  // logical i == 0: new sample is older than oldest, replace oldest slot
  if (i == 0) {
    int oldest_phys = historyPhysicalIndex(cursor, n, 0);
    times[oldest_phys] = t;
    return values + oldest_phys*dim;
  }

  // logical i == n: new sample is newer than newest, advance cursor and write
  if (i == n) {
    cursor = (cursor + 1) % n;
    buf[1] = (mjtNum)cursor;

    // cursor now points to the new newest slot (which was the old oldest)
    times[cursor] = t;
    return values + cursor*dim;
  }

  // 0 < i < n: out-of-order insertion, shift [1, i-1] left (dropping 0), insert at i-1
  for (int j = 0; j < i-1; j++) {
    int src_phys = historyPhysicalIndex(cursor, n, j+1);
    int dst_phys = historyPhysicalIndex(cursor, n, j);
    times[dst_phys] = times[src_phys];
    mju_copy(values + dst_phys*dim, values + src_phys*dim, dim);
  }
  int insert_phys = historyPhysicalIndex(cursor, n, i-1);
  times[insert_phys] = t;
  return values + insert_phys*dim;
}


// read vector value at time t; interp: 0=zero-order-hold, 1=linear, 2=cubic spline
// returns pointer to sample on exact match, before oldest, after newest, or ZOH (res untouched)
// returns NULL and writes interpolated result to res on interpolation
const mjtNum* mju_historyRead(const mjtNum* buf, int n, int dim, mjtNum* res,
                              mjtNum t, int interp) {
  int cursor = (int)buf[1];
  const mjtNum* times = buf + 2;
  const mjtNum* values = buf + 2 + n;

  int oldest_phys = historyPhysicalIndex(cursor, n, 0);
  int newest_phys = historyPhysicalIndex(cursor, n, n-1);
  mjtNum t_oldest = times[oldest_phys];
  mjtNum t_newest = times[newest_phys];

  // extrapolate before oldest: return pointer to oldest value
  if (t <= t_oldest + mjMINVAL) {
    return values + oldest_phys*dim;
  }

  // extrapolate after newest: return pointer to newest value
  if (t >= t_newest - mjMINVAL) {
    return values + newest_phys*dim;
  }

  // find bracketing logical index: times[i-1] < t <= times[i]
  int i = historyFindIndex(times, n, cursor, t);
  int phys_i = historyPhysicalIndex(cursor, n, i);

  // check for exact match at i
  if (mju_abs(t - times[phys_i]) < mjMINVAL) {
    return values + phys_i*dim;
  }

  // lo = i-1, hi = i (we know i > 0 because t > t_oldest)
  int phys_lo = historyPhysicalIndex(cursor, n, i-1);
  int phys_hi = phys_i;

  // zero-order hold: return pointer to lo (most recent sample <= t)
  if (interp == 0) {
    return values + phys_lo*dim;
  }

  mjtNum dt = times[phys_hi] - times[phys_lo];
  mjtNum alpha = (t - times[phys_lo]) / dt;

  // piecewise linear interpolation
  if (interp == 1) {
    for (int d = 0; d < dim; d++) {
      res[d] = values[phys_lo*dim+d] + alpha * (values[phys_hi*dim+d] - values[phys_lo*dim+d]);
    }
  }

  // cubic spline interpolation
  else {
    // Hermite basis functions
    mjtNum alpha2 = alpha * alpha;
    mjtNum alpha3 = alpha2 * alpha;
    mjtNum h00 = 2*alpha3 - 3*alpha2 + 1;
    mjtNum h10 = alpha3 - 2*alpha2 + alpha;
    mjtNum h01 = -2*alpha3 + 3*alpha2;
    mjtNum h11 = alpha3 - alpha2;

    for (int d = 0; d < dim; d++) {
      // finite differenced catmull-rom slopes, 0 at endpoints (constant extrapolation)

      mjtNum m_lo = 0;
      if (i > 1) {
        int phys_lo_prev = historyPhysicalIndex(cursor, n, i-2);
        mjtNum dt_lo = times[phys_hi] - times[phys_lo_prev];
        m_lo = (values[phys_hi*dim+d] - values[phys_lo_prev*dim+d]) / dt_lo;
      }

      mjtNum m_hi = 0;
      if (i < n - 1) {
        int phys_hi_next = historyPhysicalIndex(cursor, n, i+1);
        mjtNum dt_hi = times[phys_hi_next] - times[phys_lo];
        m_hi = (values[phys_hi_next*dim+d] - values[phys_lo*dim+d]) / dt_hi;
      }

      res[d] = h00 * values[phys_lo*dim+d] +
               h10 * dt * m_lo +
               h01 * values[phys_hi*dim+d] +
               h11 * dt * m_hi;
    }
  }

  return NULL;
}


//------------------------------ miscellaneous -----------------------------------------------------

// convert contact force to pyramid representation
// the pyramid frame is: V0_i = N + mu_i*T_i
//                       V1_i = N - mu_i*T_i
void mju_encodePyramid(mjtNum* pyramid, const mjtNum* force, const mjtNum* mu, int dim) {
  // special handling of frictionless contacts
  if (dim == 1) {
    pyramid[0] = force[0];
    return;
  }

  mjtNum a = force[0]/(dim-1), b;

  // arbitrary redundancy resolution:
  //  pyramid0_i + pyramid1_i = force_normal/(dim-1) = a
  //  pyramid0_i - pyramid1_i = force_tangent_i/mu_i = b
  for (int i=0; i < dim-1; i++) {
    b = mju_min(a, force[i+1]/mu[i]);
    pyramid[2*i] = (a+b)/2;
    pyramid[2*i+1] = (a-b)/2;
  }
}


// convert pyramid representation to contact force
void mju_decodePyramid(mjtNum* force, const mjtNum* pyramid, const mjtNum* mu, int dim) {
  // special handling of frictionless contacts
  if (dim == 1) {
    force[0] = pyramid[0];
    return;
  }

  // force_normal = sum(pyramid0_i + pyramid1_i)
  force[0] = 0;
  for (int i=0; i < 2*(dim-1); i++) {
    force[0] += pyramid[i];
  }

  // force_tangent_i = (pyramid0_i - pyramid1_i) * mu_i
  for (int i=0; i < dim-1; i++) {
    force[i+1] = (pyramid[2*i] - pyramid[2*i+1]) * mu[i];
  }
}


// integrate spring-damper analytically, return pos(t)
mjtNum mju_springDamper(mjtNum pos0, mjtNum vel0, mjtNum k, mjtNum b, mjtNum t) {
  mjtNum det, det_tol, c1, c2, r1, r2, w;

  // determinant of characteristic equation
  det = b*b - 4*k;

  // scale tolerance with determinant terms to make regime selection invariant to time units
  det_tol = mjMINVAL * mju_max(b*b, 4*mju_abs(k));

  // overdamping
  //  pos(t) = c1*exp(r1*t) + c2*exp(r2*t);  r12 = (-b +- sqrt(det))/2
  if (det > det_tol) {
    // compute w = sqrt(det)/2
    w = mju_sqrt(det)/2;

    // avoid cancellation: compute the root of larger magnitude, then use r1*r2 = k
    if (b >= 0) {
      r2 = -b/2 - w;
      r1 = k/r2;
    } else {
      r1 = -b/2 + w;
      r2 = k/r1;
    }

    // compute coefficients
    c1 = (pos0*r2-vel0) / (r2-r1);
    c2 = (pos0*r1-vel0) / (r1-r2);

    // evaluate result
    return c1*mju_exp(r1*t) + c2*mju_exp(r2*t);
  }

  // critical damping
  //  pos(t) = exp(-b*t/2) * (c1 + c2*t)
  else if (det <= det_tol && det >= -det_tol) {
    // compute coefficients
    c1 = pos0;
    c2 = vel0 + b*c1/2;

    // evaluate result
    return mju_exp(-b*t/2) * (c1 + c2*t);
  }

  // underdamping
  //  pos(t) = exp(-b*t/2) * (c1*cos(w*t) + c2*sin(w*t));  w = sqrt(abs(det))/2
  else {
    // compute w
    w = mju_sqrt(mju_abs(det))/2;

    // compute coefficients
    c1 = pos0;
    c2 = (vel0 + b*c1/2)/w;

    // evaluate result
    return mju_exp(-b*t/2) * (c1*mju_cos(w*t) + c2*mju_sin(w*t));
  }
}


// print matrix to screen
void mju_printMat(const mjtNum* mat, int nr, int nc) {
  for (int r=0; r < nr; r++) {
    for (int c=0; c < nc; c++) {
      printf("%.8f ", mat[r*nc+c]);
    }
    printf("\n");
  }
  printf("\n");
}


// print sparse matrix to screen
void mju_printMatSparse(const mjtNum* mat, int nr,
                        const int* rownnz, const int* rowadr,
                        const int* colind) {
  for (int r=0; r < nr; r++) {
    for (int adr=rowadr[r]; adr < rowadr[r]+rownnz[r]; adr++) {
      printf("(%d %d): %9.6f  ", r, colind[adr], mat[adr]);
    }
    printf("\n");
  }
  printf("\n");
}


// min function, avoid re-evaluation
mjtNum mju_min(mjtNum a, mjtNum b) {
  return a <= b ? a : b;
}


// max function, avoid re-evaluation
mjtNum mju_max(mjtNum a, mjtNum b) {
  return a >= b ? a : b;
}


// clip x to the range [min, max]
mjtNum mju_clip(mjtNum x, mjtNum min, mjtNum max) {
  return x < min ? min : (x > max ? max : x);
}


// sign function
mjtNum mju_sign(mjtNum x) {
  return (x > 0) - (x < 0);
}


// round to nearest integer; return 0 if x is NaN
int mju_round(mjtNum x) {
  double d = (double)x;
  if (d != d) return 0;
  if (d > INT_MAX) return INT_MAX;
  if (d < INT_MIN) return INT_MIN;
  return (int)round(d);
}


// mapping between object type ids and names
static const struct {
  mjtObj type;
  const char* name;
} kObjTypes[] = {
  {mjOBJ_BODY,     "body"},
  {mjOBJ_XBODY,    "xbody"},
  {mjOBJ_JOINT,    "joint"},
  {mjOBJ_DOF,      "dof"},
  {mjOBJ_GEOM,     "geom"},
  {mjOBJ_SITE,     "site"},
  {mjOBJ_CAMERA,   "camera"},
  {mjOBJ_LIGHT,    "light"},
  {mjOBJ_FLEX,     "flex"},
  {mjOBJ_MESH,     "mesh"},
  {mjOBJ_SKIN,     "skin"},
  {mjOBJ_HFIELD,   "hfield"},
  {mjOBJ_TEXTURE,  "texture"},
  {mjOBJ_MATERIAL, "material"},
  {mjOBJ_PAIR,     "pair"},
  {mjOBJ_EXCLUDE,  "exclude"},
  {mjOBJ_EQUALITY, "equality"},
  {mjOBJ_TENDON,   "tendon"},
  {mjOBJ_ACTUATOR, "actuator"},
  {mjOBJ_SENSOR,   "sensor"},
  {mjOBJ_NUMERIC,  "numeric"},
  {mjOBJ_TEXT,     "text"},
  {mjOBJ_TUPLE,    "tuple"},
  {mjOBJ_KEY,      "key"},
  {mjOBJ_PLUGIN,   "plugin"},
  {mjOBJ_FRAME,    "frame"},
};
static const int kNumObjTypes = (int) (sizeof(kObjTypes) / sizeof(kObjTypes[0]));


// convert type id to type name
const char* mju_type2Str(int type) {
  for (int i=0; i < kNumObjTypes; i++) {
    if ((int) kObjTypes[i].type == type) {
      return kObjTypes[i].name;
    }
  }
  return 0;
}


// convert type name to type id
int mju_str2Type(const char* str) {
  for (int i=0; i < kNumObjTypes; i++) {
    if (!strcmp(str, kObjTypes[i].name)) {
      return kObjTypes[i].type;
    }
  }
  return mjOBJ_UNKNOWN;
}


// return human readable number of bytes using standard letter suffix
const char* mju_writeNumBytes(size_t nbytes) {
  int i;
  static mjTHREADLOCAL char message[20];
  static const char suffix[] = " KMGTPE";
  for (i=0; i < 6; i++) {
    const size_t bits = (size_t)(1) << (10*(6-i));
    if (nbytes >= bits && !(nbytes & (bits - 1))) {
      break;
    }
  }
  if (i < 6) {
    mjSNPRINTF(message, "%zu%c", nbytes >> (10*(6-i)), suffix[6-i]);
  } else {
    mjSNPRINTF(message, "%zu", nbytes >> (10*(6-i)));
  }
  return message;
}


// warning text
const char* mju_warningText(int warning, size_t info) {
  static mjTHREADLOCAL char str[1000];

  switch ((mjtWarning) warning) {
  case mjWARN_INERTIA:
    mjSNPRINTF(str,
               "Inertia matrix is too close to singular, or the effective-metric solve failed to "
               "converge, at DOF %zu. Check model.",
               info);
    break;

  case mjWARN_CONTACTFULL:
    mjSNPRINTF(str,
               "Too many contacts. The arena memory is full, increase arena memory allocation. "
               "(ncon = %zu)", info);
    break;

  case mjWARN_CNSTRFULL:
    mjSNPRINTF(str,
               "Insufficient arena memory for the number of constraints generated. "
               "Increase arena memory allocation above %s bytes.", mju_writeNumBytes(info));
    break;

  case mjWARN_BADQPOS:
    mjSNPRINTF(str, "Nan, Inf or huge value in QPOS at DOF %zu. The simulation is unstable.", info);
    break;

  case mjWARN_BADQVEL:
    mjSNPRINTF(str, "Nan, Inf or huge value in QVEL at DOF %zu. The simulation is unstable.", info);
    break;

  case mjWARN_BADQACC:
    mjSNPRINTF(str, "Nan, Inf or huge value in QACC at DOF %zu. The simulation is unstable.", info);
    break;

  case mjWARN_BADCTRL:
    mjSNPRINTF(str, "Nan, Inf or huge value in CTRL at ACTUATOR %zu. The simulation is unstable.",
               info);
    break;

  default:
    mjSNPRINTF(str, "Unknown warning type %d.", warning);
  }

  return str;
}


// return 1 if nan or abs(x)>mjMAXVAL, 0 otherwise
int mju_isBad(mjtNum x) {
  return (x != x || x > mjMAXVAL || x < -mjMAXVAL);
}


// return 1 if all elements are 0
int mju_isZero(const mjtNum* vec, int n) {
  for (int i=0; i < n; i++) {
    if (vec[i] != 0) {
      return 0;
    }
  }

  return 1;
}


// return 1 if all bytes are 0x00 (note: -0.0 has non-zero sign byte)
int mju_isZeroByte(const unsigned char* vec, int n) {
  if (!n || *vec) return !n;
  return memcmp(vec, vec + 1, n - 1) == 0;
}


// set integer vector to 0
void mju_zeroInt(int* res, int n) {
  memset(res, 0, n*sizeof(int));
}


// copy int vector vec into res
void mju_copyInt(int* res, const int* vec, int n) {
  memcpy(res, vec, n*sizeof(int));
}


// fill int vector with val
void mju_fillInt(int* res, int val, int n) {
  for (int i = 0; i < n; i++) {
    res[i] = val;
  }
}


// standard normal random number generator (optional second number)
mjtNum mju_standardNormal(mjtNum* num2) {
  const mjtNum scale = 2/((mjtNum)RAND_MAX);
  mjtNum x1, x2, w;

  do {
    x1 = scale * (mjtNum)rand() - 1;
    x2 = scale * (mjtNum)rand() - 1;
    w = x1 * x1 + x2 * x2;
  } while (w >= 1 || w == 0);

  w = mju_sqrt((-2 * mju_log(w)) / w);
  if (num2) {
    *num2 = x2 * w;
  }

  return (x1 * w);
}


// convert from float to mjtNum
void mju_f2n(mjtNum* res, const float* vec, int n) {
  for (int i=0; i < n; i++) {
    res[i] = (mjtNum) vec[i];
  }
}


// convert from mjtNum to float
void mju_n2f(float* res, const mjtNum* vec, int n) {
  for (int i=0; i < n; i++) {
    res[i] = (float) vec[i];
  }
}


// convert from double to mjtNum
void mju_d2n(mjtNum* res, const double* vec, int n) {
  for (int i=0; i < n; i++) {
    res[i] = (mjtNum) vec[i];
  }
}


// convert from mjtNum to double
void mju_n2d(double* res, const mjtNum* vec, int n) {
  for (int i=0; i < n; i++) {
    res[i] = (double) vec[i];
  }
}


// gather: res[i] = vec[ind[i]], or copy if ind is NULL
void mju_gather(mjtNum* restrict res, const mjtNum* restrict vec, const int* restrict ind, int n) {
  if (!ind) {
    mju_copy(res, vec, n);
    return;
  }

  for (int i=0; i < n; i++) {
    res[i] = vec[ind[i]];
  }
}


// masked gather (set to 0 at negative indices)
void mju_gatherMasked(mjtNum* restrict res, const mjtNum* restrict vec,
                      const int* restrict ind, int n) {
  for (int i=0; i < n; i++) {
    res[i] = ind[i] >= 0 ? vec[ind[i]] : 0;
  }
}


// scatter: res[ind[i]] = vec[i], or copy if ind is NULL
void mju_scatter(mjtNum* restrict res, const mjtNum* restrict vec, const int* restrict ind, int n) {
  if (!ind) {
    mju_copy(res, vec, n);
    return;
  }

  for (int i=0; i < n; i++) {
    res[ind[i]] = vec[i];
  }
}


// gather integers
void mju_gatherInt(int* restrict res, const int* restrict vec, const int* restrict ind, int n) {
  for (int i=0; i < n; i++) {
    res[i] = vec[ind[i]];
  }
}


// scatter integers
void mju_scatterInt(int* restrict res, const int* restrict vec, const int* restrict ind, int n) {
  for (int i=0; i < n; i++) {
    res[ind[i]] = vec[i];
  }
}


// insertion sort, increasing order
void mju_insertionSort(mjtNum* list, int n) {
  for (int i=1; i < n; i++) {
    mjtNum x = list[i];
    int j = i-1;
    while (j >= 0 && list[j] > x) {
      list[j+1] = list[j];
      j--;
    }
    list[j+1] = x;
  }
}


// integer insertion sort, increasing order
void mju_insertionSortInt(int* list, int n) {
  for (int i=1; i < n; i++) {
    int x = list[i];
    int j = i-1;
    while (j >= 0 && list[j] > x) {
      list[j+1] = list[j];
      j--;
    }
    list[j+1] = x;
  }
}


// Halton sequence
mjtNum mju_Halton(int index, int base) {
  int n0 = index;
  mjtNum b = (mjtNum)base;
  mjtNum f = 1/b, hn = 0;

  while (n0 > 0) {
    int n1 = n0/base;
    int r = n0 - n1*base;
    hn += f*r;
    f /= b;
    n0 = n1;
  }

  return hn;
}


// call strncpy, then set dst[n-1] = 0
char* mju_strncpy(char *dst, const char *src, int n) {
  if (dst && src && n > 0) {
    strncpy(dst, src, n);
    dst[n-1] = 0;
  }

  return dst;
}


// polynomial force coefficient: force = -x * mju_polyForce(...)
//   flg_odd=0: linear + poly[0]*x   + poly[1]*x^2 + ...
//   flg_odd=1: linear + poly[0]*|x| + poly[1]*x^2 + ...  (p is even, p*x is odd)
mjtNum mju_polyForce(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd) {
  x = flg_odd ? mju_abs(x) : x;
  mjtNum res = linear;

  mjtNum xpow = 1;
  for (int i=0; i < n; i++) {
    xpow *= x;
    res += poly[i] * xpow;
  }

  return res;
}


// derivative of (x * mju_polyForce) w.r.t. x
mjtNum mjd_xPolyForce(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd) {
  x = flg_odd ? mju_abs(x) : x;
  mjtNum res = linear;

  mjtNum xpow = 1;
  for (int i=0; i < n; i++) {
    xpow *= x;
    res += (i+2) * poly[i] * xpow;
  }

  return res;
}


// potential energy: integral from 0 to x of mju_polyForce(t) * t dt
mjtNum mju_polyPotential(mjtNum linear, const mjtNum* poly, mjtNum x, int n, int flg_odd) {
  x = flg_odd ? mju_abs(x) : x;
  mjtNum res = linear * (x * x)/2;

  mjtNum xpow = x;
  for (int i=0; i < n; i++) {
    xpow *= x;
    res += poly[i] / (i+3) * (xpow * x);
  }

  return res;
}


// sigmoid function over 0<=x<=1 using quintic polynomial
mjtNum mju_sigmoid(mjtNum x) {
  // fast return
  if (x <= 0) {
    return 0;
  }
  if (x >= 1) {
    return 1;
  }

  // sigmoid: f(x) = 6*x^5 - 15*x^4 + 10*x^3
  // solution of f(0) = f'(0) = f''(0) = 0, f(1) = 1, f'(1) = f''(1) = 0
  return x*x*x * (3*x * (2*x - 5) + 10);
}


// compute the barycentric weights w of the closest point on triangle ABC to p
void mjc_triWeights(mjtNum w[3], const mjtNum p[3], const mjtNum a[3], const mjtNum b[3],
                    const mjtNum c[3]) {
  // compute barycentric coordinates via Voronoi regions (See Ericson 5.1.5)
  mjtNum ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  mjtNum ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  mjtNum ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
  mjtNum bp[3] = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
  mjtNum cp[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};

  mjtNum dot1 = mju_dot3(ab, ap);
  mjtNum dot2 = mju_dot3(ac, ap);
  mjtNum dot3 = mju_dot3(ab, bp);
  mjtNum dot4 = mju_dot3(ac, bp);
  mjtNum dot5 = mju_dot3(ab, cp);
  mjtNum dot6 = mju_dot3(ac, cp);

  // vertex region outside A
  if (dot1 <= 0 && dot2 <= 0) {
    w[0] = 1, w[1] = 0, w[2] = 0;
    return;
  }

  // vertex region outside B
  if (dot3 >= 0 && dot4 <= dot3) {
    w[0] = 0, w[1] = 1, w[2] = 0;
    return;
  }

  // vertex region outside C
  if (dot6 >= 0 && dot5 <= dot6) {
    w[0] = 0, w[1] = 0, w[2] = 1;
    return;
  }

  // signed areas of PBC, PCA, PAB scaled by 4*area(ABC)
  mjtNum va = dot3 * dot6 - dot5 * dot4;
  mjtNum vb = dot5 * dot2 - dot1 * dot6;
  mjtNum vc = dot1 * dot4 - dot3 * dot2;

  // edge region AB
  if (vc <= 0 && dot1 >= 0 && dot3 <= 0 && dot1 > dot3) {
    mjtNum t = dot1 / (dot1 - dot3);
    w[0] = 1 - t,  w[1] = t, w[2] = 0;
    return;
  }

  // edge region AC
  if (vb <= 0 && dot2 >= 0 && dot6 <= 0 && dot2 > dot6) {
    mjtNum t = dot2 / (dot2 - dot6);
    w[0] = 1 - t, w[1] = 0, w[2] = t;
    return;
  }

  // edge region BC
  mjtNum d43 = dot4 - dot3, d56 = dot5 - dot6;
  if (va <= 0 && d43 >= 0 && d56 >= 0 && d43 + d56 > 0) {
    mjtNum t = d43 / (d43 + d56);
    w[0] = 0, w[1] = 1 - t, w[2] = t;
    return;
  }

  // face region ABC
  mjtNum denom = va + vb + vc;

  // collapsed or needle triangle: the areas are rounding noise, project onto the longest edge
#ifdef mjUSESINGLE
  const mjtNum pareps = 1e-5f;
#else
  const mjtNum pareps = 1e-11;
#endif
  mjtNum nrm[3];
  mji_cross(nrm, ab, ac);
  mjtNum bc[3] = {c[0] - b[0], c[1] - b[1], c[2] - b[2]};
  mjtNum ab2 = mju_dot3(ab, ab), ac2 = mju_dot3(ac, ac), bc2 = mju_dot3(bc, bc);
  mjtNum lmax2 = mjMAX(ab2, ac2);
  lmax2 = mjMAX(lmax2, bc2);
  if (denom <= 0 || mju_dot3(nrm, nrm) <= pareps * lmax2 * lmax2) {
    w[0] = 0, w[1] = 0, w[2] = 0;
    if (ab2 >= ac2 && ab2 >= bc2) {
      mjtNum s = ab2 > 0 ? mju_clip(dot1 / ab2, 0, 1) : 0;
      w[0] = 1 - s, w[1] = s;
    } else if (ac2 >= bc2) {
      mjtNum s = mju_clip(dot2 / ac2, 0, 1);
      w[0] = 1 - s, w[2] = s;
    } else {
      mjtNum s = mju_clip(d43 / bc2, 0, 1);
      w[1] = 1 - s, w[2] = s;
    }
    return;
  }
  mjtNum d = 1 / denom, t = vb * d, u = vc * d;
  w[0] = 1 - t - u, w[1] = t, w[2] = u;
}


// clamp t to [lo, 1] and recompute s on first segment (s_lo at t=lo, s_hi at t=1)
static inline void clampSeg(mjtNum w[2], mjtNum s, mjtNum t, mjtNum s_lo, mjtNum s_hi, mjtNum lo) {
  if (t < lo) {
    w[0] = mju_clip(s_lo, lo, 1), w[1] = lo;
  } else if (t > 1) {
    w[0] = mju_clip(s_hi, lo, 1), w[1] = 1;
  } else {
    w[0] = s, w[1] = t;
  }
}


// core closest-point weight solver for segments with directions (d1, d2) and offset ca;
// centered=0 solves in [0, 1], centered=1 solves in [-1, 1]
static inline int segWeightsCore(mjtNum w[4], const mjtNum d1[3], const mjtNum d2[3],
                                 const mjtNum ca[3], int centered) {
  const mjtNum sin2 = 1e-8;  // sin^2(0.006 deg) cutoff for parallel segments
  const mjtNum lo = centered ? -1 : 0;

  mjtNum dot1 = mju_dot3(d1, d1);
  mjtNum dot2 = mju_dot3(d2, d2);
  mjtNum dot3 = mju_dot3(d2, ca);
  mjtNum dot4 = mju_dot3(d1, ca);
  mjtNum dot5 = mju_dot3(d1, d2);

  // both segments degenerate into points
  if (dot1 <= mjMINVAL && dot2 <= mjMINVAL) {
    w[0] = 0, w[1] = 0;
    return 1;
  }

  // first segment degenerates into a point
  if (dot1 <= mjMINVAL) {
    w[0] = 0, w[1] = mju_clip(dot3 / dot2, lo, 1);
    return 1;
  }

  // second segment degenerates into a point
  if (dot2 <= mjMINVAL) {
    w[0] = mju_clip(-dot4 / dot1, lo, 1), w[1] = 0;
    return 1;
  }

  // projections of t=lo and t=1 onto d1
  mjtNum s_lo = (centered ? -dot4 - dot5 : -dot4) / dot1;
  mjtNum s_hi = (dot5 - dot4) / dot1;

  // compute determinant via Lagrange's identity to avoid cancellation for parallel segments
  mjtNum cross[3];
  mji_cross(cross, d1, d2);
  mjtNum det = mju_dot3(cross, cross);

  // segments are considered non-parallel
  if (det > sin2 * dot1 * dot2) {
    // compute s via Binet-Cauchy identity to avoid cancellation for near-parallel segments
    mjtNum cross_ca[3];
    mji_cross(cross_ca, d2, ca);
    mjtNum s = mju_clip(mju_dot3(cross, cross_ca) / det, lo, 1);
    clampSeg(w, s, (dot5 * s + dot3) / dot2, s_lo, s_hi, lo);
    return 1;
  }

  // segments are close to parallel (compute closest points on both segments)
  clampSeg(w, lo, (centered ? dot3 - dot5 : dot3) / dot2, s_lo, s_hi, lo);
  clampSeg(w + 2, 1, (dot5 + dot3) / dot2, s_lo, s_hi, lo);
  return 2;
}


// compute the barycentric weights w = {s1, t1, s2, t2} in [0, 1] of the closest points
// A + s*(B - A) on segment AB and C + t*(D - C) on segment CD;
// return the number of closest point pairs (1, or 2 if parallel)
int mjc_segWeights(mjtNum w[4], const mjtNum a[3], const mjtNum b[3], const mjtNum c[3],
                   const mjtNum d[3]) {
  // compute barycentric coordinates via Voronoi regions (See Ericson 5.1.9)
  mjtNum ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  mjtNum cd[3] = {d[0] - c[0], d[1] - c[1], d[2] - c[2]};
  mjtNum ca[3] = {a[0] - c[0], a[1] - c[1], a[2] - c[2]};
  return segWeightsCore(w, ab, cd, ca, 0);
}


// compute centered weights w = {u1, v1, u2, v2} in [-1, 1] of the closest points
// u*a1 and rel + v*a2 on two centered segments; return pair count (1, or 2 if parallel)
int mjc_segWeightsCentered(mjtNum w[4], const mjtNum a1[3], const mjtNum a2[3],
                           const mjtNum rel[3]) {
  mjtNum ca[3] = {-rel[0], -rel[1], -rel[2]};
  return segWeightsCore(w, a1, a2, ca, 1);
}
