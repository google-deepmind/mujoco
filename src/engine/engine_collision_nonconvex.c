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

#include "engine/engine_collision_nonconvex.h"

#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_collision_convex.h"
#include "engine/engine_core_util.h"
#include "engine/engine_inline.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"


// cosine tolerance on unit-normal dot products: <= tol (~90 deg), >= 1 - tol (~0.26 deg)
#define ANG_TOL ((mjtNum)1e-5)

// geometric distance tolerance for point-in-face and plane-crossing predicates
#define DIST_TOL ((mjtNum)1e-5)

// maximum projected-depth / EPA-depth ratio for fallback paths (limits projecting onto distant faces)
#define DEPTH_RATIO_MAX 7

// lateral tilt weight along face tangent when probing a wide object straddling a prism face
#define PROBE_TILT ((mjtNum)0.25)

// classification of a convex piece contact feature against its EPA normal
typedef enum {
  CON_VALID   = 0,  // valid exterior feature: keep the contact
  CON_PROJECT = 1,  // contact on internal wall requiring projection onto an exterior face
  CON_SEAM    = 2   // lean across a coplanar seam: the neighbor owns the contact
} ConClass;

// bitmask of vertices of prism face
static const int hfield_face_mask[5] = {
  0x38,  // 0b111000: face 0 (top):    verts 3, 4, 5
  0x07,  // 0b000111: face 1 (bottom): verts 0, 1, 2
  0x1b,  // 0b011011: face 2 (side 2): verts 0, 1, 3, 4
  0x36,  // 0b110110: face 3 (side 3): verts 1, 2, 4, 5
  0x2d   // 0b101101: face 4 (side 4): verts 0, 2, 3, 5
};

// convert a single-bit face mask (1 << face) to its face index (0 <= face <= 4)
static inline int hfieldFaceIndex(int mask) {
  return (mask > 1) + (mask > 2) + (mask > 4) + (mask > 8);
}

// exterior face summary for an hfield triangular prism in hfield-local coordinates
typedef struct {
  mjtNum tri_n[3];  // outward unit normal of top triangle (face 0)
  int tri;          // triangle index within grid cell (0 or 1)
  int facemask;     // bit face set iff prism face (0 <= face <= 4) is exterior
} HFieldPrism;


// copy counter-clockwise vertex indices of prism face (0 <= face <= 4) into vert;
// return vertex count (3 or 4)
static inline int hfieldFaceVerts(int vert[4], int face) {
  static const int verts[5][4] = {
    {3, 4, 5, -1},
    {0, 2, 1, -1},
    {3, 0, 1, 4},
    {4, 1, 2, 5},
    {5, 2, 0, 3}
  };
  vert[0] = verts[face][0];
  vert[1] = verts[face][1];
  vert[2] = verts[face][2];
  vert[3] = verts[face][3];
  return face < 2 ? 3 : 4;
}


// return outward local unit normal of an exterior prism face (0: top, 1: bottom, 2, 3, 4: sides);
// internal diagonal side walls (tri 0 face 3, tri 1 face 4) are never exterior and map to zero
static inline const mjtNum* hfieldFaceNormal(const HFieldPrism* hf, int face) {
  static const mjtNum n[2][5][3] = {
    {{0, 0, 0}, {0, 0, -1}, {-1, 0, 0}, {0, 0, 0}, {0, 1, 0}},
    {{0, 0, 0}, {0, 0, -1}, {0, -1, 0}, {1, 0, 0}, {0, 0, 0}}
  };
  return face == 0 ? hf->tri_n : n[hf->tri][face];
}


// compute unit normal of counter-clockwise triangle v (3x3)
static inline void triNormal(mjtNum res[3], const mjtNum v[9]) {
  mjtNum e1[3], e2[3];
  mju_sub3(e1, v + 3, v);
  mju_sub3(e2, v + 6, v);
  mju_cross(res, e1, e2);
  mju_normalize3(res);
}


// compute hfield top triangle local vertices in counter-clockwise order from +Z
void mjc_hfieldTopTriangle(mjtNum res[9], const mjCCDObj* obj, int prism_id) {
  int nrow = obj->data.hfield.hfield_nrow;
  int ncol = obj->data.hfield.hfield_ncol;
  const float* hdata = obj->data.hfield.hfield_data;
  mjtNum size_x = obj->size[0];
  mjtNum size_y = obj->size[1];
  mjtNum size_z = obj->size[2];
  int r, c, tri;
  mjc_hfieldPrismCoords(prism_id, ncol - 1, &r, &c, &tri);
  mjtNum dx = (2 * size_x) / (ncol - 1);
  mjtNum dy = (2 * size_y) / (nrow - 1);
  int gc[3] = {c, c + tri, c + 1};
  int gr[3] = {r + 1 - tri, r, r + 1};
  for (int k = 0; k < 3; k++) {
    res[3*k + 0] = dx * gc[k] - size_x;
    res[3*k + 1] = dy * gr[k] - size_y;
    res[3*k + 2] = hdata[gr[k] * ncol + gc[k]] * size_z;
  }
}


// return prism_id of the adjacent hfield prism across top edge k (k = 0, 1, 2 for prism edges
// 3->4, 4->5, 5->3), or -1 if edge k lies on the outer hfield perimeter
static inline int hfieldNeighborPrismId(const mjCCDObj* obj, int k) {
  int nrow = obj->data.hfield.hfield_nrow;
  int ncol = obj->data.hfield.hfield_ncol;
  int r, c, tri;
  mjc_hfieldPrismCoords(obj->data.hfield.prism_id, ncol - 1, &r, &c, &tri);

  // cell offset (dr, dc) across top edge k for tri 0 and tri 1 (diagonal stays in same cell)
  static const int dr[2][3] = {{0, 0, 1}, {-1, 0, 0}};
  static const int dc[2][3] = {{-1, 0, 0}, {0, 1, 0}};
  int nr = r + dr[tri][k];
  int nc = c + dc[tri][k];
  if (nr < 0 || nr >= nrow - 1 || nc < 0 || nc >= ncol - 1) {
    return -1;
  }
  return mjc_hfieldPrismId(nr, nc, 1 - tri, ncol - 1);
}


// classify local contact normal leaning across the top edge above side wall s (2 <= s <= 4);
// set *leaned = 1 iff local_n leans outward across that edge
static inline ConClass hfieldSeamEdgeCliff(const mjCCDObj* obj, const HFieldPrism* hf,
                                           int s, const mjtNum local_n[3], int* leaned) {
  int k = s - 2;
  static const int next[3] = {1, 2, 0};
  const mjtNum* prism = obj->data.hfield.prism;
  mjtNum edge[3], m_out[3];
  mju_sub3(edge, prism + 3*(3 + next[k]), prism + 3*(3 + k));
  mju_cross(m_out, edge, hf->tri_n);
  if (mju_normalize3(m_out) < mjMINVAL) {
    *leaned = 1;
    return CON_VALID;
  }
  *leaned = (mju_dot3(local_n, m_out) > ANG_TOL);
  if (!*leaned) {
    return CON_VALID;
  }
  // perimeter edge: the side wall below it is a real exterior face
  if (hf->facemask & (1 << s)) {
    return CON_VALID;
  }
  int nbr_id = hfieldNeighborPrismId(obj, k);
  if (nbr_id < 0) {
    return CON_VALID;
  }
  mjtNum v[9], nbr_n[3];
  mjc_hfieldTopTriangle(v, obj, nbr_id);
  triNormal(nbr_n, v);
  if (mju_dot3(nbr_n, m_out) > ANG_TOL) {
    // convex ridge: valid only while local_n stays within the [tri_n, nbr_n] cone
    mjtNum m_in_neighbor[3];
    mju_cross(m_in_neighbor, edge, nbr_n);
    mjtNum mlen = mju_norm3(m_in_neighbor);
    if (mlen >= mjMINVAL && mju_dot3(local_n, m_in_neighbor) > ANG_TOL * mlen) {
      return CON_PROJECT;
    }
    return CON_VALID;
  }
  if (mju_dot3(nbr_n, hf->tri_n) > 1 - ANG_TOL) {
    return CON_SEAM;
  }
  return CON_PROJECT;
}


// return 1 if local_n leans across the interior bottom edge below side wall s (2 <= s <= 4);
// the base is flat, so every interior bottom seam is coplanar; set *leaned = 1 iff local_n leans
// outward across that edge (whether interior or perimeter)
static inline int hfieldBottomEdgeCliff(const mjCCDObj* obj, const HFieldPrism* hf,
                                        int s, const mjtNum local_n[3], int* leaned) {
  int k = s - 2;
  static const int next[3] = {1, 2, 0};
  const mjtNum* pa = obj->data.hfield.prism + 3*k;
  const mjtNum* pb = obj->data.hfield.prism + 3*next[k];

  // outward horizontal normal across bottom edge k -> k + 1 (that of side wall s): (ey, -ex)
  mjtNum mx = pb[1] - pa[1];
  mjtNum my = pa[0] - pb[0];
  mjtNum mlen = mju_sqrt(mx*mx + my*my);
  *leaned = (mlen >= mjMINVAL) && (mx*local_n[0] + my*local_n[1] > ANG_TOL * mlen);
  return *leaned && !(hf->facemask & (1 << s));
}


// return 1 if global point pt lies inside the prism's 3 vertical side walls,
// allowing ext_tol across exterior perimeter walls and int_tol across internal cut walls
static inline int hfieldPointInVerticalPrism(const mjtNum pt[3], const mjCCDObj* prism,
                                             int facemask, mjtNum ext_tol, mjtNum int_tol) {
  mjtNum lp[3];
  mjc_globalToLocal(lp, prism->mat, pt, prism->pos);
  static const int next[3] = {1, 2, 0};
  for (int k = 0; k < 3; k++) {
    const mjtNum* pa = prism->data.hfield.prism + 3*k;
    const mjtNum* pb = prism->data.hfield.prism + 3*next[k];
    mjtNum mx = pb[1] - pa[1];
    mjtNum my = pa[0] - pb[0];
    mjtNum mlen = mju_sqrt(mx*mx + my*my);
    if (mlen < mjMINVAL) {
      continue;
    }
    mjtNum tol = (facemask & (1 << (k + 2))) ? ext_tol : int_tol;
    if ((lp[0] - pa[0])*mx + (lp[1] - pa[1])*my > tol * mlen) {
      return 0;
    }
  }
  return 1;
}


// return 1 if witness pt on other (inflated along -dir by shape_margin) lies in vertical prism
static inline int hfieldWitnessInVerticalPrism(const mjtNum pt[3], const mjtNum dir[3],
                                               mjtNum shape_margin, const mjCCDObj* prism,
                                               int facemask, mjtNum ext_tol) {
  mjtNum raw[3];
  if (shape_margin > 0) {
    mju_addScl3(raw, pt, dir, shape_margin);
  } else {
    mju_copy3(raw, pt);
  }
  return hfieldPointInVerticalPrism(raw, prism, facemask, ext_tol, DIST_TOL);
}


// return 1 if every internal vertical cut wall crossed by support pt (inflated along -n by
// shape_margin) also lies outside top face 0's corresponding oblique edge half-space, so
// mjc_multicontact polygon/edge clipping will clip it back inside the prism
static inline int hfieldTopClipSafe(const mjtNum pt[3], const mjtNum gv[9], const mjtNum n[3],
                                    mjtNum shape_margin, const mjCCDObj* prism, int facemask) {
  mjtNum raw[3], lp[3];
  if (shape_margin > 0) {
    mju_addScl3(raw, pt, n, shape_margin);
  } else {
    mju_copy3(raw, pt);
  }
  mjc_globalToLocal(lp, prism->mat, raw, prism->pos);
  static const int next[3] = {1, 2, 0};
  for (int k = 0; k < 3; k++) {
    if (facemask & (1 << (k + 2))) {
      continue;
    }
    const mjtNum* pa = prism->data.hfield.prism + 3*k;
    const mjtNum* pb = prism->data.hfield.prism + 3*next[k];
    mjtNum mx = pb[1] - pa[1];
    mjtNum my = pa[0] - pb[0];
    mjtNum mlen = mju_sqrt(mx*mx + my*my);
    if (mlen < mjMINVAL || (lp[0] - pa[0])*mx + (lp[1] - pa[1])*my <= DIST_TOL * mlen) {
      continue;
    }
    mjtNum edge[3], m_out[3], rel[3];
    mju_sub3(edge, gv + 3*next[k], gv + 3*k);
    mju_cross(m_out, edge, n);
    mjtNum flen = mju_norm3(m_out);
    mju_sub3(rel, pt, gv + 3*k);
    if (flen >= mjMINVAL && mju_dot3(rel, m_out) <= DIST_TOL * flen) {
      return 0;
    }
  }
  return 1;
}


// return 1 if point pt lies within tol of face f's 2D boundary prism (in global frame)
static inline int hfieldPointInFacePrism(const mjtNum pt[3], const mjtNum gv[12], int nvert,
                                         const mjtNum n[3], mjtNum tol) {
  for (int i = 0; i < nvert; i++) {
    int inxt = (i + 1 == nvert) ? 0 : i + 1;
    mjtNum edge[3], m_out[3], rel[3];
    mju_sub3(edge, gv + 3*inxt, gv + 3*i);
    mju_cross(m_out, edge, n);
    mjtNum mlen = mju_norm3(m_out);
    if (mlen < mjMINVAL) {
      continue;
    }
    mju_sub3(rel, pt, gv + 3*i);
    if (mju_dot3(rel, m_out) > tol * mlen) {
      return 0;
    }
  }
  return 1;
}


// compute global outward normal n and global vertices gv of prism face f; return vertex count
static inline int hfieldFaceGlobal(mjtNum n[3], mjtNum gv[12], const mjCCDObj* prism,
                                   const HFieldPrism* hf, int f) {
  int fvert[4];
  int nvert = hfieldFaceVerts(fvert, f);
  mji_mulMatVec3(n, prism->mat, hfieldFaceNormal(hf, f));
  for (int i = 0; i < nvert; i++) {
    mjc_localToGlobal(gv + 3*i, prism->mat, prism->data.hfield.prism + 3*fvert[i], prism->pos);
  }
  return nvert;
}


// find deepest support x (vertex index vi) of other along -n, inflated by margin_other;
// return its signed distance to the plane through p0 with normal n, minus margin_prism
static inline mjtNum hfieldDeepestSupport(mjtNum x[3], int* vi, mjCCDObj* other,
                                          const mjtNum n[3], const mjtNum p0[3],
                                          mjtNum margin_other, mjtNum margin_prism) {
  mjtNum dir[3] = {-n[0], -n[1], -n[2]}, diff[3];
  other->support(x, other, dir);
  *vi = other->vertindex;
  if (margin_other > 0) {
    mji_addToScl3(x, dir, margin_other);
  }
  mju_sub3(diff, x, p0);
  return mju_dot3(diff, n) - margin_prism;
}


// probe whether other straddles face f's centroid by interpolating between its deepest support
// x_supp along -n and a second support tilted toward the centroid; if it penetrates face f
// within max_depth, write witness x_other_out and penetration distance dist_out and return 1
static int hfieldStraddleProbe(mjCCDObj* other, const mjtNum gv[12], int nvert,
                               const mjtNum n[3], const mjtNum x_supp[3], const mjtNum c_other[3],
                               mjtNum margin_other, mjtNum margin_prism, mjtNum margin_tol,
                               mjtNum max_depth, mjtNum x_other_out[3], mjtNum* dist_out) {
  mjtNum fc[3] = {0, 0, 0};
  for (int i = 0; i < nvert; i++) {
    mju_addTo3(fc, gv + 3*i);
  }
  mju_scl3(fc, fc, (mjtNum)1 / nvert);

  // unit tangent t in face f's plane from x_supp toward face centroid fc
  mjtNum t[3];
  mju_sub3(t, fc, x_supp);
  mji_addToScl3(t, n, -mju_dot3(t, n));
  mjtNum tlen = mju_normalize3(t);
  if (tlen < mjMINVAL) {
    return 0;
  }

  // second support tilted along t; check that segment [x_supp, x2] reaches fc laterally
  mjtNum dir[3];
  for (int i = 0; i < 3; i++) {
    dir[i] = -n[i] + PROBE_TILT * t[i];
  }
  mju_normalize3(dir);
  mjtNum x2[3];
  other->support(x2, other, dir);
  if (margin_other > 0) {
    mji_addToScl3(x2, dir, margin_other);
  }
  mjtNum span[3];
  mju_sub3(span, x2, x_supp);
  mjtNum denom = mju_dot3(span, t);
  if (denom <= mjMINVAL || tlen > denom + DIST_TOL) {
    return 0;
  }

  // interpolate along [x_supp, x2] at fc's lateral position and require it on the -n side of other
  mjtNum alpha = mju_min(1, tlen / denom);
  mjtNum p_interp[3], rel_c[3], diff[3];
  mju_addScl3(p_interp, x_supp, span, alpha);
  mju_sub3(rel_c, p_interp, c_other);
  if (mju_dot3(rel_c, n) > margin_tol) {
    return 0;
  }
  mju_sub3(diff, p_interp, gv);
  mjtNum dist = mju_dot3(diff, n) - margin_prism;
  if (dist >= 0 || -dist > max_depth) {
    return 0;
  }
  *dist_out = dist;
  mju_addScl3(x_other_out, fc, n, margin_prism + dist);

  // when p_interp is laterally offset from x_other_out (orthogonal to t), verify other covers fc
  mjtNum lat[3];
  mju_sub3(lat, x_other_out, p_interp);
  if (mju_normalize3(lat) > DIST_TOL) {
    mjtNum x_lat[3], lat_diff[3];
    other->support(x_lat, other, lat);
    if (margin_other > 0) {
      mji_addToScl3(x_lat, lat, margin_other);
    }
    mju_sub3(lat_diff, x_lat, x_other_out);
    if (mju_dot3(lat_diff, lat) < -DIST_TOL) {
      return 0;
    }
  }
  return 1;
}


// project an internal cut-wall or concave-seam hit onto the shallowest valid exterior face of
// virtual hfield prism, given simplex vertex mask, unit EPA normal n_epa (outward from prism) and
// EPA depth; if supp_only is set, require support(other, -n) inside face f;
// return 1 if valid contact recovered, 0 if rejected
static int hfieldProjectExterior(mjCCDObj* prism, const HFieldPrism* hf, int mark,
                                 mjCCDObj* other, const mjtNum n_epa[3], mjtNum depth,
                                 mjtNum x_prism_out[3], mjtNum x_other_out[3], mjtNum* dist_out,
                                 mjtNum n_out[3], int supp_only) {
  mjtNum x_prism_orig[3], x_other_orig[3];
  mju_copy3(x_prism_orig, x_prism_out);
  mju_copy3(x_other_orig, x_other_out);

  mjtNum margin_prism = (prism->geom >= 0) ? prism->margin / 2 : 0;
  mjtNum margin_other = (other->geom >= 0) ? other->margin / 2 : 0;
  mjtNum shape_margin_other = (other->geom >= 0 || other->flex >= 0) ? other->margin / 2 : 0;
  mjtNum margin_tol = margin_prism + margin_other + DIST_TOL;
  mjtNum ext_tol = margin_prism + shape_margin_other + DIST_TOL;
  mjtNum max_fallback_depth = DEPTH_RATIO_MAX * depth + margin_tol;

  // candidate exterior faces, restricted to the top/bottom face if the simplex lies on it
  int cand = hf->facemask;
  if ((hfield_face_mask[0] & mark) == mark) {
    cand &= 0x1;
  } else if ((hfield_face_mask[1] & mark) == mark) {
    cand &= 0x2;
  }

  mjtNum c_other[3];
  other->center(c_other, other);

  int best_face = -1, best_other_vi = -1, best_allow_multi = 0;
  mjtNum best_score = 0, best_other_vert[3] = {0, 0, 0};

  for (int f = 0; f < 5; f++) {
    if (!(cand & (1 << f))) {
      continue;
    }
    mjtNum n[3], gv[12];
    int nvert = hfieldFaceGlobal(n, gv, prism, hf, f);

    // require other to cross exterior face f (at least one point on +n side of inflated plane)
    mjtNum x_ext[3], diff[3];
    other->support(x_ext, other, n);
    mju_sub3(diff, x_ext, gv);
    if (mju_dot3(diff, n) + margin_other - margin_prism < -DIST_TOL) {
      continue;
    }

    // deepest support of other along -n: accept directly if inside face f, inside the vertical
    // prism (for sloped top face 0), and behind the EPA cut plane
    mjtNum x_other[3], x_supp[3];
    int supp_vi;
    mjtNum score = hfieldDeepestSupport(x_supp, &supp_vi, other, n, gv,
                                        margin_other, margin_prism);
    if (score >= 0) {
      continue;
    }
    mju_copy3(x_other, x_supp);

    // orthogonal projection onto a steep top face can accept points across internal vertical cut
    // walls, so also bound uninflated top-face witnesses to the prism's 3 vertical side walls
    int in_face = hfieldPointInFacePrism(x_other, gv, nvert, n, DIST_TOL);
    int in_vert = (f != 0) || hfieldWitnessInVerticalPrism(x_other, n, shape_margin_other, prism,
                                                           hf->facemask, ext_tol);
    int use_supp = in_face && in_vert;
    if (use_supp) {
      mjtNum wdiff[3];
      mju_sub3(wdiff, x_other, x_prism_orig);
      if (mju_dot3(wdiff, n_epa) > margin_tol) {
        use_supp = 0;
      }
    }

    mjtNum dist;
    if (use_supp) {
      dist = score;
    } else if (!supp_only && -score <= max_fallback_depth &&
               hfieldPointInFacePrism(x_other_orig, gv, nvert, n, DIST_TOL) &&
               (f != 0 || hfieldWitnessInVerticalPrism(x_other_orig, n_epa, shape_margin_other,
                                                       prism, hf->facemask, ext_tol))) {
      // fallback 1: EPA witness x_other_orig lies inside face f on the -n side of other
      mjtNum rel_c[3];
      mju_sub3(rel_c, x_other_orig, c_other);
      if (mju_dot3(rel_c, n) > margin_tol) {
        continue;
      }
      mju_copy3(x_other, x_other_orig);
      mju_sub3(diff, x_other, gv);
      dist = mju_dot3(diff, n) - margin_prism;
      if (dist >= 0) {
        continue;
      }
      score = dist;
    } else if (!supp_only && -score <= max_fallback_depth &&
               hfieldStraddleProbe(other, gv, nvert, n, x_supp, c_other, margin_other,
                                   margin_prism, margin_tol, max_fallback_depth,
                                   x_other, &dist) &&
               (f != 0 || hfieldWitnessInVerticalPrism(x_other, n, shape_margin_other, prism,
                                                       hf->facemask, ext_tol))) {
      // fallback 2: wide object straddling face f whose support(-n) is a distant corner
      score = dist;
    } else {
      continue;
    }

    if (best_face < 0 || score > best_score) {
      best_face = f;
      // disable multicontact if x_supp crosses an internal vertical wall without leaving face 0's
      // oblique edge half-space, which polygon/edge clipping cannot clip away
      best_allow_multi = (f != 0) || in_vert ||
                         hfieldTopClipSafe(x_supp, gv, n, shape_margin_other, prism, hf->facemask);
      best_other_vi = best_allow_multi ? supp_vi : -1;
      mju_copy3(best_other_vert, x_supp);
      best_score = score;
      *dist_out = dist;
      mju_copy3(x_other_out, x_other);
      mju_addScl3(x_prism_out, x_other, n, -dist);
      mju_copy3(n_out, n);
    }
  }

  // buried fallback: other is centered over this prism below its top face (e.g. tunneled) and
  // above its bottom face, so push it out the top face; also allow when supp_only if other is
  // completely below the top plane (never crosses face 0)
  if (best_face < 0 && (cand & 0x1)) {
    mjtNum n[3], gv[12];
    hfieldFaceGlobal(n, gv, prism, hf, 0);
    int allow = 0;
    if (!supp_only) {
      mjtNum rel_top[3];
      mju_sub3(rel_top, c_other, gv);
      allow = (mju_dot3(rel_top, n) <= margin_tol);
    } else {
      mjtNum x_ext[3], diff[3];
      other->support(x_ext, other, n);
      mju_sub3(diff, x_ext, gv);
      allow = (mju_dot3(diff, n) + margin_other - margin_prism < -DIST_TOL);
    }
    int above_bottom = 1;
    if (allow && (hf->facemask & 0x2)) {
      mjtNum n_bot[3], gv_bot[12], rel_bot[3];
      hfieldFaceGlobal(n_bot, gv_bot, prism, hf, 1);
      mju_sub3(rel_bot, c_other, gv_bot);
      if (mju_dot3(rel_bot, n_bot) > margin_tol) {
        above_bottom = 0;
      }
    }
    if (allow && above_bottom && hfieldPointInFacePrism(c_other, gv, 3, n, DIST_TOL) &&
        hfieldPointInVerticalPrism(c_other, prism, hf->facemask, ext_tol, DIST_TOL)) {
      int vi;
      mjtNum dist = hfieldDeepestSupport(x_other_out, &vi, other, n, gv,
                                         margin_other, margin_prism);
      if (dist < 0) {
        best_face = 0;
        best_allow_multi = hfieldWitnessInVerticalPrism(x_other_out, n, shape_margin_other, prism,
                                                        hf->facemask, ext_tol);
        best_other_vi = best_allow_multi ? vi : -1;
        mju_copy3(best_other_vert, x_other_out);
        *dist_out = dist;
        mju_addScl3(x_prism_out, x_other_out, n, -dist);
        mju_copy3(n_out, n);
      }
    }
  }

  if (best_face < 0) {
    return 0;
  }

  // update support simplices to the projected exterior face so mjc_multicontact can clip them
  int best_vert[4];
  hfieldFaceVerts(best_vert, best_face);
  prism->nsupp = 3;
  for (int i = 0; i < 3; i++) {
    int vi = best_vert[i];
    prism->suppind[i] = vi;
    mjc_localToGlobal(prism->suppvert + 3*i, prism->mat, prism->data.hfield.prism + 3*vi,
                      prism->pos);
  }
  if (best_other_vi >= 0) {
    other->nsupp = 1;
    other->suppind[0] = best_other_vi;
    mju_copy3(other->suppvert, best_other_vert);
  } else if (best_allow_multi && other->geom_type == mjGEOM_CAPSULE) {
    other->nsupp = 1;
    other->suppind[0] = -1;
    mju_copy3(other->suppvert, x_other_out);
  } else {
    other->nsupp = 0;
  }
  return 1;
}


// return 1 if prism vertex column k (0..2) lies on one of the 4 outer corners of the heightfield
static inline int hfieldIsOuterCorner(const mjCCDObj* prism, int k) {
  int nrow = prism->data.hfield.hfield_nrow;
  int ncol = prism->data.hfield.hfield_ncol;
  int r, c, tri;
  mjc_hfieldPrismCoords(prism->data.hfield.prism_id, ncol - 1, &r, &c, &tri);
  int vr = r + (tri == 0 ? (k != 1) : (k == 2));
  int vc = c + (tri == 0 ? (k == 2) : (k != 0));
  return (vr == 0 || vr == nrow - 1) && (vc == 0 || vc == ncol - 1);
}


// classify hfield prism simplex (vertex mask) against the outward unit EPA normal n;
// ccd_tol is m->opt.ccd_tolerance, used to scale perpendicularity tolerance on early EPA stops
static inline ConClass hfieldClassifyFeature(const mjCCDObj* prism, const HFieldPrism* hf,
                                             int mark, const mjtNum n[3], mjtNum ccd_tol) {
  // simplex dimension and lowest simplex vertex
  int dim = 0, v0 = -1;
  for (int v = 0; v < 6; v++) {
    if (mark & (1 << v)) {
      v0 = (v0 < 0) ? v : v0;
      dim++;
    }
  }

  // empty simplex: keep contact; tetrahedron from GJK: always project
  if (dim == 0) {
    return CON_VALID;
  }
  if (dim == 4) {
    return CON_PROJECT;
  }

  // faces containing every simplex vertex
  int common = 0;
  for (int f = 0; f < 5; f++) {
    if ((hfield_face_mask[f] & mark) == mark) {
      common |= 1 << f;
    }
  }

  mjtNum local_n[3];
  mjc_globalToLocal(local_n, prism->mat, n, NULL);
  // EPA angular error near perpendicularity scales as sqrt(ccd_tolerance)
  mjtNum perp_tol = mju_max(ANG_TOL, mju_min((mjtNum)1e-2, mju_sqrt(mju_max(0, ccd_tol))));

  // exterior faces containing the whole simplex
  int ext = common & hf->facemask;

  // triangle: valid iff it lies on an exterior face aligned with local_n (at most one face)
  if (dim == 3) {
    return (ext && mju_dot3(local_n, hfieldFaceNormal(hf, hfieldFaceIndex(ext))) >= 1 - ANG_TOL)
           ? CON_VALID : CON_PROJECT;
  }

  // segment: prism edge (top, bottom, or vertical) or side wall diagonal
  if (dim == 2) {
    int top = mark >> 3, bot = mark & hfield_face_mask[1];

    // diagonal of side wall common: valid only on an exterior wall aligned with local_n
    if (top && bot && top != bot) {
      return (ext && mju_dot3(local_n, hfieldFaceNormal(hf, hfieldFaceIndex(ext))) >= 1 - ANG_TOL)
             ? CON_VALID : CON_PROJECT;
    }

    // edge between the two faces in common: both exterior (EPA's normal lies in their cone since
    // the prism is convex), both internal cut walls, or one of each
    if (ext == common) {
      return CON_VALID;
    }
    if (!ext) {
      return CON_PROJECT;
    }
    int f = hfieldFaceIndex(ext);
    mjtNum ndn = mju_dot3(local_n, hfieldFaceNormal(hf, f));
    if (ndn <= perp_tol) {
      return CON_PROJECT;
    }
    if (ndn >= 1 - ANG_TOL) {
      return CON_VALID;
    }

    // top or bottom edge leaning toward its internal side wall s (0b11100: faces 2, 3, 4);
    // since ndn < 1 - ANG_TOL, a converged edge normal must lean outward across s
    if (f == 0) {
      int s = hfieldFaceIndex(common & 0x1c);
      int leaned = 0;
      ConClass c = hfieldSeamEdgeCliff(prism, hf, s, local_n, &leaned);
      return leaned ? c : CON_PROJECT;
    }
    if (f == 1) {
      int s = hfieldFaceIndex(common & 0x1c);
      int leaned = 0;
      return hfieldBottomEdgeCliff(prism, hf, s, local_n, &leaned) ? CON_SEAM : CON_PROJECT;
    }

    // vertical edge between one perimeter wall and one internal wall: valid only at the 4 outer
    // hfield corners, otherwise the perimeter skirt continues coplanarly into the adjacent cell
    return hfieldIsOuterCorner(prism, v0 % 3) ? CON_VALID : CON_SEAM;
  }

  // vertex: valid if an incident exterior face faces local_n without a seam cliff; the two
  // top/bottom edges meeting at vertex column k lie above/below side walls 2 + k and 2 + k - 1
  static const int prev[3] = {2, 0, 1};
  int k = v0 % 3, s1 = 2 + k, s2 = 2 + prev[k];
  int saw_seam = 0;
  for (int f = 0; f < 5; f++) {
    if (!(ext & (1 << f))) {
      continue;
    }
    const mjtNum* fn = hfieldFaceNormal(hf, f);
    mjtNum ndn = mju_dot3(local_n, fn);
    if (ndn <= perp_tol) {
      continue;
    }
    if (ndn >= 1 - ANG_TOL) {
      return CON_VALID;
    }
    if (f >= 2) {
      // exterior perimeter side wall: valid at an outer corner or in the vertical (fn, z) plane,
      // otherwise local_n leans horizontally across an interior cut wall along the coplanar skirt
      if (!saw_seam &&
          (hfieldIsOuterCorner(prism, k) ||
           mju_abs(-fn[1]*local_n[0] + fn[0]*local_n[1]) <= ANG_TOL)) {
        return CON_VALID;
      }
      saw_seam = 1;
      continue;
    }
    ConClass cliff;
    if (f == 0) {
      int l1 = 0, l2 = 0;
      ConClass c1 = hfieldSeamEdgeCliff(prism, hf, s1, local_n, &l1);
      ConClass c2 = hfieldSeamEdgeCliff(prism, hf, s2, local_n, &l2);
      // CON_VALID < CON_PROJECT < CON_SEAM: seam lean takes precedence; if local_n leans into
      // neither incident edge while ndn < 1 - ANG_TOL, it lies outside the vertex normal cone
      cliff = (l1 || l2) ? (c1 > c2 ? c1 : c2) : CON_PROJECT;
    } else {
      int l1 = 0, l2 = 0;
      int seam = hfieldBottomEdgeCliff(prism, hf, s1, local_n, &l1) ||
                 hfieldBottomEdgeCliff(prism, hf, s2, local_n, &l2);
      cliff = seam ? CON_SEAM : ((l1 || l2) ? CON_VALID : CON_PROJECT);
    }
    if (cliff == CON_VALID) {
      return CON_VALID;
    }
    saw_seam |= (cliff == CON_SEAM);
  }
  return saw_seam ? CON_SEAM : CON_PROJECT;
}


// project internal hfield prism hits onto exterior face and reject coplanar-seam leans;
// updates x1, x2, dist, and (if non-NULL) unit normal from obj1 to obj2;
// ccd_tol is m->opt.ccd_tolerance; return 1 if contact is kept or recovered, 0 if rejected
int mjc_hfieldCheckAndProject(mjCCDObj* obj1, mjCCDObj* obj2,
                              mjtNum x1[3], mjtNum x2[3], mjtNum* dist, mjtNum normal[3],
                              mjtNum ccd_tol) {
  int is_hf1 = (obj1->geom_type == mjGEOM_HFIELD && obj1->data.hfield.prism_id >= 0);
  int is_hf2 = (obj2->geom_type == mjGEOM_HFIELD && obj2->data.hfield.prism_id >= 0);
  if (!is_hf1 && !is_hf2) {
    return 1;
  }
  mjCCDObj* prism = is_hf1 ? obj1 : obj2;
  mjCCDObj* other = is_hf1 ? obj2 : obj1;
  mjtNum* x_prism = is_hf1 ? x1 : x2;
  mjtNum* x_other = is_hf1 ? x2 : x1;

  mjtNum n[3], depth;
  if (normal && mju_dot3(normal, normal) > mjMINVAL) {
    if (is_hf1) {
      mju_copy3(n, normal);
    } else {
      mju_scl3(n, normal, -1);
    }
    depth = -(*dist);
  } else {
    mju_sub3(n, x_prism, x_other);
    depth = mju_normalize3(n);
  }
  if (depth < mjMINVAL) {
    return 1;
  }

  // populate exterior face summary for this prism
  int nrow = prism->data.hfield.hfield_nrow;
  int ncol = prism->data.hfield.hfield_ncol;
  int r, c, tri;
  mjc_hfieldPrismCoords(prism->data.hfield.prism_id, ncol - 1, &r, &c, &tri);
  HFieldPrism hf;
  triNormal(hf.tri_n, prism->data.hfield.prism + 9);
  hf.tri = tri;
  hf.facemask = 0x3;  // top (0) and bottom (1) are always exterior
  if (tri == 0) {
    hf.facemask |= ((c == 0) << 2) | ((r == nrow - 2) << 4);
  } else {
    hf.facemask |= ((r == 0) << 2) | ((c == ncol - 2) << 3);
  }

  int mark = 0;
  for (int k = 0; k < prism->nsupp; k++) {
    mark |= 1 << prism->suppind[k];
  }
  ConClass feature = hfieldClassifyFeature(prism, &hf, mark, n, ccd_tol);
  if (feature == CON_VALID) {
    return 1;
  }
  mjtNum n_proj[3];
  int ok = hfieldProjectExterior(prism, &hf, mark, other, n, depth, x_prism, x_other, dist,
                                 n_proj, feature == CON_SEAM);
  if (ok && normal) {
    if (is_hf1) {
      mju_copy3(normal, n_proj);
    } else {
      mju_scl3(normal, n_proj, -1);
    }
  }
  return ok;
}


// convert hfield-local AAMM bounds (xmin, ymin, zmin, xmax, ymax, zmax) to cell subgrid
// [rmin, rmax) x [cmin, cmax); return 1 if overlapping, 0 if disjoint or empty
static int hfieldBoundsToSubgrid(const mjModel* m, int hid, const mjtNum aamm[6],
                                 int* rmin, int* rmax, int* cmin, int* cmax) {
  const mjtNum* size = m->hfield_size + 4*hid;
  int nr = m->hfield_nrow[hid] - 1;
  int nc = m->hfield_ncol[hid] - 1;
  if (nr < 1 || nc < 1) {
    return 0;
  }

  // AAMM box-box test
  if ((aamm[0] > size[0]) || (aamm[3] < -size[0]) ||
      (aamm[1] > size[1]) || (aamm[4] < -size[1]) ||
      (aamm[2] > size[2]) || (aamm[5] < -size[3])) {
    return 0;
  }

  // compute sub-grid cell bounds [rmin, rmax) x [cmin, cmax)
  *cmin = (int) mju_max(0, mju_floor((aamm[0] + size[0]) / (2 * size[0]) * nc));
  *cmax = (int) mju_min(nc, mju_ceil((aamm[3] + size[0]) / (2 * size[0]) * nc));
  *rmin = (int) mju_max(0, mju_floor((aamm[1] + size[1]) / (2 * size[1]) * nr));
  *rmax = (int) mju_min(nr, mju_ceil((aamm[4] + size[1]) / (2 * size[1]) * nr));

  // ensure non-empty range when AAMM lies exactly on a grid line (symmetric on interior lines)
  if (*cmin == *cmax) {
    if (*cmin > 0) {
      (*cmin)--;
    }
    if (*cmax < nc) {
      (*cmax)++;
    }
  }
  if (*rmin == *rmax) {
    if (*rmin > 0) {
      (*rmin)--;
    }
    if (*rmax < nr) {
      (*rmax)++;
    }
  }
  return 1;
}


// compute overlapping hfield subgrid [rmin, rmax) x [cmin, cmax) and zmin for geom g2;
// return 1 if overlap is non-empty, 0 if disjoint
int mjc_hfieldSubgridGeom(const mjModel* m, const mjData* d, int g1, int g2, mjtNum margin,
                          int* rmin, int* rmax, int* cmin, int* cmax, mjtNum* zmin_out) {
  int hid = m->geom_dataid[g1];
  const mjtNum* pos1 = d->geom_xpos + 3*g1;
  const mjtNum* mat1 = d->geom_xmat + 9*g1;
  const mjtNum* pos2 = d->geom_xpos + 3*g2;
  const mjtNum* mat2 = d->geom_xmat + 9*g2;
  const mjtNum* size = m->hfield_size + 4*hid;

  // express geom2 pos in hfield frame
  mjtNum local_pos[3];
  mjc_globalToLocal(local_pos, mat1, pos2, pos1);

  // early return using box-sphere test
  mjtNum r = m->geom_rbound[g2] + margin;
  if ((size[0] < local_pos[0] - r) || (-size[0] > local_pos[0] + r) ||
      (size[1] < local_pos[1] - r) || (-size[1] > local_pos[1] + r) ||
      (size[2] < local_pos[2] - r) || (-size[3] > local_pos[2] + r)) {
    return 0;
  }

  // spheres have an exact isotropic AABB, avoiding CCD setup and 6 support calls
  if (m->geom_type[g2] == mjGEOM_SPHERE) {
    mjtNum sr = m->geom_size[3*g2];
    mjtNum aamm[6] = {
      local_pos[0] - sr - margin, local_pos[1] - sr - margin, local_pos[2] - sr - margin,
      local_pos[0] + sr + margin, local_pos[1] + sr + margin, local_pos[2] + sr + margin
    };
    *zmin_out = aamm[2];
    return hfieldBoundsToSubgrid(m, hid, aamm, rmin, rmax, cmin, cmax);
  }

  // express geom2 in hfield frame and compute tight AABB via 6 support calls
  mjCCDObj obj2;
  mjc_initCCDObj(&obj2, m, d, g2, 0);
  mji_mulMatTMat3(obj2.mat, mat1, mat2);
  mju_copy3(obj2.pos, local_pos);

  // compute AAMM expanded by margin in -/+ x, y, and z directions
  mjtNum aamm[6], res[3], dir[3] = {0, 0, 0};
  for (int i = 0; i < 3; i++) {
    dir[i] = 1;
    obj2.support(res, &obj2, dir);
    aamm[i+3] = res[i] + margin;

    dir[i] = -1;
    obj2.support(res, &obj2, dir);
    aamm[i] = res[i] - margin;

    dir[i] = 0;
  }

  *zmin_out = aamm[2];
  return hfieldBoundsToSubgrid(m, hid, aamm, rmin, rmax, cmin, cmax);
}


// compute overlapping hfield subgrid [rmin, rmax) x [cmin, cmax) and zmin for flex element (f, e);
// return 1 if overlap is non-empty, 0 if disjoint
int mjc_hfieldSubgridElem(const mjModel* m, const mjData* d, int g, int f, int e, mjtNum margin,
                          int* rmin, int* rmax, int* cmin, int* cmax, mjtNum* zmin_out) {
  // hfield data
  int hid = m->geom_dataid[g];
  const mjtNum* pos = d->geom_xpos + 3*g;
  const mjtNum* mat = d->geom_xmat + 9*g;

  // element data
  int dim = m->flex_dim[f];
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + e*(dim + 1);
  const mjtNum* vert = d->flexvert_xpos + 3*m->flex_vertadr[f];
  mjtNum box[2];
  mjtNum radius = (dim == 1 && mj_rodBoxSize(m, f, box)
                       ? mju_max(m->flex_radius[f], mju_norm(box, 2))
                       : m->flex_radius[f]) + margin;

  // compute AABB of element vertices in hfield frame
  mjtNum evert[3], aamm[6] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
  for (int i = 0; i <= dim; i++) {
    mjc_globalToLocal(evert, mat, vert + 3*edata[i], pos);
    aamm[0] = mju_min(aamm[0], evert[0]);
    aamm[1] = mju_min(aamm[1], evert[1]);
    aamm[2] = mju_min(aamm[2], evert[2]);
    aamm[3] = mju_max(aamm[3], evert[0]);
    aamm[4] = mju_max(aamm[4], evert[1]);
    aamm[5] = mju_max(aamm[5], evert[2]);
  }
  aamm[0] -= radius;
  aamm[1] -= radius;
  aamm[2] -= radius;
  aamm[3] += radius;
  aamm[4] += radius;
  aamm[5] += radius;

  // compute zmin and overlapping subgrid
  *zmin_out = aamm[2];
  return hfieldBoundsToSubgrid(m, hid, aamm, rmin, rmax, cmin, cmax);
}


// return 1 if two hfield prisms are identical or in adjacent (3x3) grid cells
static inline int areHFieldPrismsAdjacent(const mjModel* m, int hid, int pa, int pb) {
  if (hid < 0 || pa < 0 || pb < 0) {
    return 0;
  }
  if (pa == pb) {
    return 1;
  }
  int nc = m->hfield_ncol[hid] - 1;
  int ra, ca, ta, rb, cb, tb;
  mjc_hfieldPrismCoords(pa, nc, &ra, &ca, &ta);
  mjc_hfieldPrismCoords(pb, nc, &rb, &cb, &tb);
  int dr = ra - rb, dc = ca - cb;
  return dr >= -1 && dr <= 1 && dc >= -1 && dc <= 1;
}


// return 1 if sub-geoms sub_a and sub_b of geom g are identical or adjacent across a shared feature
int mjc_isAdjacent(const mjModel* m, int g, int sub_a, int sub_b) {
  if (sub_a == sub_b) {
    return 1;
  }
  if (m->geom_type[g] == mjGEOM_HFIELD) {
    return areHFieldPrismsAdjacent(m, m->geom_dataid[g], sub_a, sub_b);
  }
  return 0;
}


// return squared position tolerance (0.1% of the smaller positive bounding radius) for merging
// coincident piece pre-contacts between two objects with bounding radii r1 and r2
mjtNum mjc_dedupeTol2(mjtNum r1, mjtNum r2) {
  mjtNum r = (r1 > 0 && r2 > 0) ? mju_min(r1, r2) : mju_max(r1, r2);
  mjtNum tol = (mjtNum)1e-3 * r;
  return tol * tol;
}


// return 1 if pre-contact b duplicates a: positions coincide within tol2 and normals agree (wider
// ~8 deg cosine tolerance across adjacent pieces, tighter ~0.8 deg otherwise); a keeps the
// canonical winner by (dist, pos, normal) so merging is order-invariant
int mjc_dedupePreContact(mjPreContact* a, const mjPreContact* b, mjtNum tol2, int adjacent) {
  mjtNum diff[3];
  mju_sub3(diff, a->pos, b->pos);
  if (mju_dot3(diff, diff) > tol2) {
    return 0;
  }
  mjtNum cos_tol = adjacent ? 1 - (mjtNum)1e-2 : 1 - (mjtNum)1e-4;
  if (mju_dot3(a->normal, b->normal) <= cos_tol) {
    return 0;
  }
  int cmp = (b->dist != a->dist) ? (b->dist < a->dist ? -1 : 1) : 0;
  for (int i = 0; !cmp && i < 3; i++) {
    if (b->pos[i] != a->pos[i]) {
      cmp = b->pos[i] < a->pos[i] ? -1 : 1;
    }
  }
  for (int i = 0; !cmp && i < 3; i++) {
    if (b->normal[i] != a->normal[i]) {
      cmp = b->normal[i] < a->normal[i] ? -1 : 1;
    }
  }
  if (cmp < 0) {
    *a = *b;
  }
  return 1;
}
