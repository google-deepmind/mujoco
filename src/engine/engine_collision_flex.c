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

#include "engine/engine_collision_flex.h"

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_collision_convex.h"
#include "engine/engine_collision_primitive.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"

// sphere : triangle with radius
static int sphereTriangle(mjPreContact* con, mjtNum margin, const mjtNum* s,
                          mjtNum rs, const mjtNum* t1, const mjtNum* t2,
                          const mjtNum* t3, mjtNum rt) {
  mjtNum rbound = margin + rs + rt;
  mjtNum w[3], X[3], nrm[3];
  mjc_triWeights(w, s, t1, t2, t3);
  for (int k = 0; k < 3; k++) {
    X[k] = w[0] * t1[k] + w[1] * t2[k] + w[2] * t3[k];
  }

  // compute contact normal and distance
  mju_sub3(nrm, X, s);
  mjtNum dst = mju_normalize3(nrm);
  if (dst > rbound) {
    return 0;
  }

  // construct contact
  con[0].dist = dst - rs - rt;
  mju_addScl3(con[0].pos, s, nrm, rs + con[0].dist / 2);
  mju_copy3(con[0].normal, nrm);
  mju_zero3(con[0].tangent);

  return 1;
}


// populate nbr[k] with the opposite vertex of the adjacent triangle across Stencil2D edge k,
// or NULL on a boundary edge; when edge_own and nbr_active are non-NULL, also populate 3-bit
// masks indicating interior edges whose neighbor is active (not filtered by skip_body1 or
// skip_body2) and owned by this triangle (first incident triangle in flex_elem order)
static void triNeighbors(const mjModel* m, const mjtNum* vertxpos, int f, int e,
                         const int* edata, const mjtNum* nbr[3], int skip_body1,
                         int skip_body2, int* edge_own, int* nbr_active) {
  nbr[0] = nbr[1] = nbr[2] = NULL;
  int own = 0, active = 0;
  if (m->flex_elemedge && m->flex_edgeflap && m->flex_elemedgeadr[f] >= 0) {
    const int* eedge = m->flex_elemedge + m->flex_elemedgeadr[f] + 3*e;
    const int* bdata = m->flex_vertbodyid + m->flex_vertadr[f];
    int eadr = m->flex_edgeadr[f];
    for (int k=0; k < 3; k++) {
      const int* flap = m->flex_edgeflap + 2*(eadr + eedge[k]);
      if (flap[0] >= 0 && flap[1] >= 0) {
        int is_first = (flap[0] == edata[k]);
        int vnbr = is_first ? flap[1] : flap[0];
        nbr[k] = vertxpos + 3*vnbr;
        int bv = bdata[vnbr];
        if (bv < 0 || (bv != skip_body1 && bv != skip_body2)) {
          active |= (1 << k);
          if (is_first) {
            own |= (1 << k);
          }
        }
      }
    }
  }
  if (edge_own) {
    *edge_own = own;
  }
  if (nbr_active) {
    *nbr_active = active;
  }
}


// clip convex polygon *cur (nin vertices, max mjBOXBOX_MAXVERT) against dot(nrm, x - pnt) <= 0;
// the result is written to *spare and the buffers are swapped; returns the vertex count
static int clipPlane(int nin, mjtNum (**cur)[3], mjtNum (**spare)[3],
                     const mjtNum nrm[3], const mjtNum pnt[3]) {
  mjtNum (*in)[3] = *cur;
  mjtNum (*out)[3] = *spare;
  mjtNum d[mjBOXBOX_MAXVERT];
  for (int k=0; k < nin; k++) {
    mjtNum dif[3];
    mju_sub3(dif, in[k], pnt);
    d[k] = mju_dot3(nrm, dif);
  }

  int nout = 0;
  for (int k=0; k < nin; k++) {
    int k1 = (k + 1 == nin) ? 0 : k + 1;

    // emit the vertex if inside
    if (d[k] <= 0 && nout < mjBOXBOX_MAXVERT) {
      mju_copy3(out[nout++], in[k]);
    }

    // emit the intersection if the edge strictly crosses the plane
    if (((d[k] < 0 && d[k1] > 0) || (d[k] > 0 && d[k1] < 0)) && nout < mjBOXBOX_MAXVERT) {
      mjtNum dif[3];
      mju_sub3(dif, in[k1], in[k]);
      mju_addScl3(out[nout++], in[k], dif, d[k] / (d[k] - d[k1]));
    }
  }
  *cur = out;
  *spare = in;
  return nout;
}


// box : triangle with radius; nbr[k] is the opposite vertex of the adjacent
// triangle across Stencil2D edge k ((t2, t3), (t3, t1), (t1, t2)), or NULL on a boundary
static int boxTriangle(mjPreContact* con, mjtNum margin, const mjtNum* pos,
                       const mjtNum* mat, const mjtNum* size, const mjtNum* t1,
                       const mjtNum* t2, const mjtNum* t3, mjtNum rt,
                       const mjtNum* const nbr[3]) {
#ifdef mjUSESINGLE
  const mjtNum touch_rel = 1e-6f;
  const mjtNum pareps = 1e-7f;
  const mjtNum sgneps = 1e-5f;
  const mjtNum dupeps = 1e-10f;
#else
  const mjtNum touch_rel = 1e-12;
  const mjtNum pareps = 1e-16;
  const mjtNum sgneps = 1e-9;
  const mjtNum dupeps = 1e-14;
#endif
  const mjtNum edgebias = 1e-6;
  const mjtNum rbound = rt + margin;

  // transform triangle vertices to box-local frame
  const mjtNum* tri[3] = {t1, t2, t3};
  mjtNum v[3][3];
  mjtNum scale = mjMAX(size[0], mjMAX(size[1], size[2]));
  for (int i=0; i < 3; i++) {
    mjtNum diff[3];
    mju_sub3(diff, tri[i], pos);
    mji_mulMatTVec3(v[i], mat, diff);
    for (int j=0; j < 3; j++) {
      mjtNum av = mju_abs(v[i][j]);
      if (av > scale) {
        scale = av;
      }
    }
  }
  mjtNum touch = touch_rel * scale;

  // 13-axis SAT in box-local frame; maxgap tracks true separation over all axes,
  // while best_* tracks the winning regime-2 exit axis (faces, boundary edges, and
  // interior edges that separate the cores)
  // best_kind: 0 = box face, 1 = triangle normal, 2 = box edge x triangle edge
  mjtNum maxgap = -mjMAXVAL;
  mjtNum best_gap = -mjMAXVAL;
  mjtNum best_axis[3] = {-1, 0, 0};
  int best_kind = 0;
  int best_j = 0;
  int best_s = -1;
  int best_imin = 0;
  int best_a = 0;
  int best_k = 0;

  // 6 box face axes (- before + on exact ties)
  for (int j=0; j < 3; j++) {
    for (int si=0; si < 2; si++) {
      mjtNum s = (si == 0) ? -1 : 1;
      int imin = 0;
      mjtNum gmin = s * v[0][j];
      for (int i=1; i < 3; i++) {
        mjtNum val = s * v[i][j];
        if (val < gmin) {
          gmin = val;
          imin = i;
        }
      }
      mjtNum gap = gmin - size[j];
      if (gap > rbound) {
        return 0;
      }
      if (gap > maxgap) {
        maxgap = gap;
      }
      if (gap > best_gap) {
        best_gap = gap;
        best_axis[0] = best_axis[1] = best_axis[2] = 0;
        best_axis[j] = s;
        best_kind = 0;
        best_j = j;
        best_s = (si == 0) ? -1 : 1;
        best_imin = imin;
      }
    }
  }

  // triangle plane normal (+-N) with full 3-vertex projection
  mjtNum e1[3], e2[3], tn[3];
  mju_sub3(e1, v[1], v[0]);
  mju_sub3(e2, v[2], v[0]);
  mji_cross(tn, e1, e2);
  mjtNum tn2 = mju_dot3(tn, tn);
  int valid_tri = (tn2 > pareps * mju_dot3(e1, e1) * mju_dot3(e2, e2));
  int plane_straddles = 0;
  if (valid_tri) {
    mjtNum nh[3];
    mju_scl3(nh, tn, 1 / mju_sqrt(tn2));
    mjtNum rho = size[0]*mju_abs(nh[0]) + size[1]*mju_abs(nh[1]) + size[2]*mju_abs(nh[2]);
    mjtNum p0 = mju_dot3(nh, v[0]);
    mjtNum p1 = mju_dot3(nh, v[1]);
    mjtNum p2 = mju_dot3(nh, v[2]);
    mjtNum pmin = mjMIN(p0, mjMIN(p1, p2));
    mjtNum pmax = mjMAX(p0, mjMAX(p1, p2));
    plane_straddles = (pmin <= rho && pmax >= -rho);
    for (int si=0; si < 2; si++) {
      mjtNum s = (si == 0) ? -1 : 1;
      mjtNum gap = (si == 0) ? (-pmax - rho) : (pmin - rho);
      if (gap > rbound) {
        return 0;
      }
      if (gap > maxgap) {
        maxgap = gap;
      }
      if (gap > best_gap) {
        best_gap = gap;
        mju_scl3(best_axis, nh, s);
        best_kind = 1;
      }
    }
  }
  mjtNum best_face_gap = best_gap;
  mjtNum best_face_axis[3];
  mju_copy3(best_face_axis, best_axis);
  int best_face_kind = best_kind;

  // 9 edge-cross axes: box axis a x Stencil2D triangle edge k
  for (int a=0; a < 3; a++) {
    int b = (a + 1) % 3;
    int c = (a + 2) % 3;
    for (int k=0; k < 3; k++) {
      const mjtNum* te0 = v[(k + 1) % 3];
      const mjtNum* te1 = v[(k + 2) % 3];
      const mjtNum* opp = v[k];
      mjtNum f[3];
      mju_sub3(f, te1, te0);
      mjtNum ax[3] = {0, 0, 0};
      ax[b] = -f[c];
      ax[c] = f[b];
      mjtNum ax2 = ax[b]*ax[b] + ax[c]*ax[c];
      if (ax2 <= pareps * mju_dot3(f, f)) {
        continue;
      }
      mjtNum inv = 1 / mju_sqrt(ax2);
      ax[b] *= inv;
      ax[c] *= inv;
      mjtNum rho = size[b]*mju_abs(ax[b]) + size[c]*mju_abs(ax[c]);
      mjtNum pe0 = mju_dot3(ax, te0);
      mjtNum pe1 = mju_dot3(ax, te1);
      mjtNum peo = mju_dot3(ax, opp);
      mjtNum pmin = mjMIN(peo, mjMIN(pe0, pe1));
      mjtNum pmax = mjMAX(peo, mjMAX(pe0, pe1));
      for (int si=0; si < 2; si++) {
        mjtNum s = (si == 0) ? -1 : 1;
        mjtNum gap = (si == 0) ? (-pmax - rho) : (pmin - rho);
        if (gap > rbound) {
          return 0;
        }
        if (gap > maxgap) {
          maxgap = gap;
        }
        // only edges whose edge (not opposite vertex) is supporting can win regime 2; an
        // interior edge is not an exit, it can only win by separating the cores
        if ((!nbr[k] || gap > 0) && s*(peo - pe0) >= -touch) {
          mjtNum thresh = (best_kind != 2 && best_face_gap < 0)
                              ? best_gap + edgebias * (-best_face_gap)
                              : best_gap;
          if (gap > thresh) {
            best_gap = gap;
            mju_scl3(best_axis, ax, s);
            best_kind = 2;
            best_a = a;
            best_k = k;
          }
        }
      }
    }
  }

  // substitute the best face axis when a winning edge axis is nearly parallel to it
  // (within ~8 degrees) unless the edge is better by 5% of face depth, matching mjraw_BoxBox;
  // the axes are signed exit directions: a face axis pointing the opposite way is no substitute
  if (best_kind == 2 && mju_dot3(best_axis, best_face_axis) > (mjtNum)0.99 &&
      best_gap < best_face_gap + (mjtNum)0.05*mju_abs(best_face_gap) + mjMINVAL) {
    best_kind = best_face_kind;
    best_gap = best_face_gap;
    mju_copy3(best_axis, best_face_axis);
  }

  int cnt = 0;

  // regime 1: core box and core triangle are separated
  if (maxgap > touch) {
    // (a) triangle vertices vs. box: exact clamped Euclidean distance
    for (int i=0; i < 3; i++) {
      if (cnt >= mjMAXCONPAIR) {
        break;
      }
      mjtNum p[3], vec[3];
      for (int j=0; j < 3; j++) {
        p[j] = mjMAX(-size[j], mjMIN(size[j], v[i][j]));
      }
      mju_sub3(vec, v[i], p);
      mjtNum dst = mju_normalize3(vec);
      if (dst <= mjMINVAL || dst > rbound) {
        continue;
      }
      con[cnt].dist = dst - rt;
      mji_mulMatVec3(con[cnt].normal, mat, vec);
      mju_addScl3(con[cnt].pos, tri[i], con[cnt].normal, -(rt + con[cnt].dist/2));
      mju_zero3(con[cnt].tangent);
      cnt++;
    }

    // (b) 8 box corners vs. triangle (in box-local frame)
    for (int i=0; i < 8; i++) {
      if (cnt >= mjMAXCONPAIR) {
        break;
      }
      mjtNum corner[3] = {
        (i & 1) ? size[0] : -size[0],
        (i & 2) ? size[1] : -size[1],
        (i & 4) ? size[2] : -size[2]
      };
      mjtNum w[3], q[3], dif[3];
      mjc_triWeights(w, corner, v[0], v[1], v[2]);
      for (int j=0; j < 3; j++) {
        q[j] = w[0]*v[0][j] + w[1]*v[1][j] + w[2]*v[2][j];
      }
      mju_sub3(dif, q, corner);
      mjtNum dst = mju_normalize3(dif);
      if (dst > rbound) {
        continue;
      }
      con[cnt].dist = dst - rt;
      mji_mulMatVec3(con[cnt].normal, mat, dif);
      mjtNum cloc[3];
      mju_addScl3(cloc, corner, dif, con[cnt].dist/2);
      mji_mulMatVec3(con[cnt].pos, mat, cloc);
      mju_addTo3(con[cnt].pos, pos);
      mju_zero3(con[cnt].tangent);
      cnt++;
    }

    // (c) 9 support box-edge x triangle-edge pairs with normal-cone filtering
    for (int a=0; a < 3; a++) {
      int b = (a + 1) % 3;
      int c = (a + 2) % 3;
      for (int k=0; k < 3; k++) {
        const mjtNum* te0 = v[(k + 1) % 3];
        const mjtNum* te1 = v[(k + 2) % 3];
        mjtNum f[3];
        mju_sub3(f, te1, te0);
        mjtNum ax[3] = {0, 0, 0};
        ax[b] = -f[c];
        ax[c] = f[b];
        mjtNum ax2 = ax[b]*ax[b] + ax[c]*ax[c];
        if (ax2 <= pareps * mju_dot3(f, f)) {
          continue;
        }
        mjtNum inv = 1 / mju_sqrt(ax2);
        ax[b] *= inv;
        ax[c] *= inv;
        mjtNum pe = mju_dot3(ax, te0);
        if (pe < 0) {
          ax[b] = -ax[b];
          ax[c] = -ax[c];
        }

        // select support box edge signs (both signs if component is near zero)
        int sbs[2], scs[2];
        int nsb = 1, nsc = 1;
        if (mju_abs(ax[b]) <= sgneps) {
          sbs[0] = -1; sbs[1] = 1; nsb = 2;
        } else {
          sbs[0] = (ax[b] > 0) ? 1 : -1;
        }
        if (mju_abs(ax[c]) <= sgneps) {
          scs[0] = -1; scs[1] = 1; nsc = 2;
        } else {
          scs[0] = (ax[c] > 0) ? 1 : -1;
        }

        for (int isb=0; isb < nsb; isb++) {
          for (int isc=0; isc < nsc; isc++) {
            if (cnt >= mjMAXCONPAIR) {
              break;
            }
            mjtNum sb = sbs[isb], sc = scs[isc];
            mjtNum be0[3], be1[3];
            be0[a] = -size[a]; be1[a] = size[a];
            be0[b] = sb*size[b]; be1[b] = sb*size[b];
            be0[c] = sc*size[c]; be1[c] = sc*size[c];
            mjtNum w[4];
            int nseg = mjc_segWeights(w, be0, be1, te0, te1);
            if (nseg != 1 || w[0] <= mjMINVAL || w[0] >= 1 - mjMINVAL ||
                w[1] <= mjMINVAL || w[1] >= 1 - mjMINVAL) {
              continue;
            }
            mjtNum p[3], q[3], vec[3];
            for (int j=0; j < 3; j++) {
              p[j] = be0[j] + w[0]*(be1[j] - be0[j]);
              q[j] = te0[j] + w[1]*(te1[j] - te0[j]);
            }
            mju_sub3(vec, q, p);
            // normal-cone check: vec must point outward from the box edge
            if (vec[b]*sb < -touch || vec[c]*sc < -touch) {
              continue;
            }
            mjtNum dst = mju_normalize3(vec);
            if (dst <= mjMINVAL || dst > rbound) {
              continue;
            }
            // skip interior edge pushed from the neighbour triangle's side when straddling plane
            if (nbr[k] && valid_tri && plane_straddles) {
              mjtNum ndiff[3], nloc[3], onbr[3];
              mju_sub3(ndiff, nbr[k], pos);
              mji_mulMatTVec3(nloc, mat, ndiff);
              mju_sub3(onbr, nloc, q);
              if (mju_dot3(vec, onbr) < 0) {
                continue;
              }
            }
            con[cnt].dist = dst - rt;
            mji_mulMatVec3(con[cnt].normal, mat, vec);
            mjtNum cloc[3];
            mju_addScl3(cloc, q, vec, -(rt + con[cnt].dist/2));
            mji_mulMatVec3(con[cnt].pos, mat, cloc);
            mju_addTo3(con[cnt].pos, pos);
            mju_zero3(con[cnt].tangent);
            cnt++;
          }
        }
      }
    }
    return cnt;
  }

  // regime 2: core shapes intersect or touch; emit manifold along best_axis

  // refine the box face depths: only the part of the triangle inside the lateral prism of a face
  // has to clear that face, the rest slides past the box (the SAT vertex projections overestimate
  // the depth); clip against the 4 side planes only, never against the face and its opposite
  mjtNum lat[3][2][mjBOXBOX_MAXVERT][3];
  mjtNum (*latcur[3])[3];
  int nlat[3];

  // exit of the SAT: every refined face is compared with it, not with a face preferred to it
  // earlier, so that the result does not depend on the order of the faces
  const mjtNum sat_gap = best_gap;
  const int sat_kind = best_kind;
  mjtNum sat_axis[3];
  mju_copy3(sat_axis, best_axis);
  for (int j=0; j < 3; j++) {
    int ax0 = (j + 1) % 3;
    int ay0 = (j + 2) % 3;
    mjtNum (*spare)[3] = lat[j][1];
    latcur[j] = lat[j][0];
    for (int i=0; i < 3; i++) {
      mju_copy3(latcur[j][i], v[i]);
    }
    nlat[j] = 3;
    nlat[j] = mjc_clipHalfPlane(nlat[j], &latcur[j], &spare, ax0, 1, size[ax0]);
    nlat[j] = mjc_clipHalfPlane(nlat[j], &latcur[j], &spare, ax0, -1, size[ax0]);
    nlat[j] = mjc_clipHalfPlane(nlat[j], &latcur[j], &spare, ay0, 1, size[ay0]);
    nlat[j] = mjc_clipHalfPlane(nlat[j], &latcur[j], &spare, ay0, -1, size[ay0]);
    if (!nlat[j]) {
      continue;
    }
    for (int si=0; si < 2; si++) {
      mjtNum s = (si == 0) ? -1 : 1;
      mjtNum gmin = s * latcur[j][0][j];
      for (int m=1; m < nlat[j]; m++) {
        mjtNum val = s * latcur[j][m][j];
        if (val < gmin) {
          gmin = val;
        }
      }
      mjtNum gap = gmin - size[j];

      // grazing cores: a prism part clear of its face is not an exit
      if (gap > touch) {
        continue;
      }

      // the shallowest refined face wins if it is shallower than the exit of the SAT; if none
      // is, a refined face is preferred over a nearly parallel winning edge axis, as above
      int prefer = (sat_kind == 2 && s*sat_axis[j] > (mjtNum)0.99 &&
                    sat_gap < gap + (mjtNum)0.05*mju_abs(gap) + mjMINVAL);
      if (gap > mjMAX(best_gap, sat_gap) || (prefer && best_gap <= sat_gap)) {
        best_gap = gap;
        best_axis[0] = best_axis[1] = best_axis[2] = 0;
        best_axis[j] = s;
        best_kind = 0;
        best_j = j;
        best_s = (si == 0) ? -1 : 1;
      }
    }
  }

  mjtNum nrm[3];
  mji_mulMatVec3(nrm, mat, best_axis);

  if (best_kind == 0) {
    // box face axis best_j with sign best_s: vertices of the triangle clipped to the face prism
    int ax0 = (best_j + 1) % 3;
    int ay0 = (best_j + 2) % 3;
    mjtNum (*cur)[3] = latcur[best_j];
    mjtNum accepted[mjBOXBOX_MAXVERT][2];
    int naccept = 0;
    // merge clipped vertices within box-face-scaled dupeps plus coordinate-scaled touch tolerance
    mjtNum dupe2 = dupeps * (size[ax0]*size[ax0] + size[ay0]*size[ay0]) + touch*touch;
    for (int m=0; m < nlat[best_j] && cnt < mjMAXCONPAIR; m++) {
      mjtNum dist = best_s*cur[m][best_j] - size[best_j] - rt;
      if (dist > margin) {
        continue;
      }
      // vertices above each other along the face axis are one contact: keep the deepest
      int idx = cnt;
      for (int q=0; q < naccept; q++) {
        mjtNum dx = cur[m][ax0] - accepted[q][0];
        mjtNum dy = cur[m][ay0] - accepted[q][1];
        if (dx*dx + dy*dy <= dupe2) {
          idx = q;
          break;
        }
      }
      if (idx < cnt) {
        if (dist >= con[idx].dist) {
          continue;
        }
      } else {
        accepted[naccept][0] = cur[m][ax0];
        accepted[naccept][1] = cur[m][ay0];
        naccept++;
        cnt++;
      }

      con[idx].dist = dist;
      mji_mulMatVec3(con[idx].pos, mat, cur[m]);
      mju_addTo3(con[idx].pos, pos);
      mju_addToScl3(con[idx].pos, nrm, -(rt + dist/2));
      mju_copy3(con[idx].normal, nrm);
      mju_zero3(con[idx].tangent);
    }

    // fallback if the triangle misses the face prism: closest vertex found by the SAT
    if (cnt == 0 && best_gap - rt <= margin) {
      mjtNum dist = best_gap - rt;
      con[cnt].dist = dist;
      mju_addScl3(con[cnt].pos, tri[best_imin], nrm, -(rt + dist/2));
      mju_copy3(con[cnt].normal, nrm);
      mju_zero3(con[cnt].tangent);
      cnt++;
    }
  } else if (best_kind == 1) {
    // triangle plane normal axis: emit box corners projecting inside triangle
    mjtNum plane_d = mjMIN(mju_dot3(best_axis, v[0]),
                           mjMIN(mju_dot3(best_axis, v[1]), mju_dot3(best_axis, v[2])));
    mjtNum hmin = mjMAXVAL;
    for (int i=0; i < 8 && cnt < mjMAXCONPAIR; i++) {
      mjtNum corner[3] = {
        (i & 1) ? size[0] : -size[0],
        (i & 2) ? size[1] : -size[1],
        (i & 4) ? size[2] : -size[2]
      };
      mjtNum h = plane_d - mju_dot3(best_axis, corner);
      mjtNum dist = h - rt;
      if (dist > margin) {
        continue;
      }
      mjtNum q_proj[3], w[3], q[3], dif[3];
      mju_addScl3(q_proj, corner, best_axis, h);
      mjc_triWeights(w, q_proj, v[0], v[1], v[2]);
      for (int j=0; j < 3; j++) {
        q[j] = w[0]*v[0][j] + w[1]*v[1][j] + w[2]*v[2][j];
      }
      mju_sub3(dif, q_proj, q);
      if (mju_dot3(dif, dif) <= touch*touch) {
        hmin = mjMIN(hmin, h);
        con[cnt].dist = dist;
        mjtNum cloc[3];
        mju_addScl3(cloc, corner, best_axis, dist/2);
        mji_mulMatVec3(con[cnt].pos, mat, cloc);
        mju_addTo3(con[cnt].pos, pos);
        mju_copy3(con[cnt].normal, nrm);
        mju_zero3(con[cnt].tangent);
        cnt++;
      }
    }

    // the deepest box corner is not under the triangle: a box edge or face crosses the triangle
    // deeper than the corners above; add the deepest box point under the triangle
    if (cnt < mjMAXCONPAIR && (cnt == 0 || hmin > best_gap + touch)) {
      // outward side planes of the prism that the triangle sweeps along the normal
      mjtNum side[3][3];
      for (int k=0; k < 3; k++) {
        mjtNum edge[3], opp[3];
        mju_sub3(edge, v[(k+2)%3], v[(k+1)%3]);
        mju_sub3(opp, v[k], v[(k+1)%3]);
        mji_cross(side[k], edge, best_axis);
        if (mju_dot3(side[k], opp) > 0) {
          mji_cross(side[k], best_axis, edge);
        }
      }

      // the point is on a box face that the normal points out of: clip each of them to the
      // prism, starting with the most aligned one, which keeps a point as deep as on the others
      int fj = (mju_abs(best_axis[1]) > mju_abs(best_axis[0]) + sgneps) ? 1 : 0;
      if (mju_abs(best_axis[2]) > mju_abs(best_axis[fj]) + sgneps) {
        fj = 2;
      }
      mjtNum hdeep = mjMAXVAL;
      mjtNum xdeep[3] = {0, 0, 0};
      int ndeep = 0;
      for (int jj=0; jj < 3; jj++) {
        int j = (fj + jj) % 3;
        if (mju_abs(best_axis[j]) <= sgneps) {
          continue;
        }
        int ja = (j + 1) % 3;
        int jb = (j + 2) % 3;
        mjtNum poly[2][mjBOXBOX_MAXVERT][3];
        mjtNum (*cur)[3] = poly[0];
        mjtNum (*spare)[3] = poly[1];
        for (int i=0; i < 4; i++) {
          cur[i][j] = (best_axis[j] > 0) ? size[j] : -size[j];
          cur[i][ja] = (i == 1 || i == 2) ? size[ja] : -size[ja];
          cur[i][jb] = (i >= 2) ? size[jb] : -size[jb];
        }
        int npoly = 4;
        for (int k=0; k < 3; k++) {
          npoly = clipPlane(npoly, &cur, &spare, side[k], v[(k+1)%3]);
        }

        // deepest vertices of the clipped face, averaged if several are equally deep
        mjtNum hface = mjMAXVAL;
        for (int m=0; m < npoly; m++) {
          hface = mjMIN(hface, plane_d - mju_dot3(best_axis, cur[m]));
        }
        if (hface >= hdeep - touch) {
          continue;
        }
        hdeep = hface;
        ndeep = 0;
        mju_zero3(xdeep);
        for (int m=0; m < npoly; m++) {
          if (plane_d - mju_dot3(best_axis, cur[m]) <= hdeep + touch) {
            mju_addTo3(xdeep, cur[m]);
            ndeep++;
          }
        }
      }

      if (ndeep && hdeep < hmin - touch && hdeep - rt <= margin) {
        mjtNum scl = 1 / (mjtNum)ndeep;
        mjtNum dist = hdeep - rt;
        mjtNum cloc[3];
        mju_scl3(cloc, xdeep, scl);
        mju_addToScl3(cloc, best_axis, dist/2);
        con[cnt].dist = dist;
        mji_mulMatVec3(con[cnt].pos, mat, cloc);
        mju_addTo3(con[cnt].pos, pos);
        mju_copy3(con[cnt].normal, nrm);
        mju_zero3(con[cnt].tangent);
        cnt++;
      } else if (cnt == 0 && best_gap - rt <= margin) {
        // fallback if no box face is under the triangle: point of the triangle closest to the
        // deepest box corner
        mjtNum deep[3] = {
          best_axis[0] >= 0 ? size[0] : -size[0],
          best_axis[1] >= 0 ? size[1] : -size[1],
          best_axis[2] >= 0 ? size[2] : -size[2]
        };
        mjtNum w[3], q_loc[3];
        mjc_triWeights(w, deep, v[0], v[1], v[2]);
        for (int j=0; j < 3; j++) {
          q_loc[j] = w[0]*v[0][j] + w[1]*v[1][j] + w[2]*v[2][j];
        }
        mjtNum dist = best_gap - rt;
        con[cnt].dist = dist;
        mji_mulMatVec3(con[cnt].pos, mat, q_loc);
        mju_addTo3(con[cnt].pos, pos);
        mju_addToScl3(con[cnt].pos, nrm, -(rt + dist/2));
        mju_copy3(con[cnt].normal, nrm);
        mju_zero3(con[cnt].tangent);
        cnt++;
      }
    }
  } else {
    // edge axis: box edge along best_a x triangle edge best_k
    mjtNum dist = best_gap - rt;
    if (dist <= margin) {
      int a = best_a;
      int b = (a + 1) % 3;
      int c = (a + 2) % 3;
      mjtNum sb = (best_axis[b] >= 0) ? 1 : -1;
      mjtNum sc = (best_axis[c] >= 0) ? 1 : -1;
      mjtNum be0[3], be1[3];
      be0[a] = -size[a]; be1[a] = size[a];
      be0[b] = sb*size[b]; be1[b] = sb*size[b];
      be0[c] = sc*size[c]; be1[c] = sc*size[c];
      const mjtNum* te0 = v[(best_k + 1) % 3];
      const mjtNum* te1 = v[(best_k + 2) % 3];
      mjtNum w[4];
      int nseg = mjc_segWeights(w, be0, be1, te0, te1);
      mjtNum ts = (nseg == 2) ? (w[1] + w[3])/2 : w[1];
      mjtNum q_loc[3];
      for (int j=0; j < 3; j++) {
        q_loc[j] = te0[j] + ts*(te1[j] - te0[j]);
      }
      con[cnt].dist = dist;
      mji_mulMatVec3(con[cnt].pos, mat, q_loc);
      mju_addTo3(con[cnt].pos, pos);
      mju_addToScl3(con[cnt].pos, nrm, -(rt + dist/2));
      mju_copy3(con[cnt].normal, nrm);
      mju_zero3(con[cnt].tangent);
      cnt++;
    }
  }

  return cnt;
}


// closest point q to p on the triangle (0, u1, u2)
static inline void triClosest(mjtNum q[3], const mjtNum p[3], const mjtNum u1[3],
                              const mjtNum u2[3]) {
  const mjtNum u0[3] = {0, 0, 0};
  mjtNum w[3];
  mjc_triWeights(w, p, u0, u1, u2);
  for (int j=0; j < 3; j++) {
    q[j] = w[1]*u1[j] + w[2]*u2[j];
  }
}


// set capsule : triangle contact at point p of the capsule axis, given relative to t1
static inline void capsuleContact(mjPreContact* con, mjtNum dist, const mjtNum p[3],
                                  const mjtNum nrm[3], mjtNum radius, const mjtNum t1[3]) {
  con->dist = dist;
  mju_addScl3(con->pos, p, nrm, radius + dist/2);
  mju_addTo3(con->pos, t1);
  mju_copy3(con->normal, nrm);
  mju_zero3(con->tangent);
}


// return 1 if segment (a, b) touches or pierces triangle (c, e, v) within capsuleTriangle's
// relative rounding tolerance (edge_dst is the distance to the shared edge (c, e))
static int segTouchesTri(const mjtNum a[3], const mjtNum b[3], const mjtNum ab[3],
                         const mjtNum c[3], const mjtNum e[3], const mjtNum v[3],
                         mjtNum edge_dst, mjtNum touch_rel, mjtNum pareps) {
  mjtNum u1[3], u2[3], la[3], lb[3];
  mju_sub3(u1, e, c);
  mju_sub3(u2, v, c);
  mju_sub3(la, a, c);
  mju_sub3(lb, b, c);

  mjtNum uu1 = mju_dot3(u1, u1);
  mjtNum uu2 = mju_dot3(u2, u2);
  mjtNum nh[3];
  mji_cross(nh, u1, u2);
  mjtNum n2 = mju_dot3(nh, nh);
  if (n2 <= pareps * uu1 * uu2) {
    return 0;
  }

  mjtNum la2 = mju_dot3(la, la);
  mjtNum lb2 = mju_dot3(lb, lb);
  mjtNum umax = mjMAX(uu1, uu2);
  mjtNum lmax = mjMAX(la2, lb2);
  mjtNum scale2 = mjMAX(umax, lmax);
  mjtNum touch = touch_rel * mju_sqrt(scale2);
  if (edge_dst <= touch) {
    return 1;
  }

  mju_scl3(nh, nh, 1 / mju_sqrt(n2));
  mjtNum d1 = mju_dot3(nh, la);
  mjtNum d2 = mju_dot3(nh, lb);
  if (mjMIN(d1, d2) > touch || mjMAX(d1, d2) < -touch) {
    return 0;
  }

  mjtNum touch2 = touch*touch;

  // interior plane crossing
  if (d1*d2 < 0) {
    mjtNum x[3], qx[3], dx[3];
    mju_addScl3(x, la, ab, d1 / (d1 - d2));
    triClosest(qx, x, u1, u2);
    mju_sub3(dx, x, qx);
    if (mju_dot3(dx, dx) <= touch2) {
      return 1;
    }
  }

  // segment endpoints near the triangle plane
  const mjtNum d[2] = {d1, d2};
  const mjtNum* ends[2] = {la, lb};
  for (int i=0; i < 2; i++) {
    if (mju_abs(d[i]) <= touch) {
      mjtNum q[3], dif[3];
      triClosest(q, ends[i], u1, u2);
      mju_sub3(dif, q, ends[i]);
      if (mju_dot3(dif, dif) <= touch2) {
        return 1;
      }
    }
  }

  // other two neighbor edges against segment (covers opposite vertex v and coplanar crossings)
  const mjtNum u0[3] = {0, 0, 0};
  const mjtNum* ec[2] = {u0, u1};
  for (int i=0; i < 2; i++) {
    mjtNum w[4];
    int n = mjc_segWeights(w, la, lb, ec[i], u2);
    for (int r=0; r < n; r++) {
      mjtNum p[3], q[3], dif[3];
      mju_addScl3(p, la, ab, w[2*r]);
      for (int j=0; j < 3; j++) {
        q[j] = ec[i][j] + w[2*r+1]*(u2[j] - ec[i][j]);
      }
      mju_sub3(dif, q, p);
      if (mju_dot3(dif, dif) <= touch2) {
        return 1;
      }
    }
  }
  return 0;
}


// capsule : triangle with radius; nbr[k] is the opposite vertex of the adjacent
// triangle across Stencil2D edge k ((t2, t3), (t3, t1), (t1, t2)), or NULL on a boundary;
// nbr_active bit k is 1 if that adjacent triangle is active against this geom, and edge_own
// bit k is 1 if this triangle owns that interior edge for regime-1 contact emission
static int capsuleTriangle(mjPreContact* con, mjtNum margin, const mjtNum* pos,
                           const mjtNum* mat, const mjtNum* size,
                           const mjtNum* t1, const mjtNum* t2, const mjtNum* t3,
                           mjtNum rt, const mjtNum* const nbr[3], int edge_own,
                           int nbr_active) {
#ifdef mjUSESINGLE
  const mjtNum touch_rel = 1e-6f;
  const mjtNum pareps = 1e-7f;
#else
  const mjtNum touch_rel = 1e-12;
  const mjtNum pareps = 1e-16;
#endif
  const mjtNum edgebias = 1e-6;

  // work relative to t1 to preserve precision far from the origin
  mjtNum radius = size[0];
  mjtNum len = size[1];
  mjtNum rbound = radius + rt + margin;
  mjtNum axis[3] = {mat[2], mat[5], mat[8]};
  mjtNum rel[3], a[3], b[3], ab[3];
  mju_sub3(rel, pos, t1);
  mju_addScl3(a, rel, axis, -len);
  mju_addScl3(b, rel, axis, len);
  mju_sub3(ab, b, a);

  mjtNum u0[3] = {0, 0, 0}, u1[3], u2[3];
  mju_sub3(u1, t2, t1);
  mju_sub3(u2, t3, t1);
  const mjtNum* vert[3] = {u0, u1, u2};

  // coordinate scale and relative touching tolerance
  mjtNum uu1 = mju_dot3(u1, u1);
  mjtNum uu2 = mju_dot3(u2, u2);
  mjtNum scale2 = mjMAX(mjMAX(uu1, uu2), mjMAX(mju_dot3(a, a), mju_dot3(b, b)));
  mjtNum touch = touch_rel * mju_sqrt(scale2);

  // triangle plane normal and slab early-out
  mjtNum nh[3];
  mji_cross(nh, u1, u2);
  mjtNum n2 = mju_dot3(nh, nh);
  int valid_tri = (n2 > pareps * uu1 * uu2);
  mjtNum d1 = 0, d2 = 0;
  if (valid_tri) {
    mju_scl3(nh, nh, 1 / mju_sqrt(n2));
    d1 = mju_dot3(nh, a);
    d2 = mju_dot3(nh, b);
    if (mjMIN(d1, d2) > rbound || mjMAX(d1, d2) < -rbound) {
      return 0;
    }
  }

  mjtNum ab2 = mju_dot3(ab, ab);
  int is_seg = (ab2 > mjMINVAL);

  // check whether the capsule axis crosses the triangle interior
  int regime2 = 0;
  mjtNum p_touch[3] = {a[0], a[1], a[2]};
  if (valid_tri && is_seg && d1*d2 < 0) {
    mjtNum x[3], qx[3], dx[3];
    mju_addScl3(x, a, ab, d1 / (d1 - d2));
    triClosest(qx, x, u1, u2);
    mju_sub3(dx, x, qx);
    if (mju_dot3(dx, dx) <= touch*touch) {
      regime2 = 1;
      mju_copy3(p_touch, x);
    }
  }

  // regime 1: closest-feature contacts when core shapes are separated; the first feature
  // touching within rounding is the regime 2 witness p_touch (avoid noise normals)
  int cnt = 0;
  if (!regime2) {
    // squared distance beyond which a feature neither touches nor makes contact
    mjtNum range = mjMAX(rbound, touch);
    mjtNum range2 = range*range;

    // capsule endpoints against triangle (a zero-length capsule has a single end cap)
    const mjtNum* ends[2] = {a, b};
    for (int i=0; i < (is_seg ? 2 : 1); i++) {
      mjtNum q[3], dif[3];
      triClosest(q, ends[i], u1, u2);
      mju_sub3(dif, q, ends[i]);
      if (mju_dot3(dif, dif) > range2) {
        continue;
      }
      mjtNum dst = mju_normalize3(dif);
      if (dst <= touch && valid_tri) {
        regime2 = 1;
        mju_copy3(p_touch, ends[i]);
        break;
      }
      if (dst <= rbound && cnt < mjMAXCONPAIR) {
        capsuleContact(con + cnt++, dst - radius - rt, ends[i], dif, radius, t1);
      }
    }

    // triangle vertices and edges against open capsule shaft
    if (is_seg && !regime2) {
      for (int i=0; i < 3; i++) {
        mjtNum vec[3];
        mju_sub3(vec, vert[i], a);
        mjtNum t = mju_dot3(vec, ab) / ab2;
        if (t <= mjMINVAL || t >= 1 - mjMINVAL) {
          continue;
        }
        mjtNum closest[3];
        mju_addScl3(closest, a, ab, t);
        mju_sub3(vec, vert[i], closest);
        if (mju_dot3(vec, vec) > range2) {
          continue;
        }
        mjtNum dst = mju_normalize3(vec);
        if (dst <= touch && valid_tri) {
          regime2 = 1;
          mju_copy3(p_touch, closest);
          break;
        }
        if (dst > rbound || cnt >= mjMAXCONPAIR) {
          continue;
        }
        con[cnt].dist = dst - radius - rt;
        mju_copy3(con[cnt].normal, vec);
        mju_zero3(con[cnt].tangent);
        mju_add3(con[cnt].pos, closest, vert[i]);
        mju_addToScl3(con[cnt].pos, vec, radius - rt);
        mju_scl3(con[cnt].pos, con[cnt].pos, 0.5);
        mju_addTo3(con[cnt].pos, t1);
        cnt++;
      }

      // Stencil2D edge k connects vert[(k+1)%3] and vert[(k+2)%3], opposite vert[k]
      for (int k=0; k < 3 && !regime2; k++) {
        const mjtNum* c = vert[(k+1) % 3];
        const mjtNum* e = vert[(k+2) % 3];
        mjtNum w[4];
        int n = mjc_segWeights(w, a, b, c, e);
        if (n != 1 || w[0] <= mjMINVAL || w[0] >= 1 - mjMINVAL ||
            w[1] <= mjMINVAL || w[1] >= 1 - mjMINVAL) {
          continue;
        }
        mjtNum p[3], q[3], dif[3];
        mju_addScl3(p, a, ab, w[0]);
        for (int j=0; j < 3; j++) {
          q[j] = c[j] + w[1]*(e[j] - c[j]);
        }
        mju_sub3(dif, q, p);
        if (mju_dot3(dif, dif) > range2) {
          continue;
        }
        mjtNum dst = mju_normalize3(dif);

        // touching edge has no reliable direction and must reach regime 2 on both triangles
        if (dst <= touch && valid_tri) {
          regime2 = 1;
          mju_copy3(p_touch, p);
          break;
        }
        if (dst > rbound || cnt >= mjMAXCONPAIR) {
          continue;
        }

        // emit each active interior edge at most once: skip on the non-owner triangle, and on
        // the owner skip if the capsule axis crosses or touches the neighbor triangle so piercing
        // near an interior edge yields only the neighbor's normal exit regardless of triangle order
        if (nbr[k] && (nbr_active & (1 << k))) {
          if (!(edge_own & (1 << k))) {
            continue;
          }
          mjtNum vnbr[3];
          mju_sub3(vnbr, nbr[k], t1);
          if (segTouchesTri(a, b, ab, c, e, vnbr, dst, touch_rel, pareps)) {
            continue;
          }
        }
        con[cnt].dist = dst - radius - rt;
        mju_copy3(con[cnt].normal, dif);
        mju_zero3(con[cnt].tangent);
        mju_add3(con[cnt].pos, p, q);
        mju_addToScl3(con[cnt].pos, dif, radius - rt);
        mju_scl3(con[cnt].pos, con[cnt].pos, 0.5);
        mju_addTo3(con[cnt].pos, t1);
        cnt++;
      }
    }

    // contacts of separated features are discarded when the core shapes touch
    if (!regime2) {
      return cnt;
    }
    cnt = 0;
  }

  // regime 2: minimum translation over the triangle normal and boundary edge axes
  // +nh translates the triangle in +nh (past max(d1, d2)); -nh past min(d1, d2)
  mjtNum depth_pos = mjMAX(d1, d2);
  mjtNum depth_neg = -mjMIN(d1, d2);
  mjtNum best_depth;
  mjtNum nrm[3];
  int near_end;  // 0 for a, 1 for b
  if (depth_neg <= depth_pos) {
    best_depth = depth_neg;
    mju_scl3(nrm, nh, -1);
    near_end = (d1 <= d2) ? 0 : 1;
  } else {
    best_depth = depth_pos;
    mju_copy3(nrm, nh);
    near_end = (d1 >= d2) ? 0 : 1;
  }

  // boundary edge axes: ab x edge_k (only boundary edges are valid exits of a cloth mesh)
  // an edge axis must beat the triangle normal by a bias, since the normal exit keeps both end
  // caps; an edge axis nearly parallel to the normal (within ~8 degrees) must be better by 5% of
  // the normal depth, matching mjraw_BoxBox
  int win_edge = -1;
  mjtNum face_depth = best_depth;
  if (is_seg) {
    for (int k=0; k < 3; k++) {
      if (nbr[k]) {
        continue;
      }
      const mjtNum* c = vert[(k+1) % 3];
      const mjtNum* e = vert[(k+2) % 3];
      const mjtNum* opp = vert[k];
      mjtNum ed[3], ax[3];
      mju_sub3(ed, e, c);
      mji_cross(ax, ab, ed);
      mjtNum ax2 = mju_dot3(ax, ax);
      if (ax2 <= pareps * ab2 * mju_dot3(ed, ed)) {
        continue;
      }
      mju_scl3(ax, ax, 1 / mju_sqrt(ax2));
      mjtNum oc[3];
      mju_sub3(oc, opp, c);
      if (mju_dot3(ax, oc) < 0) {
        mju_scl3(ax, ax, -1);
      }
      mjtNum s_max = mjMAX(mju_dot3(ax, a), mju_dot3(ax, b));
      mjtNum t_min = mjMIN(mju_dot3(ax, u0), mjMIN(mju_dot3(ax, u1), mju_dot3(ax, u2)));
      mjtNum dk = s_max - t_min;
      mjtNum bias = (mju_abs(mju_dot3(ax, nh)) > (mjtNum)0.99) ? (mjtNum)0.05 : edgebias;
      if (dk < face_depth - mjMAX(bias*mju_abs(face_depth), touch) && dk < best_depth) {
        best_depth = dk;
        mju_copy3(nrm, ax);
        win_edge = k;
      }
    }
  }

  // coplanar regime-2 exit along +-N: emit end caps that project onto the triangle, or p_touch
  // if neither does
  mjtNum dist = -best_depth - radius - rt;
  if (win_edge < 0 && mju_abs(d1 - d2) <= touch) {
    if (dist <= margin) {
      const mjtNum* ends[2] = {a, b};
      int nend = 0;
      for (int i=0; i < (is_seg ? 2 : 1); i++) {
        mjtNum q[3], dif[3];
        triClosest(q, ends[i], u1, u2);
        mju_sub3(dif, q, ends[i]);
        mju_addToScl3(dif, nh, -mju_dot3(dif, nh));
        if (mju_dot3(dif, dif) <= touch*touch && cnt < mjMAXCONPAIR) {
          capsuleContact(con + cnt++, dist, ends[i], nrm, radius, t1);
          nend++;
        }
      }
      if (nend == 0 && cnt < mjMAXCONPAIR) {
        capsuleContact(con + cnt++, dist, p_touch, nrm, radius, t1);
      }
    }
    return cnt;
  }

  // compute regime-2 witness on capsule axis
  mjtNum p[3];
  if (win_edge >= 0) {
    const mjtNum* c = vert[(win_edge+1) % 3];
    const mjtNum* e = vert[(win_edge+2) % 3];
    mjtNum w[4];
    int n = mjc_segWeights(w, a, b, c, e);
    mjtNum s = (n == 2) ? (w[0] + w[2])/2 : w[0];
    mju_addScl3(p, a, ab, s);
  } else {
    mju_copy3(p, near_end == 0 ? a : b);
  }

  if (dist <= margin && cnt < mjMAXCONPAIR) {
    capsuleContact(con + cnt++, dist, p, nrm, radius, t1);
  }

  // when exiting along +-N, keep the other end cap if it lies on the valid side
  if (win_edge < 0 && is_seg && cnt < mjMAXCONPAIR) {
    const mjtNum* other = (near_end == 0) ? b : a;
    mjtNum q[3], dif[3];
    triClosest(q, other, u1, u2);
    mju_sub3(dif, q, other);
    mjtNum dst = mju_normalize3(dif);

    // an end cap touching the triangle has no reliable direction: use the exit normal
    if (dst <= touch) {
      mju_copy3(dif, nrm);
    }
    if (dst <= rbound && mju_dot3(dif, nrm) > 0) {
      capsuleContact(con + cnt++, dst - radius - rt, other, dif, radius, t1);
    }
  }

  return cnt;
}


// outward unit normals nrm and offsets off of the faces of tetrahedron v, such that
// dot(nrm[i], p) - off[i] is the signed distance from p to face i (opposite vertex i);
// return 0 if the tetrahedron is (nearly) flat
static int tetFaces(mjtNum nrm[4][3], mjtNum off[4], const mjtNum* v[4]) {
  // volume relative to the edge lengths at v[0], below which the face orientations are
  // ill-conditioned in single precision; both sides scale as length^3, which does not
  // underflow for small elements
  const mjtNum flat = 1e-6;
  mjtNum e1[3], e2[3], e3[3], e12[3];
  mju_sub3(e1, v[1], v[0]);
  mju_sub3(e2, v[2], v[0]);
  mju_sub3(e3, v[3], v[0]);
  mji_cross(e12, e1, e2);
  mjtNum vol6 = mju_dot3(e12, e3);
  if (mju_abs(vol6) <= flat * mju_norm3(e1) * mju_norm3(e2) * mju_norm3(e3)) {
    return 0;
  }

  for (int i=0; i < 4; i++) {
    const mjtNum* a = v[(i+1) % 4];
    mjtNum ab[3], ac[3], ai[3];
    mju_sub3(ab, v[(i+2) % 4], a);
    mju_sub3(ac, v[(i+3) % 4], a);
    mju_sub3(ai, v[i], a);
    mji_cross(nrm[i], ab, ac);
    mju_normalize3(nrm[i]);
    if (mju_dot3(nrm[i], ai) > 0) {
      mju_scl3(nrm[i], nrm[i], -1);
    }
    off[i] = mju_dot3(nrm[i], a);
  }
  return 1;
}


// closest points p on segment AB and q on triangle t, assuming AB does not cross t; return the
// squared distance, and in feature the feature of t containing q whose normal is exact:
// 1 for the interior of t, 2 + i for the interior of edge t[i] t[i+1] with q - p along the
// cross product of AB and the edge, 0 otherwise
static mjtNum segTriangle(mjtNum p[3], mjtNum q[3], int* feature, const mjtNum a[3],
                          const mjtNum b[3], const mjtNum* t[3]) {
  mjtNum best = mjMAXVAL, ab[3], x[3], y[3], dif[3], w[4];
  mju_sub3(ab, b, a);
  *feature = 0;

  // segment endpoints : triangle, a single point for a sphere
  int point = (ab[0] == 0 && ab[1] == 0 && ab[2] == 0);
  const mjtNum* end[2] = {a, b};
  for (int i=0; i < 2 - point; i++) {
    mjc_triWeights(w, end[i], t[0], t[1], t[2]);
    for (int k=0; k < 3; k++) {
      y[k] = w[0]*t[0][k] + w[1]*t[1][k] + w[2]*t[2][k];
    }
    mju_sub3(dif, y, end[i]);
    mjtNum dist2 = mju_dot3(dif, dif);
    if (dist2 < best) {
      best = dist2;
      mju_copy3(p, end[i]);
      mju_copy3(q, y);
      *feature = (w[0] > 0 && w[1] > 0 && w[2] > 0);
    }
  }

  // segment : triangle edges, which the triangle query covers for a point
  if (point) {
    return best;
  }
  for (int i=0; i < 3; i++) {
    const mjtNum* c = t[i];
    const mjtNum* e = t[(i+1) % 3];
    int n = mjc_segWeights(w, a, b, c, e);
    for (int j=0; j < n; j++) {
      mju_addScl3(x, a, ab, w[2*j]);
      for (int k=0; k < 3; k++) {
        y[k] = c[k] + w[2*j+1]*(e[k] - c[k]);
      }
      mju_sub3(dif, y, x);
      mjtNum dist2 = mju_dot3(dif, dif);
      if (dist2 < best) {
        best = dist2;
        mju_copy3(p, x);
        mju_copy3(q, y);
        int interior = n == 1 && w[0] > 0 && w[0] < 1 && w[1] > 0 && w[1] < 1;
        *feature = interior ? 2 + i : 0;
      }
    }
  }

  return best;
}


// edges of a tetrahedron, as pairs of vertex indices
static const int tetEdge[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};


// minimum translation of segment AB out of tetrahedron v over the separating axes, which are
// the face normals and the cross products of AB with the edges, given the signed distances sa
// and sb of A and B to the faces; return the depth (negative if separated, then the axis is the
// one of maximum separation), set nrm to the axis from the segment to the tetrahedron, and edge
// to the edge of a cross product axis or -1 for a face normal
static mjtNum tetSepAxis(mjtNum nrm[3], int* edge, const mjtNum a[3], const mjtNum b[3],
                         const mjtNum* v[4], mjtNum fnrm[4][3], const mjtNum sa[4],
                         const mjtNum sb[4]) {
  mjtNum depth = mjMAXVAL, ab[3];
  mju_sub3(ab, b, a);
  *edge = -1;

  // face normals, translating out through face i
  for (int i=0; i < 4; i++) {
    mjtNum depth_i = -mjMIN(sa[i], sb[i]);
    if (depth_i < depth) {
      depth = depth_i;
      mju_scl3(nrm, fnrm[i], -1);
    }
  }

  // segment x edges, skipping (near) parallel pairs which are covered by the face normals
  for (int k=0; k < 6; k++) {
    mjtNum e[3], axis[3];
    mju_sub3(e, v[tetEdge[k][1]], v[tetEdge[k][0]]);
    mji_cross(axis, ab, e);
    mjtNum norm2 = mju_dot3(axis, axis);
    if (norm2 <= mjMINVAL * mju_dot3(ab, ab) * mju_dot3(e, e)) {
      continue;
    }
    mju_scl3(axis, axis, 1 / mju_sqrt(norm2));

    // overlap of the segment and tetrahedron projections, translating along +axis or -axis
    mjtNum proja = mju_dot3(axis, a), projb = mju_dot3(axis, b);
    mjtNum smin = mjMIN(proja, projb), smax = mjMAX(proja, projb);
    mjtNum tmin = mjMAXVAL, tmax = -mjMAXVAL;
    for (int i=0; i < 4; i++) {
      mjtNum proj = mju_dot3(axis, v[i]);
      tmin = mjMIN(tmin, proj);
      tmax = mjMAX(tmax, proj);
    }
    if (tmax - smin < depth) {
      depth = tmax - smin;
      mju_scl3(nrm, axis, -1);
      *edge = k;
    }
    if (smax - tmin < depth) {
      depth = smax - tmin;
      mju_copy3(nrm, axis);
      *edge = k;
    }
  }

  return depth;
}


// capsule (segment pa pb with radius r, a sphere if pa = pb) : tetrahedron vert with radius rt,
// the analytic counterpart of mjc_ConvexElem; return the number of contacts (0 or 1), or -1
// if the tetrahedron is degenerate
static int capsuleTetrahedron(mjPreContact* con, mjtNum margin, const mjtNum pa[3],
                              const mjtNum pb[3], mjtNum r, const mjtNum* vert[4], mjtNum rt) {
  // distance relative to the coordinates, below which the direction between the closest points
  // is rounding noise
#ifdef mjUSESINGLE
  const mjtNum touch = 1e-6f;
#else
  const mjtNum touch = 1e-12;
#endif

  // work relative to the first vertex, limiting rounding at large coordinates
  mjtNum vloc[4][3], a[3], b[3];
  const mjtNum* v[4] = {vloc[0], vloc[1], vloc[2], vloc[3]};
  for (int i=0; i < 4; i++) {
    mju_sub3(vloc[i], vert[i], vert[0]);
  }
  mju_sub3(a, pa, vert[0]);
  mju_sub3(b, pb, vert[0]);

  mjtNum fnrm[4][3], foff[4];
  if (!tetFaces(fnrm, foff, v)) {
    return -1;
  }

  // signed distances of A and B to the faces, clip AB to the tetrahedron
  mjtNum sa[4], sb[4], t0 = 0, t1 = 1;
  for (int i=0; i < 4; i++) {
    sa[i] = mju_dot3(fnrm[i], a) - foff[i];
    sb[i] = mju_dot3(fnrm[i], b) - foff[i];
    if (sa[i] > 0 && sb[i] > 0) {
      t0 = 1, t1 = 0;
    } else if (sa[i] > 0) {
      t0 = mjMAX(t0, sa[i] / (sa[i] - sb[i]));
    } else if (sb[i] > 0) {
      t1 = mjMIN(t1, sa[i] / (sa[i] - sb[i]));
    }
  }

  // signed distance between segment and tetrahedron, normal from capsule to tetrahedron,
  // deepest (or closest) point p on segment
  mjtNum dist, nrm[3] = {0, 0, 0}, p[3] = {a[0], a[1], a[2]}, ab[3];
  mju_sub3(ab, b, a);

  // separated: closest points between segment and tetrahedron faces, skipping the faces with
  // the segment on their inner side, since the closest point on the tetrahedron lies on a face
  // with p on its outer side (at least one, as the segment is outside)
  if (t0 > t1) {
    mjtNum dist2 = mjMAXVAL, q[3] = {0, 0, 0};
    int face = 0, feature = 0;
    for (int i=0; i < 4; i++) {
      if (sa[i] <= 0 && sb[i] <= 0) {
        continue;
      }
      const mjtNum* t[3] = {v[(i+1) % 4], v[(i+2) % 4], v[(i+3) % 4]};
      mjtNum pi[3], qi[3];
      int fi;
      mjtNum di2 = segTriangle(pi, qi, &fi, a, b, t);
      if (di2 < dist2) {
        dist2 = di2;
        face = i;
        feature = fi;
        mju_copy3(p, pi);
        mju_copy3(q, qi);
      }
    }
    dist = mju_sqrt(dist2);

    // q inside the face: face normal
    if (feature == 1) {
      mju_scl3(nrm, fnrm[face], -1);
    }

    // q inside an edge and p inside the segment: cross product, toward the centroid
    else if (feature > 1) {
      int j = feature - 2;
      const mjtNum* c = v[(face + 1 + j) % 4];
      const mjtNum* e = v[(face + 1 + (j+1) % 3) % 4];
      mjtNum ce[3], cen[3];
      mju_sub3(ce, e, c);
      mji_cross(nrm, ab, ce);
      mju_normalize3(nrm);
      for (int k=0; k < 3; k++) {
        cen[k] = (v[0][k] + v[1][k] + v[2][k] + v[3][k])/4 - q[k];
      }
      if (mju_dot3(nrm, cen) < 0) {
        mju_scl3(nrm, nrm, -1);
      }
    }

    // vertex or edge end: direction between the closest points, or the separating axis of
    // maximum separation if they are within rounding of each other
    else {
      mjtNum scale2 = mjMAX(mjMAX(mju_dot3(v[1], v[1]), mju_dot3(v[2], v[2])),
                            mjMAX(mju_dot3(v[3], v[3]), mjMAX(mju_dot3(a, a), mju_dot3(b, b))));
      if (dist2 > touch*touch * scale2) {
        mju_sub3(nrm, q, p);
        mju_scl3(nrm, nrm, 1 / dist);
      } else {
        int edge;
        tetSepAxis(nrm, &edge, a, b, v, fnrm, sa, sb);
      }
    }
  }

  // intersecting: minimum translation over the separating axes
  else {
    int edge;
    dist = -tetSepAxis(nrm, &edge, a, b, v, fnrm, sa, sb);

    // edge axis: closest point on segment to the edge
    if (edge >= 0) {
      mjtNum w[4];
      int n = mjc_segWeights(w, a, b, v[tetEdge[edge][0]], v[tetEdge[edge][1]]);
      mju_addScl3(p, a, ab, n == 2 ? (w[0] + w[2])/2 : w[0]);
    }

    // face axis: deepest endpoint, or the middle of the clipped segment if parallel
    else {
      mjtNum da = mju_dot3(nrm, a), db = mju_dot3(nrm, b);
      if (da > db) {
        mju_copy3(p, a);
      } else if (db > da) {
        mju_copy3(p, b);
      } else {
        mju_addScl3(p, a, ab, (t0 + t1)/2);
      }
    }
  }

  // construct contact
  con[0].dist = dist - r - rt;
  if (con[0].dist >= margin) {
    return 0;
  }
  mju_addScl3(con[0].pos, p, nrm, r + con[0].dist/2);
  mju_addTo3(con[0].pos, vert[0]);
  mju_copy3(con[0].normal, nrm);
  mju_zero3(con[0].tangent);
  return 1;
}


// clip a 2D polygon (in box-face axes a, b) to [-sa, sa] x [-sb, sb] and return centroid
static int clipPolyRect2D(mjtNum out[2], mjtNum poly_in[][2], int n_in,
                          mjtNum sa, mjtNum sb) {
  mjtNum buf[2][8][2];
  int n = n_in;
  for (int i = 0; i < n; i++) {
    buf[0][i][0] = poly_in[i][0];
    buf[0][i][1] = poly_in[i][1];
  }
  int cur = 0;
  const mjtNum lim[2] = {sa, sb};
  for (int ax = 0; ax < 2 && n > 0; ax++) {
    for (int s = -1; s <= 1 && n > 0; s += 2) {
      int nxt = 1 - cur;
      int m = 0;
      for (int i = 0; i < n && m < 8; i++) {
        int j = (i + 1) % n;
        mjtNum d0 = s * buf[cur][i][ax] - lim[ax];
        mjtNum d1 = s * buf[cur][j][ax] - lim[ax];
        if (d0 <= 0) {
          buf[nxt][m][0] = buf[cur][i][0];
          buf[nxt][m][1] = buf[cur][i][1];
          m++;
        }
        if ((d0 < 0 && d1 > 0) || (d0 > 0 && d1 < 0)) {
          mjtNum t = d0 / (d0 - d1);
          if (m < 8) {
            buf[nxt][m][0] = buf[cur][i][0] + t * (buf[cur][j][0] - buf[cur][i][0]);
            buf[nxt][m][1] = buf[cur][i][1] + t * (buf[cur][j][1] - buf[cur][i][1]);
            m++;
          }
        }
      }
      cur = nxt;
      n = m;
    }
  }
  if (n <= 0) {
    return 0;
  }
  out[0] = out[1] = 0;
  for (int i = 0; i < n; i++) {
    out[0] += buf[cur][i][0];
    out[1] += buf[cur][i][1];
  }
  out[0] /= n;
  out[1] /= n;
  return 1;
}


// box (center pos, rotation mat, half-extents size) : tetrahedron vert with radius rt,
// exact analytic counterpart of mjc_SubConvexElem; return 0 or 1, or -1 if degenerate
static mjNOINLINE int boxTetrahedron(mjPreContact* con, mjtNum margin, const mjtNum pos[3],
                                     const mjtNum mat[9], const mjtNum size[3],
                                     const mjtNum* vert[4], mjtNum rt) {
#ifdef mjUSESINGLE
  const mjtNum touch_rel = 1e-6f;
  const mjtNum pareps = 1e-7f;
#else
  const mjtNum touch_rel = 1e-12;
  const mjtNum pareps = 1e-16;
#endif
  const mjtNum edgebias = 1e-6;
  mjtNum pad = margin + rt;

  // transform tetrahedron vertices to box-local frame (limits rounding at large coordinates)
  mjtNum vloc[4][3];
  const mjtNum* v[4] = {vloc[0], vloc[1], vloc[2], vloc[3]};
  for (int i = 0; i < 4; i++) {
    mjtNum dp[3];
    mju_sub3(dp, vert[i], pos);
    mji_mulMatTVec3(vloc[i], mat, dp);
  }

  // 1. box face axes: quick slab reject and initial SAT best axis
  mjtNum best_gap = -mjMAXVAL;
  mjtNum best_nrm[3] = {0, 0, 0};
  int best_kind = 0;
  int best_vi = 0;
  int best_fi = 0;
  int best_j = 0, best_k = 0;
  mjtNum tmin_ax[3], tmax_ax[3];
  for (int j = 0; j < 3; j++) {
    int imin = 0, imax = 0;
    mjtNum vmin = vloc[0][j], vmax = vloc[0][j];
    for (int i = 1; i < 4; i++) {
      if (vloc[i][j] < vmin) { vmin = vloc[i][j]; imin = i; }
      if (vloc[i][j] > vmax) { vmax = vloc[i][j]; imax = i; }
    }
    tmin_ax[j] = vmin;
    tmax_ax[j] = vmax;
    mjtNum gpos = vmin - size[j];
    mjtNum gneg = -vmax - size[j];
    if (gpos >= pad || gneg >= pad) {
      return 0;
    }
    if (gpos > best_gap) {
      best_gap = gpos;
      best_nrm[0] = best_nrm[1] = best_nrm[2] = 0;
      best_nrm[j] = 1;
      best_kind = 0;
      best_j = j;
      best_vi = imin;
    }
    if (gneg > best_gap) {
      best_gap = gneg;
      best_nrm[0] = best_nrm[1] = best_nrm[2] = 0;
      best_nrm[j] = -1;
      best_kind = 0;
      best_j = j;
      best_vi = imax;
    }
  }

  mjtNum scale2 = size[0]*size[0] + size[1]*size[1] + size[2]*size[2];
  for (int i = 0; i < 4; i++) {
    scale2 = mjMAX(scale2, mju_dot3(vloc[i], vloc[i]));
  }
  mjtNum touch = touch_rel * mju_sqrt(scale2);

  // 2. separated KKT vertex certificate: if closest tet vertex v[bi] to box has
  //    (v[bi] - proj_box(v[bi])) supporting the whole tet, it is the exact global closest pair
  int vert_bi = -1;
  mjtNum vert_bd2 = mjMAXVAL;
  mjtNum vert_bp[3] = {0, 0, 0};
  mjtNum vd2[4];
  int any_inside = 0;
  for (int i = 0; i < 4; i++) {
    mjtNum p[3] = {
      mju_clip(vloc[i][0], -size[0], size[0]),
      mju_clip(vloc[i][1], -size[1], size[1]),
      mju_clip(vloc[i][2], -size[2], size[2]),
    };
    mjtNum d0 = vloc[i][0] - p[0];
    mjtNum d1 = vloc[i][1] - p[1];
    mjtNum d2 = vloc[i][2] - p[2];
    mjtNum dist2 = d0*d0 + d1*d1 + d2*d2;
    vd2[i] = dist2;
    if (dist2 <= touch*touch) {
      any_inside = 1;
    }
    if (dist2 < vert_bd2) {
      vert_bd2 = dist2;
      vert_bi = i;
      vert_bp[0] = p[0]; vert_bp[1] = p[1]; vert_bp[2] = p[2];
    }
  }
  if (!any_inside && vert_bi >= 0) {
    mjtNum dif[3] = {
      vloc[vert_bi][0] - vert_bp[0],
      vloc[vert_bi][1] - vert_bp[1],
      vloc[vert_bi][2] - vert_bp[2],
    };
    mjtNum d = mju_sqrt(vert_bd2);
    mjtNum eps = touch * d;
    int kkt = 1;
    for (int i = 0; i < 4; i++) {
      if (i == vert_bi) continue;
      mjtNum dv[3];
      mju_sub3(dv, vloc[i], vloc[vert_bi]);
      if (mju_dot3(dv, dif) < -eps) {
        kkt = 0;
        break;
      }
    }
    if (kkt) {
      mjtNum dist = d - rt;
      if (dist >= margin) {
        return 0;
      }
      mjtNum nloc[3] = {dif[0] / d, dif[1] / d, dif[2] / d};
      // average tied supporting vertices on parallel faces for symmetric contact placement
      mjtNum pavg[3] = {vert_bp[0], vert_bp[1], vert_bp[2]};
      mjtNum tie_d2 = touch * (2*d + touch);
      int ntie = 1;
      for (int i = 0; i < 4; i++) {
        if (i == vert_bi || vd2[i] - vert_bd2 > tie_d2) {
          continue;
        }
        mjtNum pi[3] = {
          mju_clip(vloc[i][0], -size[0], size[0]),
          mju_clip(vloc[i][1], -size[1], size[1]),
          mju_clip(vloc[i][2], -size[2], size[2]),
        };
        mju_addTo3(pavg, pi);
        ntie++;
      }
      if (ntie > 1) {
        mju_scl3(pavg, pavg, 1 / (mjtNum)ntie);
      }
      mjtNum ploc[3];
      mju_addScl3(ploc, pavg, nloc, dist / 2);
      con[0].dist = dist;
      mji_mulMatVec3(con[0].normal, mat, nloc);
      mji_mulMatVec3(con[0].pos, mat, ploc);
      mju_addTo3(con[0].pos, pos);
      mju_zero3(con[0].tangent);
      return 1;
    }
  }

  // 3. full exact SAT: 4 tet face normals
  mjtNum fnrm[4][3], foff[4], rbox[4];
  if (!tetFaces(fnrm, foff, v)) {
    return -1;
  }
  for (int i = 0; i < 4; i++) {
    rbox[i] = mju_abs(fnrm[i][0])*size[0] +
              mju_abs(fnrm[i][1])*size[1] +
              mju_abs(fnrm[i][2])*size[2];
    mjtNum gap = -foff[i] - rbox[i];
    if (gap >= pad) {
      return 0;
    }
    if (gap > best_gap) {
      best_gap = gap;
      mju_scl3(best_nrm, fnrm[i], -1);
      best_kind = 1;
      best_fi = i;
    }
  }

  // save best face gap (6 box faces + 4 tet faces) for edgebias tie-breaking
  mjtNum best_face_gap = best_gap;

  // 4. full exact SAT: 18 box-axis x tet-edge axes
  for (int k = 0; k < 6; k++) {
    const mjtNum* va = vloc[tetEdge[k][0]];
    const mjtNum* vb = vloc[tetEdge[k][1]];
    mjtNum e[3] = {vb[0] - va[0], vb[1] - va[1], vb[2] - va[2]};
    mjtNum e2 = mju_dot3(e, e);
    for (int j = 0; j < 3; j++) {
      int a = (j + 1) % 3;
      int b = (j + 2) % 3;
      mjtNum axa = -e[b];
      mjtNum axb = e[a];
      mjtNum n2 = axa*axa + axb*axb;
      if (n2 <= pareps * e2) {
        continue;
      }
      mjtNum rb_raw = mju_abs(axa)*size[a] + mju_abs(axb)*size[b];
      mjtNum tmin = axa*vloc[0][a] + axb*vloc[0][b];
      mjtNum tmax = tmin;
      for (int i = 1; i < 4; i++) {
        mjtNum proj = axa*vloc[i][a] + axb*vloc[i][b];
        if (proj < tmin) tmin = proj;
        if (proj > tmax) tmax = proj;
      }
      mjtNum gpos_raw = tmin - rb_raw;
      mjtNum gneg_raw = -tmax - rb_raw;
      mjtNum gmax_raw = mjMAX(gpos_raw, gneg_raw);
      mjtNum thresh = (best_kind != 2 && best_face_gap < 0)
                          ? best_gap + edgebias * (-best_face_gap)
                          : best_gap;
      mjtNum check = mjMIN(thresh, pad);
      if (check > 0) {
        if (gmax_raw <= 0 || gmax_raw * gmax_raw < check * check * n2) {
          continue;
        }
      } else if (gmax_raw < 0 && gmax_raw * gmax_raw > check * check * n2) {
        continue;
      }
      mjtNum inv = 1 / mju_sqrt(n2);
      mjtNum gpos = gpos_raw * inv;
      mjtNum gneg = gneg_raw * inv;
      if (gpos >= pad || gneg >= pad) {
        return 0;
      }
      if (gpos > thresh) {
        best_gap = gpos;
        best_nrm[j] = 0; best_nrm[a] = axa * inv; best_nrm[b] = axb * inv;
        best_kind = 2;
        best_j = j;
        best_k = k;
        thresh = best_gap;
      }
      if (gneg > thresh) {
        best_gap = gneg;
        best_nrm[j] = 0; best_nrm[a] = -axa * inv; best_nrm[b] = -axb * inv;
        best_kind = 2;
        best_j = j;
        best_k = k;
      }
    }
  }

  // 5. separated cores within pad: exact global closest pair (zero CCD fallback)
  if (best_gap > 0) {
    // 5.0. if winning SAT axis is a box face and supporting tet feature overlaps the box face
    //      rectangle, its clipped centroid achieves exact lower bound best_gap symmetrically
    if (best_kind == 0) {
      int a = (best_j + 1) % 3;
      int b = (best_j + 2) % 3;
      mjtNum s = best_nrm[best_j];
      mjtNum minval = s * vloc[best_vi][best_j];
      mjtNum tied[4][2];
      int ntie = 0;
      for (int i = 0; i < 4; i++) {
        if (s * vloc[i][best_j] <= minval + touch) {
          tied[ntie][0] = vloc[i][a];
          tied[ntie][1] = vloc[i][b];
          ntie++;
        }
      }
      mjtNum cen[2] = {0, 0};
      int overlaps = 0;
      if (ntie == 1 || ntie == 4) {
        if (mju_abs(vloc[best_vi][a]) <= size[a] && mju_abs(vloc[best_vi][b]) <= size[b]) {
          cen[0] = vloc[best_vi][a];
          cen[1] = vloc[best_vi][b];
          overlaps = 1;
        }
      } else if (ntie == 2) {
        mjtNum s0 = 0, s1 = 1;
        mjtNum dx = tied[1][0] - tied[0][0], dy = tied[1][1] - tied[0][1];
        const mjtNum p0[2] = {tied[0][0], tied[0][1]};
        const mjtNum dp[2] = {dx, dy};
        const mjtNum lim[2] = {size[a], size[b]};
        for (int ax = 0; ax < 2 && s0 <= s1; ax++) {
          for (int sg = -1; sg <= 1 && s0 <= s1; sg += 2) {
            mjtNum num = lim[ax] - sg * p0[ax];
            mjtNum den = sg * dp[ax];
            if (mju_abs(den) <= mjMINVAL) {
              if (num < 0) { s0 = 1; s1 = 0; }
            } else if (den > 0) {
              s1 = mjMIN(s1, num / den);
            } else {
              s0 = mjMAX(s0, num / den);
            }
          }
        }
        if (s0 <= s1) {
          mjtNum tm = (s0 + s1) / 2;
          cen[0] = tied[0][0] + tm * dx;
          cen[1] = tied[0][1] + tm * dy;
          overlaps = 1;
        }
      } else if (ntie == 3 && clipPolyRect2D(cen, tied, ntie, size[a], size[b])) {
        overlaps = 1;
      }
      if (overlaps) {
        mjtNum dist = best_gap - rt;
        if (dist >= margin) {
          return 0;
        }
        mjtNum pb[3];
        pb[best_j] = s * size[best_j];
        pb[a] = cen[0];
        pb[b] = cen[1];
        mjtNum ploc[3];
        mju_addScl3(ploc, pb, best_nrm, dist / 2);
        con[0].dist = dist;
        mji_mulMatVec3(con[0].normal, mat, best_nrm);
        mji_mulMatVec3(con[0].pos, mat, ploc);
        mju_addTo3(con[0].pos, pos);
        mju_zero3(con[0].tangent);
        return 1;
      }
    }

    mjtNum pad2 = pad * pad;
    mjtNum best_d2 = (vert_bi >= 0 && vert_bd2 < pad2) ? vert_bd2 : pad2;
    int have_cand = (vert_bi >= 0 && vert_bd2 < pad2);
    mjtNum p_best[3] = {vert_bp[0], vert_bp[1], vert_bp[2]};
    mjtNum q_best[3] = {0, 0, 0};
    if (have_cand) {
      mju_copy3(q_best, vloc[vert_bi]);
    }

    // 5a. fast KKT check: deepest box corner against each outer tet face
    int kkt_found = 0;
    for (int i = 0; i < 4 && !kkt_found; i++) {
      if (rbox[i] <= foff[i] - touch) {
        continue;
      }
      mjtNum corner[3] = {
        fnrm[i][0] >= 0 ? -size[0] : size[0],
        fnrm[i][1] >= 0 ? -size[1] : size[1],
        fnrm[i][2] >= 0 ? -size[2] : size[2],
      };
      const mjtNum* t0 = vloc[(i + 1) % 4];
      const mjtNum* t1 = vloc[(i + 2) % 4];
      const mjtNum* t2 = vloc[(i + 3) % 4];
      mjtNum w[3], q[3], dif[3];
      mjc_triWeights(w, corner, t0, t1, t2);
      for (int m = 0; m < 3; m++) {
        q[m] = w[0]*t0[m] + w[1]*t1[m] + w[2]*t2[m];
      }
      mju_sub3(dif, q, corner);
      mjtNum d2 = mju_dot3(dif, dif);
      if (d2 < best_d2) {
        best_d2 = d2;
        have_cand = 1;
        mju_copy3(p_best, corner);
        mju_copy3(q_best, q);
      }
      if (d2 > touch*touch) {
        mjtNum d = mju_sqrt(d2);
        mjtNum eps = touch * d;
        mjtNum ceps = touch_rel * d;
        int ok = (dif[0]*corner[0] >= -ceps*size[0] &&
                  dif[1]*corner[1] >= -ceps*size[1] &&
                  dif[2]*corner[2] >= -ceps*size[2]);
        for (int m = 0; m < 4 && ok; m++) {
          mjtNum dv[3];
          mju_sub3(dv, vloc[m], q);
          if (mju_dot3(dv, dif) < -eps) {
            ok = 0;
          }
        }
        if (ok) {
          if (d2 >= pad2) {
            return 0;
          }
          best_d2 = d2;
          have_cand = 1;
          mju_copy3(p_best, corner);
          mju_copy3(q_best, q);
          kkt_found = 1;
        }
      }
    }

    // 5b. general exact separated fallback: AABB-culled box edges against outer tet faces
    if (!kkt_found) {
      for (int i = 0; i < 4; i++) {
        if (rbox[i] <= foff[i] - touch) {
          continue;
        }
        const mjtNum* tri[3] = {vloc[(i + 1) % 4], vloc[(i + 2) % 4], vloc[(i + 3) % 4]};
        for (int ax = 0; ax < 3; ax++) {
          int a = (ax + 1) % 3;
          int b = (ax + 2) % 3;
          for (int sa = -1; sa <= 1; sa += 2) {
            mjtNum ea = sa * size[a];
            mjtNum da_gap = ea < tmin_ax[a] ? tmin_ax[a] - ea
                          : (ea > tmax_ax[a] ? ea - tmax_ax[a] : 0);
            if (da_gap * da_gap >= best_d2) {
              continue;
            }
            for (int sb = -1; sb <= 1; sb += 2) {
              mjtNum eb = sb * size[b];
              mjtNum db_gap = eb < tmin_ax[b] ? tmin_ax[b] - eb
                            : (eb > tmax_ax[b] ? eb - tmax_ax[b] : 0);
              if (da_gap * da_gap + db_gap * db_gap >= best_d2) {
                continue;
              }
              mjtNum e0[3], e1[3];
              e0[a] = e1[a] = ea;
              e0[b] = e1[b] = eb;
              e0[ax] = -size[ax];
              e1[ax] = size[ax];
              mjtNum d0 = mju_dot3(fnrm[i], e0) - foff[i];
              mjtNum d1 = mju_dot3(fnrm[i], e1) - foff[i];
              if (d0 <= 0 && d1 <= 0) {
                continue;
              }
              mjtNum dmin = mjMIN(d0, d1);
              if (dmin > 0 && dmin*dmin >= best_d2) {
                continue;
              }
              mjtNum pi[3], qi[3];
              int feat;
              mjtNum di2 = segTriangle(pi, qi, &feat, e0, e1, tri);
              if (di2 < best_d2) {
                best_d2 = di2;
                have_cand = 1;
                mju_copy3(p_best, pi);
                mju_copy3(q_best, qi);
              }
            }
          }
        }
      }
    }

    if (!have_cand) {
      return 0;
    }
    mjtNum d = mju_sqrt(best_d2);
    mjtNum dist = d - rt;
    if (dist >= margin) {
      return 0;
    }
    mjtNum nloc[3];
    if (d > touch) {
      mju_sub3(nloc, q_best, p_best);
      mju_scl3(nloc, nloc, 1 / d);
    } else {
      mju_copy3(nloc, best_nrm);
    }
    mjtNum ploc[3];
    mju_addScl3(ploc, p_best, nloc, dist / 2);
    con[0].dist = dist;
    mji_mulMatVec3(con[0].normal, mat, nloc);
    mji_mulMatVec3(con[0].pos, mat, ploc);
    mju_addTo3(con[0].pos, pos);
    mju_zero3(con[0].tangent);
    return 1;
  }

  // 6. intersecting cores: exact EPA depth, normal, and clipped witness midpoint
  mjtNum dist = best_gap - rt;
  if (dist >= margin) {
    return 0;
  }
  mjtNum ploc[3];
  if (best_kind == 0) {
    int a = (best_j + 1) % 3;
    int b = (best_j + 2) % 3;
    mjtNum s = best_nrm[best_j];
    mjtNum minval = s * vloc[best_vi][best_j];
    mjtNum tied[4][2];
    int ntie = 0;
    for (int i = 0; i < 4; i++) {
      if (s * vloc[i][best_j] <= minval + touch) {
        tied[ntie][0] = vloc[i][a];
        tied[ntie][1] = vloc[i][b];
        ntie++;
      }
    }
    mjtNum p_ref[3];
    if (ntie == 1) {
      p_ref[best_j] = vloc[best_vi][best_j];
      p_ref[a] = mju_clip(vloc[best_vi][a], -size[a], size[a]);
      p_ref[b] = mju_clip(vloc[best_vi][b], -size[b], size[b]);
    } else {
      mjtNum cen[2];
      p_ref[best_j] = s * minval;
      if (ntie == 2) {
        // clip segment to [-size[a], size[a]] x [-size[b], size[b]]
        mjtNum t0 = 0, t1 = 1;
        mjtNum dx = tied[1][0] - tied[0][0], dy = tied[1][1] - tied[0][1];
        const mjtNum p0[2] = {tied[0][0], tied[0][1]};
        const mjtNum dp[2] = {dx, dy};
        const mjtNum lim[2] = {size[a], size[b]};
        for (int ax = 0; ax < 2 && t0 <= t1; ax++) {
          for (int sg = -1; sg <= 1 && t0 <= t1; sg += 2) {
            mjtNum num = lim[ax] - sg * p0[ax];
            mjtNum den = sg * dp[ax];
            if (mju_abs(den) <= mjMINVAL) {
              if (num < 0) { t0 = 1; t1 = 0; }
            } else if (den > 0) {
              t1 = mjMIN(t1, num / den);
            } else {
              t0 = mjMAX(t0, num / den);
            }
          }
        }
        mjtNum tm = (t0 <= t1) ? (t0 + t1) / 2 : (mjtNum)0.5;
        p_ref[a] = mju_clip(tied[0][0] + tm * dx, -size[a], size[a]);
        p_ref[b] = mju_clip(tied[0][1] + tm * dy, -size[b], size[b]);
      } else if (ntie == 3 && clipPolyRect2D(cen, tied, ntie, size[a], size[b])) {
        p_ref[a] = cen[0];
        p_ref[b] = cen[1];
      } else {
        p_ref[a] = mju_clip(vloc[best_vi][a], -size[a], size[a]);
        p_ref[b] = mju_clip(vloc[best_vi][b], -size[b], size[b]);
      }
    }
    mju_addScl3(ploc, p_ref, best_nrm, -(rt + dist / 2));
  } else if (best_kind == 1) {
    // deepest box feature along +best_nrm (unique corner, or clipped edge/face if parallel)
    int nzero = 0;
    for (int m = 0; m < 3; m++) {
      if (mju_abs(best_nrm[m]) <= touch_rel) nzero++;
    }
    mjtNum p_box[3];
    if (nzero == 0) {
      p_box[0] = best_nrm[0] >= 0 ? size[0] : -size[0];
      p_box[1] = best_nrm[1] >= 0 ? size[1] : -size[1];
      p_box[2] = best_nrm[2] >= 0 ? size[2] : -size[2];
    } else {
      // clip supporting box corners/face against the 3 side planes of tet face best_fi
      const mjtNum* t0 = vloc[(best_fi + 1) % 4];
      const mjtNum* t1 = vloc[(best_fi + 2) % 4];
      const mjtNum* t2 = vloc[(best_fi + 3) % 4];
      const mjtNum* tri[3] = {t0, t1, t2};
      mjtNum poly[2][mjBOXBOX_MAXVERT][3];
      mjtNum (*cur)[3] = poly[0];
      mjtNum (*spare)[3] = poly[1];
      int npoly = 0;
      if (nzero == 1) {
        int zax = mju_abs(best_nrm[0]) <= touch_rel ? 0
                : (mju_abs(best_nrm[1]) <= touch_rel ? 1 : 2);
        int a = (zax + 1) % 3, b = (zax + 2) % 3;
        mjtNum e0[3], e1[3], ed[3];
        e0[a] = e1[a] = best_nrm[a] >= 0 ? size[a] : -size[a];
        e0[b] = e1[b] = best_nrm[b] >= 0 ? size[b] : -size[b];
        e0[zax] = -size[zax];
        e1[zax] = size[zax];
        mju_sub3(ed, e1, e0);
        mjtNum s0 = 0, s1 = 1;
        for (int k = 0; k < 3 && s0 <= s1; k++) {
          mjtNum edge[3], opp[3], side[3];
          mju_sub3(edge, tri[(k + 2) % 3], tri[(k + 1) % 3]);
          mju_sub3(opp, tri[k], tri[(k + 1) % 3]);
          mji_cross(side, edge, best_nrm);
          if (mju_dot3(side, opp) > 0) {
            mji_cross(side, best_nrm, edge);
          }
          mjtNum rel[3];
          mju_sub3(rel, e0, tri[(k + 1) % 3]);
          mjtNum num = -mju_dot3(side, rel);
          mjtNum den = mju_dot3(side, ed);
          if (mju_abs(den) <= mjMINVAL) {
            if (num < 0) { s0 = 1; s1 = 0; }
          } else if (den > 0) {
            s1 = mjMIN(s1, num / den);
          } else {
            s0 = mjMAX(s0, num / den);
          }
        }
        mjtNum tm = (s0 <= s1) ? (s0 + s1) / 2 : (mjtNum)0.5;
        mju_addScl3(p_box, e0, ed, tm);
      } else {
        int fax = mju_abs(best_nrm[0]) > touch_rel ? 0
                : (mju_abs(best_nrm[1]) > touch_rel ? 1 : 2);
        int a = (fax + 1) % 3, b = (fax + 2) % 3;
        mjtNum fval = best_nrm[fax] >= 0 ? size[fax] : -size[fax];
        const mjtNum sa[4] = {-1, 1, 1, -1};
        const mjtNum sb[4] = {-1, -1, 1, 1};
        for (int i = 0; i < 4; i++) {
          cur[i][fax] = fval;
          cur[i][a] = sa[i] * size[a];
          cur[i][b] = sb[i] * size[b];
        }
        npoly = 4;
        for (int k = 0; k < 3 && npoly > 0; k++) {
          mjtNum edge[3], opp[3], side[3];
          mju_sub3(edge, tri[(k + 2) % 3], tri[(k + 1) % 3]);
          mju_sub3(opp, tri[k], tri[(k + 1) % 3]);
          mji_cross(side, edge, best_nrm);
          if (mju_dot3(side, opp) > 0) {
            mji_cross(side, best_nrm, edge);
          }
          npoly = clipPlane(npoly, &cur, &spare, side, tri[(k + 1) % 3]);
        }
        if (npoly > 0) {
          mju_zero3(p_box);
          for (int i = 0; i < npoly; i++) {
            mju_addTo3(p_box, cur[i]);
          }
          mju_scl3(p_box, p_box, 1 / (mjtNum)npoly);
        } else {
          p_box[0] = best_nrm[0] >= 0 ? size[0] : -size[0];
          p_box[1] = best_nrm[1] >= 0 ? size[1] : -size[1];
          p_box[2] = best_nrm[2] >= 0 ? size[2] : -size[2];
        }
      }
    }
    mju_addScl3(ploc, p_box, best_nrm, dist / 2);
  } else {
    int a = (best_j + 1) % 3;
    int b = (best_j + 2) % 3;
    mjtNum be0[3], be1[3];
    be0[a] = be1[a] = best_nrm[a] >= 0 ? size[a] : -size[a];
    be0[b] = be1[b] = best_nrm[b] >= 0 ? size[b] : -size[b];
    be0[best_j] = -size[best_j];
    be1[best_j] = size[best_j];
    mjtNum w[4];
    int nw = mjc_segWeights(w, be0, be1, vloc[tetEdge[best_k][0]], vloc[tetEdge[best_k][1]]);
    mjtNum t = (nw == 2) ? (w[0] + w[2]) / 2 : w[0];
    mjtNum pb[3];
    pb[a] = be0[a];
    pb[b] = be0[b];
    pb[best_j] = be0[best_j] + t * (be1[best_j] - be0[best_j]);
    mju_addScl3(ploc, pb, best_nrm, dist / 2);
  }

  con[0].dist = dist;
  mji_mulMatVec3(con[0].normal, mat, best_nrm);
  mji_mulMatVec3(con[0].pos, mat, ploc);
  mju_addTo3(con[0].pos, pos);
  mju_zero3(con[0].tangent);
  return 1;
}


// test a plane geom and a flex for collision, return number of contacts
int mjc_PlaneFlex(const mjModel* m, mjData* d, mjPreContact* con, int* vert, int g, int f,
                  mjtNum margin) {
  mjtNum radius = m->flex_radius[f];
  const mjtNum* pos = d->geom_xpos + 3*g;
  const mjtNum* mat = d->geom_xmat + 9*g;
  mjtNum normal[3] = {mat[2], mat[5], mat[8]};

  // prepare contact parameters (same for all vertices)
  int flex_vertnum = m->flex_vertnum[f];
  int elemnum = m->flex_elemnum[f];
  mjtNum box[2];
  int is_box = (elemnum > 0 && mj_rodBoxSize(m, f, box));
  mjtNum bound = is_box ? mju_norm(box, 2) : radius;

  // collide all flex vertices with plane
  int ncon = 0;
  for (int i = 0; i < flex_vertnum; i++) {
    const mjtNum* v = d->flexvert_xpos + 3*(m->flex_vertadr[f] + i);

    // distance from plane to vertex
    mjtNum dif[3] = {v[0] - pos[0], v[1] - pos[1], v[2] - pos[2]};
    mjtNum dist = mju_dot3(dif, normal);

    // quick reject by bounding radius
    if (dist > margin + bound) {
      continue;
    }

    if (is_box) {
      int e = mj_rodVertElem(m, f, i);
      mjtNum bpos[3], em[9], bsize[3];
      if (e >= 0 && mj_rodBoxElem(m, d, f, e, bpos, em, bsize)) {
        mjtNum m1[3] = {em[0], em[3], em[6]};
        mjtNum m2[3] = {em[1], em[4], em[7]};
        mjtNum n1 = mju_dot3(normal, m1);
        mjtNum n2 = mju_dot3(normal, m2);
        mjtNum s1 = (n1 >= 0) ? -1 : 1;
        mjtNum s2 = (n2 >= 0) ? -1 : 1;
        mjtNum c1[2] = {s1 * box[0], s1 * box[0]};
        mjtNum c2[2] = {s2 * box[1], s2 * box[1]};
        if (box[0] * mju_abs(n1) <= box[1] * mju_abs(n2)) {
          c1[1] = -c1[0];
        } else {
          c2[1] = -c2[0];
        }
        for (int k = 0; k < 2; k++) {
          mjtNum corner[3];
          for (int r = 0; r < 3; r++) {
            corner[r] = c1[k] * m1[r] + c2[k] * m2[r];
          }
          mjtNum ldist = mju_dot3(corner, normal);
          if (dist + ldist > margin || (k == 1 && ldist > 0)) {
            continue;
          }
          con[ncon].dist = dist + ldist;
          mju_add3(con[ncon].pos, v, corner);
          mju_addToScl3(con[ncon].pos, normal, -con[ncon].dist/2);
          mju_copy3(con[ncon].normal, normal);
          mju_zero3(con[ncon].tangent);
          vert[ncon] = i;
          ncon++;
        }
        continue;
      }
    }

    // no contact
    if (dist > margin + radius) {
      continue;
    }

    // create contact
    con[ncon].dist = dist - radius;
    mju_addScl3(con[ncon].pos, v, normal, -con[ncon].dist/2 - radius);
    mju_copy3(con[ncon].normal, normal);
    mju_zero3(con[ncon].tangent);
    vert[ncon] = i;
    ncon++;
  }
  return ncon;
}


// filter contact based sphere-box test, treating sphere as box
static int filterSphereBox(const mjtNum s[3], mjtNum bound, const mjtNum aabb[6]) {
  if (s[0] + bound < aabb[0] - aabb[3]) return 1;
  if (s[1] + bound < aabb[1] - aabb[4]) return 1;
  if (s[2] + bound < aabb[2] - aabb[5]) return 1;
  if (s[0] - bound > aabb[0] + aabb[3]) return 1;
  if (s[1] - bound > aabb[1] + aabb[4]) return 1;
  if (s[2] - bound > aabb[2] + aabb[5]) return 1;
  return 0;
}


// filter contact based on global AABBs
static int filterBox(const mjtNum aabb1[6], const mjtNum aabb2[6], mjtNum margin) {
  if (aabb1[0] + aabb1[3] + margin < aabb2[0] - aabb2[3]) return 1;
  if (aabb1[1] + aabb1[4] + margin < aabb2[1] - aabb2[4]) return 1;
  if (aabb1[2] + aabb1[5] + margin < aabb2[2] - aabb2[5]) return 1;
  if (aabb2[0] + aabb2[3] + margin < aabb1[0] - aabb1[3]) return 1;
  if (aabb2[1] + aabb2[4] + margin < aabb1[1] - aabb1[4]) return 1;
  if (aabb2[2] + aabb2[5] + margin < aabb1[2] - aabb1[5]) return 1;
  return 0;
}


// make capsule from two flex vertices
static void makeCapsule(const mjModel* m, const mjData* d, int f, const int vid[2],
                        mjtNum pos[3], mjtNum mat[9], mjtNum size[2]) {
  // get vertex positions
  const mjtNum* v1 = d->flexvert_xpos + 3*(m->flex_vertadr[f] + vid[0]);
  const mjtNum* v2 = d->flexvert_xpos + 3*(m->flex_vertadr[f] + vid[1]);

  // construct capsule from vertices
  mjtNum dif[3] = {v1[0]-v2[0], v1[1]-v2[1], v1[2]-v2[2]};
  size[0] = m->flex_radius[f];
  size[1] = mju_normalize3(dif)/2;

  mju_add3(pos, v1, v2);
  mju_scl3(pos, pos, 0.5);

  mjtNum quat[4];
  mju_quatZ2Vec(quat, dif);
  mji_quat2Mat(mat, quat);
}


// test a geom (or piece sub_g >= 0) and an elem for collision, return number of contacts
int mjc_SubGeomElem(const mjModel* m, mjData* d, mjPreContact* con, int g, int sub_g, int f,
                    int e, mjtNum margin) {
  int dim = m->flex_dim[f], type = m->geom_type[g], ncon;

  // bounding sphere test: only if midphase is disabled
  if (mjDISABLED(mjDSBL_MIDPHASE)) {
    int eglobal = m->flex_elemadr[f] + e;
    if (filterSphereBox(d->geom_xpos + 3*g, m->geom_rbound[g] + margin,
                        d->flexelem_aabb + 6*eglobal)) {
      return 0;
    }
  }

  // skip if element has vertices on the same body as geom
  int b = m->geom_bodyid[g];
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + e*(dim + 1);
  const int* bdata = m->flex_vertbodyid + m->flex_vertadr[f];
  for (int i = 0; i <= dim; i++) {
    if (b >= 0 && b == bdata[edata[i]]) {
      return 0;
    }
  }

  // sphere/capsule/box : 1D element (box or capsule)
  if (dim == 1 && (type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE || type == mjGEOM_BOX)) {
    mjtNum bpos[3], bmat[9], bsize[3];
    if (mj_rodBoxElem(m, d, f, e, bpos, bmat, bsize)) {
      switch (type) {
        case mjGEOM_SPHERE:
          ncon = mjraw_SphereBox(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                                 m->geom_size + 3*g, bpos, bmat, bsize);
          break;
        case mjGEOM_CAPSULE:
          ncon = mjraw_CapsuleBox(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                                  m->geom_size + 3*g, bpos, bmat, bsize);
          break;
        case mjGEOM_BOX:
          ncon = mjraw_BoxBox(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                              m->geom_size + 3*g, bpos, bmat, bsize);
          break;
        default:
          ncon = 0;
      }
      return ncon;
    }

    // make capsule from vertices
    mjtNum pos[3], mat[9], size[2];
    makeCapsule(m, d, f, edata, pos, mat, size);

    // call raw primitive for corresponding geom type
    switch (type) {
      case mjGEOM_SPHERE:
        ncon = mjraw_SphereCapsule(con, margin, d->geom_xpos + 3*g, d->geom_xmat+9*g,
                                   m->geom_size + 3*g, pos, mat, size);
        break;
      case mjGEOM_CAPSULE:
        ncon = mjraw_CapsuleCapsule(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                                    m->geom_size + 3*g, pos, mat, size);
        break;
      case mjGEOM_BOX:
        ncon = mjraw_CapsuleBox(con, margin, pos, mat, size, d->geom_xpos + 3*g,
                                d->geom_xmat + 9*g, m->geom_size + 3*g);
        for (int i=0; i < ncon; i++) {
          mju_scl3(con[i].normal, con[i].normal, -1);
        }
        break;
      default:
        ncon = 0;
    }
  }

  // sphere : triangle
  else if (type == mjGEOM_SPHERE && dim == 2) {
    const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
    ncon = sphereTriangle(con, margin,
                               d->geom_xpos + 3*g, m->geom_size[3*g],
                               vertxpos + 3*edata[0], vertxpos + 3*edata[1],
                               vertxpos + 3*edata[2], m->flex_radius[f]);
  }

  // box : triangle
  else if (type == mjGEOM_BOX && dim == 2) {
    const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
    const mjtNum* nbr[3];
    triNeighbors(m, vertxpos, f, e, edata, nbr, -1, -1, NULL, NULL);
    ncon = boxTriangle(con, margin, d->geom_xpos + 3*g,
                       d->geom_xmat + 9*g, m->geom_size + 3*g,
                       vertxpos + 3*edata[0], vertxpos + 3*edata[1],
                       vertxpos + 3*edata[2], m->flex_radius[f], nbr);
  }

  // capsule : triangle
  else if (type == mjGEOM_CAPSULE && dim == 2) {
    const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
    const mjtNum* nbr[3];
    int edge_own, nbr_active;
    triNeighbors(m, vertxpos, f, e, edata, nbr, b, -1, &edge_own, &nbr_active);
    ncon = capsuleTriangle(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                           m->geom_size + 3*g, vertxpos + 3*edata[0],
                           vertxpos + 3*edata[1], vertxpos + 3*edata[2],
                           m->flex_radius[f], nbr, edge_own, nbr_active);
  }

  // sphere/capsule : tetrahedron
  else if (dim == 3 && (type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE)) {
    const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
    const mjtNum* v[4] = {vertxpos + 3*edata[0], vertxpos + 3*edata[1],
                          vertxpos + 3*edata[2], vertxpos + 3*edata[3]};

    // segment of capsule axis, a point for spheres
    const mjtNum* pos = d->geom_xpos + 3*g;
    const mjtNum* mat = d->geom_xmat + 9*g;
    const mjtNum* size = m->geom_size + 3*g;
    mjtNum len = (type == mjGEOM_CAPSULE) ? size[1] : 0;
    mjtNum axis[3] = {mat[2], mat[5], mat[8]}, p1[3], p2[3];
    mju_addScl3(p1, pos, axis, -len);
    mju_addScl3(p2, pos, axis, len);

    ncon = capsuleTetrahedron(con, margin, p1, p2, size[0], v, m->flex_radius[f]);
    if (ncon < 0) {
      ncon = mjc_SubConvexElem(m, d, con, g, sub_g, -1, -1, -1, f, e, margin);
    }
  }

  // box : tetrahedron
  else if (dim == 3 && type == mjGEOM_BOX) {
    const mjtNum* vertxpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
    const mjtNum* v[4] = {vertxpos + 3*edata[0], vertxpos + 3*edata[1],
                          vertxpos + 3*edata[2], vertxpos + 3*edata[3]};
    ncon = boxTetrahedron(con, margin, d->geom_xpos + 3*g, d->geom_xmat + 9*g,
                          m->geom_size + 3*g, v, m->flex_radius[f]);
    if (ncon < 0) {
      ncon = mjc_SubConvexElem(m, d, con, g, sub_g, -1, -1, -1, f, e, margin);
    }
  }

  // general geom : elem
  else {
    ncon = mjc_SubConvexElem(m, d, con, g, sub_g, -1, -1, -1, f, e, margin);
  }

  return ncon;
}


// range [lo, hi] of the interpolation grid cells containing vertex v of flex f, per axis: a vertex
//   on an internal cell plane belongs to the cells on both sides, so that the result does not
//   depend on the side the vertex is rounded to; vertices within eps of a plane are treated as on
//   the plane, where eps is relative to the cell size and covers the rounding of flex_vert0 in
//   [0, 1] in single precision; if v falls in a pruned/empty cell, returns the active cell that
//   extrapolates v so mjc_elemSharedNode reflects the nodes actually driving v
void mjc_vertCellRange(const mjModel* m, int f, int v, int lo[3], int hi[3]) {
  int gv = m->flex_vertadr[f] + v;
  const mjtNum* coord = m->flex_vert0 + 3*gv;
  const int* cellnum = m->flex_cellnum + 3*f;
  int cell = m->flex_vertcell[gv];
  if (cell >= 0) {
    int cx = cellnum[0], cy = cellnum[1], cz = cellnum[2];
    int ci = mjMAX(0, mjMIN(cx - 1, (int)mju_floor(coord[0] * cx)));
    int cj = mjMAX(0, mjMIN(cy - 1, (int)mju_floor(coord[1] * cy)));
    int ck = mjMAX(0, mjMIN(cz - 1, (int)mju_floor(coord[2] * cz)));
    if (cell != ci * cy * cz + cj * cz + ck) {
      lo[0] = hi[0] = cell / (cy * cz);
      lo[1] = hi[1] = (cell / cz) % cy;
      lo[2] = hi[2] = cell % cz;
      return;
    }
  }
  for (int i = 0; i < 3; i++) {
    mjtNum u = coord[i] * cellnum[i];
    mjtNum eps = 1e-6 * cellnum[i];
    lo[i] = mjMAX(0, mjMIN(cellnum[i] - 1, (int)mju_floor(u - eps)));
    hi[i] = mjMAX(0, mjMIN(cellnum[i] - 1, (int)mju_floor(u + eps)));
  }
}


// return 1 if cell ranges [lo1, hi1] and [lo2, hi2] are within distance 1 along every axis
int mjc_cellRangeShared(const int lo1[3], const int hi1[3], const int lo2[3], const int hi2[3]) {
  return lo2[0] - hi1[0] <= 1 && lo1[0] - hi2[0] <= 1 &&
         lo2[1] - hi1[1] <= 1 && lo1[1] - hi2[1] <= 1 &&
         lo2[2] - hi1[2] <= 1 && lo1[2] - hi2[2] <= 1;
}


// return 1 if elements e1 and e2 of flex f have vertices in the same or in neighboring cells of
//   its interpolation grid, 0 for non-interpolated flexes. Such elements are driven by a common
//   grid node (neighboring cells share a face, edge or corner of nodes, for both trilinear and
//   quadratic interpolation) and can only intersect if the grid inverts locally, which is resisted
//   by elasticity; their vertices have no body for the shared-body filter
int mjc_elemSharedNode(const mjModel* m, int f, int e1, int e2) {
  if (!m->flex_interp[f]) {
    return 0;
  }

  int dim = m->flex_dim[f];
  const int* edata1 = m->flex_elem + m->flex_elemdataadr[f] + e1*(dim + 1);
  const int* edata2 = m->flex_elem + m->flex_elemdataadr[f] + e2*(dim + 1);

  if (m->flex_interp[f] < 0) {
    // shell cage mode: shared primary cage triangle node between vertices of e1 and e2
    const int* vn = m->flex_vertnode + 4*m->flex_cagevertadr[f];
    for (int i1 = 0; i1 <= dim; i1++) {
      const int* n1 = vn + 4*edata1[i1];
      for (int i2 = 0; i2 <= dim; i2++) {
        const int* n2 = vn + 4*edata2[i2];
        for (int a = 0; a < 3; a++) {
          if (n1[a] == n2[0] || n1[a] == n2[1] || n1[a] == n2[2]) {
            return 1;
          }
        }
      }
    }
    return 0;
  }

  int lo1[4][3], hi1[4][3], lo2[4][3], hi2[4][3];
  for (int i = 0; i <= dim; i++) {
    mjc_vertCellRange(m, f, edata1[i], lo1[i], hi1[i]);
    mjc_vertCellRange(m, f, edata2[i], lo2[i], hi2[i]);
  }

  // cell ranges within distance 1 along every axis
  for (int i1 = 0; i1 <= dim; i1++) {
    for (int i2 = 0; i2 <= dim; i2++) {
      if (mjc_cellRangeShared(lo1[i1], hi1[i1], lo2[i2], hi2[i2])) {
        return 1;
      }
    }
  }
  return 0;
}


// test two elems for collision, return number of contacts
int mjc_ElemElem(const mjModel* m, mjData* d, mjPreContact* con, int f1, int e1,
                 int f2, int e2, mjtNum margin) {
  int dim1 = m->flex_dim[f1], dim2 = m->flex_dim[f2];
  int ncon = 0;

  // ignore margin and gap in self-collisions
  if (f1 == f2) {
    margin = 0;
  }

  // bounding box filter (not applied in midphase)
  if (filterBox(d->flexelem_aabb + 6*(m->flex_elemadr[f1] + e1),
                d->flexelem_aabb + 6*(m->flex_elemadr[f2] + e2), margin)) {
    return 0;
  }

  // skip if elements have vertices on the same body
  const int* edata1 = m->flex_elem + m->flex_elemdataadr[f1] + e1*(dim1 + 1);
  const int* edata2 = m->flex_elem + m->flex_elemdataadr[f2] + e2*(dim2 + 1);
  const int* bdata1 = m->flex_vertbodyid + m->flex_vertadr[f1];
  const int* bdata2 = m->flex_vertbodyid + m->flex_vertadr[f2];
  for (int i1 = 0; i1 <= dim1; i1++) {
    int b1 = bdata1[edata1[i1]];
    for (int i2 = 0; i2 <= dim2; i2++) {
      if (b1 >= 0 && b1 == bdata2[edata2[i2]]) {
        return 0;
      }
    }
  }

  // 1D : 1D (box or capsule)
  if (dim1 == 1 && dim2 == 1) {
    mjtNum bpos1[3], bmat1[9], bsize1[3];
    mjtNum bpos2[3], bmat2[9], bsize2[3];
    int box1 = mj_rodBoxElem(m, d, f1, e1, bpos1, bmat1, bsize1);
    int box2 = mj_rodBoxElem(m, d, f2, e2, bpos2, bmat2, bsize2);
    if (box1 && box2) {
      return mjraw_BoxBox(con, margin, bpos1, bmat1, bsize1, bpos2, bmat2, bsize2);
    }

    mjtNum pos1[3], mat1[9], size1[2];
    mjtNum pos2[3], mat2[9], size2[2];
    if (box1) {
      makeCapsule(m, d, f2, edata2, pos2, mat2, size2);
      ncon = mjraw_CapsuleBox(con, margin, pos2, mat2, size2, bpos1, bmat1, bsize1);
      for (int i = 0; i < ncon; i++) {
        mju_scl3(con[i].normal, con[i].normal, -1);
      }
      return ncon;
    }
    if (box2) {
      makeCapsule(m, d, f1, edata1, pos1, mat1, size1);
      return mjraw_CapsuleBox(con, margin, pos1, mat1, size1, bpos2, bmat2, bsize2);
    }

    // make capsules from vertices
    makeCapsule(m, d, f1, edata1, pos1, mat1, size1);
    makeCapsule(m, d, f2, edata2, pos2, mat2, size2);

    // raw primitive
    ncon = mjraw_CapsuleCapsule(con, margin, pos1, mat1, size1, pos2, mat2, size2);
  }

  // 1D (box or capsule) : 2D (triangle)
  else if ((dim1 == 1 && dim2 == 2) || (dim1 == 2 && dim2 == 1)) {
    int flip = (dim1 == 2);
    int f_rod = flip ? f2 : f1, e_rod = flip ? e2 : e1;
    int f_tri = flip ? f1 : f2, e_tri = flip ? e1 : e2;
    const int* edata_rod = flip ? edata2 : edata1;
    const int* edata_tri = flip ? edata1 : edata2;
    const int* bdata_rod = flip ? bdata2 : bdata1;
    const mjtNum* vertxpos_tri = d->flexvert_xpos + 3*m->flex_vertadr[f_tri];
    const mjtNum* nbr[3];
    mjtNum bpos[3], bmat[9], bsize[3];
    if (mj_rodBoxElem(m, d, f_rod, e_rod, bpos, bmat, bsize)) {
      triNeighbors(m, vertxpos_tri, f_tri, e_tri, edata_tri, nbr, -1, -1, NULL, NULL);
      ncon = boxTriangle(con, margin, bpos, bmat, bsize,
                         vertxpos_tri + 3*edata_tri[0], vertxpos_tri + 3*edata_tri[1],
                         vertxpos_tri + 3*edata_tri[2], m->flex_radius[f_tri], nbr);
    } else {
      mjtNum pos[3], mat[9], size[2];
      makeCapsule(m, d, f_rod, edata_rod, pos, mat, size);
      int edge_own, nbr_active;
      triNeighbors(m, vertxpos_tri, f_tri, e_tri, edata_tri, nbr,
                   bdata_rod[edata_rod[0]], bdata_rod[edata_rod[1]], &edge_own, &nbr_active);
      ncon = capsuleTriangle(con, margin, pos, mat, size,
                             vertxpos_tri + 3*edata_tri[0], vertxpos_tri + 3*edata_tri[1],
                             vertxpos_tri + 3*edata_tri[2], m->flex_radius[f_tri],
                             nbr, edge_own, nbr_active);
    }
    if (flip) {
      for (int i = 0; i < ncon; i++) {
        mju_scl3(con[i].normal, con[i].normal, -1);
      }
    }
  }

  // 1D (box or capsule) : 3D (tetrahedron)
  else if ((dim1 == 1 && dim2 == 3) || (dim1 == 3 && dim2 == 1)) {
    int flip = (dim1 == 3);
    int f_rod = flip ? f2 : f1, e_rod = flip ? e2 : e1;
    int f_tet = flip ? f1 : f2;
    const int* edata_rod = flip ? edata2 : edata1;
    const int* edata_tet = flip ? edata1 : edata2;
    const mjtNum* vertxpos_tet = d->flexvert_xpos + 3*m->flex_vertadr[f_tet];
    const mjtNum* v[4] = {vertxpos_tet + 3*edata_tet[0], vertxpos_tet + 3*edata_tet[1],
                          vertxpos_tet + 3*edata_tet[2], vertxpos_tet + 3*edata_tet[3]};
    mjtNum bpos[3], bmat[9], bsize[3];
    if (mj_rodBoxElem(m, d, f_rod, e_rod, bpos, bmat, bsize)) {
      ncon = boxTetrahedron(con, margin, bpos, bmat, bsize, v, m->flex_radius[f_tet]);
    } else {
      const mjtNum* vertxpos_rod = d->flexvert_xpos + 3*m->flex_vertadr[f_rod];
      ncon = capsuleTetrahedron(con, margin, vertxpos_rod + 3*edata_rod[0],
                                vertxpos_rod + 3*edata_rod[1], m->flex_radius[f_rod],
                                v, m->flex_radius[f_tet]);
    }
    if (ncon < 0) {
      ncon = mjc_ConvexElem(m, d, con, -1, f1, e1, -1, f2, e2, margin);
    } else if (flip) {
      for (int i = 0; i < ncon; i++) {
        mju_scl3(con[i].normal, con[i].normal, -1);
      }
    }
  }

  // general convex collision
  else {
    ncon = mjc_ConvexElem(m, d, con, -1, f1, e1, -1, f2, e2, margin);
  }
  return ncon;
}
