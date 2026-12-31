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

// Continuous-collision geometry for deformables and rigid-body geom pairs; see header for scope.

#include "engine/engine_collision_continuous.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mjtype.h>
#include "engine/engine_collision_convex.h"
#include "engine/engine_collision_flex.h"
#include "engine/engine_collision_gjk.h"
#include "engine/engine_collision_primitive.h"
#include "engine/engine_collision_sdf.h"
#include "engine/engine_core_constraint.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"  // mj_atomic_add_size_t, mju_ctz64
#include "engine/engine_init.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"        // mj_arenaAllocByte, mjSTACKALLOC
#include "engine/engine_ray.h"
#include "engine/engine_thread.h"        // mju_numThread, mju_dispatch
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"

#define mjCONT_INF 1e30                           // sentinel distance for unbounded/empty queries
#define mjCONT_FIBHASH64 11400714819323198485ull  // 2^64 / phi multiplier for 64-bit table hashing
#define mjRIGID_CCD_MAXITER 16                    // directed conservative-advancement step cap
#ifdef mjUSESINGLE
#define mjCONT_EPS ((mjtNum)1.1920929e-7)         // float32 machine epsilon
#else
#define mjCONT_EPS ((mjtNum)2.220446049250313e-16)  // float64 machine epsilon
#endif


// point-triangle: distance, closest point cp, barycentric weights w of cp (for the barrier
// gradient).
mjtNum mjc_PtTri(const mjtNum* p, const mjtNum* a, const mjtNum* b, const mjtNum* c, mjtNum* cp,
                 mjtNum* w) {
  mjc_triWeights(w, p, a, b, c);
  for (int k=0; k < 3; k++) {
    cp[k] = w[0] * a[k] + w[1] * b[k] + w[2] * c[k];
  }
  mjtNum dd[3];
  mju_sub3(dd, p, cp);
  return mju_sqrt(mju_dot3(dd, dd));
}


// closest distance between segment p1p2 and segment q1q2; closest points cp1, cp2 and the segment
// parameters st = {s, t} (cp1 = p1+s*(p2-p1), cp2 = q1+t*(q2-q1)).
mjtNum mjc_SegSeg(const mjtNum* p1, const mjtNum* p2, const mjtNum* q1, const mjtNum* q2,
                  mjtNum* cp1, mjtNum* cp2, mjtNum* st) {
  mjtNum w[4];
  mjc_segWeights(w, p1, p2, q1, q2);
  st[0] = w[0];
  st[1] = w[1];
  for (int k=0; k < 3; k++) {
    cp1[k] = p1[k] + st[0] * (p2[k] - p1[k]);
    cp2[k] = q1[k] + st[1] * (q2[k] - q1[k]);
  }
  mjtNum dd[3];
  mju_sub3(dd, cp1, cp2);
  return mju_sqrt(mju_dot3(dd, dd));
}


// geom types mjc_GeomDist supports; a flex vertex has no continuous contact with the others
int mjc_GeomSupported(int type) {
  return type == mjGEOM_PLANE || type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE ||
         type == mjGEOM_ELLIPSOID || type == mjGEOM_CYLINDER || type == mjGEOM_BOX ||
         type == mjGEOM_MESH || type == mjGEOM_SDF;
}


// signed distance from a static geom's surface to world point x (positive outside) + optional
// outward unit normal n. Closed-form for plane/sphere/capsule/box, GJK for mesh/cylinder/ellipsoid,
// mjc_distance/mjc_gradient for sdf; returns +large (no contact) for other types.
mjtNum mjc_GeomDist(const mjModel* m, const mjData* d, int gi, const mjtNum* gpos,
                    const mjtNum* gmat, const mjtNum* x, mjtNum* n, mjtNum distmax) {
  int type = m->geom_type[gi];
  const mjtNum* size = m->geom_size + 3 * gi;
  mjtNum dx[3] = {x[0] - gpos[0], x[1] - gpos[1], x[2] - gpos[2]};
  if (n) {
    n[0] = 0;
    n[1] = 0;
    n[2] = 1;
  }

  if (type == mjGEOM_PLANE) {
    mjtNum pn[3] = {gmat[2], gmat[5], gmat[8]};  // local +z axis in world coords
    if (n) mju_copy3(n, pn);
    return mju_dot3(pn, dx);
  }
  if (type == mjGEOM_SPHERE) {
    mjtNum L = mju_sqrt(mju_dot3(dx, dx));
    if (L < (mjtNum)1e-12) {
      return -size[0];
    }
    if (n) mju_scl3(n, dx, 1 / L);
    return L - size[0];
  }
  mjtNum p[3];
  mju_mulMatTVec3(p, gmat, dx);  // world -> geom-local
  mjtNum nl[3] = {0, 0, 0}, dist;
  if (type == mjGEOM_CAPSULE) {
    mjtNum hz = size[1], zc = p[2] > hz ? hz : (p[2] < -hz ? -hz : p[2]);
    mjtNum q[3] = {p[0], p[1], p[2] - zc};  // vector from nearest axis point
    mjtNum L = mju_sqrt(mju_dot3(q, q));
    if (L < (mjtNum)1e-12) {
      nl[0] = 1;
    } else {
      mju_scl3(nl, q, 1 / L);
    }
    dist = L - size[0];
  } else if (type == mjGEOM_BOX) {
    mjtNum q[3];
    int outside = 0;
    for (int k=0; k < 3; k++) {
      mjtNum c = p[k] > size[k] ? size[k] : (p[k] < -size[k] ? -size[k] : p[k]);
      q[k] = p[k] - c;
      if (q[k] != 0) outside = 1;
    }
    if (outside) {
      mjtNum L = mju_sqrt(mju_dot3(q, q));
      dist = L;
      mju_scl3(nl, q, 1 / L);
    } else {  // inside: least-penetration face
      int ax = 0;
      mjtNum best = mjCONT_INF;
      for (int k=0; k < 3; k++) {
        mjtNum pen = size[k] - (p[k] < 0 ? -p[k] : p[k]);
        if (pen < best) {
          best = pen;
          ax = k;
        }
      }
      dist = -best;
      nl[ax] = p[ax] > 0 ? 1 : -1;
    }
  } else if (type == mjGEOM_MESH || type == mjGEOM_CYLINDER || type == mjGEOM_ELLIPSOID) {
    if (type == mjGEOM_MESH && m->mesh_polynum[m->geom_dataid[gi]] <= 0) {
      return mjCONT_INF;
    }
    mjCCDObj obj_pt = {.pos = {x[0], x[1], x[2]}, .support = mjc_pointSupport};
    mjCCDObj obj_geom;
    mjc_initCCDObj(&obj_geom, m, NULL, gi, 0);
    mju_copy3(obj_geom.pos, gpos);
    mju_copy9(obj_geom.mat, gmat);

    mjtNum x1[3] = {x[0], x[1], x[2]};
    mjtNum x2[3] = {gpos[0], gpos[1], gpos[2]};
    mjtNum gdist = mjc_gjk(&obj_pt, &obj_geom, x1, x2, distmax, m->opt.ccd_tolerance,
                           m->opt.ccd_iterations);
    if (gdist > distmax) {
      return mjCONT_INF;
    }
    if (gdist > 0) {
      mjtNum diff[3] = {x[0] - x2[0], x[1] - x2[1], x[2] - x2[2]};
      if (mju_normalize3(diff) > 0) {
        if (n) mju_copy3(n, diff);
        return gdist;
      }
    }

    // inside or on surface: closed-form penetration depth and outward normal
    if (type == mjGEOM_MESH) {
      int meshid = m->geom_dataid[gi];
      const float* vbase = m->mesh_vert + 3 * m->mesh_vertadr[meshid];
      int polyadr = m->mesh_polyadr[meshid], pn = m->mesh_polynum[meshid];
      dist = -mjCONT_INF;
      const mjtNum* bestn = m->mesh_polynormal + 3 * polyadr;
      for (int i = 0; i < pn; i++) {
        const mjtNum* pnl = m->mesh_polynormal + 3 * (polyadr + i);
        const float* v0 = vbase + 3 * m->mesh_polyvert[m->mesh_polyvertadr[polyadr+i]];
        mjtNum c = pnl[0] * v0[0] + pnl[1] * v0[1] + pnl[2] * v0[2];
        mjtNum dd = mju_dot3(pnl, p) - c;
        if (dd > dist) {
          dist = dd;
          bestn = pnl;
        }
      }
      mju_copy3(nl, bestn);
    } else if (type == mjGEOM_CYLINDER) {
      mjtNum r = mju_sqrt(p[0] * p[0] + p[1] * p[1]);
      mjtNum pr = size[0] - r;
      mjtNum pz = size[1] - mju_abs(p[2]);
      if (pr < pz) {
        dist = -pr;
        if (r > mjMINVAL) {
          nl[0] = p[0] / r;
          nl[1] = p[1] / r;
        } else {
          nl[0] = 1;
        }
      } else {
        dist = -pz;
        nl[2] = p[2] >= 0 ? 1 : -1;
      }
    } else {
      // approximate ellipsoid penetration depth and normal
      mjtNum q[3] = {p[0] / size[0], p[1] / size[1], p[2] / size[2]};
      mjtNum qnorm = mju_norm3(q);
      mjtNum smin = mju_min(size[0], mju_min(size[1], size[2]));
      dist = (qnorm - 1) * smin;
      nl[0] = p[0] / (size[0] * size[0]);
      nl[1] = p[1] / (size[1] * size[1]);
      nl[2] = p[2] / (size[2] * size[2]);
      if (mju_normalize3(nl) == 0) {
        nl[0] = 0;
        nl[2] = 1;
      }
    }
  } else if (type == mjGEOM_SDF) {
    int inst = m->geom_plugin[gi];
    if (inst < 0) {
      int meshid = m->geom_dataid[gi];
      if (meshid < 0 || m->mesh_octadr[meshid] < 0) {
        return mjCONT_INF;
      }
      if (distmax < mjCONT_INF) {
        const mjtNum* la = m->geom_aabb + 6 * gi;
        mjtNum q2 = 0;
        for (int k=0; k < 3; k++) {
          mjtNum dk = mju_abs(p[k] - la[k]) - la[3 + k];
          if (dk > 0) q2 += dk * dk;
        }
        mjtNum dmax = distmax > 0 ? distmax : 0;
        if (q2 > dmax * dmax) {
          return mjCONT_INF;
        }
      }
    } else if (!d) {
      return mjCONT_INF;
    }
    mjSDF sdf;
    int id;
    const mjpPlugin* plugin;
    mjtGeom geomtype;
    mjc_initSingleSDF(&sdf, &id, &plugin, &geomtype, m, gi);
    if (inst >= 0 && !plugin) {
      return mjCONT_INF;
    }
    dist = mjc_distance(m, d, &sdf, p);
    if (mju_isBad(dist) || dist > distmax) {
      return mjCONT_INF;
    }
    if (n) {
      mjc_gradient(m, d, &sdf, nl, p);
      if (mju_isBad(nl[0]) || mju_isBad(nl[1]) || mju_isBad(nl[2]) ||
          mju_normalize3(nl) < mjMINVAL) {
        nl[0] = 0;
        nl[1] = 0;
        nl[2] = 1;
      }
    }
  } else {
    return mjCONT_INF;  // unsupported geom -> no barrier
  }
  if (n) mju_mulMatVec3(n, gmat, nl);  // geom-local normal -> world
  return dist;
}


// the radius a geom's features carry: a sphere's center and a capsule's axis stand that far
// inside the surface; a box's or mesh's corners and edges lie on it
static mjtNum featRadius(const mjModel* m, int gi) {
  if (gi < 0) return 0;
  int type = m->geom_type[gi];
  return (type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE) ? m->geom_size[3*gi] : 0;
}


// a cylinder or ellipsoid has no corners or straight edges, so its features are those of a wireframe
// inscribed in it: rings of WIRE_NSEG points around the local z axis, joined by lines along the
// surface. A cylinder has a ring on each rim. An ellipsoid has its poles and, between them, a ring
// at each multiple of the same angle, 2*pi/WIRE_NSEG. Every point lies on the surface, so no
// feature reaches out of the geom, and the flats between them lie inside it by at most 2% of the
// cylinder's radius and 4% of the ellipsoid's semi-axes.
#define WIRE_NSEG 16

// cosine of k*2*pi/WIRE_NSEG; the sine is the cosine a quarter turn earlier
static const mjtNum wireCos[WIRE_NSEG] = {
     1,  0.92387953251128675613,  0.70710678118654752440,  0.38268343236508977173,
     0, -0.38268343236508977173, -0.70710678118654752440, -0.92387953251128675613,
    -1, -0.92387953251128675613, -0.70710678118654752440, -0.38268343236508977173,
     0,  0.38268343236508977173,  0.70710678118654752440,  0.92387953251128675613
};
static inline mjtNum wireSin(int k) {
  return wireCos[(k + 3*WIRE_NSEG/4) % WIRE_NSEG];
}


// number of rings in the wireframe of a geom type, 0 if it has none
static inline int wireRings(int type) {
  return type == mjGEOM_CYLINDER ? 2 : (type == mjGEOM_ELLIPSOID ? WIRE_NSEG/2 - 1 : 0);
}


// world-space point k of a ring in the wireframe of geom gi, rings ordered along local z; for an
// ellipsoid the rings before the first and after the last are its poles
static void wirePoint(mjtNum* out, const mjModel* m, int gi, const mjtNum* gpos,
                      const mjtNum* gmat, int ring, int k) {
  const mjtNum* size = m->geom_size + 3 * gi;
  mjtNum loc[3];
  if (m->geom_type[gi] == mjGEOM_CYLINDER) {
    loc[0] = size[0] * wireCos[k];
    loc[1] = size[0] * wireSin(k);
    loc[2] = ring ? size[1] : -size[1];
  } else {
    loc[0] = size[0] * wireSin(ring + 1) * wireCos[k];
    loc[1] = size[1] * wireSin(ring + 1) * wireSin(k);
    loc[2] = -size[2] * wireCos[ring + 1];
  }
  mju_mulMatVec3(out, gmat, loc);
  mju_addTo3(out, gpos);
}


// scale at which the regular WIRE_NSEG-gon inscribed in the unit circle, with a corner on each
// half-axis, passes through (x, y): below 1 inside the polygon, 1 on it, above 1 outside
static mjtNum wireGauge(mjtNum x, mjtNum y) {
  mjtNum scale = 0;
  x = mju_abs(x);
  y = mju_abs(y);
  for (int k=0; k < WIRE_NSEG/4; k++) {
    mjtNum side = x * (wireSin(k+1) - wireSin(k)) + y * (wireCos[k] - wireCos[k+1]);
    scale = mju_max(scale, side / wireSin(1));
  }
  return scale;
}


// whether world point x lies inside the wireframe of geom gi or on it, up to a relative rounding
// margin (0 if the geom has none). The rings of an ellipsoid are polygons, and the profile they are
// stacked along is the same polygon.
static int insideWire(const mjModel* m, int gi, const mjtNum* gpos, const mjtNum* gmat,
                      const mjtNum* x) {
  int type = m->geom_type[gi];
  if (!wireRings(type)) return 0;
  const mjtNum* size = m->geom_size + 3 * gi;
  const mjtNum one = 1 + (mjtNum)1e-5;
  mjtNum dx[3], p[3];
  mju_sub3(dx, x, gpos);
  mju_mulMatTVec3(p, gmat, dx);
  if (type == mjGEOM_CYLINDER) {
    mjtNum r = mju_max(size[0], mjMINVAL);
    return mju_abs(p[2]) <= size[1] * one && wireGauge(p[0] / r, p[1] / r) <= one;
  }
  for (int k=0; k < 3; k++) p[k] /= mju_max(size[k], mjMINVAL);
  return wireGauge(wireGauge(p[0], p[1]), p[2]) <= one;
}


// world-space VERTICES of a static geom (the features that can poke through a flex triangle
// between its vertices): box -> 8 corners; mesh -> all its vertices; sphere -> its center;
// capsule -> its two axis endpoints (both carrying the geom's radius, see featRadius); cylinder
// and ellipsoid -> the points of their wireframe; the plane and sdf none. Returns the count.
int mjc_GeomVerts(const mjModel* m, int gi, const mjtNum* gpos, const mjtNum* gmat, mjtNum* out) {
  int type = m->geom_type[gi];
  if (type == mjGEOM_SPHERE) {
    for (int k=0; k < 3; k++) out[k] = gpos[k];
    return 1;
  }
  if (type == mjGEOM_CAPSULE) {
    mjtNum axis[3] = {0, 0, m->geom_size[3*gi+1]}, wa[3];  // half-length along the local z
    mju_mulMatVec3(wa, gmat, axis);
    for (int k=0; k < 3; k++) {
      out[k] = gpos[k] - wa[k];
      out[3+k] = gpos[k] + wa[k];
    }
    return 2;
  }
  if (type == mjGEOM_BOX) {
    const mjtNum* size = m->geom_size + 3 * gi;
    int n = 0;
    for (int sx=-1; sx <= 1; sx += 2)
      for (int sy=-1; sy <= 1; sy += 2)
        for (int sz=-1; sz <= 1; sz += 2) {
          mjtNum loc[3] = {sx * size[0], sy * size[1], sz * size[2]}, wc[3];
          mju_mulMatVec3(wc, gmat, loc);
          for (int k=0; k < 3; k++) out[3*n+k] = gpos[k] + wc[k];
          n++;
        }
    return n;
  }
  if (type == mjGEOM_MESH) {
    int mid = m->geom_dataid[gi], nv = m->mesh_vertnum[mid];
    const float* vb = m->mesh_vert + 3 * m->mesh_vertadr[mid];
    for (int i=0; i < nv; i++) {
      mjtNum lv[3] = {vb[3*i], vb[3*i+1], vb[3*i+2]}, wv[3];
      mju_mulMatVec3(wv, gmat, lv);
      for (int k=0; k < 3; k++) out[3*i+k] = gpos[k] + wv[k];
    }
    return nv;
  }
  if (wireRings(type)) {
    int nring = wireRings(type), n = 0;
    for (int ring=0; ring < nring; ring++)
      for (int k=0; k < WIRE_NSEG; k++) {
        wirePoint(out + 3 * n++, m, gi, gpos, gmat, ring, k);
      }
    if (type == mjGEOM_ELLIPSOID) {
      wirePoint(out + 3 * n++, m, gi, gpos, gmat, -1, 0);
      wirePoint(out + 3 * n++, m, gi, gpos, gmat, nring, 0);
    }
    return n;
  }
  return 0;
}


// world-space EDGES of a static geom (a geom edge can slice through a flex triangle between flex
// vertices): box -> 12 edges; mesh -> its convex-polygon edges (deduped: each shared edge emitted
// once, by the polygon traversing it low->high index); capsule -> its axis (carrying the geom's
// radius, see featRadius); cylinder and ellipsoid -> the lines of their wireframe. Each edge = two
// endpoints. Returns count.
int mjc_GeomEdges(const mjModel* m, int gi, const mjtNum* gpos, const mjtNum* gmat, mjtNum* out) {
  int type = m->geom_type[gi];
  if (type == mjGEOM_CAPSULE) {
    return mjc_GeomVerts(m, gi, gpos, gmat, out) == 2 ? 1 : 0;  // the two endpoints, one edge
  }
  if (type == mjGEOM_BOX) {
    const mjtNum* size = m->geom_size + 3 * gi;
    int n = 0;
    for (int axis=0; axis < 3; axis++) {
      int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
      for (int s1=-1; s1 <= 1; s1 += 2)
        for (int s2=-1; s2 <= 1; s2 += 2) {
          mjtNum lo[3], hi[3], w1[3], w2[3];
          lo[axis] = -size[axis];
          hi[axis] = size[axis];
          lo[a1] = hi[a1] = s1 * size[a1];
          lo[a2] = hi[a2] = s2 * size[a2];
          mju_mulMatVec3(w1, gmat, lo);
          mju_mulMatVec3(w2, gmat, hi);
          for (int k=0; k < 3; k++) {
            out[6 * n + k] = gpos[k] + w1[k];
            out[6 * n + 3 + k] = gpos[k] + w2[k];
          }
          n++;
        }
    }
    return n;
  }
  if (type == mjGEOM_MESH) {
    int mid = m->geom_dataid[gi];
    const float* vb = m->mesh_vert + 3 * m->mesh_vertadr[mid];
    int pa = m->mesh_polyadr[mid], pn = m->mesh_polynum[mid], n = 0;
    for (int p=0; p < pn; p++) {
      int adr = m->mesh_polyvertadr[pa+p], nvp = m->mesh_polyvertnum[pa+p];
      for (int j=0; j < nvp; j++) {
        int a = m->mesh_polyvert[adr + j], b = m->mesh_polyvert[adr + (j + 1) % nvp];
        if (a >= b) continue;  // dedup: emit each hull edge once (the low->high traversal)
        mjtNum la[3] = {vb[3*a], vb[3*a+1], vb[3*a+2]},
               lb[3] = {vb[3*b], vb[3*b+1], vb[3*b+2]}, wa[3], wb[3];
        mju_mulMatVec3(wa, gmat, la);
        mju_mulMatVec3(wb, gmat, lb);
        for (int k=0; k < 3; k++) {
          out[6 * n + k] = gpos[k] + wa[k];
          out[6 * n + 3 + k] = gpos[k] + wb[k];
        }
        n++;
      }
    }
    return n;
  }
  if (wireRings(type)) {
    int nring = wireRings(type), n = 0;

    // around each ring
    for (int ring=0; ring < nring; ring++)
      for (int k=0; k < WIRE_NSEG; k++) {
        wirePoint(out + 6 * n, m, gi, gpos, gmat, ring, k);
        wirePoint(out + 6 * n++ + 3, m, gi, gpos, gmat, ring, (k + 1) % WIRE_NSEG);
      }

    // from ring to ring, and to the poles of an ellipsoid
    int pole = type == mjGEOM_ELLIPSOID;
    for (int ring=-pole; ring < nring - 1 + pole; ring++)
      for (int k=0; k < WIRE_NSEG; k++) {
        wirePoint(out + 6 * n, m, gi, gpos, gmat, ring, k);
        wirePoint(out + 6 * n++ + 3, m, gi, gpos, gmat, ring + 1, k);
      }
    return n;
  }
  return 0;
}


// contact standoff from a pair's detection band: the rest gap min(band, cap). See the header for
// the standoff/band semantics; cap is the caller's skin thickness ceiling.
mjtNum mjc_standoff(mjtNum band, mjtNum cap) {
  return band < cap ? band : cap;
}


// unit gap normal from a closest-point pair. Coincident features (dd == 0) have no defined
// direction, so the normal is zeroed and the contact goes inert for this linearization instead of
// emitting NaN; it is re-linearized at the next configuration. The CCD certificate keeps dd > 0,
// so this only guards configurations that are already degenerate on entry.
static void gapNormal(mjtNum* n, const mjtNum* p1, const mjtNum* p2, mjtNum dd) {
  if (dd < mjMINVAL) {
    n[0] = n[1] = n[2] = 0;
    return;
  }
  for (int k=0; k < 3; k++) n[k] = (p1[k] - p2[k]) / dd;
}


// gap g of a contact at configuration x, plus the barrier gradient direction n, the involved flex
// vertices idv[*nidx] and their weights cw (dg/d(vertex_p) = cw[p]*n). gv/ge are the precomputed
// world-space static-geom corners/edges. Single source of the per-type contact geometry.
// The engine's collision generators only emit an mjContact (dist/normal); this returns gap + normal
// + barycentric weights cw (dg/dx) for the barrier gradient/Hessian, which they do not expose.
mjtNum mjc_pairGap(const mjcFlexPair* pair, const mjModel* m, const mjData* d, const mjtNum* x,
                  const mjtNum* gv, const mjtNum* ge, const mjtNum* radii, mjtNum* n,
                  int* idv, mjtNum* cw, int* nidx, mjtNum cutoff) {
  switch (pair->type) {
    case mjcFLEX_VERT_TRI: {  // flex self-contact or cross-flex (vertex v vs triangle A,B,C)
      int v = pair->idx[0], A = pair->idx[1], B = pair->idx[2], C = pair->idx[3];
      mjtNum cp[3], w[3], dd = mjc_PtTri(&x[3*v], &x[3*A], &x[3*B], &x[3*C], cp, w);
      gapNormal(n, &x[3*v], cp, dd);
      idv[0] = v;
      idv[1] = A;
      idv[2] = B;
      idv[3] = C;
      cw[0] = 1;
      cw[1] = -w[0];
      cw[2] = -w[1];
      cw[3] = -w[2];
      *nidx = 4;
      return dd;  // MIDSURFACE distance: radii NOT subtracted (delta unchanged; see header)
    }
    case mjcFLEX_EDGE_EDGE: {  // edge a1b1 against edge a2b2: flex self OR cross-flex
      int a1 = pair->idx[0], b1 = pair->idx[1], a2 = pair->idx[2], b2 = pair->idx[3];
      mjtNum cp1[3], cp2[3], st[2],
          dd = mjc_SegSeg(&x[3*a1], &x[3*b1], &x[3*a2], &x[3*b2], cp1, cp2, st);
      gapNormal(n, cp1, cp2, dd);
      idv[0] = a1;
      idv[1] = b1;
      idv[2] = a2;
      idv[3] = b2;
      cw[0] = 1 - st[0];
      cw[1] = st[0];
      cw[2] = -(1 - st[1]);
      cw[3] = -st[1];
      *nidx = 4;
      return dd;  // MIDSURFACE distance: radii NOT subtracted (delta unchanged; see header)
    }
    case mjcFLEX_VERT_GEOM: {  // flex vertex v vs static geom g surface
      int v = pair->idx[0], gi = pair->g;
      mjtNum dd = mjc_GeomDist(m, d, gi, d->geom_xpos + 3 * gi, d->geom_xmat + 9 * gi, &x[3*v], n,
                               cutoff + radii[v]);
      idv[0] = v;
      cw[0] = 1;
      *nidx = 1;
      return dd;  // MIDSURFACE distance: radii NOT subtracted (delta unchanged; see header)
    }
    case mjcGEOM_CORNER_TRI: {  // static geom corner gv[idx0] vs flex triangle A,B,C
      const mjtNum* corner = &gv[3 * pair->idx[0]];
      int A = pair->idx[1], B = pair->idx[2], C = pair->idx[3];
      mjtNum cp[3], w[3], dd = mjc_PtTri(corner, &x[3*A], &x[3*B], &x[3*C], cp, w);
      gapNormal(n, corner, cp, dd);
      idv[0] = A;
      idv[1] = B;
      idv[2] = C;
      cw[0] = -w[0];
      cw[1] = -w[1];
      cw[2] = -w[2];
      *nidx = 3;

      // MIDSURFACE distance: flex radii NOT subtracted (delta unchanged; see header); the geom's
      // own radius is, for a sphere center or capsule endpoint standing in for a corner
      return dd - featRadius(m, pair->g);
    }
    case mjcGEOM_EDGE_EDGE:
    case mjcGEOM_CORNER_EDGE: {  // static geom edge or corner/sphere center vs flex edge a,b
      const mjtNum* p1 = (pair->type == mjcGEOM_EDGE_EDGE) ? &ge[6*pair->idx[0]]
                                                           : &gv[3*pair->idx[0]];
      const mjtNum* p2 = (pair->type == mjcGEOM_EDGE_EDGE) ? p1 + 3 : p1;
      int a = pair->idx[1], b = pair->idx[2];
      mjtNum cp1[3], cp2[3], st[2], dd = mjc_SegSeg(p1, p2, &x[3*a], &x[3*b], cp1, cp2, st);
      gapNormal(n, cp1, cp2, dd);
      idv[0] = a;
      idv[1] = b;
      cw[0] = -(1 - st[1]);
      cw[1] = -st[1];
      *nidx = 2;
      return dd - featRadius(m, pair->g);  // as above, a sphere center or capsule axis feature
    }
    default:
      mju_error("mjc_pairGap: unknown pair type %d", pair->type);
      return 0;
  }
}


// copy flex pair vertices and return number of vertices; geom features (fixed)
// are excluded -- types 3-5 store the feature index in idx[0] (geom id is in
// pair->g), so the flex vertices start at idx[1]
int mjc_pairVerts(int* v, const mjcFlexPair* pair) {
  int nv = 2, off = 0;
  switch (pair->type) {
    case mjcFLEX_VERT_TRI:
    case mjcFLEX_EDGE_EDGE:
      nv = 4;
      break;
    case mjcFLEX_VERT_GEOM:
      nv = 1;
      break;
    case mjcGEOM_CORNER_TRI:
      nv = 3;
      off = 1;
      break;
    case mjcGEOM_EDGE_EDGE:
    case mjcGEOM_CORNER_EDGE:
      nv = 2;
      off = 1;
      break;
  }

  for (int i = 0; i < nv; i++) {
    v[i] = pair->idx[off+i];
  }
  return nv;
}


// per-contact barrier activation distance d_hat. Never exceeds the global band, but shrinks to the
// thinnest participating positive radius: a thin flex (e.g. a drawstring sitting in a thick bag's
// sleeve) then gets a proportionally thin barrier zone instead of resting deep inside the thick
// neighbor's zone (which keeps it permanently active + ratchets kappa -> ill-conditioned). Zero
// radii are ignored when another participant carries a positive radius so mixed pairs do not
// collapse the band to zero. Geom features carry no radius (excluded by mjc_pairVerts), so
// geom/flex and sphere/flex contacts keep the global band.
mjtNum mjc_pairBand(const mjcFlexPair* pair, const mjtNum* radii, mjtNum band) {
  int vv[4];
  int nvv = mjc_pairVerts(vv, pair);
  mjtNum g = band;
  int has_pos = 0;
  for (int q=0; q < nvv; q++) {
    if (radii[vv[q]] > 0) has_pos = 1;
  }
  for (int q=0; q < nvv; q++) {
    if ((!has_pos || radii[vv[q]] > 0) && radii[vv[q]] < g) {
      g = radii[vv[q]];
    }
  }
  return g;
}


// conservative upper bound on pairBand4 for a query feature with positive-or-zero max radius r
// against a flex whose max vertex radius is rmax_other (other_pos == 1 when every vertex of that
// flex has strictly positive radius; otherwise an all-zero target preserves r under mjc_pairBand)
static inline mjtNum pairBandUpper(mjtNum r, mjtNum rmax_other, int other_pos, mjtNum band) {
  mjtNum rb = r > 0 ? (other_pos ? mju_min(r, rmax_other) : r) : rmax_other;
  return rb > 0 ? mju_min(band, rb) : 0;
}


// conservative upper bound on the effective radius passed to pairBandUpper for a pair of flexes
// (pos == 1 when every vertex of that flex has strictly positive radius)
static inline mjtNum pairBandFlexMax(int pos_k, mjtNum rmax_k, int pos_j, mjtNum rmax_j) {
  if (pos_k && pos_j) return mju_min(rmax_k, rmax_j);
  if (pos_k) return rmax_k;
  if (pos_j) return rmax_j;
  return mju_max(rmax_k, rmax_j);
}


// L1 norm of a 3-vector (for conservative floating-point rounding scales)
static inline mjtNum vec3L1(const mjtNum v[3]) {
  return mju_abs(v[0]) + mju_abs(v[1]) + mju_abs(v[2]);
}


// validate and renormalize a candidate unit separating normal; returns 1 on success
static inline int unitSepNormal(mjtNum n[3]) {
  mjtNum n2 = mju_dot3(n, n);
  if (!isfinite(n2) || n2 < (mjtNum)0.99 || n2 > (mjtNum)1.01) return 0;
  mjtNum inv = (mjtNum)1.0 / mju_sqrt(n2);
  n[0] *= inv;
  n[1] *= inv;
  n[2] *= inv;
  return isfinite(n[0]) && isfinite(n[1]) && isfinite(n[2]);
}


// certified lower bound g_n on point-triangle surface gap along unit normal n (tri -> p),
// subtracting O(eps_mach) dot-product and coordinate rounding slack
static inline mjtNum ptTriSep(const mjtNum n[3], const mjtNum p[3], const mjtNum a[3],
                              const mjtNum b[3], const mjtNum c[3], mjtNum feat_rad,
                              mjtNum* slack_out) {
  mjtNum r0[3], r1[3], r2[3];
  mju_sub3(r0, a, p);
  mju_sub3(r1, b, p);
  mju_sub3(r2, c, p);
  mjtNum d0 = mju_dot3(n, r0);
  mjtNum d1 = mju_dot3(n, r1);
  mjtNum d2 = mju_dot3(n, r2);
  if (!isfinite(d0) || !isfinite(d1) || !isfinite(d2)) return -mjCONT_INF;
  mjtNum mx = d0 > d1 ? d0 : d1;
  if (d2 > mx) mx = d2;
  mjtNum span = vec3L1(r0), s1 = vec3L1(r1), s2 = vec3L1(r2);
  if (s1 > span) span = s1;
  if (s2 > span) span = s2;
  mjtNum pscale = vec3L1(p), pa = vec3L1(a), pb = vec3L1(b), pc = vec3L1(c);
  if (pa > pscale) pscale = pa;
  if (pb > pscale) pscale = pb;
  if (pc > pscale) pscale = pc;
  mjtNum slack = (mjtNum)16.0 * mjCONT_EPS * (span + feat_rad) + (mjtNum)4.0 * mjCONT_EPS * pscale;
  mjtNum gn = -mx - feat_rad - slack;
  if (!isfinite(gn)) return -mjCONT_INF;
  if (slack_out) *slack_out = slack;
  return gn;
}


// certify point-triangle separating normal n_out (trying the oriented face normal for strictly
// interior hits so tight float32 slides away from the origin stay on the fast path)
static inline mjtNum certifyPtTri(mjtNum n_out[3], const mjtNum p[3], const mjtNum a[3],
                                  const mjtNum b[3], const mjtNum c[3], const mjtNum w[3],
                                  mjtNum dd, mjtNum feat_rad, mjtNum* slack_out) {
  mjtNum slack = 0;
  mjtNum gn = unitSepNormal(n_out) ? ptTriSep(n_out, p, a, b, c, feat_rad, &slack) : -mjCONT_INF;
  if (w[0] > 0 && w[1] > 0 && w[2] > 0) {
    mjtNum e1[3], e2[3], nf[3], pa[3];
    mju_sub3(e1, b, a);
    mju_sub3(e2, c, a);
    mji_cross(nf, e1, e2);
    mjtNum nf2 = mju_dot3(nf, nf);
    if (isfinite(nf2) && nf2 > 0) {
      mjtNum inv = (mjtNum)1.0 / mju_sqrt(nf2);
      mju_scl3(nf, nf, inv);
      mju_sub3(pa, p, a);
      if (mju_dot3(nf, pa) < 0) mju_scl3(nf, nf, -1);
      if (unitSepNormal(nf)) {
        mjtNum sf = 0;
        mjtNum gnf = ptTriSep(nf, p, a, b, c, feat_rad, &sf);
        if (gnf > gn) {
          mju_copy3(n_out, nf);
          gn = gnf;
          slack = sf;
        }
      }
    }
  }
  mjtNum g = dd - feat_rad;
  if (gn > g) gn = g;
  if (slack_out) *slack_out = slack;
  return gn;
}


// certified lower bound g_n on segment-segment surface gap along unit normal n ([b0,b1] -> [a0,a1])
static inline mjtNum certifySegSeg(mjtNum n_out[3], const mjtNum a0[3], const mjtNum a1[3],
                                   const mjtNum b0[3], const mjtNum b1[3], mjtNum dd,
                                   mjtNum feat_rad, mjtNum* slack_out) {
  if (!unitSepNormal(n_out)) return -mjCONT_INF;
  mjtNum ra1[3], rb0[3], rb1[3];
  mju_sub3(ra1, a1, a0);
  mju_sub3(rb0, b0, a0);
  mju_sub3(rb1, b1, a0);
  mjtNum da1 = mju_dot3(n_out, ra1);
  mjtNum db0 = mju_dot3(n_out, rb0);
  mjtNum db1 = mju_dot3(n_out, rb1);
  if (!isfinite(da1) || !isfinite(db0) || !isfinite(db1)) return -mjCONT_INF;
  mjtNum mn_a = da1 < 0 ? da1 : 0;
  mjtNum mx_b = db0 > db1 ? db0 : db1;
  mjtNum span = vec3L1(ra1), sb0 = vec3L1(rb0), sb1 = vec3L1(rb1);
  if (sb0 > span) span = sb0;
  if (sb1 > span) span = sb1;
  mjtNum pscale = vec3L1(a0), pa1 = vec3L1(a1), pb0 = vec3L1(b0), pb1 = vec3L1(b1);
  if (pa1 > pscale) pscale = pa1;
  if (pb0 > pscale) pscale = pb0;
  if (pb1 > pscale) pscale = pb1;
  mjtNum slack = (mjtNum)16.0 * mjCONT_EPS * (span + feat_rad) + (mjtNum)4.0 * mjCONT_EPS * pscale;
  mjtNum gn = (mn_a - mx_b) - feat_rad - slack;
  if (!isfinite(gn)) return -mjCONT_INF;
  mjtNum g = dd - feat_rad;
  if (gn > g) gn = g;
  if (slack_out) *slack_out = slack;
  return gn;
}


// certified lower bound g_n on point-vs-closed-form-convex-geom gap along unit normal n
static inline mjtNum certifyGeom(mjtNum n_out[3], const mjModel* m, int gi, const mjtNum gpos[3],
                                 const mjtNum gmat[9], const mjtNum p[3], mjtNum dd,
                                 mjtNum* slack_out) {
  int type = m->geom_type[gi];
  const mjtNum* size = m->geom_size + 3*gi;
  if (type == mjGEOM_PLANE) {
    n_out[0] = gmat[2];
    n_out[1] = gmat[5];
    n_out[2] = gmat[8];
  }
  if (!unitSepNormal(n_out)) return -mjCONT_INF;
  mjtNum diff[3];
  mju_sub3(diff, p, gpos);
  mjtNum proj = mju_dot3(n_out, diff);
  mjtNum span = vec3L1(diff);
  mjtNum pscale = vec3L1(p), pg = vec3L1(gpos);
  if (pg > pscale) pscale = pg;
  mjtNum sup = 0;
  if (type == mjGEOM_SPHERE) {
    sup = size[0];
    span += size[0];
  } else if (type == mjGEOM_CAPSULE) {
    mjtNum nl[3];
    mju_mulMatTVec3(nl, gmat, n_out);
    sup = size[0] + size[1] * mju_abs(nl[2]);
    span += size[0] + size[1];
  } else if (type == mjGEOM_BOX) {
    mjtNum nl[3];
    mju_mulMatTVec3(nl, gmat, n_out);
    sup = size[0] * mju_abs(nl[0]) + size[1] * mju_abs(nl[1]) + size[2] * mju_abs(nl[2]);
    span += size[0] + size[1] + size[2];
  } else if (type != mjGEOM_PLANE) {
    return -mjCONT_INF;
  }
  mjtNum slack = (mjtNum)16.0 * mjCONT_EPS * span + (mjtNum)4.0 * mjCONT_EPS * pscale;
  mjtNum gn = proj - sup - slack;
  if (!isfinite(gn)) return -mjCONT_INF;
  if (gn > dd) gn = dd;
  if (slack_out) *slack_out = slack;
  return gn;
}


// surface gap (plus optional certified unit separating normal n_out, lower bound gn_out, and
// rounding slack slack_out) of a contact with its flex vertices advanced by t*dxw (geom features
// fixed); for CCD conservative advancement (recomputes the closest feature at the advanced
// configuration). The engine has no advanced-configuration gap evaluator for conservative
// advancement (mjc_ccd is single-config).
static mjtNum conGapAdv(const mjcFlexPair* con, const mjModel* m, const mjData* d, const mjtNum* x,
                        const mjtNum* dxw, mjtNum t, const mjtNum* gv, const mjtNum* ge,
                        const mjtNum* radii, mjtNum* n_out, mjtNum* gn_out, mjtNum* slack_out) {
  int v[4];
  int nv = mjc_pairVerts(v, con);
  mjtNum P[4][3];
  if (gn_out) *gn_out = -mjCONT_INF;
  if (slack_out) *slack_out = 0;

  // the conditional keeps the multiply-add from being contracted into an FMA, so a point's
  // advanced position is bit for bit what it was when the displacement was indexed per free dof
  for (int q=0; q < nv; q++)
    for (int k=0; k < 3; k++) {
      mjtNum dk = dxw[3*v[q]+k];
      P[q][k] = x[3*v[q]+k] + (dk != 0 ? t * dk : 0);
    }
  mjtNum cp[3], w[3], c1[3], c2[3], st[2];
  switch (con->type) {
    case mjcFLEX_VERT_TRI: {
      mjtNum dd = mjc_PtTri(P[0], P[1], P[2], P[3], cp, w);  // midsurface, matching mjc_pairGap
      if (n_out) {
        gapNormal(n_out, P[0], cp, dd);
        if (gn_out) *gn_out = certifyPtTri(n_out, P[0], P[1], P[2], P[3], w, dd, 0, slack_out);
      }
      return dd;
    }
    case mjcFLEX_EDGE_EDGE: {
      // midsurface, matching mjc_pairGap
      mjtNum dd = mjc_SegSeg(P[0], P[1], P[2], P[3], c1, c2, st);
      if (n_out) {
        gapNormal(n_out, c1, c2, dd);
        if (gn_out) *gn_out = certifySegSeg(n_out, P[0], P[1], P[2], P[3], dd, 0, slack_out);
      }
      return dd;
    }
    case mjcFLEX_VERT_GEOM: {
      const mjtNum* gpos = d->geom_xpos + 3*con->g;
      const mjtNum* gmat = d->geom_xmat + 9*con->g;
      mjtNum dd = mjc_GeomDist(m, d, con->g, gpos, gmat, P[0], n_out, mjCONT_INF);
      if (n_out && gn_out) {
        *gn_out = certifyGeom(n_out, m, con->g, gpos, gmat, P[0], dd, slack_out);
      }
      return dd;
    }
    case mjcGEOM_CORNER_TRI: {  // midsurface less the feature's radius, matching mjc_pairGap
      const mjtNum* corner = &gv[3*con->idx[0]];
      mjtNum fr = featRadius(m, con->g);
      mjtNum dd = mjc_PtTri(corner, P[0], P[1], P[2], cp, w);
      if (n_out) {
        gapNormal(n_out, corner, cp, dd);
        if (gn_out) *gn_out = certifyPtTri(n_out, corner, P[0], P[1], P[2], w, dd, fr, slack_out);
      }
      return dd - fr;
    }
    case mjcGEOM_EDGE_EDGE: {
      const mjtNum* eg = &ge[6*con->idx[0]];
      mjtNum fr = featRadius(m, con->g);
      mjtNum dd = mjc_SegSeg(eg, eg + 3, P[0], P[1], c1, c2, st);
      if (n_out) {
        gapNormal(n_out, c1, c2, dd);
        if (gn_out) *gn_out = certifySegSeg(n_out, eg, eg + 3, P[0], P[1], dd, fr, slack_out);
      }
      return dd - fr;
    }
    case mjcGEOM_CORNER_EDGE: {
      const mjtNum* corner = &gv[3*con->idx[0]];
      mjtNum fr = featRadius(m, con->g);
      mjtNum dd = mjc_SegSeg(corner, corner, P[0], P[1], c1, c2, st);
      if (n_out) {
        gapNormal(n_out, c1, c2, dd);
        if (gn_out) *gn_out = certifySegSeg(n_out, corner, corner, P[0], P[1], dd, fr, slack_out);
      }
      return dd - fr;
    }
    default:
      mju_error("conGapAdv: unknown pair type %d", con->type);
      return 0;
  }
}


// directed upper bound on the gap-shrink rate along certified unit normal n via supporting
// hyperplanes of the two convex primitives: g(t + dt) >= g_n(t) - dt * l_dir(n) for all dt >= 0.
// Relative differences cancel shared constant velocity for flex-flex pairs, with an
// O(eps_mach * max|dxw|) rounding floor covering subtraction cancellation. Returns 1 on success
// (writing *l_out >= 0), 0 to fall back to isotropic l.
static inline int dirClosingRate(mjtNum* l_out, mjcFlexPairType type, const mjtNum n[3],
                                 const mjtNum* dxw, const int v[4], int nv) {
  mjtNum n2 = mju_dot3(n, n);
  if (!isfinite(n2) || n2 < (mjtNum)0.99 || n2 > (mjtNum)1.01) return 0;
  mjtNum dx_scale = 0;
  for (int q=0; q < nv; q++) {
    const mjtNum* dq = dxw + 3*v[q];
    if (!isfinite(dq[0]) || !isfinite(dq[1]) || !isfinite(dq[2])) return 0;
    mjtNum s = vec3L1(dq);
    if (s > dx_scale) dx_scale = s;
  }
  mjtNum l_dir;
  switch (type) {
    case mjcFLEX_VERT_TRI:
    case mjcFLEX_EDGE_EDGE: {
      mjtNum r1[3], r2[3], r3[3];
      mju_sub3(r1, dxw + 3*v[1], dxw + 3*v[0]);
      mju_sub3(r2, dxw + 3*v[2], dxw + 3*v[0]);
      mju_sub3(r3, dxw + 3*v[3], dxw + 3*v[0]);
      mjtNum d1 = mju_dot3(n, r1);
      mjtNum d2 = mju_dot3(n, r2);
      mjtNum d3 = mju_dot3(n, r3);
      if (!isfinite(d1) || !isfinite(d2) || !isfinite(d3)) return 0;
      if (type == mjcFLEX_VERT_TRI) {
        mjtNum mx = d1 > d2 ? d1 : d2;
        l_dir = d3 > mx ? d3 : mx;
      } else {
        mjtNum mn = d1 < 0 ? d1 : 0;
        mjtNum mx = d2 > d3 ? d2 : d3;
        l_dir = mx - mn;
      }
      break;
    }
    case mjcFLEX_VERT_GEOM:
      l_dir = -mju_dot3(n, dxw + 3*v[0]);
      if (!isfinite(l_dir)) return 0;
      break;
    case mjcGEOM_CORNER_TRI: {
      mjtNum d0 = mju_dot3(n, dxw + 3*v[0]);
      mjtNum d1 = mju_dot3(n, dxw + 3*v[1]);
      mjtNum d2 = mju_dot3(n, dxw + 3*v[2]);
      if (!isfinite(d0) || !isfinite(d1) || !isfinite(d2)) return 0;
      mjtNum mx = d0 > d1 ? d0 : d1;
      l_dir = d2 > mx ? d2 : mx;
      break;
    }
    case mjcGEOM_EDGE_EDGE:
    case mjcGEOM_CORNER_EDGE: {
      mjtNum d0 = mju_dot3(n, dxw + 3*v[0]);
      mjtNum d1 = mju_dot3(n, dxw + 3*v[1]);
      if (!isfinite(d0) || !isfinite(d1)) return 0;
      l_dir = d0 > d1 ? d0 : d1;
      break;
    }
    default:
      return 0;
  }
  mjtNum l_eff = l_dir + (mjtNum)16.0 * mjCONT_EPS * dx_scale;
  if (!isfinite(l_eff)) return 0;
  *l_out = l_eff > 0 ? l_eff : 0;
  return 1;
}


// compute safe step fraction alpha in [0, 1] by conservative advancement over candidate pairs
mjtNum mjc_advance(const mjModel* m, const mjData* d, const mjtNum* x, const mjtNum* dxw,
                   const mjtNum* gv, const mjtNum* ge, const mjtNum* radii, int nfv,
                   const mjcFlexPair* cand, int ncand, const mjtNum* cgap, const int* pt2flex,
                   int* approut, mjtNum* toiout) {
  mjtNum alpha = 1.0;
  if (approut)
    for (int c=0; c < ncand; c++)
      approut[c] = 0;  // Alg.3: per-pair "the proxy approaches this contact"
  if (toiout)
    for (int c=0; c < ncand; c++)
      toiout[c] = 1.0;  // Alg.3: per-pair collision time, 1 == does not collide this step
  for (int c=0; c < ncand; c++) {
    mjtNum g0 =
        cgap[c];  // true gap at x (>= standoff delta at rest, so the CCD always has room: no lock)
    if (g0 <= 0) continue;  // already at/under the surface: the contact solver owns it
    const mjcFlexPair* con = &cand[c];
    // isotropic mean-removal (avoid throttling coherent motion in the fallback bound l) is kept
    // gated on true same-flex self-contacts; directed conservative advancement below cancels any
    // shared translation across flex-flex pairs via exact relative vertex differences
    int other = (con->type == mjcFLEX_VERT_TRI) ? con->idx[1] : con->idx[2];
    int v[4],
        self = (con->type <= mjcFLEX_EDGE_EDGE) && (con->idx[0] < nfv) && (other < nfv) &&
               (pt2flex[con->idx[0]] == pt2flex[other]);
    int nv = mjc_pairVerts(v, con);
    mjtNum l;  // bound on the gap-shrink rate per unit alpha
    if (self) {
      mjtNum dp[4][3], mean[3] = {0, 0, 0};
      for (int q=0; q < nv; q++)
        for (int k=0; k < 3; k++) {
          dp[q][k] = dxw[3 * v[q] + k];
          mean[k] += dp[q][k];
        }
      for (int k=0; k < 3; k++) mean[k] /= nv;
      for (int q=0; q < nv; q++)
        for (int k=0; k < 3; k++) dp[q][k] -= mean[k];
      if (con->type == mjcFLEX_VERT_TRI) {
        mjtNum a2 = mju_dot3(dp[0], dp[0]), b2 = 0;
        for (int q=1; q < 4; q++) {
          mjtNum s2 = mju_dot3(dp[q], dp[q]);
          if (s2 > b2) b2 = s2;
        }
        l = (a2 > 0 ? mju_sqrt(a2) : 0) + (b2 > 0 ? mju_sqrt(b2) : 0);
      } else {
        mjtNum a2 = 0, b2 = 0;
        for (int q=0; q < 2; q++) {
          mjtNum s2 = mju_dot3(dp[q], dp[q]);
          if (s2 > a2) a2 = s2;
        }
        for (int q=2; q < 4; q++) {
          mjtNum s2 = mju_dot3(dp[q], dp[q]);
          if (s2 > b2) b2 = s2;
        }
        l = (a2 > 0 ? mju_sqrt(a2) : 0) + (b2 > 0 ? mju_sqrt(b2) : 0);
      }
    } else if (con->type == mjcFLEX_VERT_TRI) {
      const mjtNum* p0 = dxw + 3 * v[0];
      mjtNum a2 = mju_dot3(p0, p0), b2 = 0;
      for (int q=1; q < 4; q++) {
        const mjtNum* pq = dxw + 3 * v[q];
        mjtNum s2 = mju_dot3(pq, pq);
        if (s2 > b2) b2 = s2;
      }
      l = (a2 > 0 ? mju_sqrt(a2) : 0) + (b2 > 0 ? mju_sqrt(b2) : 0);
    } else if (con->type == mjcFLEX_EDGE_EDGE) {
      mjtNum a2 = 0, b2 = 0;
      for (int q=0; q < 2; q++) {
        const mjtNum* pq = dxw + 3 * v[q];
        mjtNum s2 = mju_dot3(pq, pq);
        if (s2 > a2) a2 = s2;
      }
      for (int q=2; q < 4; q++) {
        const mjtNum* pq = dxw + 3 * v[q];
        mjtNum s2 = mju_dot3(pq, pq);
        if (s2 > b2) b2 = s2;
      }
      l = (a2 > 0 ? mju_sqrt(a2) : 0) + (b2 > 0 ? mju_sqrt(b2) : 0);
    } else {
      mjtNum l2 = 0;
      for (int q=0; q < nv; q++) {
        const mjtNum* pq = dxw + 3 * v[q];
        mjtNum s2 = mju_dot3(pq, pq);
        if (s2 > l2) l2 = s2;
      }
      l = l2 > 0 ? mju_sqrt(l2) : 0;
    }
    int is_sdf = (con->type == mjcFLEX_VERT_GEOM && m->geom_type[con->g] == mjGEOM_SDF);
    if (is_sdf) {
      // trilinear octree + boxProjection exterior satisfies |grad phi| <= sqrt(3) < 2;
      // keep mjcADVANCE_SDF_LIPSCHITZ, mjcADVANCE_GAP_FRAC, and mjcADVANCE_SELF_BOUND in sync
      // with ipc_canReuseCand0 in engine_ipc.c whenever these bounds change
      l *= mjcADVANCE_SDF_LIPSCHITZ;
    }
    if (l < (mjtNum)1e-12) continue;
    if (l <= mjcADVANCE_GAP_FRAC * g0) {
      if (!is_sdf || m->geom_plugin[con->g] < 0 ||
          conGapAdv(con, m, d, x, dxw, 1.0, gv, ge, radii, NULL, NULL, NULL) >=
              ((mjtNum)1.0 - mjcADVANCE_GAP_FRAC) * g0) {
        continue;  // full alpha=1 step shrinks gap by <= l, stays above the 20% floor
      }
    }

    // use directed conservative advancement for exact closed-form convex pair types (all simplex
    // pairs and plane/sphere/capsule/box geoms; iterative GJK geoms and non-convex SDFs keep l)
    int use_dir = (con->type != mjcFLEX_VERT_GEOM) ||
                  (m->geom_type[con->g] == mjGEOM_PLANE || m->geom_type[con->g] == mjGEOM_SPHERE ||
                   m->geom_type[con->g] == mjGEOM_CAPSULE || m->geom_type[con->g] == mjGEOM_BOX);
    mjtNum gtarget = ((mjtNum)1.0 - mjcADVANCE_GAP_FRAC) * g0;
    mjtNum gn0 = -mjCONT_INF, l_dir0 = l, slack0 = 0;
    int dir_ok0 = 0;
    if (use_dir) {
      mjtNum n0[3];
      conGapAdv(con, m, d, x, dxw, 0, gv, ge, radii, n0, &gn0, &slack0);
      if (gn0 > g0) gn0 = g0;
      if (gn0 > gtarget && dirClosingRate(&l_dir0, con->type, n0, dxw, v, nv)) {
        mjtNum room0 = gn0 - gtarget;
        if (l_dir0 <= 0 || room0 >= l_dir0) {
          continue;  // certified separating-hyperplane bound keeps g(1) >= 0.2*g0
        }
        dir_ok0 = 1;
      }
    }
    if (approut)
      approut[c] =
          1;  // reaches the bisection -> the proxy closes this pair's gap this step (Alg.3 add)

    // this pair's own collision time, found on its own and capped at the full step: the earliest
    // filter compares these across pairs, so none may be cut short at the running minimum of
    // the others, which would tie every later pair with the earliest one
    mjtNum t = 0, t_safe = 0, g_safe = g0;
    for (int it=0; it < 32; it++) {
      mjtNum g, gn = -mjCONT_INF, l_dir = l, slack = 0;
      int dir_ok = 0;
      if (it == 0) {
        g = g0;
        gn = gn0;
        l_dir = l_dir0;
        slack = slack0;
        dir_ok = dir_ok0;
      } else if (use_dir) {
        mjtNum nt[3];
        g = conGapAdv(con, m, d, x, dxw, t, gv, ge, radii, nt, &gn, &slack);
        if (gn > gtarget && dirClosingRate(&l_dir, con->type, nt, dxw, v, nv)) {
          dir_ok = 1;
        }
      } else {
        g = conGapAdv(con, m, d, x, dxw, t, gv, ge, radii, NULL, NULL, NULL);
      }
      if (is_sdf && it > 0 && g < gtarget) {
        // local |grad phi| exceeded l (e.g. non-unit-gradient plugin SDF or octree seam):
        // backtrack to the last verified safe t with a tighter Lipschitz bound
        mjtNum step = t - t_safe;
        if (step <= (mjtNum)1e-12) {
          t = t_safe;
          break;
        }
        mjtNum dg = g_safe - g;
        mjtNum l_req = dg > 0 ? (mjtNum)2.0 * (dg / step) : (mjtNum)2.0 * l;
        l = l_req > l ? l_req : (mjtNum)2.0 * l;
        t = t_safe + (g_safe - gtarget) / l;
        continue;
      }
      t_safe = t;
      g_safe = g;
      mjtNum room = g - gtarget;
      if (room <= (mjtNum)1e-9 * g0) break;
      if (use_dir && it > 0 && !dir_ok && slack > 0 && room <= (mjtNum)2.0 * slack &&
          room <= (mjtNum)0.02 * g0) {
        break;  // already within rounding slack of the 20% target floor (e.g. float32)
      }
      int reach_end = (room >= (1 - t) * l);
      if (dir_ok) {
        mjtNum room_dir = gn - gtarget;
        if (l_dir <= 0 || room_dir >= (1 - t) * l_dir) {
          reach_end = 1;
        }
      }
      mjtNum dt = 0;
      if (!reach_end) {
        dt = room / l;
        if (dir_ok) {
          mjtNum dt_dir = (gn - gtarget) / l_dir;
          if (dt_dir > dt) dt = dt_dir;
        }
        if (t + dt >= 1) reach_end = 1;
      }
      if (reach_end) {
        if (!is_sdf || t >= 1) {
          t = 1.0;
          break;
        }
        t = 1.0;  // verify t=1 for SDFs before accepting
        continue;
      }
      t += dt;
    }
    if (is_sdf && t != t_safe) {
      t = t_safe;
    }
    if (toiout) {
      toiout[c] = t;
    }
    if (t < alpha) {
      alpha = t;
    }
  }
  return alpha;
}


// the radii a midsurface gap reads ABOVE the old skin gap. Used ONLY to keep the broad-phase
// detection band at its pre-midsurface reach; every pair type measures at the flex midsurface,
// so each flex participant contributes its radius (geoms have none: their surface is the surface).
static mjtNum bandOffset(const mjcFlexPair* con, const mjtNum* radii) {
  switch (con->type) {
    case mjcFLEX_VERT_TRI:
      return radii[con->idx[0]] + radii[con->idx[1]];  // vertex + triangle flex radius
    case mjcFLEX_EDGE_EDGE:
      return radii[con->idx[0]] + radii[con->idx[2]];  // both edges (flex) radii
    case mjcFLEX_VERT_GEOM:
      return radii[con->idx[0]];  // flex vertex radius
    case mjcGEOM_CORNER_TRI:
      return radii[con->idx[1]];  // flex triangle radius
    case mjcGEOM_EDGE_EDGE:
    case mjcGEOM_CORNER_EDGE:
      return radii[con->idx[1]];  // flex edge radius
    default:
      return 0.0;
  }
}


#define CAND_BLOCK_CAP 64

// one fixed-size block of candidates in the stack pool of a threaded broad phase
typedef struct {
  mjcFlexPair pairs[CAND_BLOCK_CAP];
  int n;
  int next;
} candBlock;

// shared pool of candidate blocks on the mjData stack for a threaded broad phase
typedef struct {
  candBlock* blocks;
  size_t next;
  size_t cap;
} candBlockPool;

// where addCand puts a candidate: the arena (pool == NULL; serial broad phase), or a linked list
// of stack blocks (pool != NULL; one per task of a threaded broad phase)
typedef struct {
  mjData* d;             // arena mode: arena owner
  mjcFlexPair** base;    // arena mode: start of the pushed array
  int* nc;               // arena mode: pushed count
  int full;              // set once the arena or block pool is full
  candBlockPool* pool;   // block mode: shared stack block pool (NULL in arena mode)
  int head, tail;        // block mode: first and last block indices (-1 when empty)
} candSink;


// push one candidate onto the sink
static void sinkPush(candSink* s, const mjcFlexPair* con) {
  if (s->pool) {
    if (s->full) return;
    int b = s->tail;
    if (b < 0 || s->pool->blocks[b].n == CAND_BLOCK_CAP) {
      size_t idx = mj_atomic_add_size_t(&s->pool->next, 1);
      if (idx >= s->pool->cap) {
        s->full = 1;
        return;
      }
      b = (int)idx;
      s->pool->blocks[b].n = 0;
      s->pool->blocks[b].next = -1;
      if (s->tail >= 0) {
        s->pool->blocks[s->tail].next = b;
      } else {
        s->head = b;
      }
      s->tail = b;
    }
    candBlock* blk = &s->pool->blocks[b];
    blk->pairs[blk->n++] = *con;
    return;
  }
  // in serial mode, cap arena candidate growth to half the remaining arena/stack space (mirroring
  // the threaded block pool) so subsequent BVH scratch and caller allocations cannot OOM
  if (mju_numThread(s->d) < 2 &&
      (size_t)(*s->nc + 1) * sizeof(mjcFlexPair) > mj_stackBytesAvailable(s->d)) {
    s->full = 1;
    return;
  }
  mjcFlexPair* p =
      (mjcFlexPair*)mj_arenaAllocByte(s->d, sizeof(mjcFlexPair), _Alignof(mjcFlexPair));
  if (!p) {
    s->full = 1;
    return;
  }
  *p = *con;
  if (*s->nc == 0) *s->base = p;
  (*s->nc)++;
}


// inflate a broad-phase distance bound by a small relative and absolute rounding margin
static inline mjtNum padEps(mjtNum v) {
  return v + ((mjtNum)1e-9 * mju_abs(v) + (mjtNum)1e-12);
}


// maximum absolute component of a 3-vector (propagates NaN)
static inline mjtNum maxAbs3(const mjtNum v[3]) {
  mjtNum a = mju_abs(v[0]), b = mju_abs(v[1]), c = mju_abs(v[2]);
  if (b > a || b != b) a = b;
  return (c > a || c != c) ? c : a;
}


// precision-aware rounding slack for broad-phase geom/flex AABB queries
static inline mjtNum geomBoxEps(mjtNum scale) {
#ifdef mjUSESINGLE
  return 1e-5f * scale;
#else
  return 1e-9 * scale;
#endif
}


// tight BVH-query half-width expansion around a static-geom feature for flex k:
// d->bvh_aabb_dyn already includes pad >= rk = m->flex_radius[fk] (mj_flexSkip/flexElemAABB),
// and addCand accepts only when g < bo + min(threshGeom, pb) + bound, so rk is not double-counted
// (only excess dr = max(0, rmax_k - rk) is added) and threshGeom is clamped to pairBandUpper.
// Writes conservative rounding slack to *eps_out (-1 if threshGeom, rk, fsweep_k, fstale_k, or
// ra is NaN; NaN ghat or rmax_k alone yield a finite conservative slack, rejected by addCand).
static inline mjtNum geomBoxReach(mjtNum threshGeom, mjtNum rmax_k, mjtNum rk, mjtNum ghat,
                                  mjtNum fsweep_k, mjtNum fstale_k, mjtNum* eps_out,
                                  const mjtNum* ra) {
  mjtNum dr = rmax_k > rk ? rmax_k - rk : 0;
  mjtNum pb_k = pairBandUpper(rmax_k, rmax_k, 0, ghat);
  if (pb_k < 0) pb_k = 0;
  mjtNum tg_k = (threshGeom < pb_k || threshGeom != threshGeom) ? threshGeom : pb_k;
  mjtNum boxG = tg_k + fsweep_k + fstale_k + dr;
  // sum unsigned magnitudes so negative threshGeom cannot cancel fsweep_k; include rk for
  // subtracting rk from the BVH AABB
  mjtNum fscale = 1 + mju_abs(tg_k) + fsweep_k + fstale_k + dr + rk +
                  maxAbs3(ra) + maxAbs3(ra + 3);
  *eps_out = isnan(fscale) ? -1 : geomBoxEps(fscale);
  return boxG;
}


// add geom gi's feature radius and rounding slack to a padded BVH-query half-width
static inline mjtNum paddedGeomBox(const mjModel* m, int gi, mjtNum boxG_pad) {
  mjtNum fr = featRadius(m, gi);
  return (boxG_pad + fr) + geomBoxEps(fr);
}


// inline pair detection band for a 4-vertex flex-flex pair (matches mjc_pairBand exactly)
static inline mjtNum pairBand4(const int idx[4], const mjtNum* radii, mjtNum band) {
  mjtNum r0 = radii[idx[0]], r1 = radii[idx[1]], r2 = radii[idx[2]], r3 = radii[idx[3]];
  if (r0 == r1 && r1 == r2 && r2 == r3) {
    return r0 < band ? r0 : band;
  }
  int has_pos = (r0 > 0) | (r1 > 0) | (r2 > 0) | (r3 > 0);
  mjtNum g = band;
  if ((!has_pos || r0 > 0) && r0 < g) g = r0;
  if ((!has_pos || r1 > 0) && r1 < g) g = r1;
  if ((!has_pos || r2 > 0) && r2 < g) g = r2;
  if ((!has_pos || r3 > 0) && r3 < g) g = r3;
  return g;
}


// inline pair detection band for two uniform flex radii (matches pairBand4 exactly)
static inline mjtNum pairBand2(mjtNum r0, mjtNum r1, mjtNum band) {
  if (r0 == r1) return r0 < band ? r0 : band;
  int has_pos = (r0 > 0) | (r1 > 0);
  mjtNum g = band;
  if ((!has_pos || r0 > 0) && r0 < g) g = r0;
  if ((!has_pos || r1 > 0) && r1 < g) g = r1;
  return g;
}


// squared relative vertex-displacement bound across the two sides of a 4-vertex flex-flex pair
static inline mjtNum closingBound2(const int idx[4], int n1, const mjtNum* dfrom,
                                   const mjtNum* dto) {
  mjtNum dv[4][3];
  for (int q=0; q < 4; q++) {
    int vi = idx[q];
    dv[q][0] = dto[3 * vi + 0] - dfrom[3 * vi + 0];
    dv[q][1] = dto[3 * vi + 1] - dfrom[3 * vi + 1];
    dv[q][2] = dto[3 * vi + 2] - dfrom[3 * vi + 2];
  }
  mjtNum bound2 = 0;
  for (int i=0; i < n1; i++) {
    for (int j=n1; j < 4; j++) {
      mjtNum d0 = dv[i][0] - dv[j][0];
      mjtNum d1 = dv[i][1] - dv[j][1];
      mjtNum d2 = dv[i][2] - dv[j][2];
      mjtNum l2 = d0 * d0 + d1 * d1 + d2 * d2;
      if (l2 > bound2) bound2 = l2;
    }
  }
  return bound2;
}


// conservative sqrt-free test for sqrt(d2) > m0e + sqrt(bound2)
static inline int exceedsSumSq(mjtNum d2, mjtNum m0e, mjtNum bound2) {
  mjtNum m0e2 = m0e * m0e;
  if (bound2 == 0) return d2 > m0e2;
  mjtNum b2e = bound2 * (1 + 2e-5) + 1e-24;
  mjtNum rem = d2 - m0e2 - b2e;
  return rem > 0 && rem * rem > 4.0 * m0e2 * b2e * (1.0 + 1e-5);
}


// relative-frame directional swept-AABB pre-cull for flex-flex pairs: subtracting vertex i0's
// displacement preserves all pairwise distances along x + t*(dto - dfrom) (t in [0, 1]) while
// collapsing coherent motion and rejecting cross-axis/behind-the-sweep pairs before exact
// mjc_triWeights/mjc_segWeights
static inline int sweptAABBFFSep(mjcFlexPairType type, const int idx[4], mjtNum m0,
                                 const mjtNum* x, const mjtNum* dfrom, const mjtNum* dto) {
#ifdef mjUSESINGLE
  const mjtNum swept_rel = (mjtNum)1e-4, swept_abs = (mjtNum)1e-5;
#else
  const mjtNum swept_rel = (mjtNum)1e-9, swept_abs = (mjtNum)1e-12;
#endif
  const mjtNum *x0 = x + 3*idx[0], *x1 = x + 3*idx[1];
  const mjtNum *x2 = x + 3*idx[2], *x3 = x + 3*idx[3];
  const mjtNum *f0 = dfrom + 3*idx[0], *t0 = dto + 3*idx[0];
  const mjtNum *f1 = dfrom + 3*idx[1], *t1 = dto + 3*idx[1];
  const mjtNum *f2 = dfrom + 3*idx[2], *t2 = dto + 3*idx[2];
  const mjtNum *f3 = dfrom + 3*idx[3], *t3 = dto + 3*idx[3];
  mjtNum d2 = 0, scale = 0;
  for (int c=0; c < 3; c++) {
    mjtNum dv0 = t0[c] - f0[c];
    mjtNum p0 = x0[c];
    mjtNum p1 = x1[c], q1 = p1 + ((t1[c] - f1[c]) - dv0);
    mjtNum p2 = x2[c], q2 = p2 + ((t2[c] - f2[c]) - dv0);
    mjtNum p3 = x3[c], q3 = p3 + ((t3[c] - f3[c]) - dv0);
    if (!isfinite(p0) || !isfinite(p1) || !isfinite(q1) || !isfinite(p2) || !isfinite(q2) ||
        !isfinite(p3) || !isfinite(q3)) {
      return 0;
    }
    mjtNum gap;
    if (type == mjcFLEX_VERT_TRI) {
      mjtNum lo = p1 < q1 ? p1 : q1, hi = p1 > q1 ? p1 : q1;
      if (p2 < lo) lo = p2;
      if (p2 > hi) hi = p2;
      if (q2 < lo) lo = q2;
      if (q2 > hi) hi = q2;
      if (p3 < lo) lo = p3;
      if (p3 > hi) hi = p3;
      if (q3 < lo) lo = q3;
      if (q3 > hi) hi = q3;
      scale += mju_abs(p0) + mju_abs(lo) + mju_abs(hi) + mju_abs(dv0);
      gap = lo - p0 > p0 - hi ? lo - p0 : p0 - hi;
    } else {
      mjtNum lo1 = p0 < p1 ? p0 : p1, hi1 = p0 > p1 ? p0 : p1;
      if (q1 < lo1) lo1 = q1;
      if (q1 > hi1) hi1 = q1;
      mjtNum lo2 = p2 < q2 ? p2 : q2, hi2 = p2 > q2 ? p2 : q2;
      if (p3 < lo2) lo2 = p3;
      if (p3 > hi2) hi2 = p3;
      if (q3 < lo2) lo2 = q3;
      if (q3 > hi2) hi2 = q3;
      scale += mju_abs(lo1) + mju_abs(hi1) + mju_abs(lo2) + mju_abs(hi2) + mju_abs(dv0);
      gap = lo1 - hi2 > lo2 - hi1 ? lo1 - hi2 : lo2 - hi1;
    }
    if (gap > 0) d2 += gap * gap;
  }
  mjtNum lim = m0 + swept_rel * (mju_abs(m0) + scale) + swept_abs;
  return d2 > lim * lim;
}


// fast flex-flex candidate test (VT or EE) taking the caller's precomputed feature AABB
// squared distance dist2, reach limit lim (already AABB-filtered by caller), and optional
// known_bound (>= 0 when one side is static so bound == d1 + d2 exactly), avoiding duplicate AABB
// setup, gapNormal divisions, and mjc_segWeights/mjc_triWeights/closingBound2/sqrt on rejected
// pairs while combining the exact midsurface closing-bound check with sweptAABBFFSep pre-culling
static void addCandFF(mjcFlexPairType type, int i0, int i1, int i2, int i3, mjtNum bo,
                      mjtNum pb_hint, mjtNum dist2, mjtNum lim, mjtNum known_bound,
                      const mjtNum* x, const mjtNum* radii, const mjtNum* dfrom,
                      const mjtNum* dto, mjtNum ghat, mjtNum adh, candSink* sink) {
  if (sink->full) return;
  int n1 = (type == mjcFLEX_EDGE_EDGE) ? 2 : 1;
  int idx[4] = {i0, i1, i2, i3};
  mjtNum pb = pb_hint >= 0 ? pb_hint : pairBand4(idx, radii, ghat);
  mjtNum m0 = bo + pb;
  if (adh > m0) m0 = adh;
#ifdef mjUSESINGLE
  mjtNum m0e = m0 * (1 + (mjtNum)1e-4) + (mjtNum)1e-5;
#else
  mjtNum m0e = m0 * (1 + (mjtNum)1e-5) + (mjtNum)1e-12;
#endif

  // early closing-bound & directional swept-AABB prune before mjc_triWeights/mjc_segWeights
  int have_bound = 0;
  mjtNum bound2 = 0;
  if (dist2 > m0e * m0e) {
    if (known_bound >= 0) {
      // when pb == pb_upper and one side is static, lim already equals m0 + known_bound;
      // only non-uniform radii (pb_hint < 0) can tighten the AABB bound further
      if (pb_hint < 0) {
        mjtNum mbe = m0e + known_bound * (1 + (mjtNum)1e-5);
        if (dist2 > mbe * mbe) return;
      }
    } else {
      bound2 = closingBound2(idx, n1, dfrom, dto);
      have_bound = 1;
      if (exceedsSumSq(dist2, m0e, bound2)) return;
    }
    if (sweptAABBFFSep(type, idx, m0, x, dfrom, dto)) return;
  }

  // exact squared midsurface distance without computing gapNormal or barycentric output arrays
  mjtNum dd2;
  if (type == mjcFLEX_VERT_TRI) {
    const mjtNum *pv = x + 3 * i0, *pa = x + 3 * i1, *pbv = x + 3 * i2, *pc = x + 3 * i3;
    mjtNum w[3];
    mjc_triWeights(w, pv, pa, pbv, pc);
    mjtNum d0 = pv[0] - (w[0] * pa[0] + w[1] * pbv[0] + w[2] * pc[0]);
    mjtNum d1 = pv[1] - (w[0] * pa[1] + w[1] * pbv[1] + w[2] * pc[1]);
    mjtNum d2 = pv[2] - (w[0] * pa[2] + w[1] * pbv[2] + w[2] * pc[2]);
    dd2 = d0 * d0 + d1 * d1 + d2 * d2;
  } else {
    const mjtNum *p1 = x + 3 * i0, *p2 = x + 3 * i1, *q1 = x + 3 * i2, *q2 = x + 3 * i3;
    mjtNum w[4];
    mjc_segWeights(w, p1, p2, q1, q2);
    mjtNum s = w[0], t = w[1];
    mjtNum d0 = (p1[0] + s * (p2[0] - p1[0])) - (q1[0] + t * (q2[0] - q1[0]));
    mjtNum d1 = (p1[1] + s * (p2[1] - p1[1])) - (q1[1] + t * (q2[1] - q1[1]));
    mjtNum d2 = (p1[2] + s * (p2[2] - p1[2])) - (q1[2] + t * (q2[2] - q1[2]));
    dd2 = d0 * d0 + d1 * d1 + d2 * d2;
  }
  if (dd2 <= 0) return;  // coincident features: unsigned gap has no defined normal
  mjtNum lim_sq = lim * (1 + (mjtNum)1e-5) + (mjtNum)1e-12;
  if (dd2 > lim_sq * lim_sq) return;  // far reject before sqrt (1e-5 margin safe in single prec)

  // closing-bound prune before sqrt; pairs with g < m0 always pass since bound >= 0
  if (known_bound >= 0) {
    mjtNum mbe = m0e + known_bound * (1 + (mjtNum)1e-5);
    if (dd2 > mbe * mbe) return;
    mjtNum g = mju_sqrt(dd2);
    if (g >= lim || g >= m0 + known_bound) return;
  } else {
    if (!have_bound && dd2 > m0e * m0e) {
      bound2 = closingBound2(idx, n1, dfrom, dto);
      have_bound = 1;
    }
    if (have_bound && exceedsSumSq(dd2, m0e, bound2)) return;
    mjtNum g = mju_sqrt(dd2);
    if (g >= lim) return;
    if (g >= m0) {
      if (!have_bound) bound2 = closingBound2(idx, n1, dfrom, dto);
      if (bound2 == 0 || g >= m0 + mju_sqrt(bound2)) return;
    }
  }
  mjcFlexPair con = {type, {i0, i1, i2, i3}, -1};
  sinkPush(sink, &con);
}


// flex-vs-static-geom candidate test (flex-flex pairs go through addCandFF): append a candidate
// contact if its gap at x is below the (margin-inflated) detection threshold. Candidates are
// pushed onto the arena one at a time, as mj_collision pushes its pairs: consecutive pushes of one
// type are adjacent, so *base + *nc indexes them as an array. Once the arena is full sink->full is
// set and nothing more is pushed. (A threaded broad phase pushes into per-task block lists
// instead, see candSink.)
static void addCand(mjcFlexPair con, const mjModel* m, const mjData* d, const mjtNum* x,
                    const mjtNum* gv, const mjtNum* ge, const mjtNum* radii, mjtNum thresh,
                    const mjtNum* dfrom, const mjtNum* dto, mjtNum ghat, mjtNum adh,
                    candSink* sink) {
  if (sink->full) return;
  mjtNum bo = bandOffset(&con, radii);
  mjtNum pb = mjc_pairBand(&con, radii, ghat);
  mjtNum m0 = adh > bo + pb ? adh : bo + pb;
  int vv[4], nvv = mjc_pairVerts(vv, &con);

  // directional swept-AABB pre-cull against static geoms: every point on the flex primitive along
  // x + t*(dto - dfrom) (t in [0, 1]) stays inside its swept AABB, so static geoms/features
  // outside that directional box + active band cannot collide during the step
#ifdef mjUSESINGLE
  const mjtNum swept_rel = (mjtNum)1e-4, swept_abs = (mjtNum)1e-5;
#else
  const mjtNum swept_rel = (mjtNum)1e-9, swept_abs = (mjtNum)1e-12;
#endif
  if (con.type == mjcGEOM_CORNER_TRI || con.type == mjcGEOM_CORNER_EDGE ||
      con.type == mjcGEOM_EDGE_EDGE) {
    mjtNum flo[3] = {0, 0, 0}, fhi[3] = {0, 0, 0};
    int finite = 1;
    for (int q=0; q < nvv; q++) {
      int vi = vv[q];
      for (int c=0; c < 3; c++) {
        mjtNum x0 = x[3*vi+c];
        mjtNum x1 = x0 + (dto[3*vi+c] - dfrom[3*vi+c]);
        if (!isfinite(x0) || !isfinite(x1)) {
          finite = 0;
        } else {
          mjtNum lo = x0 < x1 ? x0 : x1;
          mjtNum hi = x0 > x1 ? x0 : x1;
          if (q == 0 || lo < flo[c]) flo[c] = lo;
          if (q == 0 || hi > fhi[c]) fhi[c] = hi;
        }
      }
    }
    if (finite) {
      mjtNum scale = 0;
      mjtNum d2 = 0;
      if (con.type == mjcGEOM_EDGE_EDGE) {
        const mjtNum* p0 = &ge[6 * con.idx[0]];
        const mjtNum* p1 = p0 + 3;
        for (int c=0; c < 3; c++) {
          mjtNum glo = p0[c] < p1[c] ? p0[c] : p1[c];
          mjtNum ghi = p0[c] > p1[c] ? p0[c] : p1[c];
          scale += mju_abs(flo[c]) + mju_abs(fhi[c]) + mju_abs(glo) + mju_abs(ghi);
          mjtNum gap = flo[c] - ghi > glo - fhi[c] ? flo[c] - ghi : glo - fhi[c];
          if (gap > 0) d2 += gap * gap;
        }
      } else {
        const mjtNum* gp = &gv[3 * con.idx[0]];
        for (int c=0; c < 3; c++) {
          scale += mju_abs(flo[c]) + mju_abs(fhi[c]) + mju_abs(gp[c]);
          mjtNum gap = flo[c] - gp[c] > gp[c] - fhi[c] ? flo[c] - gp[c] : gp[c] - fhi[c];
          if (gap > 0) d2 += gap * gap;
        }
      }
      mjtNum base = bo + pb + featRadius(m, con.g);
      mjtNum lim = base + swept_rel * (mju_abs(base) + scale) + swept_abs;
      if (d2 > lim * lim) return;
    }
  } else if (con.type == mjcFLEX_VERT_GEOM) {
    int gtype = m->geom_type[con.g];
    if (gtype != mjGEOM_PLANE && gtype != mjGEOM_SDF) {
      int vi = con.idx[0];
      mjtNum x0[3], x1[3];
      int finite = 1;
      for (int c=0; c < 3; c++) {
        x0[c] = x[3*vi+c];
        x1[c] = x0[c] + (dto[3*vi+c] - dfrom[3*vi+c]);
        if (!isfinite(x0[c]) || !isfinite(x1[c])) finite = 0;
      }
      if (finite) {
        const mjtNum* gp = d->geom_xpos + 3 * con.g;
        const mjtNum* gR = d->geom_xmat + 9 * con.g;
        const mjtNum* la = m->geom_aabb + 6 * con.g;
        mjtNum r0[3] = {x0[0] - gp[0], x0[1] - gp[1], x0[2] - gp[2]};
        mjtNum r1[3] = {x1[0] - gp[0], x1[1] - gp[1], x1[2] - gp[2]};
        mjtNum l0[3], l1[3];
        mju_mulMatTVec3(l0, gR, r0);
        mju_mulMatTVec3(l1, gR, r1);
        mjtNum scale = 0;
        for (int c=0; c < 3; c++) {
          scale += mju_abs(x0[c]) + mju_abs(x1[c]) + mju_abs(gp[c]) +
                   mju_abs(la[c]) + mju_abs(la[3+c]);
        }
        mjtNum base = m0;
#ifdef mjUSESINGLE
        mjtNum rel = swept_rel;
#else
        // mesh_vert is narrowed from double to float during compile (up to 0.5 * FLT_EPSILON)
        mjtNum rel = gtype == mjGEOM_MESH ? (mjtNum)1e-6 : swept_rel;
#endif
        mjtNum lim = base + rel * (mju_abs(base) + scale) + swept_abs;
        mjtNum d2 = 0;
        for (int c=0; c < 3; c++) {
          mjtNum vlo = l0[c] < l1[c] ? l0[c] : l1[c];
          mjtNum vhi = l0[c] > l1[c] ? l0[c] : l1[c];
          mjtNum glo = la[c] - la[3+c], ghi = la[c] + la[3+c];
          mjtNum gap = vlo - ghi > glo - vhi ? vlo - ghi : glo - vhi;
          if (gap > 0) d2 += gap * gap;
        }
        if (d2 > lim * lim) return;
      }
    }
  }

  mjtNum n[3], cw[4];
  int idv[4], nidx;
  mjtNum g = mjc_pairGap(&con, m, d, x, gv, ge, radii, n, idv, cw, &nidx, thresh);
  // DETECTION band: add the flex radius back HERE (and only here) so the broad-phase reaches as
  // far as before midsurface gaps; KEEP penetrating geom pairs (g < 0) so the restoring force
  // pushes the flex back out.
  if (g >= bo + thresh) return;

  // a wireframe reads the distance to its lines, not the side they are seen from: a flex edge or
  // triangle that starts inside it (a coarse sleeve whose chords cut the surface) would be pushed
  // further in, so such a pair is left to the flex vertices. The closest point is that of cw.
  if (con.type != mjcFLEX_VERT_GEOM && wireRings(m->geom_type[con.g])) {
    mjtNum cp[3] = {0, 0, 0};
    for (int q=0; q < nidx; q++) mju_addToScl3(cp, x + 3 * idv[q], -cw[q]);
    if (insideWire(m, con.g, d->geom_xpos + 3 * con.g, d->geom_xmat + 9 * con.g, cp)) return;
  }

  // closing-bound prune against static geom: gap shrinks by at most the largest displacement of
  // any flex vertex in the pair (the geom feature is static)
  mjtNum bound2 = 0;
  for (int q=0; q < nvv; q++) {
    int vi = vv[q];
    mjtNum d0 = dto[3*vi+0] - dfrom[3*vi+0];
    mjtNum d1 = dto[3*vi+1] - dfrom[3*vi+1];
    mjtNum d2 = dto[3*vi+2] - dfrom[3*vi+2];
    mjtNum l2 = d0 * d0 + d1 * d1 + d2 * d2;
    if (l2 > bound2) bound2 = l2;
  }
  mjtNum bound = bound2 > 0 ? mju_sqrt(bound2) : 0;
  if (con.type == mjcFLEX_VERT_GEOM && m->geom_type[con.g] == mjGEOM_SDF) {
    bound *= mjcADVANCE_SDF_LIPSCHITZ;  // match mjc_advance's octree SDF Lipschitz bound
  }
  if (g < m0 + bound) {
    sinkPush(sink, &con);
  }
}


// branchless 3-axis AABB overlap test against [cx,cy,cz] +/- [hx,hy,hz]
static inline int aabbHit(const mjtNum* na, mjtNum cx, mjtNum cy, mjtNum cz,
                          mjtNum hx, mjtNum hy, mjtNum hz) {
  return (mju_abs(na[0] - cx) <= na[3] + hx) &
         (mju_abs(na[1] - cy) <= na[4] + hy) &
         (mju_abs(na[2] - cz) <= na[5] + hz);
}


// descend flex f's element BVH (built and AABB-refreshed by mj_flex at the step's xold), collecting
// the leaf element ids whose (radius-inflated) node AABB overlaps the query box [c +/- h]. Replaces
// the hand-rolled uniform spatial hash: same "nearby elements" query, but the engine's hierarchy.
// The node AABBs already include flex_radius, so a query half of thresh is a conservative superset
// (no pair within thresh is missed; the narrowphase then filters). stack must hold flex_bvhnum
// ints.
static int bvhBox(const mjModel* m, const mjData* d, int f, const mjtNum* c, const mjtNum* h,
                  int* stack, int* out, int maxout) {
  int bvhadr = m->flex_bvhadr[f];
  if (bvhadr < 0) return 0;
  const mjtNum* aabb = d->bvh_aabb_dyn + 6 * (bvhadr - m->nbvhstatic);
  mjtNum cx = c[0], cy = c[1], cz = c[2];
  mjtNum hx = h[0], hy = h[1], hz = h[2];
  if (!aabbHit(aabb, cx, cy, cz, hx, hy, hz)) return 0;
  const int* nodeid = m->bvh_nodeid + bvhadr;
  if (nodeid[0] >= 0) {
    if (maxout > 0) out[0] = nodeid[0];
    return maxout > 0 ? 1 : 0;
  }
  const int* child = m->bvh_child + 2 * bvhadr;
  int ns = 0, nout = 0;
  stack[ns++] = 0;
  while (ns) {
    int node = stack[--ns];
    int id = nodeid[node];
    if (id >= 0) {
      if (nout < maxout) out[nout++] = id;
      continue;
    }
    int c0 = child[2*node], c1 = child[2*node+1];
    int h0 = (c0 >= 0 && aabbHit(aabb + 6 * c0, cx, cy, cz, hx, hy, hz));
    int h1 = (c1 >= 0 && aabbHit(aabb + 6 * c1, cx, cy, cz, hx, hy, hz));
    // emit leaves on push when traversal order matches LIFO pop (c1 before c0)
    if (h1) {
      int id1 = nodeid[c1];
      if (id1 >= 0) {
        if (nout < maxout) out[nout++] = id1;
        h1 = 0;
      }
    }
    if (h0) {
      int id0 = nodeid[c0];
      if (id0 >= 0 && !h1) {
        if (nout < maxout) out[nout++] = id0;
      } else {
        stack[ns++] = c0;
      }
    }
    if (h1) {
      stack[ns++] = c1;
    }
  }
  return nout;
}


// return 1 if any leaf AABB of flex f's element BVH overlaps [c +/- h], 0 otherwise;
// stack must hold flex_bvhnum ints
static int bvhHasHit(const mjModel* m, const mjData* d, int f, const mjtNum* c, const mjtNum* h,
                     int* stack) {
  int bvhadr = m->flex_bvhadr[f];
  if (bvhadr < 0) {
    return 0;
  }
  const mjtNum* aabb = d->bvh_aabb_dyn + 6 * (bvhadr - m->nbvhstatic);
  mjtNum cx = c[0], cy = c[1], cz = c[2];
  mjtNum hx = h[0], hy = h[1], hz = h[2];
  if (!aabbHit(aabb, cx, cy, cz, hx, hy, hz)) {
    return 0;
  }
  const int* nodeid = m->bvh_nodeid + bvhadr;
  if (nodeid[0] >= 0) {
    return 1;
  }
  const int* child = m->bvh_child + 2 * (size_t)bvhadr;
  int ns = 0;
  stack[ns++] = 0;
  while (ns) {
    int node = stack[--ns];
    int c0 = child[2*(size_t)node], c1 = child[2*(size_t)node+1];
    if (c0 >= 0 && aabbHit(aabb + 6 * (size_t)c0, cx, cy, cz, hx, hy, hz)) {
      if (nodeid[c0] >= 0) {
        return 1;
      }
      stack[ns++] = c0;
    }
    if (c1 >= 0 && aabbHit(aabb + 6 * (size_t)c1, cx, cy, cz, hx, hy, hz)) {
      if (nodeid[c1] >= 0) {
        return 1;
      }
      stack[ns++] = c1;
    }
  }
  return 0;
}


// contype/conaffinity filter, the rule of the native pipeline (filterBitmask in
// engine_collision_driver.c): a pair is filtered unless one side's type meets the other's affinity
static int maskFiltered(int contype1, int conaffinity1, int contype2, int conaffinity2) {
  return !(contype1 & conaffinity2) && !(contype2 & conaffinity1);
}


// whether flex f is handled by the IPC step: dim-2 flexes (vertex or interpolated), interpolated
// dim-3 flexes with a boundary shell and BVH, and positive-radius circular-section dim-1 flexes
// when flex_ipc[f] is set or the deprecated global flag ipc overrides it (non-interpolated dim-3,
// zero-radius 1D, and box-section 1D flexes stay native)
static inline int ipcFlexSupported(const mjModel* m, int f) {
  if (!m->flex_ipc[f] && !mjENABLED(mjENBL_IPC)) return 0;
  if (m->flex_interp[f]) {
    if (!m->flex_nodebodyid) return 0;
    return m->flex_dim[f] == 2 ||
           (m->flex_dim[f] == 3 && m->flex_shellnum[f] > 0 && m->flex_bvhadr[f] >= 0);
  }
  return m->flex_dim[f] == 2 ||
         (m->flex_dim[f] == 1 && m->flex_radius[f] > 0 && !mj_rodBoxSize(m, f, NULL));
}


// whether static geom type is handled by IPC for a flex of dimension dim: dim-1 segments only
// have edge-interior pairs for planes, spheres, capsules, boxes and meshes (SDFs lack geom
// edge/corner features, those of cylinders and ellipsoids are approximate, and all three stay
// native for dim 1)
static inline int ipcGeomSupported(int dim, int type) {
  if (!mjc_GeomSupported(type)) return 0;
  if (dim == 1 && (type == mjGEOM_CYLINDER || type == mjGEOM_ELLIPSOID || type == mjGEOM_SDF)) {
    return 0;
  }
  return 1;
}


// the pairs the IPC step owns (see the header)
int mjc_ipcOwnsFlexFlex(const mjModel* m, int f1, int f2) {
  return ipcFlexSupported(m, f1) && ipcFlexSupported(m, f2);
}


// return 1 if IPC resolves contact between flex f and static geom g
int mjc_ipcOwnsFlexGeom(const mjModel* m, int f, int g) {
  return ipcFlexSupported(m, f) &&
         m->body_weldid[m->geom_bodyid[g]] == 0 &&
         ipcGeomSupported(m->flex_dim[f], m->geom_type[g]);
}


// whether points a and b ride on one body (ptbody is -1 for points without a body)
static inline int sameBody(const int* ptbody, int a, int b) {
  return ptbody[a] >= 0 && ptbody[a] == ptbody[b];
}


// sort three ints ascending in place
static inline void sort3i(int* a, int* b, int* c) {
  if (*a > *b) { int t = *a; *a = *b; *b = t; }
  if (*b > *c) { int t = *b; *b = *c; *c = t; }
  if (*a > *b) { int t = *a; *a = *b; *b = t; }
}


// whether two points on an interpolated flex share a lattice cell or neighboring cell
static inline int vertCellShared(const int* lo, const int* hi, int u, int v) {
  return mjc_cellRangeShared(lo + 3 * u, hi + 3 * u, lo + 3 * v, hi + 3 * v);
}


// pack three sorted vertex indices into a 64-bit hash key (exact for nv < 2^21)
static inline uint64_t packFaceKey(int a, int b, int c) {
  return ((uint64_t)a << 42) | ((uint64_t)b << 21) | (uint64_t)c;
}


// hash key for three sorted triangle vertex indices (exact when packed, polynomial otherwise)
static inline uint64_t faceHashKey(int a, int b, int c, int packed) {
  return packed ? packFaceKey(a, b, c)
                : (((uint64_t)a * 1000003ull + (uint64_t)b) * 1000003ull + (uint64_t)c);
}


// build dim-3 boundary surface tables on the caller's mjData stack frame: maps each boundary
// tetrahedron (elemlayer == 0) to its 0..4 shell triangles in m->flex_shell and deduplicates the
// boundary edges of those shell triangles. Temporary hash tables live in an inner stack frame.
static void buildDim3Surf(const mjModel* m, mjData* d, int fk, const char* is_surf_local,
                          mjcCandSurf* out) {
  int ne = m->flex_elemnum[fk];
  int ns = m->flex_shellnum[fk];
  int nv = m->flex_vertnum[fk];
  const int* el = m->flex_elem + m->flex_elemdataadr[fk];
  const int* layer = m->flex_elemlayer + m->flex_elemadr[fk];
  const int* shell = m->flex_shell + m->flex_shelldataadr[fk];

  int* tet_tri = mjSTACKALLOC(d, ne > 0 ? 4 * ne : 1, int);
  unsigned char* tet_cnt = mjSTACKALLOC(d, ne > 0 ? ne : 1, unsigned char);
  int* sedge = mjSTACKALLOC(d, ns > 0 ? 6 * ns : 1, int);
  int* striedge = mjSTACKALLOC(d, ns > 0 ? 3 * ns : 1, int);
  for (int e=0; e < ne; e++) tet_cnt[e] = 0;

  mj_markStack(d);
  // 1) hash all shell faces by their sorted vertex triple -> 1-based shell triangle index
  int fbits = 3;
  while ((1 << fbits) < 2 * ns + 8) fbits++;
  int fcap = 1 << fbits;
  int fshift = 64 - fbits;
  uint64_t fmask = (uint64_t)(fcap - 1);
  int packed = (nv < (1 << 21));
  int* ftab = mjSTACKALLOC(d, fcap, int);
  uint64_t* fkey = mjSTACKALLOC(d, fcap, uint64_t);
  for (int i=0; i < fcap; i++) ftab[i] = 0;
  for (int s=0; s < ns; s++) {
    int a = shell[3*s], b = shell[3*s+1], c = shell[3*s+2];
    sort3i(&a, &b, &c);
    uint64_t key = faceHashKey(a, b, c, packed);
    uint64_t h = (key * mjCONT_FIBHASH64) >> fshift;
    while (ftab[h] != 0) h = (h + 1) & fmask;
    ftab[h] = s + 1;
    fkey[h] = key;
  }

  // 2) match each boundary tet's faces against ftab; skip interior vertices via is_surf_local
  static const int kTetFace[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};
  for (int e=0; e < ne; e++) {
    if (layer[e] != 0) continue;
    const int* tev = el + 4 * e;
    int f_lo = 0, f_hi = 4;
    if (is_surf_local) {
      int s0 = is_surf_local[tev[0]], s1 = is_surf_local[tev[1]];
      int s2 = is_surf_local[tev[2]], s3 = is_surf_local[tev[3]];
      int nsv = s0 + s1 + s2 + s3;
      if (nsv < 3) continue;
      if (nsv == 3) {
        // only the single face opposite the lone interior vertex can be a shell face
        int f_only = !s3 ? 0 : (!s2 ? 1 : (!s1 ? 2 : 3));
        f_lo = f_only;
        f_hi = f_only + 1;
      }
    }
    for (int f=f_lo; f < f_hi; f++) {
      int a = tev[kTetFace[f][0]], b = tev[kTetFace[f][1]], c = tev[kTetFace[f][2]];
      sort3i(&a, &b, &c);
      uint64_t key = faceHashKey(a, b, c, packed);
      uint64_t h = (key * mjCONT_FIBHASH64) >> fshift;
      while (ftab[h] != 0) {
        if (fkey[h] == key) {
          int s = ftab[h] - 1;
          if (packed) {
            tet_tri[4 * e + tet_cnt[e]++] = s;
            break;
          }
          int sa = shell[3*s], sb = shell[3*s+1], sc = shell[3*s+2];
          sort3i(&sa, &sb, &sc);
          if (sa == a && sb == b && sc == c) {
            tet_tri[4 * e + tet_cnt[e]++] = s;
            break;
          }
        }
        h = (h + 1) & fmask;
      }
    }
  }

  // 3) deduplicate boundary shell edges
  int ebits = 3;
  while ((1 << ebits) < 6 * ns + 8) ebits++;
  int ecap = 1 << ebits;
  int eshift = 64 - ebits;
  uint64_t emask = (uint64_t)(ecap - 1);
  int* etab = mjSTACKALLOC(d, ecap, int);
  uint64_t* ekey = mjSTACKALLOC(d, ecap, uint64_t);
  for (int i=0; i < ecap; i++) etab[i] = 0;
  int nse = 0;
  for (int s=0; s < ns; s++) {
    const int* sv = shell + 3 * s;
    for (int j=0; j < 3; j++) {
      int u = sv[j], v = sv[(j + 1) % 3];
      if (u > v) { int t = u; u = v; v = t; }
      uint64_t key = ((uint64_t)u << 32) | (uint64_t)v;
      uint64_t h = (key * mjCONT_FIBHASH64) >> eshift;
      int eid = -1;
      while (etab[h] != 0) {
        if (ekey[h] == key) {
          eid = etab[h] - 1;
          break;
        }
        h = (h + 1) & emask;
      }
      if (eid < 0) {
        eid = nse++;
        sedge[2*eid] = u;
        sedge[2*eid+1] = v;
        etab[h] = eid + 1;
        ekey[h] = key;
      }
      striedge[3*s+j] = eid;
    }
  }
  mj_freeStack(d);

  out->is_dim3 = 1;
  out->built = 1;
  out->ned = 3;
  out->edgenum = nse;
  out->tri = shell;
  out->edge = sedge;
  out->triedge = striedge;
  out->tet_tri = tet_tri;
  out->tet_cnt = tet_cnt;
}


// whether geom type emits corner/edge features in mjc_GeomVerts / mjc_GeomEdges
static inline int isFeatureGeom(int type) {
  return type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE ||
         type == mjGEOM_BOX || type == mjGEOM_MESH || wireRings(type);
}


// whether geom gi is a static collidable IPC-supported geom compatible with at least one dynamic
// flex (whose union masks are all_ct / all_ca)
static inline int staticGeomEligible(const mjModel* m, int gi, int all_ct, int all_ca,
                                     int any_non1d) {
  int gct = m->geom_contype[gi], gca = m->geom_conaffinity[gi];
  if (gct == 0 && gca == 0) return 0;
  if (maskFiltered(gct, gca, all_ct, all_ca)) return 0;
  if (m->body_weldid[m->geom_bodyid[gi]] != 0) return 0;
  return ipcGeomSupported(any_non1d ? 2 : 1, m->geom_type[gi]);
}


// reset per-static-geom feature slices and extracted flags
static void clearStaticGeomIndex(mjcCandTopo* topo) {
  for (int si=0; si < topo->nsg; si++) {
    topo->sg_gvadr[si] = 0;
    topo->sg_gvnum[si] = 0;
    topo->sg_geadr[si] = 0;
    topo->sg_genum[si] = 0;
    topo->sg_extracted[si] = 0;
  }
}


// upper bound on mjc_GeomVerts output count for geom gi
static int geomVertCap(const mjModel* m, int gi) {
  switch (m->geom_type[gi]) {
    case mjGEOM_SPHERE:  return 1;
    case mjGEOM_CAPSULE: return 2;
    case mjGEOM_BOX:     return 8;
    case mjGEOM_MESH:    return m->mesh_vertnum[m->geom_dataid[gi]];
    case mjGEOM_CYLINDER:
      return WIRE_NSEG * wireRings(mjGEOM_CYLINDER);
    case mjGEOM_ELLIPSOID:
      return WIRE_NSEG * wireRings(mjGEOM_ELLIPSOID) + 2;
    default:             return 0;
  }
}


// upper bound on mjc_GeomEdges output count for geom gi (pre-dedup for meshes)
static uint64_t geomEdgeCap(const mjModel* m, int gi) {
  switch (m->geom_type[gi]) {
    case mjGEOM_CAPSULE: return 1;
    case mjGEOM_BOX:     return 12;
    case mjGEOM_MESH: {
      int mid = m->geom_dataid[gi];
      int pa = m->mesh_polyadr[mid], pn = m->mesh_polynum[mid];
      uint64_t cap = 0;
      for (int p=0; p < pn; p++) cap += (uint64_t)m->mesh_polyvertnum[pa + p];
      return cap;
    }
    case mjGEOM_CYLINDER:
      return WIRE_NSEG * (2 * wireRings(mjGEOM_CYLINDER) - 1);
    case mjGEOM_ELLIPSOID:
      return WIRE_NSEG * (2 * wireRings(mjGEOM_ELLIPSOID) + 1);
    default: return 0;
  }
}


// index one sorted caller-supplied geom-owner array into topo's sorted sg_* table
static char indexExternalGeomSlice(mjcCandTopo* topo, const int* geom, int n,
                                   int* adr, int* num) {
  int nsg = topo->nsg;
  const int* sg_id = topo->sg_id;
  const unsigned char* sg_type = topo->sg_type;
  int si = 0;
  for (int c=0; c < n; c++) {
    int gi = geom[c];
    while (si < nsg && sg_id[si] < gi) si++;
    if (si == nsg || sg_id[si] != gi || !isFeatureGeom(sg_type[si])) {
      return 0;
    }
    if (num[si] == 0) {
      adr[si] = c;
      topo->sg_extracted[si] = 1;
    }
    num[si]++;
  }
  return 1;
}


// index caller-supplied gvgeom/gegeom into topo's sorted sg_* table; returns 1 iff both arrays
// are grouped contiguously in non-decreasing geom-id order and every entry belongs to a
// feature-bearing geom in sg_id (otherwise resets the slices and returns 0 for the legacy path)
static char indexExternalGeomFeats(mjcCandTopo* topo, const int* gvgeom, const int* gegeom,
                                   int ngv, int nge) {
  clearStaticGeomIndex(topo);
  if (!indexExternalGeomSlice(topo, gvgeom, ngv, topo->sg_gvadr, topo->sg_gvnum) ||
      !indexExternalGeomSlice(topo, gegeom, nge, topo->sg_geadr, topo->sg_genum)) {
    clearStaticGeomIndex(topo);
    return 0;
  }
  return 1;
}


// lazily append static geom si's corner and edge features to the bound buffers (main thread only;
// skips non-sphere mjc_GeomVerts when all dynamic flexes are dim 1)
static mjNOINLINE void extractStaticGeom(const mjModel* m, const mjData* d,
                                         mjcCandTopo* topo, int si) {
  int gi = topo->sg_id[si];
  int gtype = topo->sg_type[si];
  int cap_v = (topo->any_non1d || gtype == mjGEOM_SPHERE) ? geomVertCap(m, gi) : 0;
  uint64_t cap_e = geomEdgeCap(m, gi);
  int rem_v = topo->gv_cap - topo->ngv_cur;
  int rem_e = topo->ge_cap - topo->nge_cur;
  if (cap_v < 0 || cap_v > rem_v || cap_e > (uint64_t)rem_e ||
      (cap_v > 0 && !topo->gv_buf) || (cap_e > 0 && !topo->ge_buf)) {
    mju_error("mjc_candidatesTopo: static-geom feature buffer too small for geom %d", gi);
  }
  const mjtNum* gp = d->geom_xpos + 3 * gi;
  const mjtNum* gR = d->geom_xmat + 9 * gi;

  int nv0 = topo->ngv_cur;
  int nv = cap_v > 0 ? mjc_GeomVerts(m, gi, gp, gR, topo->gv_buf + 3 * (size_t)nv0) : 0;
  topo->sg_gvadr[si] = nv0;
  topo->sg_gvnum[si] = nv;
  if (topo->gvgeom_buf) {
    for (int c=0; c < nv; c++) topo->gvgeom_buf[nv0 + c] = gi;
  }
  topo->ngv_cur = nv0 + nv;

  int ne0 = topo->nge_cur;
  int ne = cap_e > 0 ? mjc_GeomEdges(m, gi, gp, gR, topo->ge_buf + 6 * (size_t)ne0) : 0;
  topo->sg_geadr[si] = ne0;
  topo->sg_genum[si] = ne;
  if (topo->gegeom_buf) {
    for (int c=0; c < ne; c++) topo->gegeom_buf[ne0 + c] = gi;
  }
  topo->nge_cur = ne0 + ne;
  topo->sg_extracted[si] = 1;
}


// maximum bytes reserved per step for mjcCandTopo.fg_bits (strictly model-size gated)
#define CAND_FGBITS_MAXBYTES (1ULL << 16)


// initialize per-step broad-phase topology on the caller's mjData stack frame
void mjc_candTopoInit(const mjModel* m, mjData* d, mjcCandTopo* topo, int nfv, const int* fidx,
                      const int* pjnv, const int* flist, const int* fxadr, int nfd) {
  topo->nfd = nfd;
  topo->nfv = nfv;
  topo->maxbvh = 1;
  topo->maxel = 1;
  topo->maxen = 1;
  topo->nsg = 0;
  topo->has_sg_index = 0;
  topo->lazy_geom = 0;
  topo->any_non1d = 0;
  topo->has_sdf = 0;
  topo->has_adh_reach = 0;
  topo->adh_reach = NULL;
  topo->adh_rmax = NULL;
  topo->sg_id = NULL;
  topo->sg_type = NULL;
  topo->sg_ct = NULL;
  topo->sg_ca = NULL;
  topo->sg_aabb = NULL;
  topo->sg_eps = NULL;
  topo->sg_gvadr = NULL;
  topo->sg_gvnum = NULL;
  topo->sg_geadr = NULL;
  topo->sg_genum = NULL;
  topo->sg_extracted = NULL;
  topo->sg_live = NULL;
  topo->fg_bits = NULL;
  topo->fg_words = 0;
  topo->gv_buf = NULL;
  topo->ge_buf = NULL;
  topo->gvgeom_buf = NULL;
  topo->gegeom_buf = NULL;
  topo->ngv_cur = 0;
  topo->nge_cur = 0;
  topo->gv_cap = 0;
  topo->ge_cap = 0;
  topo->cand_block_hint = 0;

  int nfd1 = nfd > 0 ? nfd : 1;
  int nfv1 = nfv > 0 ? nfv : 1;
  topo->dl = mjSTACKALLOC(d, nfv1, mjtNum);
  topo->fsweep = mjSTACKALLOC(d, nfd1, mjtNum);
  topo->fstale = mjSTACKALLOC(d, nfd1, mjtNum);
  topo->fstale_lo = mjSTACKALLOC(d, 3 * nfd1, mjtNum);
  topo->fstale_hi = mjSTACKALLOC(d, 3 * nfd1, mjtNum);
  topo->fdisp_lo = mjSTACKALLOC(d, 3 * nfd1, mjtNum);
  topo->fdisp_hi = mjSTACKALLOC(d, 3 * nfd1, mjtNum);
  topo->fdir_ok = mjSTACKALLOC(d, nfd1, char);
  topo->rmax = mjSTACKALLOC(d, nfd1, mjtNum);
  topo->fbox = mjSTACKALLOC(d, 7 * nfd1, mjtNum);
  topo->fboxG = mjSTACKALLOC(d, nfd1, mjtNum);
  topo->fgeps = mjSTACKALLOC(d, nfd1, mjtNum);
  topo->fg_cnt = mjSTACKALLOC(d, nfd1, int);
  topo->fdyn = mjSTACKALLOC(d, nfd1, char);
  topo->geom_live = mjSTACKALLOC(d, nfd1, char);
  topo->fok = mjSTACKALLOC(d, nfd > 0 ? nfd * nfd : 1, char);
  topo->fok_live = mjSTACKALLOC(d, nfd > 0 ? nfd * nfd : 1, char);
  topo->surf = mjSTACKALLOC(d, nfd1, mjcCandSurf);

  int has_dim3 = 0;
  for (int k=0; k < nfd; k++) {
    int fk = flist[k], off_k = fxadr[k], nv_k = m->flex_vertnum[fk];
    if (m->flex_dim[fk] == 3) has_dim3 = 1;
    char dyn = 0;
    for (int lv=0; lv < nv_k; lv++) {
      int v = off_k + lv;
      if (fidx[v] >= 0 || (pjnv && pjnv[v] > 0)) {
        dyn = 1;
        break;
      }
    }
    topo->fdyn[k] = dyn;
    topo->geom_live[k] = 0;

    if (m->flex_bvhnum[fk] > topo->maxbvh) topo->maxbvh = m->flex_bvhnum[fk];
    if (m->flex_elemnum[fk] > topo->maxel) topo->maxel = m->flex_elemnum[fk];

    mjcCandSurf* sk = &topo->surf[k];
    sk->rad_unif = 0;
    sk->rad_pos = 0;
    if (m->flex_dim[fk] == 3) {
      sk->is_dim3 = 1;
      sk->built = 0;
      sk->ned = 3;
      sk->edgenum = 0;
      sk->tri = NULL;
      sk->edge = NULL;
      sk->triedge = NULL;
      sk->tet_tri = NULL;
      sk->tet_cnt = NULL;
    } else {
      sk->is_dim3 = 0;
      sk->built = 1;
      sk->ned = (m->flex_dim[fk] == 2) ? 3 : 1;
      sk->edgenum = m->flex_edgenum[fk];
      sk->tri = m->flex_elem + m->flex_elemdataadr[fk];
      sk->edge = m->flex_edge + 2 * m->flex_edgeadr[fk];
      sk->triedge = m->flex_elemedge + m->flex_elemedgeadr[fk];
      sk->tet_tri = NULL;
      sk->tet_cnt = NULL;
      if (sk->edgenum > topo->maxen) topo->maxen = sk->edgenum;
    }
  }

  // surface-vertex mask (dim-3 flexes collide via their boundary shell only)
  topo->is_surf = NULL;
  if (has_dim3 && nfv > 0) {
    char* is_surf = mjSTACKALLOC(d, nfv, char);
    for (int k=0; k < nfd; k++) {
      int fk = flist[k], off_k = fxadr[k], nv_k = m->flex_vertnum[fk];
      if (m->flex_dim[fk] != 3) {
        for (int lv=0; lv < nv_k; lv++) is_surf[off_k+lv] = 1;
      } else {
        for (int lv=0; lv < nv_k; lv++) is_surf[off_k+lv] = 0;
        int ns = m->flex_shellnum[fk];
        const int* shell = m->flex_shell + m->flex_shelldataadr[fk];
        for (int s=0; s < ns; s++) {
          is_surf[off_k + shell[3 * s]] = 1;
          is_surf[off_k + shell[3 * s + 1]] = 1;
          is_surf[off_k + shell[3 * s + 2]] = 1;
        }
      }
    }
    topo->is_surf = is_surf;
  }

  // static flex-pair filter fok[k*nfd+kj]: masks, selfcollide, <=2-cell interpolated self skip,
  // and static-vs-static skip (pairs with zero dynamic vertices carry no DOFs and zero motion)
  int has_interp_self = 0;
  for (int k=0; k < nfd; k++) {
    for (int kj=0; kj < nfd; kj++) {
      int fk = flist[k], fj = flist[kj];
      int ok = (topo->fdyn[k] || topo->fdyn[kj]) &&
               !maskFiltered(m->flex_contype[fk], m->flex_conaffinity[fk], m->flex_contype[fj],
                             m->flex_conaffinity[fj]);
      if (kj == k) {
        ok = ok && (m->flex_selfcollide[fk] != mjFLEXSELF_NONE);
        if (ok && m->flex_interp[fk]) {
          if (m->flex_interp[fk] > 0) {
            const int* cn = m->flex_cellnum + 3 * fk;
            if (cn[0] <= 2 && cn[1] <= 2 && cn[2] <= 2) {
              ok = 0;
            } else {
              has_interp_self = 1;
            }
          } else {
            has_interp_self = 1;
          }
        }
      }
      topo->fok[k*nfd+kj] = ok;
    }
  }

  // per-point cell ranges for self-colliding interpolated flexes with >= 3 cells on some axis
  topo->vcell_lo = NULL;
  topo->vcell_hi = NULL;
  if (has_interp_self && nfv > 0) {
    topo->vcell_lo = mjSTACKALLOC(d, 3 * nfv, int);
    topo->vcell_hi = mjSTACKALLOC(d, 3 * nfv, int);
    for (int k=0; k < nfd; k++) {
      int fk = flist[k];
      if (!m->flex_interp[fk] || !topo->fok[k*nfd+k]) continue;
      int off_k = fxadr[k], nv_k = m->flex_vertnum[fk];
      if (m->flex_interp[fk] < 0) {
        const int* vn = m->flex_vertnode + 4 * m->flex_cagevertadr[fk];
        for (int lv=0; lv < nv_k; lv++) {
          int* dst = topo->vcell_lo + 3 * (off_k + lv);
          dst[0] = vn[4*lv+0];
          dst[1] = vn[4*lv+1];
          dst[2] = vn[4*lv+2];
        }
      } else {
        for (int lv=0; lv < nv_k; lv++) {
          mjc_vertCellRange(m, fk, lv, topo->vcell_lo + 3 * (off_k + lv),
                            topo->vcell_hi + 3 * (off_k + lv));
        }
      }
    }
  }

  // body of each point (-1 for interpolated flexes, whose vertices have no body)
  int npt_all = 0;
  for (int k=0; k < nfd; k++) {
    int top = fxadr[k] + m->flex_vertnum[flist[k]];
    if (top > npt_all) npt_all = top;
  }
  topo->ptbody = mjSTACKALLOC(d, npt_all > 0 ? npt_all : 1, int);
  for (int k=0; k < nfd; k++) {
    int fk = flist[k];
    int interp = (m->flex_interp[fk] != 0);
    for (int lv=0; lv < m->flex_vertnum[fk]; lv++) {
      topo->ptbody[fxadr[k] + lv] = interp ? -1 : m->flex_vertbodyid[m->flex_vertadr[fk] + lv];
    }
  }

  // compact ascending-geom-id table of eligible static collidable geoms with cached world AABBs
  int all_ct = 0, all_ca = 0, any_dyn = 0;
  char any_non1d = 0;
  for (int k=0; k < nfd; k++) {
    if (!topo->fdyn[k]) continue;
    int fk = flist[k];
    any_dyn = 1;
    all_ct |= m->flex_contype[fk];
    all_ca |= m->flex_conaffinity[fk];
    if (m->flex_dim[fk] != 1) any_non1d = 1;
  }
  topo->any_non1d = any_non1d;
  int nsg = 0;
  if (any_dyn && (all_ct || all_ca)) {
    for (int gi=0; gi < m->ngeom; gi++) {
      if (staticGeomEligible(m, gi, all_ct, all_ca, any_non1d)) nsg++;
    }
  }
  topo->nsg = nsg;
  if (nsg > 0) {
    topo->sg_id = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_type = mjSTACKALLOC(d, (size_t)nsg, unsigned char);
    topo->sg_ct = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_ca = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_aabb = mjSTACKALLOC(d, (size_t)6 * (size_t)nsg, mjtNum);
    topo->sg_eps = mjSTACKALLOC(d, (size_t)nsg, mjtNum);
    topo->sg_gvadr = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_gvnum = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_geadr = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_genum = mjSTACKALLOC(d, (size_t)nsg, int);
    topo->sg_extracted = mjSTACKALLOC(d, (size_t)nsg, char);
    topo->sg_live = mjSTACKALLOC(d, (size_t)nsg, int);
    if (nfd >= 2) {
      size_t words = ((size_t)nfd + 63) / 64;
      if ((uint64_t)words <= (CAND_FGBITS_MAXBYTES / sizeof(uint64_t)) / (uint64_t)nsg) {
        topo->fg_bits = mjSTACKALLOC(d, (size_t)nsg * words, uint64_t);
        topo->fg_words = words;
      }
    }
    int si = 0;
    for (int gi=0; gi < m->ngeom; gi++) {
      if (!staticGeomEligible(m, gi, all_ct, all_ca, any_non1d)) continue;
      int gtype = m->geom_type[gi];
      topo->sg_id[si] = gi;
      topo->sg_type[si] = (unsigned char)gtype;
      if (gtype == mjGEOM_SDF) topo->has_sdf = 1;
      topo->sg_ct[si] = m->geom_contype[gi];
      topo->sg_ca[si] = m->geom_conaffinity[gi];
      mjtNum* ga = topo->sg_aabb + 6 * (size_t)si;
      if (gtype == mjGEOM_PLANE) {
        for (int c=0; c < 6; c++) ga[c] = 0;
        topo->sg_eps[si] = 0;
      } else {
        const mjtNum* la = m->geom_aabb + 6 * gi;
        const mjtNum* gp = d->geom_xpos + 3 * gi;
        const mjtNum* gR = d->geom_xmat + 9 * gi;
        mju_mulMatVec3(ga, gR, la);
        for (int c=0; c < 3; c++) ga[c] += gp[c];
        for (int c=0; c < 3; c++)
          ga[3+c] = mju_abs(gR[3*c]) * la[3] + mju_abs(gR[3*c+1]) * la[4] +
                    mju_abs(gR[3*c+2]) * la[5];
        mjtNum scale = 1 + maxAbs3(gp) + maxAbs3(la) + maxAbs3(la + 3) +
                       maxAbs3(ga) + maxAbs3(ga + 3);
#ifdef mjUSESINGLE
        topo->sg_eps[si] = geomBoxEps(scale);
#else
        // mesh_vert is narrowed from double to float during compile (up to 0.5 * FLT_EPSILON)
        topo->sg_eps[si] = gtype == mjGEOM_MESH ? 1e-6 * scale : geomBoxEps(scale);
#endif
      }
      topo->sg_gvadr[si] = 0;
      topo->sg_gvnum[si] = 0;
      topo->sg_geadr[si] = 0;
      topo->sg_genum[si] = 0;
      topo->sg_extracted[si] = 0;
      si++;
    }
  }
}


// compute upper-bound feature buffer capacities (gvcap, gecap, each >= 1) for topo's eligible
// static geoms; returns 1 on success or 0 on integer/size overflow
int mjc_candTopoGeomCap(const mjModel* m, const mjcCandTopo* topo, int* gvcap, int* gecap) {
  uint64_t max_num = ((uint64_t)INT_MAX < (uint64_t)(SIZE_MAX / sizeof(mjtNum)))
                         ? (uint64_t)INT_MAX
                         : (uint64_t)(SIZE_MAX / sizeof(mjtNum));
  uint64_t max_gv = max_num / 3;
  uint64_t max_ge = max_num / 6;
  uint64_t gvcap_u64 = 1, gecap_u64 = 1;
  for (int si=0; si < topo->nsg; si++) {
    int gi = topo->sg_id[si];
    unsigned char gtype = topo->sg_type[si];
    int cap_v = (topo->any_non1d || gtype == mjGEOM_SPHERE) ? geomVertCap(m, gi) : 0;
    if (cap_v < 0) return 0;
    uint64_t addv = (uint64_t)cap_v;
    uint64_t adde = geomEdgeCap(m, gi);
    if (addv > max_gv - gvcap_u64 || adde > max_ge - gecap_u64) return 0;
    gvcap_u64 += addv;
    gecap_u64 += adde;
  }
  *gvcap = (int)gvcap_u64;
  *gecap = (int)gecap_u64;
  return 1;
}


// bind caller-allocated feature buffers to topo for lazy, append-only static-geom extraction
void mjc_candTopoBindGeomBuf(mjcCandTopo* topo, mjtNum* gv, mjtNum* ge, int* gvgeom, int* gegeom,
                             int gvcap, int gecap) {
  if (gvcap < 0 || gecap < 0) {
    mju_error("mjc_candTopoBindGeomBuf: negative feature buffer capacity");
  }
  if ((topo->has_sg_index || topo->lazy_geom) && topo->nsg > 0) {
    clearStaticGeomIndex(topo);
  }
  topo->gv_buf = gv;
  topo->ge_buf = ge;
  topo->gvgeom_buf = gvgeom;
  topo->gegeom_buf = gegeom;
  topo->gv_cap = gvcap;
  topo->ge_cap = gecap;
  topo->ngv_cur = 0;
  topo->nge_cur = 0;
  topo->lazy_geom = 1;
  topo->has_sg_index = (topo->nsg > 0);
}


// bind optional per-vertex minimum midsurface detection reach for VERT_TRI and VERT_GEOM pairs
void mjc_candTopoBindAdhReach(mjcCandTopo* topo, const mjtNum* adh_reach) {
  topo->adh_reach = adh_reach;
  topo->has_adh_reach = 0;
}


// the broad phase's inputs and derived per-call tables, shared read-only by its work units
typedef struct {
  const mjModel* m;
  const mjData* d;
  const mjtNum* x;
  const mjtNum* gv;
  const mjtNum* ge;
  const int* gvgeom;
  const int* gegeom;
  int ngv, nge;
  const mjtNum* radii;
  mjtNum thresh, threshGeom;
  const mjtNum* dfrom;
  const mjtNum* dto;
  mjtNum ghat;
  int nfv;
  const int* fidx;
  const int* pjnv;
  const int* flist;
  const int* fxadr;
  int nfd;
  const int* pt2flex;
  const mjtNum* dl;        // per point travel                                       (nfv)
  const mjtNum* fsweep;    // per flex largest travel                                (nfd)
  const mjtNum* fstale;    // per flex largest distance from the BVH's configuration (nfd)
  const mjtNum* fstale_lo;  // per flex signed min (x - flexvert_xpos)             (3*nfd)
  const mjtNum* fstale_hi;  // per flex signed max (x - flexvert_xpos)             (3*nfd)
  const mjtNum* fdisp_lo;   // per flex signed min (dto - dfrom)                   (3*nfd)
  const mjtNum* fdisp_hi;   // per flex signed max (dto - dfrom)                   (3*nfd)
  const char* fdir_ok;      // 1 if fstale_{lo,hi} and fdisp_{lo,hi} are finite      (nfd)
  const mjtNum* rmax;       // per flex max vertex radius                            (nfd)
  const mjtNum* adh_reach;  // per-vertex minimum midsurface reach (NULL if inactive) (nfv)
  const mjtNum* adh_rmax;   // per flex max adhesive reach (NULL if inactive)        (nfd)
  const mjtNum* fbox;      // per flex dynamic vert box [c(3), h(3), marg]           (7*nfd)
  const char* fdyn;        // 1 if flex k has any dynamic vertex                     (nfd)
  const char* geom_live;   // 1 if flex k overlaps any static geom corner/edge       (nfd)
  const char* fok;         // active flex-pair filter (after root-AABB cull)         (nfd*nfd)
  const int* ptbody;       // body of each point                                     (npt_all)
  const mjcCandSurf* surf; // per-flex surface topology & ownership masks            (nfd)
  const char* is_surf;     // 1 if point lies on a surface (NULL when no dim-3 flex) (nfv)
  const int* vcell_lo;     // per-point cell range lo (NULL when no interp self-col) (3*nfv)
  const int* vcell_hi;     // per-point cell range hi (NULL when no interp self-col) (3*nfv)
  const int* sg_id;        // static geom model ids                                  (nsg)
  const unsigned char* sg_type;  // static geom types                                (nsg)
  const int* sg_ct;        // static geom contype                                    (nsg)
  const int* sg_ca;        // static geom conaffinity                                (nsg)
  const mjtNum* sg_aabb;   // cached world AABBs [c(3), h(3)]                        (6*nsg)
  const mjtNum* sg_eps;    // conservative AABB rounding/narrowing slack             (nsg)
  const int* sg_gvadr;     // static geom start index in gv                          (nsg)
  const int* sg_gvnum;     // static geom vertex feature count                       (nsg)
  const int* sg_geadr;     // static geom start index in ge                          (nsg)
  const int* sg_genum;     // static geom edge feature count                         (nsg)
  const int* fg_adr;       // CSR offsets into fg_sg (NULL for legacy unindexed)     (nfd+1)
  const int* fg_sg;        // overlapping static-geom indices in ascending sg order
  // the points that meet the static geoms: their bounding box and largest margin (padded), so a
  // geom whose box misses the padded point box has no candidate; npg: number of such points
  mjtNum pglo[3], pghi[3], pgmarg;
  int npg;
} candCtx;

// a unit's BVH query scratch; stampG dedups the edges of one query (stamp == qid)
typedef struct {
  int* stk;
  int* outel;
  int* stampG;
  int qid;
} candScratch;

// work units of the broad phase, in the serial order: point-vs-static-geom, geom corners & edges
// against dynamic flex BVHs, per-flex-pair vertex-vs-triangle and edge-vs-edge BVH queries
enum { candGEOMVERT = 0, candCORNER, candGEDGE, candVERT, candEDGE };
typedef struct {
  int kind, k, kj, lo, hi;
} candUnit;


// test whether two [center(3), halfsize(3)] AABBs overlap with symmetric padding pad
static inline int aabbOverlap(const mjtNum* aa, const mjtNum* ab, mjtNum pad) {
  return mju_abs(aa[0] - ab[0]) <= aa[3] + ab[3] + pad &&
         mju_abs(aa[1] - ab[1]) <= aa[4] + ab[4] + pad &&
         mju_abs(aa[2] - ab[2]) <= aa[5] + ab[5] + pad;
}


// test whether two vertices share a primary cage triangle node (stored in vcell_lo[3*v])
static inline int vertCageShared(const int* vcell_lo, int u, int v) {
  const int* a = vcell_lo + 3 * u;
  const int* b = vcell_lo + 3 * v;
  return a[0] == b[0] || a[0] == b[1] || a[0] == b[2] ||
         a[1] == b[0] || a[1] == b[1] || a[1] == b[2] ||
         a[2] == b[0] || a[2] == b[1] || a[2] == b[2];
}


// return 1 if interpolated flex vertices u and v share a cage (check_cell == 2) or cell
static inline int vertInterpShared(const int* vcell_lo, const int* vcell_hi, int check_cell,
                                   int u, int v) {
  return check_cell == 2 ? vertCageShared(vcell_lo, u, v)
                         : vertCellShared(vcell_lo, vcell_hi, u, v);
}


// build directional relative-frame query AABB [qc, qh] against a flex BVH at flexvert_xpos whose
// vertices shift by [stale_lo, stale_hi] and sweep by [disp_lo, disp_hi], for a query primitive
// with static AABB [L1, H1] at x and displacement interval [d1_lo, d1_hi]. Returns 1 on success
// (all inputs finite), 0 to fall back to isotropic query padding.
static inline int dirBvhQueryBox(mjtNum qc[3], mjtNum qh[3], const mjtNum L1[3],
                                 const mjtNum H1[3], const mjtNum d1_lo[3], const mjtNum d1_hi[3],
                                 const mjtNum stale_lo[3], const mjtNum stale_hi[3],
                                 const mjtNum disp_lo[3], const mjtNum disp_hi[3],
                                 mjtNum base_pad) {
  mjtNum pad = padEps(base_pad);
  if (!isfinite(pad)) return 0;
  for (int c=0; c < 3; c++) {
    if (!isfinite(L1[c]) || !isfinite(H1[c]) || !isfinite(d1_lo[c]) || !isfinite(d1_hi[c])) {
      return 0;
    }
    mjtNum hi_rel = disp_hi[c] - d1_lo[c];
    mjtNum lo_rel = disp_lo[c] - d1_hi[c];
    mjtNum shift_lo = hi_rel > 0 ? hi_rel : 0;
    mjtNum shift_hi = lo_rel < 0 ? lo_rel : 0;
    mjtNum scale = mju_abs(L1[c]) + mju_abs(H1[c]) + mju_abs(stale_lo[c]) + mju_abs(stale_hi[c]) +
                   mju_abs(disp_lo[c]) + mju_abs(disp_hi[c]) + mju_abs(d1_lo[c]) +
                   mju_abs(d1_hi[c]) + mju_abs(pad);
    mjtNum p = pad + geomBoxEps(scale);
    mjtNum qlo = L1[c] - stale_hi[c] - shift_lo - p;
    mjtNum qhi = H1[c] - stale_lo[c] - shift_hi + p;
    qc[c] = (qlo + qhi) / 2;
    qh[c] = (qhi - qlo) / 2;
    if (!isfinite(qc[c]) || !isfinite(qh[c])) return 0;
  }
  return 1;
}


// test one vertex-vs-triangle candidate (dim-2 element or dim-3 shell triangle) using local
// triangle travel (max dl of A,B,C) for tight addCand culling
static inline void candVertTri(const candCtx* cx, int kt, int kv, int v, int A, int B, int C,
                               mjtNum pb_v, mjtNum bo_hint, mjtNum pb_hint, int check_cell,
                               candSink* sink) {
  if (kv == kt && (v == A || v == B || v == C)) return;  // the self-adjacent triangle
  if (check_cell && (vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, v, A) ||
                     vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, v, B) ||
                     vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, v, C))) {
    return;  // same or neighboring interpolation cells/cage nodes on one flex
  }
  if (sameBody(cx->ptbody, v, A) || sameBody(cx->ptbody, v, B) || sameBody(cx->ptbody, v, C)) {
    return;  // vertex rides on the body of a triangle vertex
  }
  const mjtNum* dl = cx->dl;
  mjtNum dlt = dl[A];
  if (dl[B] > dlt) dlt = dl[B];
  if (dl[C] > dlt) dlt = dl[C];
  const mjtNum* radii = cx->radii;
  mjtNum bo = bo_hint >= 0 ? bo_hint : radii[v] + radii[A];
  mjtNum adh = 0;
  if (cx->adh_reach) {
    const mjtNum* ar = cx->adh_reach;
    if (ar[v] > adh) adh = ar[v];
    if (ar[A] > adh) adh = ar[A];
    if (ar[B] > adh) adh = ar[B];
    if (ar[C] > adh) adh = ar[C];
  }
  mjtNum lim;
  if (adh > bo + pb_v) {
    lim = padEps(adh + dl[v] + dlt);
  } else {
    mjtNum thv = padEps(pb_v + dl[v] + dlt);
    lim = bo + thv;
  }
  if (lim <= 0) return;
  mjtNum lim_e = padEps(lim);
  const mjtNum* x = cx->x;
  mjtNum dist2 = 0;
  const mjtNum *xv = x + 3 * v, *xA = x + 3 * A, *xB = x + 3 * B, *xC = x + 3 * C;
  for (int c=0; c < 3; c++) {
    mjtNum lo = xA[c], hi = lo;
    if (xB[c] < lo) lo = xB[c];
    else if (xB[c] > hi) hi = xB[c];
    if (xC[c] < lo) lo = xC[c];
    else if (xC[c] > hi) hi = xC[c];
    mjtNum gap = lo - xv[c] > xv[c] - hi ? lo - xv[c] : xv[c] - hi;
    if (gap > 0) dist2 += gap * gap;
  }
  if (dist2 > lim_e * lim_e) return;
  mjtNum kb = (dl[v] == 0 || dlt == 0) ? dl[v] + dlt : -1;
  addCandFF(mjcFLEX_VERT_TRI, v, A, B, C, bo, pb_hint, dist2, lim, kb, x, radii, cx->dfrom,
            cx->dto, cx->ghat, adh, sink);
}


// test one flex-edge vs flex-edge candidate after BVH lookup, using local edge travel
// and precomputed query edge AABB [lo1, hi1]
static inline void candEdgePair(const candCtx* cx, int self, int e1, int a1, int b1,
                                const mjtNum lo1[3], const mjtNum hi1[3], int off_k,
                                const int* edge_k, int e2, mjtNum pb_e1, mjtNum bo_hint,
                                mjtNum pb_hint, mjtNum d1, int check_cell, int qid, int* stampG,
                                candSink* sink) {
  if (self && e2 <= e1) return;  // canonical within a flex
  if (stampG[e2] == qid) return;
  stampG[e2] = qid;
  int a2 = off_k + edge_k[2*e2], b2 = off_k + edge_k[2*e2+1];
  if (a1 == a2 || a1 == b2 || b1 == a2 || b1 == b2) return;  // shared vertex -> adjacent, skip
  if (check_cell && (vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, a1, a2) ||
                     vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, a1, b2) ||
                     vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, b1, a2) ||
                     vertInterpShared(cx->vcell_lo, cx->vcell_hi, check_cell, b1, b2))) {
    return;  // same or neighboring interpolation cells/cage nodes on one flex
  }
  if (sameBody(cx->ptbody, a1, a2) || sameBody(cx->ptbody, a1, b2) ||
      sameBody(cx->ptbody, b1, a2) || sameBody(cx->ptbody, b1, b2)) {
    return;  // endpoints ride on one body
  }
  const mjtNum* radii = cx->radii;
  mjtNum d2 = cx->dl[a2] > cx->dl[b2] ? cx->dl[a2] : cx->dl[b2];
  mjtNum the = pb_e1 + d1 + d2;
  the = padEps(the);
  mjtNum bo = bo_hint >= 0 ? bo_hint : radii[a1] + radii[a2];
  mjtNum lim = bo + the;
  if (lim <= 0) return;
  mjtNum lim_e = padEps(lim);
  const mjtNum* x = cx->x;
  const mjtNum* xa = x + 3 * a2;
  const mjtNum* xb = x + 3 * b2;
  mjtNum d2box = 0;
  for (int c=0; c < 3; c++) {
    mjtNum lo2 = xa[c] < xb[c] ? xa[c] : xb[c];
    mjtNum hi2 = xa[c] > xb[c] ? xa[c] : xb[c];
    mjtNum gap = lo2 - hi1[c] > lo1[c] - hi2 ? lo2 - hi1[c] : lo1[c] - hi2;
    if (gap > 0) d2box += gap * gap;
  }
  if (d2box > lim_e * lim_e) return;
  mjtNum kb = (d1 == 0 || d2 == 0) ? d1 + d2 : -1;
  addCandFF(mjcFLEX_EDGE_EDGE, a1, b1, a2, b2, bo, pb_hint, d2box, lim, kb, x, radii, cx->dfrom,
            cx->dto, cx->ghat, 0, sink);
}


// L1-packed eligible dynamic flex AABB and collision metadata for single-pass step-2 culling
typedef struct {
  mjtNum lo[3], hi[3];  // ra[c] -/+ (ra[3+c] + fboxG[k] + 2*fgeps[k])
  int k, ct, ca, dim;
} candFlexBox;


// whether an extracted static geom has at least one corner or edge feature usable by flex dim_k
static inline int sgHasFeatForFlex(int dim_k, unsigned char gtype, int gvnum, int genum) {
  if (!ipcGeomSupported(dim_k, gtype)) return 0;
  return (gvnum > 0 && (dim_k != 1 || gtype == mjGEOM_SPHERE)) || genum > 0;
}


// whether eligible flex k's padded element BVH and masks overlap static geom si
static inline int sgHitsFlexBox(const mjModel* m, const mjData* d, const mjcCandTopo* topo,
                                int fk, int k, int si, int* stk) {
  if (maskFiltered(topo->sg_ct[si], topo->sg_ca[si],
                   m->flex_contype[fk], m->flex_conaffinity[fk])) {
    return 0;
  }
  const mjtNum* ga = topo->sg_aabb + 6 * (size_t)si;
  mjtNum pad = topo->fboxG[k] + topo->fgeps[k] + topo->sg_eps[si];
  mjtNum qh[3] = {ga[3] + pad, ga[4] + pad, ga[5] + pad};
  return bvhHasHit(m, d, fk, ga, qh, stk);
}


// lazily extract static geom si and record an overlap with flex k (dim_k);
// returns -1 if si emits no features (caller breaks), 0 if none apply to dim_k, 1 if recorded
static inline int recordStaticGeomHit(const mjModel* m, const mjData* d, mjcCandTopo* topo,
                                      int si, unsigned char gtype, int k, int dim_k,
                                      int* s_used, int* any_bvh, int* need_stamp) {
  if (topo->lazy_geom && !topo->sg_extracted[si]) {
    extractStaticGeom(m, d, topo, si);
  }
  if (topo->sg_gvnum[si] == 0 && topo->sg_genum[si] == 0) return -1;
  if (!sgHasFeatForFlex(dim_k, gtype, topo->sg_gvnum[si], topo->sg_genum[si])) return 0;
  topo->geom_live[k] = 1;
  topo->fg_cnt[k]++;
  *s_used = 1;
  *any_bvh = 1;
  if (topo->sg_genum[si] > 0) *need_stamp = 1;
  return 1;
}


// build CSR per-flex list of overlapping static-geom indices on the caller's stack frame,
// preserving strictly ascending si (hence geom-id) order per flex; decodes fg_bits when recorded
// during step 2, copies sg_live directly when only one flex is live, otherwise repeats the exact
// sgHitsFlexBox predicate
static void buildFgList(const mjModel* m, mjData* d, mjcCandTopo* topo, const int* flist,
                        int nfd, int nsg_live, const uint64_t* fg_bits, size_t fg_words,
                        int* stk, candCtx* cx) {
  int* fg_adr = mjSTACKALLOC(d, (size_t)(nfd + 1), int);
  uint64_t total_fg = 0;
  int nfd_live = 0, only_k = -1;
  fg_adr[0] = 0;
  for (int k=0; k < nfd; k++) {
    if (topo->geom_live[k]) {
      nfd_live++;
      only_k = k;
    }
    uint64_t next_fg = total_fg + (uint64_t)topo->fg_cnt[k];
    if (next_fg > (uint64_t)(INT_MAX / 2) || next_fg > (uint64_t)(SIZE_MAX / sizeof(int))) {
      mju_error("mjc_candidatesTopo: flex-geom overlap list overflow");
    }
    total_fg = next_fg;
    fg_adr[k + 1] = (int)total_fg;
    topo->fg_cnt[k] = fg_adr[k];  // reuse as write cursor below
  }
  int* fg_sg = mjSTACKALLOC(d, total_fg > 0 ? (size_t)total_fg : 1, int);
  if (fg_bits) {
    for (int i=0; i < nsg_live; i++) {
      int si = topo->sg_live[i];
      const uint64_t* row = fg_bits + (size_t)i * fg_words;
      for (size_t wi=0; wi < fg_words; wi++) {
        uint64_t bits = row[wi];
        while (bits) {
          int k = (int)((wi << 6) + (size_t)mju_ctz64(bits));
          bits &= bits - 1;
          if (topo->fg_cnt[k] >= fg_adr[k + 1]) {
            mju_error("mjc_candidatesTopo: flex-geom overlap count mismatch");
          }
          fg_sg[topo->fg_cnt[k]++] = si;
        }
      }
    }
  } else if (nfd_live == 1) {
    if (nsg_live != fg_adr[only_k+1] - fg_adr[only_k]) {
      mju_error("mjc_candidatesTopo: flex-geom overlap count mismatch");
    }
    if (nsg_live > 0) {
      mju_copyInt(fg_sg + fg_adr[only_k], topo->sg_live, nsg_live);
    }
    topo->fg_cnt[only_k] = fg_adr[only_k+1];
  } else if (nfd_live >= 2) {
    int own_stk = (stk == NULL);
    if (own_stk) {
      mj_markStack(d);
      stk = mjSTACKALLOC(d, (size_t)topo->maxbvh, int);
    }
    for (int i=0; i < nsg_live; i++) {
      int si = topo->sg_live[i];
      unsigned char gtype = topo->sg_type[si];
      int gvn = topo->sg_gvnum[si], gen = topo->sg_genum[si];
      for (int k=0; k < nfd; k++) {
        if (!topo->geom_live[k]) continue;
        int fk = flist[k];
        if (sgHasFeatForFlex(m->flex_dim[fk], gtype, gvn, gen) &&
            sgHitsFlexBox(m, d, topo, fk, k, si, stk)) {
          if (topo->fg_cnt[k] >= fg_adr[k + 1]) {
            mju_error("mjc_candidatesTopo: flex-geom overlap count mismatch");
          }
          fg_sg[topo->fg_cnt[k]++] = si;
        }
      }
    }
    if (own_stk) {
      mj_freeStack(d);
    }
  }
  for (int k=0; k < nfd; k++) {
    if (topo->fg_cnt[k] != fg_adr[k + 1]) {
      mju_error("mjc_candidatesTopo: flex-geom overlap count mismatch");
    }
  }
  cx->fg_adr = fg_adr;
  cx->fg_sg = fg_sg;
}


// descend flex fk's BVH for one geom corner feature c (geom gi) and emit candidates
static inline void candCornerHits(const candCtx* cx, const mjcCandSurf* sk, int fk, int dim_k,
                                  int ne_k, int off_k, const int* tri_k, mjtNum reachG,
                                  const mjtNum* p, const mjtNum qhvG[3], int c, int gi,
                                  candScratch* w, candSink* sink) {
  int n = bvhBox(cx->m, cx->d, fk, p, qhvG, w->stk, w->outel, ne_k);
  const int* outel = w->outel;
  for (int i=0; i < n && !sink->full; i++) {
    int e = outel[i];
    if (sk->is_dim3) {
      int tc = sk->tet_cnt[e];
      for (int t=0; t < tc && !sink->full; t++) {
        int st = sk->tet_tri[4 * e + t];
        mjcFlexPair con = {mjcGEOM_CORNER_TRI,
                           {c, off_k + tri_k[3 * st], off_k + tri_k[3 * st + 1],
                            off_k + tri_k[3 * st + 2]},
                           gi};
        addCand(con, cx->m, cx->d, cx->x, cx->gv, cx->ge, cx->radii, reachG, cx->dfrom, cx->dto,
                cx->ghat, 0, sink);
      }
    } else if (dim_k == 2) {
      mjcFlexPair con = {mjcGEOM_CORNER_TRI,
                         {c, off_k + tri_k[3*e], off_k + tri_k[3*e+1], off_k + tri_k[3*e+2]},
                         gi};
      addCand(con, cx->m, cx->d, cx->x, cx->gv, cx->ge, cx->radii, reachG, cx->dfrom, cx->dto,
              cx->ghat, 0, sink);
    } else {
      const int* el_k = cx->m->flex_elem + cx->m->flex_elemdataadr[fk];
      mjcFlexPair con = {mjcGEOM_CORNER_EDGE,
                         {c, off_k + el_k[2*e], off_k + el_k[2*e+1], 0},
                         gi};
      addCand(con, cx->m, cx->d, cx->x, cx->gv, cx->ge, cx->radii, reachG, cx->dfrom, cx->dto,
              cx->ghat, 0, sink);
    }
  }
}


// descend flex fk's BVH for one geom edge feature c (geom gi) and emit candidates
static inline void candGedgeHits(const candCtx* cx, const mjcCandSurf* sk, int fk, int ned_k,
                                 int ne_k, int off_k, const int* edge_k, const int* triedge_k,
                                 mjtNum reachG, const mjtNum qc[3], const mjtNum qh[3], int c,
                                 int gi, candScratch* w, candSink* sink) {
  int n = bvhBox(cx->m, cx->d, fk, qc, qh, w->stk, w->outel, ne_k);
  if (!n) return;
  const int* outel = w->outel;
  int* stampG = w->stampG;
  int qid = ++w->qid;
  for (int i=0; i < n && !sink->full; i++) {
    int e = outel[i];
    if (sk->is_dim3) {
      int tc = sk->tet_cnt[e];
      for (int t=0; t < tc && !sink->full; t++) {
        int st = sk->tet_tri[4 * e + t];
        for (int j=0; j < 3 && !sink->full; j++) {
          int e2 = triedge_k[3 * st + j];
          if (stampG[e2] == qid) continue;
          stampG[e2] = qid;
          mjcFlexPair con = {mjcGEOM_EDGE_EDGE,
                             {c, off_k + edge_k[2 * e2], off_k + edge_k[2 * e2 + 1], 0},
                             gi};
          addCand(con, cx->m, cx->d, cx->x, cx->gv, cx->ge, cx->radii, reachG, cx->dfrom, cx->dto,
                  cx->ghat, 0, sink);
        }
      }
    } else {
      for (int j=0; j < ned_k && !sink->full; j++) {
        int e2 = triedge_k[ned_k*e+j];
        if (stampG[e2] == qid) continue;
        stampG[e2] = qid;
        mjcFlexPair con = {mjcGEOM_EDGE_EDGE,
                           {c, off_k + edge_k[2 * e2], off_k + edge_k[2 * e2 + 1], 0},
                           gi};
        addCand(con, cx->m, cx->d, cx->x, cx->gv, cx->ge, cx->radii, reachG, cx->dfrom, cx->dto,
                cx->ghat, 0, sink);
      }
    }
  }
}


// run one work unit, pushing its candidates onto sink in the serial order
static void candRun(const candCtx* cx, const candUnit* u, candScratch* w, candSink* sink) {
  const mjModel* m = cx->m;
  const mjData* d = cx->d;
  const mjtNum* x = cx->x;
  const mjtNum* gv = cx->gv;
  const mjtNum* ge = cx->ge;
  const mjtNum* radii = cx->radii;
  const mjtNum* dfrom = cx->dfrom;
  const mjtNum* dto = cx->dto;
  const mjtNum* dl = cx->dl;
  mjtNum ghat = cx->ghat;
  int nfd = cx->nfd;

  if (u->kind == candGEOMVERT) {
    if (!cx->npg) return;
    for (int si=u->lo; si < u->hi; si++) {  // free point (flex vert) vs eligible STATIC geom
      int gi = cx->sg_id[si];
      int gtype = cx->sg_type[si];
      int gct = cx->sg_ct[si], gca = cx->sg_ca[si];

      if (gtype == mjGEOM_PLANE) {
        const mjtNum* gp = d->geom_xpos + 3 * gi;
        const mjtNum* gR = d->geom_xmat + 9 * gi;
        mjtNum pn[3] = {gR[2], gR[5], gR[8]};
        mjtNum apn[3] = {mju_abs(pn[0]), mju_abs(pn[1]), mju_abs(pn[2])};
        for (int k=0; k < nfd && !sink->full; k++) {
          const mjtNum* fb = cx->fbox + 7 * k;
          if (fb[6] < 0) continue;
          int fk = cx->flist[k];
          if (!ipcGeomSupported(m->flex_dim[fk], gtype)) continue;
          if (maskFiltered(gct, gca, m->flex_contype[fk], m->flex_conaffinity[fk])) continue;
          mjtNum dmin = pn[0] * (fb[0] - gp[0]) + pn[1] * (fb[1] - gp[1]) +
                        pn[2] * (fb[2] - gp[2]) -
                        (apn[0] * fb[3] + apn[1] * fb[4] + apn[2] * fb[5]);
          if (dmin > fb[6]) continue;
          int off_k = cx->fxadr[k], nv_k = m->flex_vertnum[fk];
          for (int lv=0; lv < nv_k && !sink->full; lv++) {
            int v = off_k + lv;
            if (cx->fidx[v] < 0 && !(cx->pjnv && cx->pjnv[v] > 0)) continue;
            if (cx->is_surf && !cx->is_surf[v]) continue;
            mjtNum g = pn[0] * (x[3*v+0] - gp[0]) + pn[1] * (x[3*v+1] - gp[1]) +
                       pn[2] * (x[3*v+2] - gp[2]);
            mjtNum rv = radii[v];
            mjtNum pb = rv < ghat ? rv : ghat;
            mjtNum adh_v = (cx->adh_reach && cx->adh_reach[v] > 0) ? cx->adh_reach[v] : 0;
            int hit;
            if (adh_v > 0) {
              mjtNum base = rv + pb;
              if (adh_v > base) base = adh_v;
              mjtNum tlim = rv + cx->thresh;
              if (adh_v > tlim) tlim = adh_v;
              hit = (g < tlim + dl[v] && g < base + dl[v]);
            } else {
              hit = (g < rv + (cx->thresh + dl[v]) && g < rv + pb + dl[v]);
            }
            if (hit) {
              mjcFlexPair con = {mjcFLEX_VERT_GEOM, {v, 0, 0, 0}, gi};
              sinkPush(sink, &con);
            }
          }
        }
        continue;
      }

      // non-plane static geom: reuse cached rotated world AABB from mjc_candTopoInit
      const mjtNum* gbox = cx->sg_aabb + 6 * (size_t)si;
      mjtNum geps_s = cx->sg_eps[si];
      mjtNum pgm = cx->pgmarg + geps_s;
      if (gbox[0] - gbox[3] - pgm > cx->pghi[0] ||
          gbox[0] + gbox[3] + pgm < cx->pglo[0] ||
          gbox[1] - gbox[4] - pgm > cx->pghi[1] ||
          gbox[1] + gbox[4] + pgm < cx->pglo[1] ||
          gbox[2] - gbox[5] - pgm > cx->pghi[2] ||
          gbox[2] + gbox[5] + pgm < cx->pglo[2]) {
        continue;
      }
      for (int k=0; k < nfd && !sink->full; k++) {
        const mjtNum* fb = cx->fbox + 7 * k;
        if (fb[6] < 0) continue;
        int fk = cx->flist[k];
        if (!ipcGeomSupported(m->flex_dim[fk], gtype)) continue;
        if (maskFiltered(gct, gca, m->flex_contype[fk], m->flex_conaffinity[fk])) continue;
        if (!aabbOverlap(fb, gbox, fb[6] + geps_s)) continue;
        int off_k = cx->fxadr[k], nv_k = m->flex_vertnum[fk];
        for (int lv=0; lv < nv_k && !sink->full; lv++) {
          int v = off_k + lv;
          if (cx->fidx[v] < 0 && !(cx->pjnv && cx->pjnv[v] > 0)) continue;
          if (cx->is_surf && !cx->is_surf[v]) continue;
          mjtNum rv = radii[v];
          mjtNum adh_v = (cx->adh_reach && cx->adh_reach[v] > 0) ? cx->adh_reach[v] : 0;
          mjtNum reach, marg;
          if (gtype == mjGEOM_SDF) {
            // keep unclamped thresh + 2*dl[v] to match addCand's SDF Lipschitz closing bound
            mjtNum t_sdf = adh_v > cx->thresh ? adh_v : cx->thresh;
            mjtNum m_sdf = adh_v > rv + cx->thresh ? adh_v : rv + cx->thresh;
            reach = t_sdf + (mjtNum)2.0 * dl[v];
            marg = m_sdf + dl[v] + geps_s;
          } else {
            mjtNum pb_v = pairBand2(rv, rv, ghat);
            if (pb_v < 0) pb_v = 0;
            if (adh_v > 0 && adh_v > rv + pb_v) {
              mjtNum tv = adh_v + geomBoxEps(1 + adh_v + dl[v]);
              reach = tv + dl[v];
              marg = reach + geps_s;
            } else {
              mjtNum tv = pb_v + geomBoxEps(1 + pb_v + rv + dl[v]);
              if (cx->thresh < tv || cx->thresh != cx->thresh) tv = cx->thresh;
              if (adh_v > 0 && rv + tv < adh_v) {
                tv = adh_v - rv + geomBoxEps(1 + adh_v + dl[v]);
              }
              reach = tv + dl[v];
              marg = reach + rv + geps_s;
            }
          }
          if (!aabbHit(gbox, x[3*v], x[3*v+1], x[3*v+2], marg, marg, marg)) {
            continue;
          }
          mjcFlexPair con = {mjcFLEX_VERT_GEOM, {v, 0, 0, 0}, gi};
          addCand(con, m, d, x, gv, ge, radii, reach, dfrom, dto, ghat, adh_v, sink);
        }
      }
    }
    return;
  }

  // query flex fk's element BVH (candCORNER, candGEDGE, candVERT, candEDGE)
  int k = u->k;
  int fk = cx->flist[k];
  int dim_k = m->flex_dim[fk];
  const mjcCandSurf* sk = &cx->surf[k];
  int ned_k = sk->ned;
  int ne_k = m->flex_elemnum[fk], off_k = cx->fxadr[k];
  const int* tri_k = sk->tri;
  const int* edge_k = sk->edge;
  const int* triedge_k = sk->triedge;
  mjtNum rk = m->flex_radius[fk];
  int ct_k = m->flex_contype[fk], ca_k = m->flex_conaffinity[fk];
  mjtNum fsweep_k = cx->fsweep[k], fstale_k = cx->fstale[k];
  int* stk = w->stk;
  int* outel = w->outel;
  int* stampG = w->stampG;

  const mjtNum* root_k = d->bvh_aabb_dyn + 6 * (m->flex_bvhadr[fk] - m->nbvhstatic);
  mjtNum rmax_k = cx->rmax[k];
  if (u->kind == candCORNER || u->kind == candGEDGE) {
    mjtNum geps_k = 0;
    mjtNum boxG = geomBoxReach(cx->threshGeom, rmax_k, rk, ghat, fsweep_k, fstale_k,
                               &geps_k, root_k);
    if (geps_k < 0) return;
    mjtNum reachG = cx->threshGeom + fsweep_k;
    mjtNum boxG_pad = boxG + geps_k;
    int indexed = (u->kj >= 0);
    int gi = indexed ? cx->sg_id[u->kj] : 0;
    mjtNum bx = indexed ? paddedGeomBox(m, gi, boxG_pad) : 0;
    if (u->kind == candCORNER) {
      int base = indexed ? cx->sg_gvadr[u->kj] : 0;
      for (int c=base + u->lo; c < base + u->hi && !sink->full; c++) {
        if (!indexed) {
          gi = cx->gvgeom[c];
          if (dim_k == 1 && m->geom_type[gi] != mjGEOM_SPHERE) continue;
          if (maskFiltered(m->geom_contype[gi], m->geom_conaffinity[gi], ct_k, ca_k)) continue;
          bx = paddedGeomBox(m, gi, boxG_pad);
        }
        const mjtNum* p = &gv[3 * (size_t)c];
        mjtNum qhvG[3] = {bx, bx, bx};
        candCornerHits(cx, sk, fk, dim_k, ne_k, off_k, tri_k, reachG, p, qhvG, c, gi, w, sink);
      }
      return;
    }

    int base = indexed ? cx->sg_geadr[u->kj] : 0;
    for (int c=base + u->lo; c < base + u->hi && !sink->full; c++) {
      if (!indexed) {
        gi = cx->gegeom[c];
        if (!ipcGeomSupported(dim_k, m->geom_type[gi])) continue;
        if (maskFiltered(m->geom_contype[gi], m->geom_conaffinity[gi], ct_k, ca_k)) continue;
        bx = paddedGeomBox(m, gi, boxG_pad);
      }
      const mjtNum* p0 = &ge[6 * (size_t)c];
      const mjtNum* p1 = p0 + 3;
      mjtNum qc[3], qh[3];
      for (int kk=0; kk < 3; kk++) {
        qc[kk] = (p0[kk] + p1[kk]) / 2;
        qh[kk] = mju_abs(p1[kk] - p0[kk]) / 2 + bx;
      }
      candGedgeHits(cx, sk, fk, ned_k, ne_k, off_k, edge_k, triedge_k, reachG, qc, qh, c, gi,
                    w, sink);
    }
    return;
  }

  mjtNum dr_k = rmax_k > rk ? rmax_k - rk : 0;

  // flex vertex (of flex kj) vs flex triangle (of flex k): self + inter-flex, both under fok.
  // Query box uses 1*pairBandUpper (matching addCand's exact acceptance band); pre-cull against
  // the target flex's root AABB before per-vertex/per-edge band/query setup.
  mjtNum rmax_j = cx->rmax[u->kj];
  int pos_k = sk->rad_pos;
  int rad_unif = sk->rad_unif && cx->surf[u->kj].rad_unif;
  mjtNum bo_hint = rad_unif ? rmax_j + rmax_k : -1;
  mjtNum pb_hint = rad_unif ? pairBand2(rmax_j, rmax_k, ghat) : -1;
  mjtNum rb_pair = pairBandFlexMax(pos_k, rmax_k, cx->surf[u->kj].rad_pos, rmax_j);
  mjtNum root_base_pad = pairBandUpper(rb_pair, 0, 0, ghat) + rmax_j + dr_k;
  if (u->kind == candVERT && cx->adh_reach) {
    mjtNum adh_pair = mju_max(cx->adh_rmax[u->kj], cx->adh_rmax[k]);
    if (adh_pair > 0) {
      mjtNum adh_pad = adh_pair - rk + geomBoxEps(adh_pair + rk);
      if (adh_pad > root_base_pad) root_base_pad = adh_pad;
    }
  }
  mjtNum root_pad = padEps(root_base_pad + cx->fsweep[u->kj] + fsweep_k + fstale_k);
  int dir_k = cx->fdir_ok[k];
  const mjtNum* stale_lo_k = cx->fstale_lo + 3 * k;
  const mjtNum* stale_hi_k = cx->fstale_hi + 3 * k;
  const mjtNum* disp_lo_k = cx->fdisp_lo + 3 * k;
  const mjtNum* disp_hi_k = cx->fdisp_hi + 3 * k;
  mjtNum rc_lo[3], rc_hi[3];
  int dir_root_ok = 0;
  if (dir_k && cx->fdir_ok[u->kj]) {
    const mjtNum* disp_lo_j = cx->fdisp_lo + 3 * u->kj;
    const mjtNum* disp_hi_j = cx->fdisp_hi + 3 * u->kj;
    mjtNum rpad = padEps(root_base_pad);
    dir_root_ok = isfinite(rpad);
    for (int c=0; c < 3 && dir_root_ok; c++) {
      mjtNum lo_rel = disp_lo_k[c] - disp_hi_j[c];
      mjtNum hi_rel = disp_hi_k[c] - disp_lo_j[c];
      mjtNum shift_lo = lo_rel < 0 ? lo_rel : 0;
      mjtNum shift_hi = hi_rel > 0 ? hi_rel : 0;
      mjtNum rlo = root_k[c] - root_k[3 + c];
      mjtNum rhi = root_k[c] + root_k[3 + c];
      mjtNum scale = mju_abs(rlo) + mju_abs(rhi) + mju_abs(stale_lo_k[c]) + mju_abs(stale_hi_k[c]) +
                     mju_abs(disp_lo_k[c]) + mju_abs(disp_hi_k[c]) + mju_abs(disp_lo_j[c]) +
                     mju_abs(disp_hi_j[c]) + mju_abs(rpad);
      mjtNum p = rpad + geomBoxEps(scale);
      rc_lo[c] = rlo + stale_lo_k[c] + shift_lo - p;
      rc_hi[c] = rhi + stale_hi_k[c] + shift_hi + p;
      if (!isfinite(rc_lo[c]) || !isfinite(rc_hi[c])) dir_root_ok = 0;
    }
  }
  if (u->kind == candVERT) {
    if (dim_k < 2) return;
    int kv = u->kj;
    int check_cell = (kv == k && cx->vcell_lo != NULL && m->flex_interp[fk] != 0)
                     ? (m->flex_interp[fk] < 0 ? 2 : 1) : 0;
    int off_v = cx->fxadr[kv];
    for (int lv=u->lo; lv < u->hi && !sink->full; lv++) {
      int v = off_v + lv;
      if (cx->is_surf && !cx->is_surf[v]) continue;  // skip dim-3 interior vertices
      const mjtNum* xv = x + 3*v;
      if (dir_root_ok ? !(xv[0] >= rc_lo[0] && xv[0] <= rc_hi[0] &&
                          xv[1] >= rc_lo[1] && xv[1] <= rc_hi[1] &&
                          xv[2] >= rc_lo[2] && xv[2] <= rc_hi[2])
                      : !aabbHit(root_k, xv[0], xv[1], xv[2], root_pad, root_pad, root_pad)) {
        continue;
      }
      mjtNum rv = radii[v];
      mjtNum pb = pairBandUpper(rv, rmax_k, pos_k, ghat);
      mjtNum base_pad = pb + rv + dr_k;
      if (cx->adh_reach) {
        mjtNum adh_v = cx->adh_reach[v] > 0 ? cx->adh_reach[v] : 0;
        mjtNum adh_vk = mju_max(adh_v, cx->adh_rmax[k]);
        if (adh_vk > 0) {
          mjtNum bv_adh = adh_vk - rk + geomBoxEps(adh_vk + rk);
          if (bv_adh > base_pad) base_pad = bv_adh;
        }
      }
      mjtNum qc[3], qh[3];
      int use_dir = 0;
      if (dir_k) {
        mjtNum dv[3] = {dto[3*v+0] - dfrom[3*v+0],
                        dto[3*v+1] - dfrom[3*v+1],
                        dto[3*v+2] - dfrom[3*v+2]};
        use_dir = dirBvhQueryBox(qc, qh, xv, xv, dv, dv, stale_lo_k, stale_hi_k, disp_lo_k,
                                 disp_hi_k, base_pad);
      }
      if (!use_dir) {
        mjtNum bv = padEps(base_pad + dl[v] + fsweep_k + fstale_k);
        qc[0] = xv[0]; qc[1] = xv[1]; qc[2] = xv[2];
        qh[0] = bv;    qh[1] = bv;    qh[2] = bv;
      }
      int n = bvhBox(m, d, fk, qc, qh, stk, outel, ne_k);
      for (int i=0; i < n && !sink->full; i++) {
        int e = outel[i];
        if (sk->is_dim3) {
          int tc = sk->tet_cnt[e];
          for (int t=0; t < tc && !sink->full; t++) {
            int s = sk->tet_tri[4 * e + t];
            candVertTri(cx, k, kv, v, off_k + tri_k[3 * s], off_k + tri_k[3 * s + 1],
                        off_k + tri_k[3 * s + 2], pb, bo_hint, pb_hint, check_cell, sink);
          }
        } else {
          candVertTri(cx, k, kv, v, off_k + tri_k[3*e], off_k + tri_k[3*e+1],
                      off_k + tri_k[3*e+2], pb, bo_hint, pb_hint, check_cell, sink);
        }
      }
    }
    return;
  }

  // flex edge (of flex kj) vs flex edge (of flex k): for inter-flex pairs, candUnits picks the
  // smaller edge set as kj so fewer edges query the larger BVH; for self-contact (kj==k), e2 > e1
  int kj = u->kj;
  int self = (kj == k);
  int check_cell = (self && cx->vcell_lo != NULL && m->flex_interp[fk] != 0)
                   ? (m->flex_interp[fk] < 0 ? 2 : 1) : 0;
  const mjcCandSurf* sj = &cx->surf[kj];
  const int* edge_j = sj->edge;
  int off_j = cx->fxadr[kj];
  for (int e1=u->lo; e1 < u->hi && !sink->full; e1++) {
    int a1 = off_j + edge_j[2*e1], b1 = off_j + edge_j[2*e1+1];
    const mjtNum* xa1 = x + 3*a1;
    const mjtNum* xb1 = x + 3*b1;
    mjtNum lo1[3], hi1[3], qc[3], qh[3];
    for (int kk=0; kk < 3; kk++) {
      mjtNum va = xa1[kk], vb = xb1[kk];
      lo1[kk] = (va < vb || va != va) ? va : vb;
      hi1[kk] = (va > vb || va != va) ? va : vb;
    }
    if (dir_root_ok) {
      if (!(hi1[0] >= rc_lo[0] && lo1[0] <= rc_hi[0] &&
            hi1[1] >= rc_lo[1] && lo1[1] <= rc_hi[1] &&
            hi1[2] >= rc_lo[2] && lo1[2] <= rc_hi[2])) {
        continue;
      }
    } else if (!aabbHit(root_k, (lo1[0] + hi1[0]) / 2, (lo1[1] + hi1[1]) / 2,
                        (lo1[2] + hi1[2]) / 2, (hi1[0] - lo1[0]) / 2 + root_pad,
                        (hi1[1] - lo1[1]) / 2 + root_pad, (hi1[2] - lo1[2]) / 2 + root_pad)) {
      continue;
    }
    mjtNum r1 = radii[a1] > radii[b1] ? radii[a1] : radii[b1];
    mjtNum pb = pairBandUpper(r1, rmax_k, pos_k, ghat);
    mjtNum d1 = dl[a1] > dl[b1] ? dl[a1] : dl[b1];
    mjtNum base_pad = pb + r1 + dr_k;
    int use_dir = 0;
    if (dir_k) {
      mjtNum d1_lo[3], d1_hi[3];
      for (int kk=0; kk < 3; kk++) {
        mjtNum da = dto[3*a1+kk] - dfrom[3*a1+kk];
        mjtNum db = dto[3*b1+kk] - dfrom[3*b1+kk];
        d1_lo[kk] = (da < db || da != da) ? da : db;
        d1_hi[kk] = (da > db || da != da) ? da : db;
      }
      use_dir = dirBvhQueryBox(qc, qh, lo1, hi1, d1_lo, d1_hi, stale_lo_k, stale_hi_k, disp_lo_k,
                               disp_hi_k, base_pad);
    }
    if (!use_dir) {
      mjtNum pad = padEps(base_pad + d1 + fsweep_k + fstale_k);
      for (int kk=0; kk < 3; kk++) {
        qc[kk] = (lo1[kk] + hi1[kk]) / 2;
        qh[kk] = (hi1[kk] - lo1[kk]) / 2 + pad;
      }
    }
    int n = bvhBox(m, d, fk, qc, qh, stk, outel, ne_k);
    if (!n) continue;
    int qid = ++w->qid;
    for (int i=0; i < n && !sink->full; i++) {
      int e = outel[i];
      if (sk->is_dim3) {
        int tc = sk->tet_cnt[e];
        for (int t=0; t < tc && !sink->full; t++) {
          int s = sk->tet_tri[4*e+t];
          for (int j=0; j < 3 && !sink->full; j++) {
            candEdgePair(cx, self, e1, a1, b1, lo1, hi1, off_k, edge_k, triedge_k[3*s+j],
                         pb, bo_hint, pb_hint, d1, check_cell, qid, stampG, sink);
          }
        }
      } else {
        for (int j=0; j < ned_k && !sink->full; j++) {
          candEdgePair(cx, self, e1, a1, b1, lo1, hi1, off_k, edge_k, triedge_k[ned_k*e+j],
                       pb, bo_hint, pb_hint, d1, check_cell, qid, stampG, sink);
        }
      }
    }
  }
}


// append the units of one segment [0, n) in chunks of at most chunk (count only if out is NULL)
static int candSegment(candUnit* out, int nu, int kind, int k, int kj, int n, int chunk) {
  for (int lo=0; lo < n; lo += chunk) {
    if (out) {
      candUnit u = {kind, k, kj, lo, n - lo < chunk ? n : lo + chunk};
      out[nu] = u;
    }
    nu++;
  }
  return nu;
}


// the BVH-query units of the broad phase in the serial order (count only if out is NULL); every
// segment is split into chunks of about n / nsplit (at least minchunk)
static int candUnits(const candCtx* cx, candUnit* out, int nsplit, int minchunk) {
  const mjModel* m = cx->m;
  int nu = 0;
#define CAND_CHUNK(n) ((n) / nsplit > minchunk ? ((n) + nsplit - 1) / nsplit : minchunk)
  for (int k=0; k < cx->nfd; k++) {
    int fk = cx->flist[k];
    if (m->flex_bvhadr[fk] < 0 || m->flex_elemnum[fk] == 0) continue;
    if (cx->geom_live[k]) {
      if (cx->fg_adr) {
        int dim_k = m->flex_dim[fk];
        int a0 = cx->fg_adr[k], a1 = cx->fg_adr[k + 1];
        for (int i=a0; i < a1; i++) {
          int si = cx->fg_sg[i];
          int n = cx->sg_gvnum[si];
          if (n > 0 && (dim_k != 1 || cx->sg_type[si] == mjGEOM_SPHERE)) {
            nu = candSegment(out, nu, candCORNER, k, si, n, CAND_CHUNK(n));
          }
        }
        for (int i=a0; i < a1; i++) {
          int si = cx->fg_sg[i];
          int n = cx->sg_genum[si];
          if (n > 0) {
            nu = candSegment(out, nu, candGEDGE, k, si, n, CAND_CHUNK(n));
          }
        }
      } else {
        nu = candSegment(out, nu, candCORNER, k, -1, cx->ngv, CAND_CHUNK(cx->ngv));
        nu = candSegment(out, nu, candGEDGE, k, -1, cx->nge, CAND_CHUNK(cx->nge));
      }
    }
    if (m->flex_dim[fk] >= 2) {
      for (int kv=0; kv < cx->nfd; kv++) {
        if (!cx->fok[k * cx->nfd + kv]) continue;
        int nvk = m->flex_vertnum[cx->flist[kv]];
        nu = candSegment(out, nu, candVERT, k, kv, nvk, CAND_CHUNK(nvk));
      }
    }
    for (int kj=0; kj <= k; kj++) {
      if (!cx->fok[k * cx->nfd + kj]) continue;
      // for inter-flex EE, query the smaller edge set against the larger flex's BVH
      int qt = k, qe = kj;
      if (kj < k && cx->surf[k].edgenum < cx->surf[kj].edgenum) {
        qt = kj;
        qe = k;
      }
      int en = cx->surf[qe].edgenum;
      nu = candSegment(out, nu, candEDGE, qt, qe, en, CAND_CHUNK(en));
    }
  }
#undef CAND_CHUNK
  return nu;
}


// threaded broad phase: unit task_id into its own block list, with thread thread_id's scratch
typedef struct {
  const candCtx* cx;
  const candUnit* units;
  candScratch* scratch;  // per thread
  candSink* sinks;       // per unit, block mode
} candTaskArg;

static void candTask(const mjModel* m, mjData* unused, void* arg, int thread_id, int task_id) {
  (void)m;
  (void)unused;
  candTaskArg* a = (candTaskArg*)arg;
  candRun(a->cx, a->units + task_id, a->scratch + thread_id, a->sinks + task_id);
}


// build the candidate-contact list reusing a per-step mjcCandTopo on the caller's stack frame
int mjc_candidatesTopo(const mjModel* m, mjData* d, const mjtNum* x, const mjtNum* gv,
                       const mjtNum* ge, const int* gvgeom, const int* gegeom, int ngv, int nge,
                       const mjtNum* radii, mjtNum thresh, mjtNum threshGeom,
                       const mjtNum* dfrom, const mjtNum* dto, mjtNum ghat, int nfv, int npt,
                       const int* fidx, const int* pjnv, const int* flist, const int* fxadr,
                       int nfd, const int* pt2flex, mjcCandTopo* topo, mjcFlexPair** cand) {
  (void)npt;
  int nc = 0, full = 0;
  *cand = NULL;
  if (mjDISABLED(mjDSBL_CONSTRAINT) || mjDISABLED(mjDSBL_CONTACT)) return 0;  // as mj_collision

  if (topo->lazy_geom) {
    gv = topo->gv_buf;
    ge = topo->ge_buf;
    gvgeom = topo->gvgeom_buf;
    gegeom = topo->gegeom_buf;
    ngv = topo->ngv_cur;
    nge = topo->nge_cur;
    topo->has_sg_index = (topo->nsg > 0);
  } else {
    topo->has_sg_index = 0;
    if ((ngv > 0 || nge > 0) && topo->nsg > 0) {
      topo->has_sg_index = indexExternalGeomFeats(topo, gvgeom, gegeom, ngv, nge);
    }
  }

  // 1) per-point sweep travel (dl), per-flex max travel (fsweep), BVH staleness (fstale),
  // signed per-axis [fstale_lo, fstale_hi] & [fdisp_lo, fdisp_hi], and rmax
  mjtNum* dl = topo->dl;
  mjtNum* fsweep = topo->fsweep;
  mjtNum* fstale = topo->fstale;
  mjtNum* fstale_lo = topo->fstale_lo;
  mjtNum* fstale_hi = topo->fstale_hi;
  mjtNum* fdisp_lo = topo->fdisp_lo;
  mjtNum* fdisp_hi = topo->fdisp_hi;
  char* fdir_ok = topo->fdir_ok;
  mjtNum* rmax = topo->rmax;
  for (int k=0; k < nfd; k++) {
    int fk = flist[k], off_k = fxadr[k], nv_k = m->flex_vertnum[fk], va_k = m->flex_vertadr[fk];
    if (!topo->fdyn[k]) {
      for (int lv=0; lv < nv_k; lv++) dl[off_k+lv] = 0;
      fsweep[k] = 0;
      fstale[k] = 0;
      for (int c=0; c < 3; c++) {
        fstale_lo[3*k+c] = 0;
        fstale_hi[3*k+c] = 0;
        fdisp_lo[3*k+c] = 0;
        fdisp_hi[3*k+c] = 0;
      }
      fdir_ok[k] = 1;
      mjtNum rlo = nv_k > 0 ? radii[off_k] : 0, rm = rlo;
      for (int lv=0; lv < nv_k; lv++) {
        mjtNum rv = radii[off_k+lv];
        if (rv < rlo) rlo = rv;
        if (rv > rm) rm = rv;
      }
      topo->surf[k].rad_unif = (rlo == rm);
      topo->surf[k].rad_pos = (nv_k > 0 && rlo > 0);
      rmax[k] = rm;
      continue;
    }
    mjtNum sw2 = 0, st2 = 0, rlo = nv_k > 0 ? radii[off_k] : 0, rm = rlo;
    mjtNum slo[3] = {0, 0, 0}, shi[3] = {0, 0, 0};
    mjtNum dlo[3] = {0, 0, 0}, dhi[3] = {0, 0, 0};
    char dir_ok = 1;
    for (int lv=0; lv < nv_k; lv++) {
      int v = off_k + lv, vg = va_k + lv;
      mjtNum d0 = dto[3*v+0] - dfrom[3*v+0];
      mjtNum d1 = dto[3*v+1] - dfrom[3*v+1];
      mjtNum d2 = dto[3*v+2] - dfrom[3*v+2];
      mjtNum dd2 = d0 * d0 + d1 * d1 + d2 * d2;
      mjtNum s0 = x[3*v+0] - d->flexvert_xpos[3*vg+0];
      mjtNum s1 = x[3*v+1] - d->flexvert_xpos[3*vg+1];
      mjtNum s2 = x[3*v+2] - d->flexvert_xpos[3*vg+2];
      mjtNum ss2 = s0 * s0 + s1 * s1 + s2 * s2;
      if (!isfinite(d0) || !isfinite(d1) || !isfinite(d2) ||
          !isfinite(s0) || !isfinite(s1) || !isfinite(s2)) {
        dir_ok = 0;
      } else if (lv == 0) {
        dlo[0] = dhi[0] = d0; dlo[1] = dhi[1] = d1; dlo[2] = dhi[2] = d2;
        slo[0] = shi[0] = s0; slo[1] = shi[1] = s1; slo[2] = shi[2] = s2;
      } else {
        if (d0 < dlo[0]) dlo[0] = d0; else if (d0 > dhi[0]) dhi[0] = d0;
        if (d1 < dlo[1]) dlo[1] = d1; else if (d1 > dhi[1]) dhi[1] = d1;
        if (d2 < dlo[2]) dlo[2] = d2; else if (d2 > dhi[2]) dhi[2] = d2;
        if (s0 < slo[0]) slo[0] = s0; else if (s0 > shi[0]) shi[0] = s0;
        if (s1 < slo[1]) slo[1] = s1; else if (s1 > shi[1]) shi[1] = s1;
        if (s2 < slo[2]) slo[2] = s2; else if (s2 > shi[2]) shi[2] = s2;
      }
      dl[v] = dd2 > 0 ? mju_sqrt(dd2) : 0;
      if (dd2 > sw2) sw2 = dd2;
      if (ss2 > st2) st2 = ss2;
      mjtNum rv = radii[v];
      if (rv < rlo) rlo = rv;
      if (rv > rm) rm = rv;
    }
    fsweep[k] = sw2 > 0 ? mju_sqrt(sw2) : 0;
    fstale[k] = st2 > 0 ? mju_sqrt(st2) : 0;
    for (int c=0; c < 3; c++) {
      fstale_lo[3*k+c] = slo[c];
      fstale_hi[3*k+c] = shi[c];
      fdisp_lo[3*k+c] = dlo[c];
      fdisp_hi[3*k+c] = dhi[c];
    }
    fdir_ok[k] = dir_ok;
    topo->surf[k].rad_unif = (rlo == rm);
    topo->surf[k].rad_pos = (nv_k > 0 && rlo > 0);
    rmax[k] = rm;
  }
  char any_adh = 0;
  if (topo->adh_reach) {
    if (!topo->adh_rmax) {
      topo->adh_rmax = mjSTACKALLOC(d, nfd > 0 ? nfd : 1, mjtNum);
    }
    for (int k=0; k < nfd; k++) {
      int off_k = fxadr[k], nv_k = m->flex_vertnum[flist[k]];
      mjtNum am = 0;
      for (int lv=0; lv < nv_k; lv++) {
        mjtNum av = topo->adh_reach[off_k + lv];
        if (av > am) am = av;
      }
      topo->adh_rmax[k] = am;
      if (am > 0) any_adh = 1;
    }
  }
  topo->has_adh_reach = any_adh;

  // 2) flex-pair root-AABB cull and per-flex geom-feature overlap check (main thread, before
  // lazy dim-3 surface build and inner stack mark; topo->fg_bits lives on the caller's frame and
  // transient fbox_e/bvh_hit_stk are popped below before step 3 and serial candGEOMVERT)
  int any_bvh = 0, need_stamp = 0, nsg_live = 0;
  uint64_t* fg_bits = NULL;
  size_t fg_words = 0;
  if (topo->has_sg_index) {
    mjtNum ulo[3] = {0, 0, 0}, uhi[3] = {0, 0, 0};
    int nfd_e = 0;
    for (int k=0; k < nfd; k++) {
      topo->geom_live[k] = 0;
      topo->fg_cnt[k] = 0;
      int fk = flist[k];
      int ba = m->flex_bvhadr[fk], ne_k = m->flex_elemnum[fk];
      if (!topo->fdyn[k] || ba < 0 || ne_k <= 0) {
        topo->fgeps[k] = -1;
        continue;
      }
      const mjtNum* ra = d->bvh_aabb_dyn + 6 * (ba - m->nbvhstatic);
      mjtNum geps_k = 0;
      mjtNum boxG = geomBoxReach(threshGeom, rmax[k], m->flex_radius[fk], ghat, fsweep[k],
                                 fstale[k], &geps_k, ra);
      if (geps_k < 0) {
        topo->fgeps[k] = -1;
        continue;
      }
      mjtNum boxG_pad = boxG + geps_k;
      topo->fboxG[k] = boxG_pad;
      topo->fgeps[k] = geps_k;
      mjtNum up = boxG_pad + 2 * geps_k;
      for (int c=0; c < 3; c++) {
        mjtNum lo = ra[c] - (ra[3+c] + up);
        mjtNum hi = ra[c] + (ra[3+c] + up);
        if (!nfd_e || lo < ulo[c]) ulo[c] = lo;
        if (!nfd_e || hi > uhi[c]) uhi[c] = hi;
      }
      nfd_e++;
    }
    if (nfd_e > 0) {
      int nsg = topo->nsg;
      int step2_marked = 0;
      candFlexBox* fbox_e = NULL;
      if (topo->fg_bits && nfd_e >= 2) {
        mj_markStack(d);
        step2_marked = 1;
        fbox_e = mjSTACKALLOC(d, (size_t)nfd_e, candFlexBox);
        fg_bits = topo->fg_bits;
        fg_words = topo->fg_words;
        int ei = 0;
        for (int k=0; k < nfd; k++) {
          if (topo->fgeps[k] < 0) continue;
          int fk = flist[k];
          const mjtNum* ra = d->bvh_aabb_dyn + 6 * (m->flex_bvhadr[fk] - m->nbvhstatic);
          // fboxG[k] already includes one fgeps[k]; the extra fgeps[k] over sgHitsFlexBox
          // absorbs rounding from splitting into lo/hi bounds
          mjtNum up = topo->fboxG[k] + 2 * topo->fgeps[k];
          candFlexBox* fb = fbox_e + ei++;
          for (int c=0; c < 3; c++) {
            fb->lo[c] = ra[c] - (ra[3+c] + up);
            fb->hi[c] = ra[c] + (ra[3+c] + up);
          }
          fb->k = k;
          fb->ct = m->flex_contype[fk];
          fb->ca = m->flex_conaffinity[fk];
          fb->dim = m->flex_dim[fk];
        }
      }
      int* bvh_hit_stk = NULL;
      if (nsg > 0) {
        if (!step2_marked) {
          mj_markStack(d);
          step2_marked = 1;
        }
        bvh_hit_stk = mjSTACKALLOC(d, (size_t)topo->maxbvh, int);
      }
      for (int si=0; si < nsg; si++) {
        unsigned char gtype = topo->sg_type[si];
        if (!isFeatureGeom(gtype)) continue;
        if (!topo->lazy_geom && !topo->sg_extracted[si]) continue;
        const mjtNum* ga = topo->sg_aabb + 6 * (size_t)si;
        mjtNum geps_s = topo->sg_eps[si];
        mjtNum glo0 = ga[0] - (ga[3] + geps_s), ghi0 = ga[0] + (ga[3] + geps_s);
        mjtNum glo1 = ga[1] - (ga[4] + geps_s), ghi1 = ga[1] + (ga[4] + geps_s);
        mjtNum glo2 = ga[2] - (ga[5] + geps_s), ghi2 = ga[2] + (ga[5] + geps_s);
        if (ghi0 < ulo[0] || glo0 > uhi[0] ||
            ghi1 < ulo[1] || glo1 > uhi[1] ||
            ghi2 < ulo[2] || glo2 > uhi[2]) {
          continue;
        }
        int s_used = 0;
        if (fg_bits) {
          int gct = topo->sg_ct[si], gca = topo->sg_ca[si];
          uint64_t* row = fg_bits + (size_t)nsg_live * fg_words;
          for (size_t wi=0; wi < fg_words; wi++) row[wi] = 0;
          for (int ei=0; ei < nfd_e; ei++) {
            const candFlexBox* fb = fbox_e + ei;
            if (ghi0 < fb->lo[0] || glo0 > fb->hi[0] ||
                ghi1 < fb->lo[1] || glo1 > fb->hi[1] ||
                ghi2 < fb->lo[2] || glo2 > fb->hi[2]) {
              continue;
            }
            if (maskFiltered(gct, gca, fb->ct, fb->ca)) continue;
            int k = fb->k;
            mjtNum pad = topo->fboxG[k] + topo->fgeps[k] + geps_s;
            mjtNum qh[3] = {ga[3] + pad, ga[4] + pad, ga[5] + pad};
            if (!bvhHasHit(m, d, flist[k], ga, qh, bvh_hit_stk)) continue;
            int hit = recordStaticGeomHit(m, d, topo, si, gtype, k, fb->dim,
                                          &s_used, &any_bvh, &need_stamp);
            if (hit < 0) break;
            if (hit > 0) row[(size_t)k >> 6] |= 1ULL << (k & 63);
          }
        } else {
          for (int k=0; k < nfd; k++) {
            if (topo->fgeps[k] < 0) continue;
            int fk = flist[k];
            if (!sgHitsFlexBox(m, d, topo, fk, k, si, bvh_hit_stk)) continue;
            if (recordStaticGeomHit(m, d, topo, si, gtype, k, m->flex_dim[fk],
                                    &s_used, &any_bvh, &need_stamp) < 0) {
              break;
            }
          }
        }
        if (s_used) topo->sg_live[nsg_live++] = si;
      }
      if (step2_marked) {
        mj_freeStack(d);
      }
    }
    if (topo->lazy_geom) {
      ngv = topo->ngv_cur;
      nge = topo->nge_cur;
    }
  } else {
    for (int k=0; k < nfd; k++) {
      int fk = flist[k];
      int ba = m->flex_bvhadr[fk], ne_k = m->flex_elemnum[fk];
      char gl = 0;
      if (topo->fdyn[k] && ba >= 0 && ne_k > 0 && (ngv > 0 || nge > 0)) {
        const mjtNum* ra = d->bvh_aabb_dyn + 6 * (ba - m->nbvhstatic);
        mjtNum geps_k = 0;
        mjtNum raw_boxG = geomBoxReach(threshGeom, rmax[k], m->flex_radius[fk], ghat, fsweep[k],
                                       fstale[k], &geps_k, ra);
        if (geps_k >= 0) {
          mjtNum boxG = raw_boxG + geps_k;
          int ct_k = m->flex_contype[fk], ca_k = m->flex_conaffinity[fk], dim_k = m->flex_dim[fk];
          for (int c=0; c < ngv && !gl; c++) {
            int gi = gvgeom[c];
            if (dim_k == 1 && m->geom_type[gi] != mjGEOM_SPHERE) continue;
            if (maskFiltered(m->geom_contype[gi], m->geom_conaffinity[gi], ct_k, ca_k)) continue;
            mjtNum bx = paddedGeomBox(m, gi, boxG);
            if (aabbHit(ra, gv[3*c+0], gv[3*c+1], gv[3*c+2], bx, bx, bx)) {
              gl = 1;
            }
          }
          for (int c=0; c < nge && !gl; c++) {
            int gi = gegeom[c];
            if (!ipcGeomSupported(dim_k, m->geom_type[gi])) continue;
            if (maskFiltered(m->geom_contype[gi], m->geom_conaffinity[gi], ct_k, ca_k)) continue;
            const mjtNum* p0 = &ge[6 * c];
            const mjtNum* p1 = &ge[6*c+3];
            mjtNum bx = paddedGeomBox(m, gi, boxG);
            mjtNum qbox[6] = {
                (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, (p0[2] + p1[2]) / 2,
                mju_abs(p1[0] - p0[0]) / 2 + bx, mju_abs(p1[1] - p0[1]) / 2 + bx,
                mju_abs(p1[2] - p0[2]) / 2 + bx};
            if (aabbOverlap(ra, qbox, 0)) gl = 1;
          }
        }
      }
      topo->geom_live[k] = gl;
      if (gl) {
        any_bvh = 1;
        if (nge > 0) need_stamp = 1;
      }
    }
  }
  for (int k=0; k < nfd; k++) {
    int fk = flist[k];
    int ba = m->flex_bvhadr[fk], ne_k = m->flex_elemnum[fk];

    for (int kj=0; kj <= k; kj++) {
      int ok = topo->fok[k*nfd+kj];
      if (ok) {
        int fj = flist[kj], bb = m->flex_bvhadr[fj];
        if (ba < 0 || bb < 0 || ne_k == 0 || m->flex_elemnum[fj] == 0) {
          ok = 0;
        } else if (kj < k) {
          const mjtNum* ra = d->bvh_aabb_dyn + 6 * (ba - m->nbvhstatic);
          const mjtNum* rb = d->bvh_aabb_dyn + 6 * (bb - m->nbvhstatic);
          mjtNum rk = rmax[k], rj = rmax[kj];
          mjtNum drk = rk > m->flex_radius[fk] ? rk - m->flex_radius[fk] : 0;
          mjtNum drj = rj > m->flex_radius[fj] ? rj - m->flex_radius[fj] : 0;
          mjtNum rb_pair = pairBandFlexMax(topo->surf[k].rad_pos, rk, topo->surf[kj].rad_pos, rj);
          mjtNum base_pad = pairBandUpper(rb_pair, 0, 0, ghat) + drk + drj;
          if (topo->has_adh_reach && (m->flex_dim[fk] >= 2 || m->flex_dim[fj] >= 2)) {
            mjtNum adh_pair = mju_max(topo->adh_rmax[k], topo->adh_rmax[kj]);
            if (adh_pair > 0) {
              mjtNum rsum = m->flex_radius[fk] + m->flex_radius[fj];
              mjtNum adh_pad = adh_pair - rsum + geomBoxEps(adh_pair + rsum);
              if (adh_pad > base_pad) base_pad = adh_pad;
            }
          }
          if (fdir_ok[k] && fdir_ok[kj]) {
            mjtNum pad = padEps(base_pad);
            for (int c=0; c < 3; c++) {
              mjtNum slo = fstale_lo[3*k+c] - fstale_hi[3*kj+c];
              mjtNum shi = fstale_hi[3*k+c] - fstale_lo[3*kj+c];
              mjtNum dlo = fdisp_lo[3*k+c] - fdisp_hi[3*kj+c];
              mjtNum dhi = fdisp_hi[3*k+c] - fdisp_lo[3*kj+c];
              mjtNum scale = mju_abs(ra[c]) + mju_abs(ra[3+c]) + mju_abs(rb[c]) +
                             mju_abs(rb[3+c]) + mju_abs(fstale_lo[3*k+c]) +
                             mju_abs(fstale_hi[3*k+c]) + mju_abs(fstale_lo[3*kj+c]) +
                             mju_abs(fstale_hi[3*kj+c]) + mju_abs(fdisp_lo[3*k+c]) +
                             mju_abs(fdisp_hi[3*k+c]) + mju_abs(fdisp_lo[3*kj+c]) +
                             mju_abs(fdisp_hi[3*kj+c]) + mju_abs(pad);
              mjtNum p = pad + geomBoxEps(scale);
              mjtNum lo = (ra[c] - ra[3+c]) - (rb[c] + rb[3+c]) + slo + (dlo < 0 ? dlo : 0);
              mjtNum hi = (ra[c] + ra[3+c]) - (rb[c] - rb[3+c]) + shi + (dhi > 0 ? dhi : 0);
              if (lo > p || hi < -p) {
                ok = 0;
                break;
              }
            }
          } else {
            mjtNum pad = padEps(base_pad + fsweep[k] + fsweep[kj] + fstale[k] + fstale[kj]);
            if (!aabbOverlap(ra, rb, pad)) ok = 0;
          }
        }
      }
      topo->fok_live[k*nfd+kj] = ok;
      topo->fok_live[kj*nfd+k] = ok;
      if (ok) {
        any_bvh = 1;
        need_stamp = 1;
      }
    }
  }

  // 3) lazily build dim-3 boundary surface tables into the caller's stack frame
  // (persists across cand0 / candN within mj_ipc, freed when the caller releases its frame)
  for (int k=0; k < nfd; k++) {
    if (topo->surf[k].built) continue;
    int need = topo->geom_live[k];
    for (int kj=0; !need && kj < nfd; kj++) {
      if (topo->fok_live[k * nfd + kj]) need = 1;
    }
    if (!need) continue;
    const char* is_surf_local = topo->is_surf ? topo->is_surf + fxadr[k] : NULL;
    buildDim3Surf(m, d, flist[k], is_surf_local, &topo->surf[k]);
    if (topo->surf[k].edgenum > topo->maxen) topo->maxen = topo->surf[k].edgenum;
  }

  mj_markStack(d);
  candCtx cx = {m, d, x, gv, ge, gvgeom, gegeom, ngv, nge, radii, thresh, threshGeom, dfrom, dto,
                ghat, nfv, fidx, pjnv, flist, fxadr, nfd, pt2flex, dl, fsweep, fstale, fstale_lo,
                fstale_hi, fdisp_lo, fdisp_hi, fdir_ok, rmax,
                topo->has_adh_reach ? topo->adh_reach : NULL,
                topo->has_adh_reach ? topo->adh_rmax : NULL,
                topo->fbox, topo->fdyn, topo->geom_live, topo->fok_live, topo->ptbody, topo->surf,
                topo->is_surf, topo->vcell_lo, topo->vcell_hi, topo->sg_id, topo->sg_type,
                topo->sg_ct, topo->sg_ca, topo->sg_aabb, topo->sg_eps, topo->sg_gvadr,
                topo->sg_gvnum, topo->sg_geadr, topo->sg_genum, NULL, NULL,
                {0, 0, 0}, {0, 0, 0}, 0, 0};
  for (int k=0; k < nfd; k++) {
    mjtNum* fb = topo->fbox + 7 * k;
    fb[6] = -1;
    if (!topo->fdyn[k]) continue;
    int off_k = fxadr[k], nv_k = m->flex_vertnum[flist[k]];
    mjtNum flo[3] = {0, 0, 0}, fhi[3] = {0, 0, 0}, fmarg = 0;
    int fnpg = 0;
    for (int lv=0; lv < nv_k; lv++) {
      int v = off_k + lv;
      if (fidx[v] < 0 && !(pjnv && pjnv[v] > 0)) continue;
      if (topo->is_surf && !topo->is_surf[v]) continue;
      mjtNum rv = radii[v];
      mjtNum tv = thresh;
      if (!topo->has_sdf) {
        mjtNum pb_v = pairBand2(rv, rv, ghat);
        if (pb_v < 0) pb_v = 0;
        tv = (thresh < pb_v || thresh != thresh) ? thresh : pb_v;
      }
      mjtNum marg = tv + dl[v] + rv;
      if (cx.adh_reach && cx.adh_reach[v] > 0) {
        mjtNum adh_v = cx.adh_reach[v];
        mjtNum am = adh_v + geomBoxEps(1 + adh_v + dl[v]) + dl[v];
        if (am > marg) marg = am;
      }
      if (!fnpg || marg > fmarg || marg != marg) fmarg = marg;
      for (int c=0; c < 3; c++) {
        mjtNum xv = x[3*v+c];
        if (!fnpg || xv < flo[c]) flo[c] = xv;
        if (!fnpg || xv > fhi[c]) fhi[c] = xv;
      }
      fnpg++;
    }
    if (fnpg > 0) {
      for (int c=0; c < 3; c++) {
        fb[c] = (flo[c] + fhi[c]) / 2;
        fb[3+c] = (fhi[c] - flo[c]) / 2;
        if (!cx.npg || flo[c] < cx.pglo[c]) cx.pglo[c] = flo[c];
        if (!cx.npg || fhi[c] > cx.pghi[c]) cx.pghi[c] = fhi[c];
      }
      if (!cx.npg || fmarg > cx.pgmarg || fmarg != fmarg) cx.pgmarg = fmarg;
      mjtNum fb_scale = 1 + mju_abs(fmarg) + maxAbs3(fb) + maxAbs3(fb + 3);
      fb[6] = isnan(fmarg) ? -1 : fmarg + geomBoxEps(fb_scale);
      cx.npg += fnpg;
    }
  }
  // pad clear of the per-point test's round-off
  cx.pgmarg += geomBoxEps(1 + mju_abs(cx.pgmarg) + maxAbs3(cx.pglo) + maxAbs3(cx.pghi));
  candSink arena = {d, cand, &nc, 0, NULL, -1, -1};
  int nthread = mju_numThread(d);

  // serial broad phase: allocate BVH scratch and work units before pushing candidates so
  // candGEOMVERT cannot exhaust the stack ahead of the BVH pass (topo->fg_bits, at most
  // CAND_FGBITS_MAXBYTES, lives on the caller's frame alongside the other topo arrays; fbox_e is
  // freed before this point)
  int nsg = topo->nsg;
  if (nthread < 2) {
    candScratch w = {NULL, NULL, NULL, 0};
    int nu = 0;
    candUnit* units = NULL;
    if (any_bvh) {
      int* stk = mjSTACKALLOC(d, topo->maxbvh, int);
      int* outel = mjSTACKALLOC(d, topo->maxel, int);
      int* stampG = need_stamp ? mjSTACKALLOC(d, topo->maxen, int) : NULL;
      if (stampG) {
        for (int e=0; e < topo->maxen; e++) stampG[e] = -1;
      }
      if (topo->has_sg_index && nsg_live > 0) {
        buildFgList(m, d, topo, flist, nfd, nsg_live, fg_bits, fg_words, stk, &cx);
      }
      w.stk = stk;
      w.outel = outel;
      w.stampG = stampG;
      nu = candUnits(&cx, NULL, 1, INT_MAX);
      if (nu > 0) {
        units = mjSTACKALLOC(d, nu, candUnit);
        candUnits(&cx, units, 1, INT_MAX);
      }
    }
    if (cx.npg > 0 && nsg > 0) {
      candUnit u = {candGEOMVERT, 0, 0, 0, nsg};
      candRun(&cx, &u, NULL, &arena);
    }
    if (any_bvh && !arena.full) {
      for (int i=0; i < nu && !arena.full; i++) candRun(&cx, units + i, &w, &arena);
    }
  } else {
    if (any_bvh && topo->has_sg_index && nsg_live > 0) {
      buildFgList(m, d, topo, flist, nfd, nsg_live, fg_bits, fg_words, NULL, &cx);
    }
    int gchunk = nsg / (4*nthread) > 1 ? (nsg + 4*nthread - 1) / (4*nthread) : 1;
    int ng = (cx.npg > 0 && nsg > 0) ? candSegment(NULL, 0, candGEOMVERT, 0, 0, nsg, gchunk) : 0;
    int nb = any_bvh ? candUnits(&cx, NULL, 4*nthread, 16) : 0;
    int nu = ng + nb;
    if (nu > 0) {
      candUnit* units = mjSTACKALLOC(d, nu, candUnit);
      if (ng > 0) candSegment(units, 0, candGEOMVERT, 0, 0, nsg, gchunk);
      if (nb > 0) candUnits(&cx, units + ng, 4*nthread, 16);
      candSink* sinks = mjSTACKALLOC(d, nu, candSink);
      candScratch* scratch = mjSTACKALLOC(d, nthread, candScratch);
      size_t nbvh = any_bvh ? (size_t)topo->maxbvh : 0;
      size_t nel = any_bvh ? (size_t)topo->maxel : 0;
      size_t nst = need_stamp ? (size_t)topo->maxen : 0;
      size_t per_thr = nbvh + nel + nst;
      size_t nscr = (size_t)nthread * per_thr;
      int* sbuf = mjSTACKALLOC(d, nscr > 0 ? nscr : 1, int);
      for (int t=0; t < nthread; t++) {
        int* base = sbuf + (size_t)t * per_thr;
        int* p = base;
        int* stk = nbvh ? p : NULL; p += nbvh;
        int* outel = nel ? p : NULL; p += nel;
        int* stampG = nst ? p : NULL;
        if (stampG) {
          for (size_t e=0; e < nst; e++) stampG[e] = -1;
        }
        candScratch w = {stk, outel, stampG, 0};
        scratch[t] = w;
      }
      // start with a bounded block slab and grow up to half of the remaining stack space on
      // overflow, leaving the other half free for the contiguous arena merge and dispatch frame
      size_t avail = mj_stackBytesAvailable(d);
      size_t frame = 3 * mj_stackFrameBytes() +
                     mj_stackBytes(sizeof(candBlock), _Alignof(candBlock)) +
                     _Alignof(mjcFlexPair);
      size_t maxblocks = avail > frame ? (avail - frame) / (2 * sizeof(candBlock)) : 0;
      if (maxblocks > (size_t)INT_MAX) maxblocks = (size_t)INT_MAX;
      if (maxblocks == 0) {
        full = 1;
      } else {
        size_t min_cap = (size_t)nu <= SIZE_MAX / 2 ? 2 * (size_t)nu : SIZE_MAX;
        if (min_cap < 64) min_cap = 64;
        size_t cap = topo->cand_block_hint > min_cap ? topo->cand_block_hint : min_cap;
        if (cap > maxblocks) cap = maxblocks;
        for (;;) {
          mj_markStack(d);
          candBlockPool pool = {mjSTACKALLOC(d, cap, candBlock), 0, cap};
          for (int i=0; i < nu; i++) {
            candSink s = {d, NULL, NULL, 0, &pool, -1, -1};
            sinks[i] = s;
          }
          candTaskArg targ = {&cx, units, scratch, sinks};
          mju_dispatch(m, d, candTask, &targ, nu);
          int pool_full = 0;
          for (int i=0; i < nu; i++) {
            if (sinks[i].full) {
              pool_full = 1;
              break;
            }
          }
          if (pool_full && cap < maxblocks) {
            mj_freeStack(d);
            cap = cap <= maxblocks / 4 ? 4 * cap : maxblocks;
            continue;
          }
          if (pool_full) full = 1;
          size_t used = pool.next < cap ? pool.next : cap;
          size_t next_hint = used <= SIZE_MAX - (size_t)nu ? used + (size_t)nu : SIZE_MAX;
          if (next_hint > topo->cand_block_hint) topo->cand_block_hint = next_hint;

          // merge per-unit block lists into one contiguous arena slice in unit order
          size_t total = 0;
          for (int i=0; i < nu; i++) {
            for (int b=sinks[i].head; b >= 0; b = pool.blocks[b].next) {
              total += (size_t)pool.blocks[b].n;
            }
          }
          if (total > 0) {
            size_t rem = mj_stackBytesAvailable(d);
            size_t align = _Alignof(mjcFlexPair);
            size_t mis = ((uintptr_t)d->arena + d->parena) % align;
            size_t pad = mis ? align - mis : 0;
            size_t fit = rem > pad ? (rem - pad) / sizeof(mjcFlexPair) : 0;
            if (fit > (size_t)INT_MAX) fit = (size_t)INT_MAX;
            size_t take = total;
            if (take > fit) {
              take = fit;
              arena.full = 1;
            }
            if (take > 0) {
              mjcFlexPair* dst =
                  (mjcFlexPair*)mj_arenaAllocByte(d, take * sizeof(mjcFlexPair), align);
              if (!dst) {
                arena.full = 1;
              } else {
                *cand = dst;
                size_t copied = 0;
                for (int i=0; i < nu && copied < take; i++) {
                  for (int b=sinks[i].head; b >= 0 && copied < take; b = pool.blocks[b].next) {
                    const candBlock* blk = &pool.blocks[b];
                    size_t copy_n = (size_t)blk->n;
                    if (copy_n > take - copied) copy_n = take - copied;
                    if (copy_n > 0) {
                      memcpy(dst + copied, blk->pairs, copy_n * sizeof(mjcFlexPair));
                      copied += copy_n;
                    }
                  }
                }
                nc = (int)copied;
              }
            }
          }
          mj_freeStack(d);
          break;
        }
      }
    }
  }
  if (arena.full) full = 1;
  mj_freeStack(d);
  if (full) {
    mj_warning(d, mjWARN_CONTACTFULL, nc + 1);
    mju_warning("IPC: arena full after %d candidate pairs; the rest were dropped, so geometry "
                "there can pass through. Increase the model's memory attribute. Time = %.4f",
                nc, d->time);
  }
  return nc;
}


// standalone candidate-contact query (allocates a temporary per-call mjcCandTopo on the stack)
int mjc_candidates(const mjModel* m, mjData* d, const mjtNum* x, const mjtNum* gv,
                   const mjtNum* ge, const int* gvgeom, const int* gegeom, int ngv, int nge,
                   const mjtNum* radii, mjtNum thresh, mjtNum threshGeom, const mjtNum* dfrom,
                   const mjtNum* dto, mjtNum ghat, int nfv, int npt, const int* fidx,
                   const int* pjnv, const int* flist, const int* fxadr, int nfd,
                   const int* pt2flex, mjcFlexPair** cand) {
  if (mjDISABLED(mjDSBL_CONSTRAINT) || mjDISABLED(mjDSBL_CONTACT)) {
    *cand = NULL;
    return 0;
  }
  mj_markStack(d);
  mjcCandTopo topo;
  mjc_candTopoInit(m, d, &topo, nfv, fidx, pjnv, flist, fxadr, nfd);
  int nc = mjc_candidatesTopo(m, d, x, gv, ge, gvgeom, gegeom, ngv, nge, radii, thresh, threshGeom,
                              dfrom, dto, ghat, nfv, npt, fidx, pjnv, flist, fxadr, nfd, pt2flex,
                              &topo, cand);
  mj_freeStack(d);
  return nc;
}


// add body b's joint velocity contribution (cdof * qvel) to 6D spatial velocity cvel
static inline void addBodyVel(const mjModel* m, const mjData* d, int b, mjtNum cvel[6]) {
  int bda = m->body_dofadr[b];
  int dofnum = m->body_dofnum[b];
  for (int j = 0; j < dofnum; j++) {
    mjtNum qv = d->qvel[bda + j];
    if (qv != 0) {
      const mjtNum* cdof = d->cdof + 6 * (bda + j);
      for (int k = 0; k < 6; k++) {
        cvel[k] += cdof[k] * qv;
      }
    }
  }
}


// compute the 6D spatial velocity cvel at subtree_com shared by the bodies welded to body weld,
// summing cdof * qvel from weld up to the world
static void weldBodyVel(const mjModel* m, const mjData* d, int weld, mjtNum cvel[6]) {
  mju_zero(cvel, 6);
  for (int b = weld; b > 0; b = m->body_parentid[b]) {
    addBodyVel(m, d, b, cvel);
  }
}


// compute the step motion of geom g over the time interval [0, t], given the spatial velocity cvel
// of its body at subtree_com
static void geomStepMotion(const mjModel* m, const mjData* d, int g, mjtNum t,
                           const mjtNum cvel[6], mjcGeomSweep* sw) {
  // transform 6D spatial velocity from subtree_com to geom_xpos
  mjtNum gvel[6];
  mju_transformSpatial(gvel, cvel, 0, d->geom_xpos + 3 * g,
                       d->subtree_com + 3 * m->body_rootid[m->geom_bodyid[g]], NULL);

  mju_zero3(sw->dw);
  if (m->geom_type[g] != mjGEOM_SPHERE) {
    mju_scl3(sw->dw, gvel, t);
  }
  mju_scl3(sw->dx, gvel + 3, t);

  // for any point q on the geom surface, its velocity is v + w x (q - xpos)
  // where v is the linear velocity and w is the angular velocity
  // the upper bound on the distance traveled for any point on the surface is
  // lin_dist + ang_dist * max_q |q - xpos| via the triangle inequality
  sw->sweep = mju_norm3(sw->dx) + mju_norm3(sw->dw) * m->geom_rbound[g];
}


// set the cached step motion of geom g from the spatial velocities of all bodies;
// planes, SDFs, unsupported types and geoms welded to the world keep zero motion
static void cacheGeomStepMotion(const mjModel* m, const mjData* d, int g, mjtNum t,
                                const mjtNum* body_cvel, mjcGeomSweep* sw) {
  int type = m->geom_type[g];
  int bodyid = m->geom_bodyid[g];
  if (m->body_weldid[bodyid] == 0 || type == mjGEOM_PLANE || type == mjGEOM_SDF ||
      !mjc_GeomSupported(type)) {
    return;
  }
  geomStepMotion(m, d, g, t, body_cvel + 6 * bodyid, sw);
}


// precompute per-geom step motion over the time interval [0, t]; if collidable_only, a geom with
// no contype or conaffinity bit that is in no explicit pair is skipped and keeps zero motion
void mjc_geomStepMotionAll(const mjModel* m, mjData* d, mjtNum t, int collidable_only,
                           mjcGeomSweep* sweeps) {
  int nbody = m->nbody, ngeom = m->ngeom;
  if (ngeom == 0) {
    return;
  }
  memset(sweeps, 0, ngeom * sizeof(mjcGeomSweep));

  mj_markStack(d);
  mjtNum* body_cvel = mjSTACKALLOC(d, 6 * nbody, mjtNum);

  // compute the 6D spatial velocity at subtree_com of every body in one top-down pass; this adds
  // cdof * qvel from the world down, where weldBodyVel adds from the body up, so the two can
  // differ by rounding for a body with several moving ancestors
  mju_zero(body_cvel, 6);
  for (int b = 1; b < nbody; b++) {
    mjtNum* cvel = body_cvel + 6 * b;
    mju_copy(cvel, body_cvel + 6 * m->body_parentid[b], 6);
    addBodyVel(m, d, b, cvel);
  }

  // compute step motion for collidable geoms
  for (int g = 0; g < ngeom; g++) {
    if (!collidable_only || m->geom_contype[g] || m->geom_conaffinity[g]) {
      cacheGeomStepMotion(m, d, g, t, body_cvel, sweeps + g);
    }
  }

  // a geom without collision bits still collides when named in an explicit pair
  if (collidable_only) {
    for (int i = 0; i < 2 * m->npair; i++) {
      int g = (i < m->npair) ? m->pair_geom1[i] : m->pair_geom2[i - m->npair];
      if (!m->geom_contype[g] && !m->geom_conaffinity[g]) {
        cacheGeomStepMotion(m, d, g, t, body_cvel, sweeps + g);
      }
    }
  }

  mj_freeStack(d);
}


// advance rigid geom pose (obj->pos, obj->mat) by step * (dx, dw)
static inline void advanceGeomPose(mjCCDObj* obj, const mjtNum dx[3], const mjtNum dw[3],
                                   mjtNum step) {
  mju_addToScl3(obj->pos, dx, step);

  // guard against near-zero rotation angles
  mjtNum wnorm = mju_norm3(dw);
  if (wnorm * step < mjMINVAL) {
    return;
  }

  mjtNum axis[3], dq[4], dmat[9], mat[9];
  mju_copy9(mat, obj->mat);
  mju_scl3(axis, dw, 1 / wnorm);
  mju_axisAngle2Quat(dq, axis, wnorm * step);
  mji_quat2Mat(dmat, dq);
  mji_mulMatMat3(obj->mat, dmat, mat);
}


// evaluate distance and witnesses (in/out x1, x2 seeded by caller; normal from g1 to g2)
// at current obj1/obj2 poses
static inline mjtNum evalGeomPairDist(const mjModel* m, mjCCDObj* obj1, mjCCDObj* obj2,
                                      mjtNum distmax, mjtNum x1[3], mjtNum x2[3],
                                      mjtNum normal[3]) {
  // radii of spheres and capsules (shrunk to point and line segment for GJK)
  int type1 = obj1->geom_type, type2 = obj2->geom_type;
  mjtNum r1 = (type1 == mjGEOM_SPHERE || type1 == mjGEOM_CAPSULE) ? obj1->size[0] : 0;
  mjtNum r2 = (type2 == mjGEOM_SPHERE || type2 == mjGEOM_CAPSULE) ? obj2->size[0] : 0;

  // distance returned by GJK and cutoff distance for GJK
  mjtNum dist = 0, cutoff = distmax + r1 + r2;

  // planes not supported by GJK
  int has_plane = (type1 == mjGEOM_PLANE) - (type2 == mjGEOM_PLANE);
  if (has_plane) {
    mjCCDObj* plane = has_plane > 0 ? obj1 : obj2;
    mjCCDObj* other = has_plane > 0 ? obj2 : obj1;
    mjtNum* x = has_plane > 0 ? x2 : x1;
    mjtNum n[3] = {plane->mat[2], plane->mat[5], plane->mat[8]};

    mjtNum s[3], dir[3] = {-n[0], -n[1], -n[2]};
    other->support(s, other, dir);
    other->nsupp = 1;
    other->suppind[0] = other->vertindex;
    mju_copy3(other->suppvert, s);

    // account for sphere or capsule radius
    mjtNum r = has_plane > 0 ? r2 : r1;
    mju_addScl3(x, s, n, -r);

    dist = mju_dot3(n, x) - mju_dot3(n, plane->pos);
    mju_addScl3(has_plane > 0 ? x1 : x2, x, n, -dist);
    mju_scl3(normal, n, has_plane);
    return dist;
  }

  normal[0] = 0, normal[1] = 0, normal[2] = 1;

  dist = mjc_gjk(obj1, obj2, x1, x2, cutoff, m->opt.ccd_tolerance, m->opt.ccd_iterations);
  if (dist <= cutoff) {
    mjtNum diff[3] = {x2[0] - x1[0], x2[1] - x1[1], x2[2] - x1[2]};
    if (mju_normalize3(diff) > 0) {
      mju_copy3(normal, diff);
    }
    mju_addToScl3(x1, normal, r1);
    mju_addToScl3(x2, normal, -r2);
  }
  return dist - (r1 + r2);
}


// compute effective contact distance so that mj_referenceConstraint arrests (1 - t) of the
// normal velocity over this step and lands the geom at margin at t = 1
// TODO(kylebayes): consider reusing the solver directly
static inline mjtNum contactDist(const mjModel* m, int g1, int g2, int ipair, mjtNum margin,
                                 mjtNum t, mjtNum closing_dist) {
  // compute effective solref and solimp for g1 and g2
  mjtNum solref[mjNREF], solimp[mjNIMP], friction[5], adhesion;
  int condim;
  if (ipair >= 0) {
    mju_copy(solref, m->pair_solref + mjNREF * ipair, mjNREF);
    mju_copy(solimp, m->pair_solimp + mjNIMP * ipair, mjNIMP);
  } else {
    mj_contactParam(m, &condim, solref, solimp, friction, &adhesion, g1, g2, -1, -1);
  }
  mj_assignRef(m, solref, solref);
  mj_assignImp(m, solimp, solimp);
  if ((solref[0] > 0) ^ (solref[1] > 0)) {
    mj_defaultSolRefImp(solref, NULL);
  }

  // compute dimensionless step stiffness (k0 = k * dt^2) and damping (b0 = b * dt) from solref,
  // either in standard (timeconst, dampratio) mode or direct (-stiffness, -damping) mode
  mjtNum dt = m->opt.timestep;
  mjtNum imp = mju_min(mjMAXIMP, mju_max(mjMINIMP, solimp[1]));
  mjtNum delta = mju_max(1e-4, solimp[2]);
  if (dt > 0) {
    mjtNum k0 = 0, b0 = 0;
    if (solref[0] > 0) {
      mjtNum tau_ref = (!mjDISABLED(mjDSBL_REFSAFE) && !mj_isMetric(m))
                       ? mju_max(2 * dt, solref[0])
                       : mju_max(mjMINVAL, solref[0]);
      mjtNum d_ratio = mju_max(mjMINVAL, solref[1]);
      k0 = (dt * dt) / mju_max(mjMINVAL, tau_ref * tau_ref * d_ratio * d_ratio);
      b0 = 2 * dt / tau_ref;
    } else {
      k0 = -solref[0] * dt * dt;
      b0 = -solref[1] * dt;
    }

    // solve for virtual penetration delta so that mj_referenceConstraint's spring-damper response
    // absorbs the remaining (1 - t) fraction of closing_dist after damping is accounted for
    if (mj_isMetric(m)) {
      if (!mjDISABLED(mjDSBL_REFSAFE) && solref[0] > 0 && k0 > imp) {
        mjtNum excess = k0 / imp;
        mjtNum fmax = (mjtNum)mjMAXIMP * (1 - imp) /
                      mju_max(mjMINVAL, imp * (1 - (mjtNum)mjMAXIMP));
        k0 = imp;
        b0 = mju_min(b0 / mju_sqrt(excess), imp * mju_max(0, fmax - 2));
      }
      if (k0 > mjMINVAL) {
        mjtNum rem = 1 - t - t * (b0 + k0);
        delta = (rem / k0) * closing_dist;
      }
    } else if (k0 > mjMINVAL) {
      mjtNum rem = 1 - t - b0;
      delta = (rem / k0) * closing_dist;
    }
  }
  return margin - delta;
}


// map witness point x_t from advanced geom pose (obj->pos, obj->mat) back to t = 0 geom pose
static inline void pullbackGeomPoint(mjtNum x_0[3], const mjtNum x_t[3],
                                     const mjCCDObj* obj, const mjData* d) {
  int g = obj->geom;
  mjtNum diff[3], local[3];
  mju_sub3(diff, x_t, obj->pos);
  mju_mulMatTVec3(local, obj->mat, diff);
  mji_mulMatVec3(x_0, d->geom_xmat + 9 * g, local);
  mju_addTo3(x_0, d->geom_xpos + 3 * g);
}


// return 1 if body pair (b1, b2) is excluded via <contact><exclude>
static inline int isBodyPairExcluded(const mjModel* m, int b1, int b2) {
  // TODO(kylebayes): consider binary search over m->exclude_signature
  unsigned int sig = ((unsigned int)mjMIN(b1, b2) << 16) + mjMAX(b1, b2);
  for (int i = 0; i < m->nexclude; i++) {
    if ((unsigned int)m->exclude_signature[i] == sig) {
      return 1;
    }
  }
  return 0;
}


// return <contact><pair> index for geoms (g1, g2), or -1 if none
static inline int findExplicitGeomPair(const mjModel* m, int g1, int g2) {
  // TODO(kylebayes): consider binary search over m->pair_signature
  for (int i = 0; i < m->npair; i++) {
    if ((m->pair_geom1[i] == g1 && m->pair_geom2[i] == g2) ||
        (m->pair_geom1[i] == g2 && m->pair_geom2[i] == g1)) {
      return i;
    }
  }
  return -1;
}


// return 1 if geoms g1 and g2 are within margin at t = 0
static inline int isGeomPairWithinMargin(const mjModel* m, const mjData* d,
                                         int g1, int g2, mjtNum margin) {
  int type1 = m->geom_type[g1], type2 = m->geom_type[g2];
  if (type1 == mjGEOM_PLANE && type2 == mjGEOM_PLANE) {
    return 0;
  }
  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m, d, g1, 0);
  mjc_initCCDObj(&obj2, m, d, g2, 0);
  if (type1 == mjGEOM_SPHERE) obj1.support = mjc_pointSupport;
  if (type1 == mjGEOM_CAPSULE) obj1.support = mjc_lineSupport;
  if (type2 == mjGEOM_SPHERE) obj2.support = mjc_pointSupport;
  if (type2 == mjGEOM_CAPSULE) obj2.support = mjc_lineSupport;

  mjtNum tol = margin + m->opt.ccd_tolerance;
  mjtNum x1[3], x2[3], normal[3];
  mju_copy3(x1, obj1.pos);
  mju_copy3(x2, obj2.pos);
  return evalGeomPairDist(m, &obj1, &obj2, tol, x1, x2, normal) <= tol;
}


// return 1 if segment [a, b] swept by geom g1 (paired with g2) is occluded by another geom
static inline int isRayOccluded(const mjModel* m, const mjData* d, int g1, int g2,
                                const mjtNum a[3], const mjtNum b[3]) {
  mjtNum ab[3];
  mju_sub3(ab, b, a);
  mjtNum len2 = mju_dot3(ab, ab);
  if (len2 < mjMINVAL * mjMINVAL) {
    return 0;
  }

  // shrink segment slightly to avoid self-hits on geoms touching a or b from outside
  const mjtNum eps = 1e-5;
  mjtNum pnt[3], vec[3];
  mju_addScl3(pnt, a, ab, eps);
  mju_scl3(vec, ab, 1 - 2 * eps);

  mjtNum mid[3];
  mju_addScl3(mid, a, ab, 0.5);
  mjtNum half_len = mju_sqrt(len2) / 2;

  int b1 = m->geom_bodyid[g1], b2 = m->geom_bodyid[g2];
  int weld1 = m->body_weldid[b1];
  int weld2 = m->body_weldid[b2];
  int p1 = m->body_weldid[m->body_parentid[weld1]];
  int fltparent = !mjDISABLED(mjDSBL_FILTERPARENT);
  int ct1 = m->geom_contype[g1], ca1 = m->geom_conaffinity[g1];

  // TODO(kylebayes): consider doing this as a post-processing step on the
  // speculative contacts in engine_collision_driver (which also respects
  // mjcb_contactfilter on the main thread) instead of iterating over all geoms here
  for (int g3 = 0; g3 < m->ngeom; g3++) {
    int type = m->geom_type[g3];
    if (g3 == g1 || g3 == g2 || type == mjGEOM_SDF || !mjc_GeomSupported(type)) {
      continue;
    }

    // skip g3 if its bounding sphere cannot overlap the segment's sphere
    if (m->geom_rbound[g3] > 0) {
      mjtNum diff[3];
      mju_sub3(diff, d->geom_xpos + 3 * g3, mid);
      mjtNum max_r = m->geom_rbound[g3] + half_len;
      if (mju_dot3(diff, diff) > max_r * max_r) {
        continue;
      }
    }

    // g3 must not share a weld with g1 (or a moving weld with g2) and must collide with g1
    int b3 = m->geom_bodyid[g3];
    int weld3 = m->body_weldid[b3];
    if (weld3 == weld1 || (weld3 == weld2 && weld2 != 0)) {
      continue;
    }
    int p3 = m->body_weldid[m->body_parentid[weld3]];
    int ct3 = m->geom_contype[g3], ca3 = m->geom_conaffinity[g3];
    int ipair = findExplicitGeomPair(m, g1, g3);
    if (ipair < 0) {
      if (!((ct1 & ca3) || (ct3 & ca1)) || isBodyPairExcluded(m, b1, b3) ||
          (fltparent && weld1 != 0 && weld3 != 0 && (weld1 == p3 || weld3 == p1))) {
        continue;
      }
    }

    int hit = 0;
    if (type == mjGEOM_PLANE) {
      const mjtNum* gpos = d->geom_xpos + 3 * g3;
      const mjtNum* gmat = d->geom_xmat + 9 * g3;
      mjtNum n[3] = {gmat[2], gmat[5], gmat[8]};
      mjtNum diff[3];
      mju_sub3(diff, a, gpos);
      mjtNum da = mju_dot3(diff, n);
      mjtNum db = da + mju_dot3(ab, n);
      hit = (da * db <= 0 && (mju_abs(da) > eps || mju_abs(db) > eps));
    } else if (type == mjGEOM_MESH) {
      mjtNum x = mj_rayMesh(m, d, g3, pnt, vec, NULL);
      hit = (x >= 0 && x <= 1);
    } else {
      mjtNum x = mju_rayGeom(d->geom_xpos + 3 * g3, d->geom_xmat + 9 * g3,
                             m->geom_size + 3 * g3, pnt, vec, type, NULL);
      hit = (x >= 0 && x <= 1);
    }

    if (hit) {
      mjtNum margin3 = mj_assignMargin(
          m, ipair >= 0 ? m->pair_margin[ipair] : m->geom_margin[g1] + m->geom_margin[g3]);
      if (!isGeomPairWithinMargin(m, d, g1, g3, margin3)) {
        return 1;
      }
    }
  }
  return 0;
}


// return 1 if either swept witness ray or the connecting segment at impact is occluded
static int isWitnessOccluded(const mjModel* m, const mjData* d, int g1, int g2,
                             int g_fast, int g_slow, const mjCCDObj* obj1, const mjCCDObj* obj2,
                             const mjtNum x1_t[3], const mjtNum x2_t[3],
                             mjtNum x1_0[3], mjtNum x2_0[3]) {
  pullbackGeomPoint(x1_0, x1_t, obj1, d);
  pullbackGeomPoint(x2_0, x2_t, obj2, d);
  return isRayOccluded(m, d, g1, g2, x1_0, x1_t) ||
         isRayOccluded(m, d, g2, g1, x2_0, x2_t) ||
         isRayOccluded(m, d, g_fast, g_slow, x1_t, x2_t);
}


// conservative advancement between two geoms g1 and g2 using precomputed step motion sw1, sw2;
// has_explicit_pair is nonzero if (g1, g2) may have an explicit <contact><pair>, 0 otherwise;
// write up to 4 contacts into con and return number of contacts
int mjc_advanceGeomPairWithSweep(const mjModel* m, const mjData* d, int g1, int g2,
                                 int has_explicit_pair, mjtNum margin, const mjcGeomSweep* sw1,
                                 const mjcGeomSweep* sw2, mjPreContact* con, void* buffer) {
  int type1 = g1 >= 0 ? m->geom_type[g1] : -1, type2 = g2 >= 0 ? m->geom_type[g2] : -1;
  if (!mjc_GeomSupported(type1) || !mjc_GeomSupported(type2) ||
      type1 == mjGEOM_SDF || type2 == mjGEOM_SDF ||
      (type1 == mjGEOM_PLANE && type2 == mjGEOM_PLANE)) {
    return 0;
  }

  const mjtNum* dx1 = sw1->dx;
  const mjtNum* dw1 = sw1->dw;
  const mjtNum* dx2 = sw2->dx;
  const mjtNum* dw2 = sw2->dw;
  mjtNum s1 = sw1->sweep;
  mjtNum s2 = sw2->sweep;
  mjtNum sweep = s1 + s2;
  if (sweep < mjMINVAL) {
    return 0;
  }

  mjtNum dx[3];
  mju_sub3(dx, dx1, dx2);
  mjtNum rot_sweep = (s1 - mju_norm3(dx1)) + (s2 - mju_norm3(dx2));

  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m, d, g1, 0);
  mjc_initCCDObj(&obj2, m, d, g2, 0);
  if (type1 == mjGEOM_SPHERE) obj1.support = mjc_pointSupport;
  if (type1 == mjGEOM_CAPSULE) obj1.support = mjc_lineSupport;
  if (type2 == mjGEOM_SPHERE) obj2.support = mjc_pointSupport;
  if (type2 == mjGEOM_CAPSULE) obj2.support = mjc_lineSupport;

  mjtNum r1 = (type1 == mjGEOM_SPHERE || type1 == mjGEOM_CAPSULE) ? obj1.size[0] : 0;
  mjtNum r2 = (type2 == mjGEOM_SPHERE || type2 == mjGEOM_CAPSULE) ? obj2.size[0] : 0;
  mjtNum distmax = sweep + margin;

  mjtNum x1[3], x2[3], normal[3];
  mju_copy3(x1, obj1.pos);
  mju_copy3(x2, obj2.pos);
  mjtNum dist0 = evalGeomPairDist(m, &obj1, &obj2, distmax, x1, x2, normal);

  // already in contact or too far apart (no extra collision needed)
  if (dist0 <= margin || dist0 - margin > sweep) {
    return 0;
  }

  // target distance to shrink to (2% of initial distance to always get witness
  // points from GJK)
  mjtNum target = (mjtNum)0.02 * (dist0 - margin) + margin;

  // relative tolerance for early exit
  mjtNum rel_tol = mju_max(m->opt.ccd_tolerance, (target - margin) / 2);
  mjtNum t = 0, dist = dist0;

  // directed conservative advancement (capped at 16 steps)
  for (int it = 0; it < mjRIGID_CCD_MAXITER; it++) {
    mjtNum clearance = dist - target;
    if (clearance <= rel_tol) {
      break;
    }

    mjtNum dir_sweep = mju_dot3(normal, dx) + rot_sweep;
    if (dir_sweep <= mjMINVAL) {
      return 0;
    }

    mjtNum step = clearance / dir_sweep;
    t += step;
    if (t >= 1) {
      return 0;
    }

    // transport un-inflated core witness points into advanced geom frames
    mjtNum core1[3], core2[3], diff1[3], diff2[3], local1[3], local2[3];
    mju_addScl3(core1, x1, normal, -r1);
    mju_addScl3(core2, x2, normal, r2);
    mju_sub3(diff1, core1, obj1.pos);
    mju_sub3(diff2, core2, obj2.pos);
    mju_mulMatTVec3(local1, obj1.mat, diff1);
    mju_mulMatTVec3(local2, obj2.mat, diff2);

    advanceGeomPose(&obj1, dx1, dw1, step);
    advanceGeomPose(&obj2, dx2, dw2, step);

    mjtNum tmp1[3], tmp2[3];
    mji_mulMatVec3(tmp1, obj1.mat, local1);
    mju_add3(x1, obj1.pos, tmp1);
    mji_mulMatVec3(tmp2, obj2.mat, local2);
    mju_add3(x2, obj2.pos, tmp2);

    dist = evalGeomPairDist(m, &obj1, &obj2, distmax, x1, x2, normal);

    // remaining motion cannot reach margin (also guarantees dist <= distmax, valid normal)
    if (dist - margin > (1 - t) * sweep) {
      return 0;
    }
  }

  // full-step displacements of witness points x1, x2: dp = dx + dw x (x - pos)
  mjtNum rel1[3], rel2[3], rot1[3], rot2[3], dp1[3], dp2[3], drel[3];
  mju_sub3(rel1, x1, obj1.pos);
  mju_sub3(rel2, x2, obj2.pos);
  mji_cross(rot1, dw1, rel1);
  mji_cross(rot2, dw2, rel2);
  mju_add3(dp1, dx1, rot1);
  mju_add3(dp2, dx2, rot2);

  // normal closing distance over the step (max of instantaneous and average closing rates)
  mju_sub3(drel, dp1, dp2);
  mjtNum vn = mju_dot3(normal, drel);
  mjtNum closing_dist = mju_max(vn, (dist0 - dist) / mju_max(t, mjMINVAL));

  // linear extrapolation fallback if 16-step cap was reached (non-conservative under rotation)
  if (dist - target > rel_tol) {
    if (vn <= mjMINVAL || dist - margin > (1 - t) * vn) {
      return 0;
    }
    t += (dist - target) / vn;
  }
  if (closing_dist <= 0) {
    return 0;
  }

  int ncon = 0;
  if (con) {
    int nx = 1;
    mjtNum x1_all[12], x2_all[12], dist_all[4];
    mju_copy3(x1_all, x1);
    mju_copy3(x2_all, x2);
    dist_all[0] = dist;

    // plane geoms always use multicontact
    int has_plane = (type1 == mjGEOM_PLANE || type2 == mjGEOM_PLANE);
    if (buffer && (has_plane || !mjDISABLED(mjDSBL_MULTICCD))) {
      mjtNum pad = 2 * mju_max(0, dist) + (1 - t) * closing_dist +
                   m->opt.ccd_tolerance;
      obj1.margin = pad;
      obj2.margin = pad;
      mju_addToScl3(x1_all, normal, pad / 2);
      mju_addToScl3(x2_all, normal, -pad / 2);
      int has_mesh = (type1 == mjGEOM_MESH || type2 == mjGEOM_MESH);
      nx = mjc_multicontact(&obj1, &obj2, x1_all, x2_all, dist_all, NULL, 4,
                            has_mesh ? m->nmeshdegmax : 0,
                            has_mesh ? m->npolygonmax : 0, buffer);
      for (int i = 0; i < nx; i++) {
        mju_addToScl3(x1_all + 3*i, normal, -pad / 2);
        mju_addToScl3(x2_all + 3*i, normal, pad / 2);
      }
    }

    // several explicit pairs may name the same geoms: the parameters of the first one apply
    int ipair = has_explicit_pair ? findExplicitGeomPair(m, g1, g2) : -1;
    mjtNum cdist = contactDist(m, g1, g2, ipair, margin, t, closing_dist);
    // TODO(kylebayes): slower body gets a lever-arm error proportional to tangential travel;
    // the real fix is per-body contact points in the Jacobian
    mjtNum w1 = s1 / sweep, w2 = s2 / sweep;
    int g_fast = s1 >= s2 ? g1 : g2, g_slow = s1 >= s2 ? g2 : g1;
    for (int i = 0; i < nx; i++) {
      const mjtNum* x1_t = x1_all + 3*i;
      const mjtNum* x2_t = x2_all + 3*i;
      mjtNum x1_0[3], x2_0[3];
      if (isWitnessOccluded(m, d, g1, g2, g_fast, g_slow, &obj1, &obj2,
                            x1_t, x2_t, x1_0, x2_0)) {
        continue;
      }
      con[ncon].pos[0] = w1 * x1_0[0] + w2 * x2_0[0];
      con[ncon].pos[1] = w1 * x1_0[1] + w2 * x2_0[1];
      con[ncon].pos[2] = w1 * x1_0[2] + w2 * x2_0[2];
      con[ncon].dist = cdist;
      mju_copy3(con[ncon].normal, normal);
      mju_zero3(con[ncon].tangent);
      ncon++;
    }
  } else {
    int g_fast = s1 >= s2 ? g1 : g2, g_slow = s1 >= s2 ? g2 : g1;
    mjtNum x1_0[3], x2_0[3];
    if (!isWitnessOccluded(m, d, g1, g2, g_fast, g_slow, &obj1, &obj2,
                           x1, x2, x1_0, x2_0)) {
      ncon = 1;
    }
  }

  return ncon;
}


// conservative advancement between two geoms g1 and g2 over the timestep;
// write up to 4 contacts into con and return number of contacts
int mjc_advanceGeomPair(const mjModel* m, const mjData* d, int g1, int g2,
                        mjtNum margin, mjPreContact* con, void* buffer) {
  int geom[2] = {g1, g2};
  mjcGeomSweep sw[2];
  memset(sw, 0, sizeof(sw));
  for (int i = 0; i < 2; i++) {
    int weld = geom[i] >= 0 ? m->body_weldid[m->geom_bodyid[geom[i]]] : 0;
    if (weld != 0) {
      mjtNum cvel[6];
      weldBodyVel(m, d, weld, cvel);
      geomStepMotion(m, d, geom[i], m->opt.timestep, cvel, sw + i);
    }
  }
  return mjc_advanceGeomPairWithSweep(m, d, g1, g2, m->npair > 0, margin, sw, sw + 1, con, buffer);
}
