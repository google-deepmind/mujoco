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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_VIS_VISUALIZE_H_
#define MUJOCO_SRC_ENGINE_ENGINE_VIS_VISUALIZE_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjvisualize.h>

#ifdef __cplusplus
extern "C" {
#endif

#define mjMAXCURVE 64  // maximum number of points along a curve (catenary or geodesic)
#define mjMAXSPOOL 512 // maximum number of points along the turns of a spool wrap

// set (type, size, pos, mat) connector-type geom between given points
//  assume that mjv_initGeom was already called to set all other properties
MJAPI void mjv_connector(mjvGeom* geom, int type, mjtNum width,
                         const mjtNum from[3], const mjtNum to[3]);

// initialize given fields when not NULL, set the rest to their default values
MJAPI void mjv_initGeom(mjvGeom* geom, int type, const mjtNum size[3],
                        const mjtNum pos[3], const mjtNum mat[9], const float rgba[4]);

// update entire scene
MJAPI void mjv_updateScene(const mjModel* m, mjData* d, const mjvOption* opt,
                           const mjvPerturb* pert, mjvCamera* cam, int catmask, mjvScene* scn);

// add geoms from selected categories to existing scene
MJAPI void mjv_addGeoms(const mjModel* m, mjData* d, const mjvOption* opt,
                        const mjvPerturb* pert, int catmask, mjvScene* scn);

// make list of lights only
MJAPI void mjv_makeLights(const mjModel* m, const mjData* d, mjvScene* scn);

// update visible flexes only
void mjv_updateActiveFlex(const mjModel* m, mjData* d, mjvScene* scn, const mjvOption* opt);

// update skins only
MJAPI void mjv_updateSkin(const mjModel* m, const mjData* d, mjvScene* scn);

// update visible skins only
MJAPI void mjv_updateActiveSkin(const mjModel* m, const mjData* d, mjvScene* scn,
                                const mjvOption* opt);

// determines if tendon should be rendered as a catenary curve and, if so, computes its length
MJAPI int mjv_isCatenary(const mjModel* m, const mjData* d, int i, mjtNum* length);

// computes points along a catenary curve; returns 0 if catenary is NULL or ncatenary is too small
// (needs at least 2 points, or 3 for a near-vertical hanging-bead approximation)
MJAPI int mjv_catenary(const mjtNum x0[3], const mjtNum x1[3], const mjtNum gravity[3],
                       mjtNum length, mjtNum* catenary, int ncatenary);

// computes points along a wrapped geodesic curve on a sphere or cylinder
MJAPI int mjv_geodesic(mjtNum* pts, int npts, const mjtNum xpos[3], const mjtNum xmat[9],
                       mjtNum radius, int type, const mjtNum wpnt[12]);

// computes points along the turns of a spool wrap of tendon i, from the wrap point at address adr
// of the path in mjData to the next; returns number of points, 0 if the wrap is not a spool wrap
// or if pts is NULL or npts < 2
MJAPI int mjv_spool(const mjModel* m, const mjData* d, int i, int adr, mjtNum* pts, int npts);

// convert HSV to RGB
MJAPI void mjv_hsv2rgb(float *RGB, float H, float S, float V);

// compute rbound for mjvGeom
float mjv_rbound(const mjvGeom* geom);

// tensions T[0..capnum] of capstan tendon i, one per stretch between frictional bends: the
// reference tension plus the weighted friction forces; return 0 if no capstan row is active
static inline int mjv_capstanTensions(const mjModel* m, const mjData* d, int i,
                                      mjtNum T[mjMAXCAPBEND+1]) {
  int capnum = m->tendon_capnum[i], capadr = m->tendon_capadr[i], active = 0;
  if (!capnum || !d->nf) {
    return 0;
  }
  mjtNum tref = d->ten_tref[i], cap_f[mjMAXCAPBEND] = {0};
  if (!(tref > 0)) {
    return 0;
  }
  for (int r=d->ne; r < d->ne + d->nf; r++) {
    int c = d->efc_id[r] - capadr;
    if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN && c >= 0 && c < capnum) {
      cap_f[c] = d->efc_force[r];
      active = 1;
    }
  }
  if (!active) {
    return 0;
  }
  const mjtNum* w = d->cap_weight + capadr;
  for (int g=0; g <= capnum; g++) {
    mjtNum tg = tref;
    for (int b=0; b < capnum; b++) {
      tg += (b < g ? 1 - w[b] : -w[b]) * cap_f[b];
    }
    T[g] = tg > (mjtNum)mjMINVAL ? tg : (mjtNum)mjMINVAL;
  }
  return 1;
}

// advance the cursor (w, p, grp) over the wrap objects of tendon i up to path segment j;
// g0, g1 index the tensions at the two ends of the segment (they differ on a frictional arc)
static inline void mjv_capstanWrapGroup(const mjModel* m, const mjData* d, int i, int j,
                                        int* w_ptr, int* p_ptr, int* grp_ptr,
                                        int* g0, int* g1) {
  int adr = m->tendon_adr[i], wend = adr + m->tendon_num[i];
  int pend = d->ten_wrapadr[i] + d->ten_wrapnum[i], capnum = m->tendon_capnum[i];
  int w = *w_ptr, p = *p_ptr, grp = *grp_ptr, gprev = grp;
  while (w < wend && p <= j) {
    int type = m->wrap_type[w];
    int isgeom = type != mjWRAP_PULLEY && type != mjWRAP_SITE;
    int wrapped = isgeom && p < pend && d->wrap_obj[p] == m->wrap_objid[w];
    int step = type != mjWRAP_SPOOL && w > adr && w < wend - 1 &&
               m->wrap_capstan[w] > 0 && grp < capnum;
    gprev = wrapped ? grp : grp + step;
    grp += step;
    p += wrapped ? 2 : (isgeom ? 0 : 1);
    w++;
  }
  *w_ptr = w;
  *p_ptr = p;
  *grp_ptr = grp;
  *g0 = (p == j + 2) ? gprev : grp;
  *g1 = grp;
}

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_VIS_VISUALIZE_H_
