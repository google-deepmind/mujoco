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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_COLLISION_CONTINUOUS_H_
#define MUJOCO_SRC_ENGINE_ENGINE_COLLISION_CONTINUOUS_H_

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// Continuous collision for deformables. The discrete pipeline (engine_collision_*) generates
// contact points at a configuration; this module prices gaps along trajectories: differentiable
// vertex-triangle / edge-edge / vertex-geom distance kernels with closest-point barycentrics,
// swept-volume candidate generation over the flex BVH, per-pair gap evaluation with the gradient's
// vertex weights, and a conservative advancement (CCD) that bounds each pair's time of impact.
// A consumer supplies two lengths:
//   cap   -- the standoff ceiling: a pair's rest gap is min(band, cap), so thin participants keep
//            a proportionally thin skin and thick ones do not carry a fat layer;
//   band  -- the detection reach: how early the broad phase starts tracking a pair. Not a physical
//            length; wider costs candidates, narrower hands pairs to the solver later.
// ALL pair types measure their gap at the flex MIDSURFACE: mjc_pairGap does not subtract the flex
// radii, because where the geometry is tighter than the radii (a string threaded through a hem, a
// liner resting on its bin) a skin-to-skin gap is permanently negative and the pair would be
// discarded as invalid -- no CCD coverage, so the region could tunnel. For types 2-5 the gap is
// flex-midsurface to geom SURFACE (a geom's surface is its geometry; it has no radius to fold).
// The broad phase adds the flex radii back into its reach so detection range is unchanged (see
// addCand).

// Pair types for continuous collision. A geom's features are its box corners and edges, its mesh
// vertices and hull edges, a sphere's center and a capsule's axis endpoints and axis; the last
// three stand the geom's radius inside its surface, which the gap subtracts.
typedef enum {
  mjcFLEX_VERT_TRI     = 0,  // flex vertex vs flex triangle
  mjcFLEX_EDGE_EDGE    = 1,  // flex edge vs flex edge
  mjcFLEX_VERT_GEOM    = 2,  // flex vertex vs geom surface
  mjcGEOM_CORNER_TRI   = 3,  // geom corner feature vs flex triangle
  mjcGEOM_EDGE_EDGE    = 4,  // geom edge feature vs flex edge
  mjcGEOM_CORNER_EDGE  = 5,  // geom corner/sphere feature vs 1D flex edge
} mjcFlexPairType;

// One candidate contact pair: the geometric identity only.
// idx holds free-point indices (types 0/1: all four; type 2: idx[0];
// types 3-5: the feature index in idx[0], then the flex-side points), g the geom for types 2-5.
// Solver state (multipliers, ages) and any cached linearization of the gap belong to the
// consumer, not to this struct.
typedef struct mjcFlexPair_ {
  mjcFlexPairType type;  // pair type
  int idx[4];  // participant free-point indices, meaning per type (see mjc_pairGap)
  int g;       // geom id, types 2-5 only
} mjcFlexPair;

// the standoff of a pair whose detection band is `band`: min(band, cap)
mjtNum mjc_standoff(mjtNum band, mjtNum cap);

// the involved free-point indices of a pair (up to 4), for iterating its vertices
MJAPI int mjc_pairVerts(int* v, const mjcFlexPair* pair);

// per-pair detection band: min over the pair's flex radii and `band` (see the header note on
// midsurface gaps for why the radii enter the band and not the gap)
MJAPI mjtNum mjc_pairBand(const mjcFlexPair* pair, const mjtNum* radii, mjtNum band);

// Gap of a pair at configuration x, plus the gradient's direction n and its vertex weights:
// dg/d(vertex idv[p]) = cw[p]*n, p < *nidx. gv/ge are the precomputed world-space geom corners and
// edges (mjc_GeomVerts/mjc_GeomEdges), radii the per-free-point radii. Early-out beyond cutoff.
MJAPI mjtNum mjc_pairGap(const mjcFlexPair* pair, const mjModel* m, const mjData* d,
                         const mjtNum* x, const mjtNum* gv, const mjtNum* ge, const mjtNum* radii,
                         mjtNum* n, int* idv, mjtNum* cw, int* nidx, mjtNum cutoff);

// Swept candidate generation: all pairs whose gap can enter the detection band along the segment
// dfrom -> dto, gathered over the flex BVH (self and cross-flex) and the geom features (gv, ge,
// with the owning geom of each in gvgeom, gegeom), under the native collision filtering: none
// with contact disabled, the contype/conaffinity rule per pair, selfcollide for self-contact.
// thresh / threshGeom are the base flex-flex / flex-geom reach at the query configuration x;
// each query extends it by the travel of the points involved along the sweep, and the BVH
// queries by the distance of the flex from the configuration its tree was built at (the state's),
// so no pair that the sweep can bring into the band is missed. ghat is the detection band. The
// candidates are pushed onto the mjData arena one at a time, so they form a contiguous array that
// lives until the arena is next reset (the position stage); *cand receives its start and the
// count is returned. If the arena fills, the remaining pairs are dropped with a warning: raise
// the model's memory attribute. A point meets the static geoms if it is free (fidx >= 0) or
// rides a moving body (pjnv[point] > 0; pjnv may be NULL when no point does): a point pinned to
// a static body never moves towards them.
// Under the ipc flag the IPC step detects and resolves these pairs itself, so the native pipeline
// neither generates nor keeps a contact for them: two dim-2 flexes (vertex or interpolated),
// interpolated dim-3 flexes (via their boundary shell), or positive-radius circular dim-1 flexes
// (a flex with itself included), and such a flex against a static geom of a type the mode supports
// (for dim 1, cylinders and ellipsoids stay native since they lack geom edge/corner features).
// Flex against a moving body, non-interpolated dim-3 flexes, zero-radius or box-section 1D flexes,
// and the other geom types stay native, with their friction.
MJAPI int mjc_ipcOwnsFlexFlex(const mjModel* m, int f1, int f2);
MJAPI int mjc_ipcOwnsFlexGeom(const mjModel* m, int f, int g);

// Per-flex surface topology for mjc_candidates (dim-1/2 alias mjModel; dim-3 is built lazily).
typedef struct {
  char is_dim3;                   // 1 if dim-3 shell tables below are populated
  char built;                     // 1 if surface tables are populated (dim-3 is built lazily)
  char rad_unif;                  // 1 if all vertices of this flex share radius rmax
  char rad_pos;                   // 1 if all vertices of this flex have positive radius
  int ned;                        // edges per surface element (3 for dim >= 2, 1 for dim 1)
  int edgenum;                    // number of surface edges
  const int* tri;                 // surface triangles (3 ints each; flex_elem or flex_shell)
  const int* edge;                // surface edges (2 ints each; flex_edge or stack sedge)
  const int* triedge;             // surface edge ids per element/tri (flex_elemedge or striedge)
  const int* tet_tri;             // dim-3 only: up to 4 shell tri ids per tet (4 * elemnum)
  const unsigned char* tet_cnt;   // dim-3 only: shell tri count per tet (0..4, elemnum)
} mjcCandSurf;

// Per-step static broad-phase topology hoisted across repeated mjc_candidates calls in one step
// (all arrays live on the caller's mjData stack frame; lazy dim-3 surface tables are allocated
// into the same frame before each call's inner scratch mark).
typedef struct {
  int nfd, nfv, maxbvh, maxel, maxen;
  int nsg;                // eligible static collidable geoms (strictly ascending geom id)
  char has_sg_index;      // 1 if sg_gv*/sg_ge* index the current call's gv/ge buffers
  char lazy_geom;         // 1 if gv_buf/ge_buf are populated lazily on demand (append-only)
  char any_non1d;         // 1 if any dynamic flex has dim != 1
  char has_sdf;           // 1 if any eligible static geom is mjGEOM_SDF
  char has_adh_reach;     // 1 if any vertex has positive adh_reach in current call
  char* fdyn;             // 1 if flex k has any dynamic vertex                              (nfd)
  char* is_surf;          // 1 if point lies on surface (NULL if no dim-3 flex)              (nfv)
  char* fok;              // static flex-pair filter (masks, selfcollide, static-static) (nfd*nfd)
  char* fok_live;         // per-call active flex-pair filter after root-AABB cull       (nfd*nfd)
  char* geom_live;        // per-call flag: flex k has overlapping static geom features      (nfd)
  int* vcell_lo;          // per-point cell range lo (NULL if no interp self-col)          (3*nfv)
  int* vcell_hi;          // per-point cell range hi (NULL if no interp self-col)          (3*nfv)
  int* ptbody;            // body of each point (-1 for interpolated flexes)             (npt_all)
  mjtNum* dl;             // per-point sweep travel scratch                                  (nfv)
  mjtNum* fsweep;         // per-flex max travel scratch                                     (nfd)
  mjtNum* fstale;         // per-flex max BVH staleness scratch                              (nfd)
  mjtNum* fstale_lo;      // per-flex signed min (x - flexvert_xpos) per axis              (3*nfd)
  mjtNum* fstale_hi;      // per-flex signed max (x - flexvert_xpos) per axis              (3*nfd)
  mjtNum* fdisp_lo;       // per-flex signed min (dto - dfrom) per axis                    (3*nfd)
  mjtNum* fdisp_hi;       // per-flex signed max (dto - dfrom) per axis                    (3*nfd)
  char* fdir_ok;          // 1 if fstale_{lo,hi} and fdisp_{lo,hi} are all finite            (nfd)
  mjtNum* rmax;           // per-flex max vertex radius scratch                              (nfd)
  const mjtNum* adh_reach;  // optional per-vertex adhesive reach (NULL if none)             (nfv)
  mjtNum* adh_rmax;         // per-flex max adhesive reach scratch                           (nfd)
  mjtNum* fbox;           // per-flex dynamic vert box [c(3), h(3), marg] (<0 if none)     (7*nfd)
  mjtNum* fboxG;          // per-flex static-geom BVH reach scratch                          (nfd)
  mjtNum* fgeps;          // per-flex static-geom rounding slack (<0 if ineligible)          (nfd)
  int* fg_cnt;            // per-flex overlapping static-geom count / write cursor           (nfd)
  mjcCandSurf* surf;      // per-flex surface tables                                         (nfd)
  int* sg_id;             // model geom id of each static geom (NULL if nsg == 0)            (nsg)
  unsigned char* sg_type; // geom type of each static geom                                   (nsg)
  int* sg_ct;             // geom contype                                                    (nsg)
  int* sg_ca;             // geom conaffinity                                                (nsg)
  mjtNum* sg_aabb;        // cached world AABB [c(3), h(3)] (zeroed for planes)            (6*nsg)
  mjtNum* sg_eps;         // per-geom conservative rounding slack                            (nsg)
  int* sg_gvadr;          // start index in gv buffer                                        (nsg)
  int* sg_gvnum;          // extracted/indexed vertex feature count                          (nsg)
  int* sg_geadr;          // start index in ge buffer                                        (nsg)
  int* sg_genum;          // extracted/indexed edge feature count                            (nsg)
  char* sg_extracted;     // 1 if features are populated in gv/ge                            (nsg)
  int* sg_live;           // per-call scratch: static geoms hitting >= 1 dynamic flex        (nsg)
  uint64_t* fg_bits;      // per-call overlap bitset (NULL if nfd<2 or >64 KiB)   (nsg*fg_words)
  size_t fg_words;        // uint64_t words per static geom row in fg_bits
  mjtNum* gv_buf;         // bound lazy geom-vertex buffer (caller-owned)
  mjtNum* ge_buf;         // bound lazy geom-edge buffer (caller-owned)
  int* gvgeom_buf;        // bound lazy geom-vertex owner buffer (caller-owned)
  int* gegeom_buf;        // bound lazy geom-edge owner buffer (caller-owned)
  int ngv_cur, nge_cur;   // current lazy feature counts (monotonically appended)
  int gv_cap, ge_cap;     // capacities of gv_buf/ge_buf
  size_t cand_block_hint;  // threaded block-pool initial slab hint (blocks)
} mjcCandTopo;

// initialize per-step broad-phase topology on the caller's mjData stack frame
MJAPI void mjc_candTopoInit(const mjModel* m, mjData* d, mjcCandTopo* topo, int nfv,
                            const int* fidx, const int* pjnv, const int* flist, const int* fxadr,
                            int nfd);

// compute upper-bound feature buffer capacities (gvcap, gecap, each >= 1) for topo's eligible
// static geoms; returns 1 on success or 0 on integer/size overflow
int mjc_candTopoGeomCap(const mjModel* m, const mjcCandTopo* topo, int* gvcap, int* gecap);

// bind caller-allocated feature buffers to topo for lazy, append-only static-geom extraction
MJAPI void mjc_candTopoBindGeomBuf(mjcCandTopo* topo, mjtNum* gv, mjtNum* ge, int* gvgeom,
                                   int* gegeom, int gvcap, int gecap);

// bind optional per-vertex minimum midsurface detection reach (nfv, NULL to disable) applied only
// to mjcFLEX_VERT_TRI (max over the 4 vertices) and mjcFLEX_VERT_GEOM (vertex reach), raising the
// static cutoff m0 to max(bo + pb, adh) without altering mjc_pairBand or edge/corner pair types
MJAPI void mjc_candTopoBindAdhReach(mjcCandTopo* topo, const mjtNum* adh_reach);

// mjc_candidates reusing a per-step mjcCandTopo (caller's stack frame stays active across calls);
// when external gvgeom/gegeom are sorted and eligible, coordinates are assumed to match
// d->geom_xpos and m->geom_aabb
MJAPI int mjc_candidatesTopo(const mjModel* m, mjData* d, const mjtNum* x, const mjtNum* gv,
                             const mjtNum* ge, const int* gvgeom, const int* gegeom, int ngv,
                             int nge, const mjtNum* radii, mjtNum thresh, mjtNum threshGeom,
                             const mjtNum* dfrom, const mjtNum* dto, mjtNum ghat, int nfv, int npt,
                             const int* fidx, const int* pjnv, const int* flist, const int* fxadr,
                             int nfd, const int* pt2flex, mjcCandTopo* topo, mjcFlexPair** cand);

// when external gvgeom/gegeom are sorted and eligible, coordinates are assumed to match
// d->geom_xpos and m->geom_aabb
MJAPI int mjc_candidates(const mjModel* m, mjData* d, const mjtNum* x, const mjtNum* gv,
                         const mjtNum* ge, const int* gvgeom, const int* gegeom, int ngv, int nge,
                         const mjtNum* radii, mjtNum thresh, mjtNum threshGeom,
                         const mjtNum* dfrom, const mjtNum* dto, mjtNum ghat, int nfv, int npt,
                         const int* fidx, const int* pjnv, const int* flist, const int* fxadr,
                         int nfd, const int* pt2flex, mjcFlexPair** cand);

// Conservative-advancement gap-closure threshold and motion multipliers shared between mjc_advance
// and ipc_canReuseCand0; keep these in sync whenever mjc_advance's floor or motion bounds change
// so outer == 0 candidate reuse never skips a pair that could close in mjc_advance.
#define mjcADVANCE_GAP_FRAC      ((mjtNum)0.8)   // skip CCD when l <= 0.8 * g0 (20% gap floor)
#define mjcADVANCE_SDF_LIPSCHITZ ((mjtNum)2.0)   // octree SDF exterior |grad phi| <= sqrt(3) < 2
#define mjcADVANCE_SELF_BOUND    ((mjtNum)2.32)  // upper bound on mean-removed 3D self motion (4/sqrt(3))
#define mjcCAND0_MARGIN_FRAC     ((mjtNum)0.79)  // strict outer == 0 reuse margin (< mjcADVANCE_GAP_FRAC)

// Conservative advancement: the largest alpha in [0, 1] such that moving every point from x by
// alpha*dxw (per point, 3 per point; a point that does not move has zeros) keeps every candidate's
// gap above a fraction of its value at x (no pair's gap is closed by more than 80%), so the
// advanced configuration stays intersection-free. cgap holds each candidate's gap at x (from
// mjc_pairGap). Optional outputs: approut[c] = 1 if the full step closes candidate c into its
// active zone; toiout[c] = candidate c's own time of impact (1 if it does not collide this step).
MJAPI mjtNum mjc_advance(const mjModel* m, const mjData* d, const mjtNum* x, const mjtNum* dxw,
                         const mjtNum* gv, const mjtNum* ge, const mjtNum* radii, int nfv,
                         const mjcFlexPair* cand, int ncand, const mjtNum* cgap,
                         const int* pt2flex, int* approut, mjtNum* toiout);

// point-triangle distance (closest point cp and barycentric weights w)
MJAPI mjtNum mjc_PtTri(const mjtNum* p, const mjtNum* a, const mjtNum* b, const mjtNum* c,
                       mjtNum* cp, mjtNum* w);

// segment-segment distance (closest points and line parameters st)
MJAPI mjtNum mjc_SegSeg(const mjtNum* p1, const mjtNum* p2, const mjtNum* q1, const mjtNum* q2,
                        mjtNum* cp1, mjtNum* cp2, mjtNum* st);

// is geom type supported by mjc_GeomDist (plane, sphere, capsule, ellipsoid, cylinder, box, mesh, sdf)
MJAPI int mjc_GeomSupported(int type);

// signed distance (+ outward unit normal n, optional) from geom gi's surface, at pose
// gpos/gmat, to world point x; early-out beyond distmax (d needed only for plugin SDFs)
MJAPI mjtNum mjc_GeomDist(const mjModel* m, const mjData* d, int gi, const mjtNum* gpos,
                          const mjtNum* gmat, const mjtNum* x, mjtNum* n, mjtNum distmax);

// world-space corner features of geom gi at pose gpos/gmat (out sized by the caller): box corners,
// mesh vertices, a sphere's center, a capsule's axis endpoints, points on the surface of a cylinder
// (32) or ellipsoid (114); return count
MJAPI int mjc_GeomVerts(const mjModel* m, int gi, const mjtNum* gpos, const mjtNum* gmat,
                        mjtNum* out);

// world-space edge features of geom gi at pose gpos/gmat (out sized by the caller): box edges,
// mesh hull edges, a capsule's axis, lines between the points on a cylinder (48) or ellipsoid
// (240); return count
MJAPI int mjc_GeomEdges(const mjModel* m, int gi, const mjtNum* gpos, const mjtNum* gmat,
                        mjtNum* out);

// cached per-geom step motion for speculative collision detection
typedef struct {
  mjtNum dx[3];       // linear step displacement at geom_xpos
  mjtNum dw[3];       // angular step rotation vector (zero for spheres)
  mjtNum sweep;       // upper bound on surface point travel: |dx| + |dw|*rbound
} mjcGeomSweep;

// precompute per-geom step motion over the time interval [0, t]; if collidable_only, a geom with
// no contype or conaffinity bit that is in no explicit pair is skipped and keeps zero motion
void mjc_geomStepMotionAll(const mjModel* m, mjData* d, mjtNum t, int collidable_only,
                           mjcGeomSweep* sweeps);

// conservative advancement between two geoms g1 and g2 using precomputed step motion sw1, sw2;
// has_explicit_pair is nonzero if (g1, g2) may have an explicit <contact><pair>, 0 otherwise;
// write up to 4 contacts into con and return number of contacts
int mjc_advanceGeomPairWithSweep(const mjModel* m, const mjData* d, int g1, int g2,
                                 int has_explicit_pair, mjtNum margin, const mjcGeomSweep* sw1,
                                 const mjcGeomSweep* sw2, mjPreContact* con, void* buffer);

// conservative advancement between two geoms g1 and g2 over the timestep;
// write up to 4 contacts into con and return number of contacts
MJAPI int mjc_advanceGeomPair(const mjModel* m, const mjData* d, int g1, int g2,
                              mjtNum margin, mjPreContact* con, void* buffer);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_COLLISION_CONTINUOUS_H_
