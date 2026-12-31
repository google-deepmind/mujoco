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

#include "user/user_flexcomp.h"

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mjspec.h>
#include <mujoco/mjtype.h>
#include "cc/array_safety.h"
#include "engine/engine_core_util.h"
#include "engine/engine_util_misc.h"
#include "user/user_api.h"
#include "user/user_cache.h"
#include "user/user_model.h"
#include "user/user_objects.h"
#include "user/user_resource.h"
#include "user/user_util.h"

namespace {
namespace mju = ::mujoco::util;
using mujoco::user::PairHash;
using std::pow;
}  // namespace

// strncpy with 0, return false
static bool comperr(char* error, const char* msg, int error_sz) {
  mju_strncpy(error, msg, error_sz);
  return false;
}


// return true if doftype uses interpolated lattice or cage nodes
static bool IsInterpolated(mjtDof doftype) {
  return doftype == mjFCOMPDOF_TRILINEAR || doftype == mjFCOMPDOF_QUADRATIC;
}


// attach ndof orthogonal slide joints (along x, y, z) to body
static void AddSlideJoints(mjsBody* body, int ndof) {
  for (int j = 0; j < ndof; j++) {
    mjsJoint* jnt = mjs_addJoint(body, nullptr);
    jnt->type     = mjJNT_SLIDE;
    mjuu_setvec(jnt->pos, 0, 0, 0);
    mjuu_setvec(jnt->axis, 0, 0, 0);
    jnt->axis[j] = 1;
  }
}


// copy active flexcomp plugin binding onto body
static void AttachPlugin(mjsBody* body, const mjsPlugin& plugin, const std::string& instance_name) {
  mjsPlugin* pplugin = &body->plugin;
  pplugin->active    = true;
  pplugin->element   = static_cast<mjsElement*>(plugin.element);
  mjs_setString(pplugin->plugin_name, mjs_getString(plugin.plugin_name));
  mjs_setString(pplugin->name, instance_name.c_str());
}


// create a free 3-slider body for an unpinned interpolated flex node and append its name
static mjsBody* AddNodeBody(mjsBody*           parent,
                            mjsFlex*           pf,
                            const std::string& flex_name,
                            int                gi,
                            int                gj,
                            int                gk,
                            const double       pos[3],
                            double             node_mass,
                            double             inertiabox) {
  mjsBody* pb = mjs_addBody(parent, nullptr);
  mjuu_copyvec(pb->pos, pos, 3);
  mjuu_zerovec(pb->ipos, 3);
  pb->mass             = node_mass;
  pb->inertia[0]       = pb->mass * (2.0 * inertiabox * inertiabox) / 3.0;
  pb->inertia[1]       = pb->mass * (2.0 * inertiabox * inertiabox) / 3.0;
  pb->inertia[2]       = pb->mass * (2.0 * inertiabox * inertiabox) / 3.0;
  pb->explicitinertial = true;
  AddSlideJoints(pb, 3);

  char txt[100];
  mju::sprintf_arr(txt, "%s_%d_%d_%d", flex_name.c_str(), gi, gj, gk);
  mjs_setName(pb->element, txt);
  mjs_appendString(pf->nodebody, mjs_getName(pb->element)->c_str());
  return pb;
}


// rescale node body masses and inertias so total mass matches target_mass
static void NormalizeBodyMasses(const std::vector<mjsBody*>& bodies, double target_mass) {
  double total_mass = 0;
  for (mjsBody* pb : bodies) { total_mass += pb->mass; }
  if (total_mass > 0) {
    double scale = target_mass / total_mass;
    for (mjsBody* pb : bodies) {
      pb->mass       *= scale;
      pb->inertia[0] *= scale;
      pb->inertia[1] *= scale;
      pb->inertia[2] *= scale;
    }
  }
}


// constructor: set defaults outside mjCDef
mjCFlexcomp::mjCFlexcomp() {
  type     = mjFCOMPTYPE_GRID;
  count[0] = count[1] = count[2] = 10;
  cellcount[0] = cellcount[1] = cellcount[2] = -1;
  mjuu_setvec(spacing, 0.02, 0.02, 0.02);
  mjuu_setvec(scale, 1, 1, 1);
  mjuu_setvec(origin, 0, 0, 0);
  mass       = 1;
  inertiabox = 0.005;
  equality   = 0;
  mjuu_setvec(pos, 0, 0, 0);
  mjuu_setvec(quat, 1, 0, 0, 0);
  frame          = nullptr;
  rigid          = false;
  centered       = false;
  doftype        = mjFCOMPDOF_FULL;
  has_dim        = false;
  has_origin     = false;
  has_flatskin   = false;
  has_inertiabox = false;
  yield_single   = false;
  file_or_mesh   = false;
  gen_texcoord   = false;

  mjs_defaultPlugin(&plugin);
  mjs_defaultOrientation(&alt);
  plugin_name          = "";
  plugin_instance_name = "";
  plugin.plugin_name   = (mjString*)&plugin_name;
  plugin.name          = (mjString*)&plugin_instance_name;
}


// copy flex default properties from a default class
void mjCFlexcomp::CopyDefault(const mjCDef* cdef) {
  if (!cdef) { return; }
  def.Flex()   = cdef->Flex();
  def.name     = cdef->name;
  yield_single = cdef->Flex().yield_single;
  has_flatskin = cdef->Flex().has_flatskin;
  def.PointToLocal();
}


// identify empty cells and pin nodes exclusively in empty cells
void mjCFlexcomp::MarkEmptyCells(
    mjCFlex* flex, const double* points, const double minmax[6], int nx, int ny, int nz) {
  // delegate cell_empty computation to mjCFlex
  int nelem = element.size() / (flex->spec.dim + 1);
  flex->ComputeCellEmpty(points, element.data(), nelem, flex->spec.dim, minmax);

  // pin nodes that belong exclusively to empty cells
  for (int gi = 0; gi < nx; gi++) {
    for (int gj = 0; gj < ny; gj++) {
      for (int gk = 0; gk < nz; gk++) {
        if (flex->NodeInEmptyCells(gi, gj, gk)) {
          int idx     = gi * ny * nz + gj * nz + gk;
          pinned[idx] = true;
        }
      }
    }
  }
}


// extract ordered vertices of a single connected open 1D chain of >= 2 edges; returns false if the
// edge graph is closed, branched, disconnected, or has fewer than 2 edges
static bool ExtractOpenRodChain(int                                     nvert,
                                const std::vector<std::pair<int, int>>& edges,
                                int                                     preferred_start,
                                std::vector<int>&                       chain_verts) {
  chain_verts.clear();
  int nedge = static_cast<int>(edges.size());
  if (nedge < 2 || nvert < 3) { return false; }

  std::vector<std::vector<int>> neighbors(nvert);
  for (const auto& e : edges) {
    if (e.first < 0 ||
        e.first >= nvert ||
        e.second < 0 ||
        e.second >= nvert ||
        e.first == e.second) {
      return false;
    }
    neighbors[e.first].push_back(e.second);
    neighbors[e.second].push_back(e.first);
  }

  int end0 = -1, end1 = -1;
  for (int v = 0; v < nvert; v++) {
    if (neighbors[v].size() > 2) { return false; }
    if (neighbors[v].size() == 1) {
      if (end0 < 0) {
        end0 = v;
      } else if (end1 < 0) {
        end1 = v;
      } else {
        return false;
      }
    }
  }
  if (end0 < 0 || end1 < 0) { return false; }

  int start = (preferred_start == end0 || preferred_start == end1) ? preferred_start : end0;
  chain_verts.reserve(nedge + 1);
  int prev = -1, curr = start;
  for (int step = 0; step <= nedge; step++) {
    chain_verts.push_back(curr);
    if (step == nedge) { break; }
    int next = -1;
    for (int nb : neighbors[curr]) {
      if (nb != prev) {
        next = nb;
        break;
      }
    }
    if (next < 0) { return false; }
    prev = curr;
    curr = next;
  }
  return static_cast<int>(chain_verts.size()) == nedge + 1;
}


static bool ExtractOpenRodChainElem(int                     nvert,
                                    const std::vector<int>& elem,
                                    std::vector<int>&       chain_verts) {
  chain_verts.clear();
  if (elem.size() < 4 || elem.size() % 2 != 0) { return false; }
  std::vector<std::pair<int, int>> edges;
  edges.reserve(elem.size() / 2);
  for (size_t i = 0; i < elem.size(); i += 2) {
    int u = std::min(elem[i], elem[i + 1]);
    int v = std::max(elem[i], elem[i + 1]);
    if (std::find(edges.begin(), edges.end(), std::make_pair(u, v)) == edges.end()) {
      edges.emplace_back(u, v);
    }
  }
  return ExtractOpenRodChain(nvert, edges, elem[0], chain_verts);
}


//------------------ shrink-wrapped coarse shell cage helpers --------------------------------------

// exact closest point on triangle (a, b, c) to query point p (Ericson, RTCD 5.1.5)
static void ClosestPointOnTriangle(
    const double p[3], const double a[3], const double b[3], const double c[3], double out[3]) {
  double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  double ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  double ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
  double d1    = mjuu_dot3(ab, ap);
  double d2    = mjuu_dot3(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    mjuu_copyvec(out, a, 3);
    return;
  }

  double bp[3] = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
  double d3    = mjuu_dot3(ab, bp);
  double d4    = mjuu_dot3(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    mjuu_copyvec(out, b, 3);
    return;
  }

  double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    double denom = d1 - d3;
    double v     = denom > 0.0 ? d1 / denom : 0.0;
    for (int k = 0; k < 3; k++) { out[k] = a[k] + v * ab[k]; }
    return;
  }

  double cp[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
  double d5    = mjuu_dot3(ab, cp);
  double d6    = mjuu_dot3(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    mjuu_copyvec(out, c, 3);
    return;
  }

  double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    double denom = d2 - d6;
    double w     = denom > 0.0 ? d2 / denom : 0.0;
    for (int k = 0; k < 3; k++) { out[k] = a[k] + w * ac[k]; }
    return;
  }

  double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    double denom = (d4 - d3) + (d5 - d6);
    double w     = denom > 0.0 ? (d4 - d3) / denom : 0.0;
    for (int k = 0; k < 3; k++) { out[k] = b[k] + w * (c[k] - b[k]); }
    return;
  }

  double sum = va + vb + vc;
  if (sum <= 0.0) {
    mjuu_copyvec(out, a, 3);
    return;
  }
  double denom = 1.0 / sum;
  double v     = vb * denom;
  double w     = vc * denom;
  for (int k = 0; k < 3; k++) { out[k] = a[k] + v * ab[k] + w * ac[k]; }
}


// lightweight median-split triangle BVH for fast closest-point queries
struct ShellTriBVH {
  struct Node {
    double bmin[3];
    double bmax[3];
    int    left  = -1;
    int    right = -1;
    int    start = 0;
    int    count = 0;
  };

  const double*     verts = nullptr;
  const int*        tris  = nullptr;
  std::vector<int>  order;
  std::vector<Node> nodes;

  void Build(const double* v, const int* t, int ntri, double min_area2 = 0.0) {
    verts = v;
    tris  = t;
    order.clear();
    order.reserve(ntri);
    if (min_area2 > 0.0) {
      double min_n2 = min_area2 * min_area2;
      for (int i = 0; i < ntri; i++) {
        const double* p0    = v + 3 * t[3 * i + 0];
        const double* p1    = v + 3 * t[3 * i + 1];
        const double* p2    = v + 3 * t[3 * i + 2];
        double        e1[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
        double        e2[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
        double        nrm[3];
        mjuu_crossvec(nrm, e1, e2);
        if (mjuu_dot3(nrm, nrm) > min_n2) { order.push_back(i); }
      }
    }
    if (order.empty()) {
      order.resize(ntri);
      for (int i = 0; i < ntri; i++) { order[i] = i; }
    }
    nodes.clear();
    int nkeep = static_cast<int>(order.size());
    if (nkeep <= 0) { return; }
    nodes.reserve(2 * nkeep);
    BuildRec(0, nkeep);
  }

  int BuildRec(int start, int count) {
    int id = static_cast<int>(nodes.size());
    nodes.emplace_back();
    Node& nd   = nodes[id];
    nd.bmin[0] = nd.bmin[1] = nd.bmin[2] = std::numeric_limits<double>::infinity();
    nd.bmax[0] = nd.bmax[1] = nd.bmax[2] = -std::numeric_limits<double>::infinity();
    for (int i = start; i < start + count; i++) {
      const int* tri = tris + 3 * order[i];
      for (int k = 0; k < 3; k++) {
        const double* p = verts + 3 * tri[k];
        for (int a = 0; a < 3; a++) {
          nd.bmin[a] = std::min(nd.bmin[a], p[a]);
          nd.bmax[a] = std::max(nd.bmax[a], p[a]);
        }
      }
    }
    if (count <= 8) {
      nd.start = start;
      nd.count = count;
      return id;
    }
    int    axis = 0;
    double ext0 = nd.bmax[0] - nd.bmin[0];
    double ext1 = nd.bmax[1] - nd.bmin[1];
    double ext2 = nd.bmax[2] - nd.bmin[2];
    if (ext1 > ext0 && ext1 >= ext2) {
      axis = 1;
    } else if (ext2 > ext0 && ext2 > ext1) {
      axis = 2;
    }
    int mid = start + count / 2;
    std::nth_element(
        order.begin() + start,
        order.begin() + mid,
        order.begin() + start + count,
        [&](int a, int b) {
          const int* ta = tris + 3 * a;
          const int* tb = tris + 3 * b;
          double ca = verts[3 * ta[0] + axis] + verts[3 * ta[1] + axis] + verts[3 * ta[2] + axis];
          double cb = verts[3 * tb[0] + axis] + verts[3 * tb[1] + axis] + verts[3 * tb[2] + axis];
          if (ca != cb) { return ca < cb; }
          return a < b;
        });
    int left        = BuildRec(start, mid - start);
    int right       = BuildRec(mid, start + count - mid);
    nodes[id].left  = left;
    nodes[id].right = right;
    return id;
  }

  static double BoxDist2(const double p[3], const double bmin[3], const double bmax[3]) {
    double d2 = 0.0;
    for (int a = 0; a < 3; a++) {
      if (p[a] < bmin[a]) {
        double d  = bmin[a] - p[a];
        d2       += d * d;
      } else if (p[a] > bmax[a]) {
        double d  = p[a] - bmax[a];
        d2       += d * d;
      }
    }
    return d2;
  }

  double ClosestPoint(const double p[3], double out[3], int* out_tri = nullptr) const {
    double best_d2  = std::numeric_limits<double>::infinity();
    int    best_tri = 0;
    out[0] = out[1] = out[2] = 0.0;
    if (nodes.empty()) {
      if (out_tri) { *out_tri = -1; }
      return best_d2;
    }
    auto lex_less = [](const double a[3], const double b[3]) {
      for (int k = 0; k < 3; k++) {
        if (std::abs(a[k] - b[k]) > 1e-12) { return a[k] < b[k]; }
      }
      return false;
    };
    int stack[64];
    int sp      = 0;
    stack[sp++] = 0;
    while (sp > 0) {
      const Node& nd  = nodes[stack[--sp]];
      double      eps = std::isfinite(best_d2) ? 1e-12 * best_d2 + 1e-24 : 0.0;
      if (BoxDist2(p, nd.bmin, nd.bmax) > best_d2 + eps) { continue; }
      if (nd.count > 0) {
        for (int i = nd.start; i < nd.start + nd.count; i++) {
          int        ti  = order[i];
          const int* tri = tris + 3 * ti;
          double     q[3];
          ClosestPointOnTriangle(p, verts + 3 * tri[0], verts + 3 * tri[1], verts + 3 * tri[2], q);
          double dx = p[0] - q[0], dy = p[1] - q[1], dz = p[2] - q[2];
          double d2 = dx * dx + dy * dy + dz * dz;
          eps       = std::isfinite(best_d2) ? 1e-12 * best_d2 + 1e-24 : 0.0;
          if (d2 < best_d2 - eps) {
            best_d2  = d2;
            best_tri = ti;
            mjuu_copyvec(out, q, 3);
          } else if (d2 <= best_d2 + eps) {
            if (lex_less(q, out) || (!lex_less(out, q) && ti < best_tri)) {
              best_tri = ti;
              mjuu_copyvec(out, q, 3);
            }
            if (d2 < best_d2) { best_d2 = d2; }
          }
        }
      } else {
        double dl = BoxDist2(p, nodes[nd.left].bmin, nodes[nd.left].bmax);
        double dr = BoxDist2(p, nodes[nd.right].bmin, nodes[nd.right].bmax);
        if (dl < dr) {
          if (dr <= best_d2 + eps && sp < 64) { stack[sp++] = nd.right; }
          if (dl <= best_d2 + eps && sp < 64) { stack[sp++] = nd.left; }
        } else {
          if (dl <= best_d2 + eps && sp < 64) { stack[sp++] = nd.left; }
          if (dr <= best_d2 + eps && sp < 64) { stack[sp++] = nd.right; }
        }
      }
    }
    if (out_tri) { *out_tri = best_tri; }
    return std::sqrt(best_d2);
  }
};


// number of boundary nodes on an (nx, ny, nz) box surface grid; -1 on overflow/invalid
static int BoxSurfaceNodeCount(int nx, int ny, int nz) {
  if (nx < 2 || ny < 2 || nz < 2) { return -1; }
  int64_t ex = nx - 1;
  int64_t ey = ny - 1;
  int64_t ez = nz - 1;
  int64_t nq = 2 * (ex * ey + ey * ez + ex * ez);
  int64_t nn = nq + 2;
  if (nn > INT_MAX) { return -1; }
  return static_cast<int>(nn);
}


// canonical 6-face outward-oriented quads and grid-to-cage map for an (nx, ny, nz) box surface
static void BuildBoxSurfaceQuads(int                              nx,
                                 int                              ny,
                                 int                              nz,
                                 std::vector<int>&                grid_to_cage,
                                 std::vector<std::array<int, 4>>& quads) {
  grid_to_cage.assign(static_cast<size_t>(nx) * ny * nz, -1);
  int nc = 0;
  for (int gi = 0; gi < nx; gi++) {
    for (int gj = 0; gj < ny; gj++) {
      for (int gk = 0; gk < nz; gk++) {
        if (gi == 0 || gi == nx - 1 || gj == 0 || gj == ny - 1 || gk == 0 || gk == nz - 1) {
          grid_to_cage[(gi * ny + gj) * nz + gk] = nc++;
        }
      }
    }
  }
  auto cid = [&](int i, int j, int k) { return grid_to_cage[(i * ny + j) * nz + k]; };
  quads.clear();
  quads.reserve(
      static_cast<size_t>(2 * ((nx - 1) * (ny - 1) + (ny - 1) * (nz - 1) + (nx - 1) * (nz - 1))));
  // x = 0 (-x outward) and x = nx - 1 (+x outward)
  for (int j = 0; j < ny - 1; j++) {
    for (int k = 0; k < nz - 1; k++) {
      quads.push_back({cid(0, j, k), cid(0, j, k + 1), cid(0, j + 1, k + 1), cid(0, j + 1, k)});
      quads.push_back({cid(nx - 1, j, k),
                       cid(nx - 1, j + 1, k),
                       cid(nx - 1, j + 1, k + 1),
                       cid(nx - 1, j, k + 1)});
    }
  }
  // y = 0 (-y outward) and y = ny - 1 (+y outward)
  for (int i = 0; i < nx - 1; i++) {
    for (int k = 0; k < nz - 1; k++) {
      quads.push_back({cid(i, 0, k), cid(i + 1, 0, k), cid(i + 1, 0, k + 1), cid(i, 0, k + 1)});
      quads.push_back({cid(i, ny - 1, k),
                       cid(i, ny - 1, k + 1),
                       cid(i + 1, ny - 1, k + 1),
                       cid(i + 1, ny - 1, k)});
    }
  }
  // z = 0 (-z outward) and z = nz - 1 (+z outward)
  for (int i = 0; i < nx - 1; i++) {
    for (int j = 0; j < ny - 1; j++) {
      quads.push_back({cid(i, j, 0), cid(i, j + 1, 0), cid(i + 1, j + 1, 0), cid(i + 1, j, 0)});
      quads.push_back({cid(i, j, nz - 1),
                       cid(i + 1, j, nz - 1),
                       cid(i + 1, j + 1, nz - 1),
                       cid(i, j + 1, nz - 1)});
    }
  }
}


// extract boundary surface triangles from dim=2 triangles or dim=3 tetrahedra
static void ExtractBoundaryTriangles(int                     dim,
                                     const std::vector<int>& elem,
                                     std::vector<int>&       tris) {
  tris.clear();
  if (dim == 2) {
    tris = elem;
    return;
  }
  if (dim != 3) { return; }
  struct TriKey {
    int  a, b, c;
    bool operator==(const TriKey& o) const { return a == o.a && b == o.b && c == o.c; }
  };
  struct TriKeyHash {
    size_t operator()(const TriKey& k) const {
      size_t h  = static_cast<size_t>(k.a) * 73856093u;
      h        ^= static_cast<size_t>(k.b) * 19349663u;
      h        ^= static_cast<size_t>(k.c) * 83492791u;
      return h;
    }
  };
  static constexpr int kTetFaces[4][3] = {
      {0, 2, 1},
      {0, 1, 3},
      {1, 2, 3},
      {2, 0, 3}
  };
  std::unordered_map<TriKey, std::pair<int, std::array<int, 3>>, TriKeyHash> counts;
  int ntet = static_cast<int>(elem.size()) / 4;
  for (int t = 0; t < ntet; t++) {
    const int* v = elem.data() + 4 * t;
    for (int f = 0; f < 4; f++) {
      int a = v[kTetFaces[f][0]], b = v[kTetFaces[f][1]], c = v[kTetFaces[f][2]];
      int s[3] = {a, b, c};
      std::sort(s, s + 3);
      TriKey key{s[0], s[1], s[2]};
      auto   it = counts.find(key);
      if (it == counts.end()) {
        counts.emplace(key, std::make_pair(1, std::array<int, 3>{a, b, c}));
      } else {
        it->second.first++;
      }
    }
  }
  for (const auto& kv : counts) {
    if (kv.second.first == 1) {
      tris.push_back(kv.second.second[0]);
      tris.push_back(kv.second.second[1]);
      tris.push_back(kv.second.second[2]);
    }
  }
}


// shrink-wrap box surface cage onto input mesh boundary via closest-point + tangential Laplacian
static void ShrinkWrapCage(int                              nx,
                           int                              ny,
                           int                              nz,
                           const double                     minmax[6],
                           const std::vector<double>&       surf_verts,
                           const std::vector<int>&          surf_tris,
                           std::vector<double>&             cage_pos,
                           std::vector<std::array<int, 4>>& cage_quads,
                           std::vector<int>&                grid_to_cage) {
  int nc = BoxSurfaceNodeCount(nx, ny, nz);
  if (nc <= 0) {
    cage_pos.clear();
    cage_quads.clear();
    grid_to_cage.clear();
    return;
  }
  BuildBoxSurfaceQuads(nx, ny, nz, grid_to_cage, cage_quads);
  cage_pos.assign(3 * nc, 0.0);
  for (int gi = 0; gi < nx; gi++) {
    for (int gj = 0; gj < ny; gj++) {
      for (int gk = 0; gk < nz; gk++) {
        int c = grid_to_cage[(gi * ny + gj) * nz + gk];
        if (c < 0) { continue; }
        double s            = static_cast<double>(gi) / (nx - 1);
        double t            = static_cast<double>(gj) / (ny - 1);
        double u            = static_cast<double>(gk) / (nz - 1);
        cage_pos[3 * c + 0] = minmax[0] + s * (minmax[3] - minmax[0]);
        cage_pos[3 * c + 1] = minmax[1] + t * (minmax[4] - minmax[1]);
        cage_pos[3 * c + 2] = minmax[2] + u * (minmax[5] - minmax[2]);
      }
    }
  }

  int ntri = static_cast<int>(surf_tris.size()) / 3;
  if (ntri <= 0) { return; }

  double dx = minmax[3] - minmax[0], dy = minmax[4] - minmax[1], dz = minmax[5] - minmax[2];
  double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (diag <= mjMINVAL) { return; }

  ShellTriBVH bvh;
  bvh.Build(surf_verts.data(), surf_tris.data(), ntri);

  // if all box-surface nodes already lie on the input surface (e.g. box/grid), preserve exact box
  double max_init_dist = 0.0;
  for (int c = 0; c < nc; c++) {
    double q[3];
    max_init_dist = std::max(max_init_dist, bvh.ClosestPoint(cage_pos.data() + 3 * c, q));
  }
  if (max_init_dist <= 1e-9 * diag) { return; }

  // build 1-ring adjacency from box quads
  std::vector<std::vector<int>> nbrs(nc);
  for (const auto& q : cage_quads) {
    for (int k = 0; k < 4; k++) {
      int a = q[k], b = q[(k + 1) & 3];
      if (std::find(nbrs[a].begin(), nbrs[a].end(), b) == nbrs[a].end()) { nbrs[a].push_back(b); }
      if (std::find(nbrs[b].begin(), nbrs[b].end(), a) == nbrs[b].end()) { nbrs[b].push_back(a); }
    }
  }

  std::vector<double> normals(3 * nc, 0.0);
  std::vector<double> next_pos(3 * nc, 0.0);
  auto                neighbor_delta = [&](int c, const double* pc, double d[3]) {
    double avg[3] = {0.0, 0.0, 0.0};
    for (int nb : nbrs[c]) {
      avg[0] += cage_pos[3 * nb + 0];
      avg[1] += cage_pos[3 * nb + 1];
      avg[2] += cage_pos[3 * nb + 2];
    }
    double inv = nbrs[c].empty() ? 0.0 : 1.0 / static_cast<double>(nbrs[c].size());
    d[0]       = avg[0] * inv - pc[0];
    d[1]       = avg[1] * inv - pc[1];
    d[2]       = avg[2] * inv - pc[2];
  };
  constexpr int kNumIters = 20;
  for (int iter = 0; iter < kNumIters; iter++) {
    // closest-point projection onto surface
    for (int c = 0; c < nc; c++) {
      double q[3];
      bvh.ClosestPoint(cage_pos.data() + 3 * c, q);
      mjuu_copyvec(cage_pos.data() + 3 * c, q, 3);
    }
    if (iter >= kNumIters - 2) { continue; }

    // area-weighted vertex normals from current cage quads
    std::fill(normals.begin(), normals.end(), 0.0);
    for (const auto& q : cage_quads) {
      const double* p0    = cage_pos.data() + 3 * q[0];
      const double* p1    = cage_pos.data() + 3 * q[1];
      const double* p2    = cage_pos.data() + 3 * q[2];
      const double* p3    = cage_pos.data() + 3 * q[3];
      double        e1[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
      double        e2[3] = {p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]};
      double        fn[3];
      mjuu_crossvec(fn, e1, e2);
      for (int k = 0; k < 4; k++) {
        normals[3 * q[k] + 0] += fn[0];
        normals[3 * q[k] + 1] += fn[1];
        normals[3 * q[k] + 2] += fn[2];
      }
    }

    // tangential Laplacian smoothing
    for (int c = 0; c < nc; c++) {
      double*       nrm  = normals.data() + 3 * c;
      double        nlen = std::sqrt(mjuu_dot3(nrm, nrm));
      const double* pc   = cage_pos.data() + 3 * c;
      double        d[3];
      neighbor_delta(c, pc, d);
      if (nlen > 1e-12) {
        double nh[3]  = {nrm[0] / nlen, nrm[1] / nlen, nrm[2] / nlen};
        double dn     = mjuu_dot3(d, nh);
        d[0]         -= dn * nh[0];
        d[1]         -= dn * nh[1];
        d[2]         -= dn * nh[2];
      }
      next_pos[3 * c + 0] = pc[0] + 0.25 * d[0];
      next_pos[3 * c + 1] = pc[1] + 0.25 * d[1];
      next_pos[3 * c + 2] = pc[2] + 0.25 * d[2];
    }
    cage_pos.swap(next_pos);
  }

  // separate any collapsed or nearly-collapsed cage edges created by closest-point snapping
  double min_edge  = 1e-2 * diag / std::max({nx, ny, nz});
  double min_edge2 = min_edge * min_edge;
  for (int pass = 0; pass < 10; pass++) {
    bool any_short = false;
    std::copy(cage_pos.begin(), cage_pos.end(), next_pos.begin());
    for (int c = 0; c < nc; c++) {
      const double* pc         = cage_pos.data() + 3 * c;
      bool          short_edge = false;
      for (int nb : nbrs[c]) {
        const double* pn = cage_pos.data() + 3 * nb;
        double        d2 = (pn[0] - pc[0]) * (pn[0] - pc[0]) +
                           (pn[1] - pc[1]) * (pn[1] - pc[1]) +
                           (pn[2] - pc[2]) * (pn[2] - pc[2]);
        if (d2 < min_edge2) {
          short_edge = true;
          break;
        }
      }
      if (!short_edge) { continue; }
      any_short = true;
      double d[3];
      neighbor_delta(c, pc, d);
      next_pos[3 * c + 0] = pc[0] + 0.25 * d[0];
      next_pos[3 * c + 1] = pc[1] + 0.25 * d[1];
      next_pos[3 * c + 2] = pc[2] + 0.25 * d[2];
    }
    if (!any_short) { break; }
    cage_pos.swap(next_pos);
  }
}


// make flexcomp object
bool mjCFlexcomp::Make(mjsBody* body, char* error, int error_sz, const mjVFS* vfs) {
  // a mesh asset can only be used by mesh and gmsh flexcomps
  if (!mesh.empty() && type != mjFCOMPTYPE_MESH && type != mjFCOMPTYPE_GMSH) {
    return comperr(error, "mesh asset can only be used with flexcomp type mesh or gmsh", error_sz);
  }

  mjCModel*    model    = static_cast<mjCBody*>(body->element)->model;
  mjsCompiler* compiler = static_cast<mjCBody*>(body->element)->compiler;
  mjsFlex*     dflex    = def.spec.flex;
  bool         direct =
      (type == mjFCOMPTYPE_DIRECT || type == mjFCOMPTYPE_MESH || type == mjFCOMPTYPE_GMSH);

  // check parent body name
  if (mjs_getName(body->element)->empty()) {
    return comperr(error, "Parent body must have name", error_sz);
  }

  // check dim
  if (dflex->dim < 0 || dflex->dim > 3) {
    return comperr(error, "Invalid dim, must be between 0 and 3", error_sz);
  }

  // dim=0 particle cloud checks
  if (dflex->dim == 0) {
    if (dflex->radius <= 0) {
      return comperr(error, "dim=0 flex requires positive radius", error_sz);
    }
    if (doftype == mjFCOMPDOF_TRILINEAR || doftype == mjFCOMPDOF_QUADRATIC) {
      return comperr(error, "dim=0 flex does not support interpolated dof", error_sz);
    }
    if (equality != 0) {
      return comperr(error, "dim=0 flex does not support edge equality", error_sz);
    }
    if (!has_inertiabox) { inertiabox = dflex->radius; }
  }

  // shell cages are piecewise-linear triangulated surfaces; disallow quadratic order and strain
  // equalities with elastic2d
  if (doftype == mjFCOMPDOF_QUADRATIC && dflex->elastic2d) {
    return comperr(error,
                   "dof='quadratic' is not supported with elastic2d; use dof='trilinear' with a "
                   "finer cellcount",
                   error_sz);
  }
  if (equality == 3 && IsInterpolated(doftype) && dflex->elastic2d) {
    return comperr(error,
                   "equality='strain' is not supported for interpolated shells (elastic2d != "
                   "'none'); use elastic2d='both' instead",
                   error_sz);
  }

  // check counts
  for (int i = 0; i < 3; i++) {
    if (count[i] < 1 || ((doftype == mjFCOMPDOF_RADIAL && count[i] < 2) && dflex->dim == 3)) {
      return comperr(error, "Count too small", error_sz);
    }
  }
  if (mjuu_gridSize(count) < 0) {
    return comperr(error,
                   "Count too large, the number of grid points must fit in an int",
                   error_sz);
  }

  // check spacing
  double minspace = 2 * dflex->radius + dflex->margin;
  if (!direct) {
    if (spacing[0] < minspace || spacing[1] < minspace || spacing[2] < minspace) {
      return comperr(error, "Spacing must be larger than geometry size", error_sz);
    }
  }

  // check scale
  if (scale[0] < mjMINVAL || scale[1] < mjMINVAL || scale[2] < mjMINVAL) {
    return comperr(error, "Scale must be larger than mjMINVAL", error_sz);
  }

  // check mass and inertia
  if (mass < mjMINVAL || inertiabox < mjMINVAL) {
    return comperr(error, "Mass and inertiabox must be larger than mjMINVAL", error_sz);
  }

  // check edge equality: 0=none, 1=edge, 3=strain (2=vert was removed)
  if (equality != 0 && equality != 1 && equality != 3) {
    return comperr(error,
                   "Invalid edge equality, must be 0 (none), 1 (edge) or 3 (strain)",
                   error_sz);
  }

  // compute orientation
  const char* alterr = mjs_resolveOrientation(quat, compiler->degree, compiler->eulerseq, &alt);
  if (alterr) { return comperr(error, alterr, error_sz); }

  // accumulate enclosing frame chain if present
  for (const mjCFrame* f = frame ? static_cast<const mjCFrame*>(frame->element) : nullptr; f;
       f                 = f->frame) {
    double framequat[4];
    mjuu_copyvec(framequat, f->spec.quat, 4);
    const char* ferr =
        mjs_resolveOrientation(framequat, compiler->degree, compiler->eulerseq, &f->spec.alt);
    if (ferr) { return comperr(error, ferr, error_sz); }
    mjuu_normvec(framequat, 4);
    mjuu_frameaccumChild(f->spec.pos, framequat, pos, quat);
  }

  // type-specific constructor: populate point and element, possibly set dim
  bool res;
  switch (type) {
    case mjFCOMPTYPE_GRID:
    case mjFCOMPTYPE_CIRCLE:
      res = MakeGrid(error, error_sz);
      break;

    case mjFCOMPTYPE_BOX:
    case mjFCOMPTYPE_CYLINDER:
    case mjFCOMPTYPE_ELLIPSOID:
      res = MakeBox(error, error_sz, dflex->dim);
      break;

    case mjFCOMPTYPE_SQUARE:
    case mjFCOMPTYPE_DISC:
      res = MakeSquare(error, error_sz);
      break;

    case mjFCOMPTYPE_MESH:
      res = MakeMesh(model, compiler, error, error_sz, vfs);
      break;

    case mjFCOMPTYPE_GMSH:
      res = MakeGMSH(model, compiler, error, error_sz, vfs);
      break;

    case mjFCOMPTYPE_DIRECT:
      if (dflex->dim == 0 && element.empty() && point.size() >= 3 && point.size() % 3 == 0) {
        int n = point.size() / 3;
        element.reserve(n);
        for (int i = 0; i < n; i++) { element.push_back(i); }
      } else if (dflex->dim == 1 && element.empty() && point.size() >= 6 && point.size() % 3 == 0) {
        int n = point.size() / 3;
        for (int i = 0; i < n - 1; i++) {
          element.push_back(i);
          element.push_back(i + 1);
        }
      }
      res = true;
      break;

    default:
      return comperr(error, "Unknown flexcomp type", error_sz);
  }
  if (!res) { return false; }

  // default flatskin shading for box, cylinder and 3D grid unless explicitly set
  if (!has_flatskin && (type == mjFCOMPTYPE_BOX ||
                        type == mjFCOMPTYPE_CYLINDER ||
                        (type == mjFCOMPTYPE_GRID && dflex->dim == 3))) {
    dflex->flatskin = true;
  }

  // check pin sizes
  if (pinrange.size() % 2) {
    return comperr(error, "Pin range number must be multiple of 2", error_sz);
  }
  if (dflex->dim <= 1 && !(pingrid.empty() && pingridrange.empty())) {
    return comperr(error,
                   dflex->dim == 0 ? "Pin grid(range) cannot be used with dim=0"
                                   : "Pin grid(range) cannot be used with dim=1",
                   error_sz);
  }
  if (dflex->dim >= 2) {
    if (pingrid.size() % dflex->dim) {
      return comperr(error, "Pin grid number must be multiple of dim", error_sz);
    }
    if (pingridrange.size() % (2 * dflex->dim)) {
      return comperr(error, "Pin grid range number of must be multiple of 2*dim", error_sz);
    }
  }
  if (type != mjFCOMPTYPE_GRID &&
      !(pingrid.empty() && pingridrange.empty()) &&
      !IsInterpolated(doftype)) {
    return comperr(error, "Pin grid(range) can only be used with grid or interpolated", error_sz);
  }

  // require element and point
  if (point.empty() || element.empty()) {
    return comperr(error, "Point and element required", error_sz);
  }

  // check point size
  if (point.size() % 3) { return comperr(error, "Point size must be a multiple of 3", error_sz); }

  // check element size
  if (element.size() % (dflex->dim + 1)) {
    return comperr(error, "Element size must be a multiple of dim+1", error_sz);
  }

  // get number of points
  int npnt = point.size() / 3;

  // check elem vertex ids
  for (int i = 0; i < (int)element.size(); i++) {
    if (element[i] < 0 || element[i] >= npnt) {
      char msg[100];
      snprintf(msg,
               sizeof(msg),
               "element %d has point id %d, number of points is %d",
               i,
               element[i],
               npnt);
      return comperr(error, msg, error_sz);
    }
  }

  // check per-vertex texcoord size before any vertex compaction
  if (!texcoord.empty() && elemtexcoord.empty() && (int)texcoord.size() != 2 * npnt) {
    return comperr(error, "two texture coordinates per vertex expected", error_sz);
  }

  // apply scaling for direct types
  if (direct && (scale[0] != 1 || scale[1] != 1 || scale[2] != 1)) {
    for (int i = 0; i < npnt; i++) {
      point[3 * i]     *= scale[0];
      point[3 * i + 1] *= scale[1];
      point[3 * i + 2] *= scale[2];
    }
  }

  // apply pose transform to points
  for (int i = 0; i < npnt; i++) {
    double newp[3], oldp[3] = {point[3 * i], point[3 * i + 1], point[3 * i + 2]};
    mjuu_trnVecPose(newp, pos, quat, oldp);
    point[3 * i]     = newp[0];
    point[3 * i + 1] = newp[1];
    point[3 * i + 2] = newp[2];
  }

  // compute bounding box of points
  double minmax[6] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
  for (int i = 0; i < npnt; i++) {
    for (int j = 0; j < 3; j++) {
      minmax[j + 0] = std::min(minmax[j + 0], point[3 * i + j]);
      minmax[j + 3] = std::max(minmax[j + 3], point[3 * i + j]);
    }
  }

  // construct pinned array
  int nnode          = 0;
  int count_check[3] = {count[0], count[1], count[2]};
  if (IsInterpolated(doftype)) {
    int order = doftype == mjFCOMPDOF_TRILINEAR ? 1 : 2;
    // cellcount applies to all types (see the nodal mesh below), else single cell
    int cx = 1, cy = 1, cz = 1;
    if (cellcount[0] >= 0 || cellcount[1] >= 0 || cellcount[2] >= 0) {
      cx = cellcount[0];
      cy = cellcount[1];
      cz = cellcount[2];
    }
    if (cx == 0 || cy == 0 || cz == 0) {
      return comperr(error, "cellcount must be positive", error_sz);
    }

    // nodes are indexed with ints
    int ncell[3] = {cx, cy, cz};
    for (int k = 0; k < 3; k++) {
      bool valid     = ncell[k] > 0 && ncell[k] <= (INT_MAX - 1) / order;
      count_check[k] = valid ? ncell[k] * order + 1 : -1;
    }
    nnode = mjuu_gridSize(count_check);
    if (nnode < 0) {
      return comperr(error,
                     "cellcount is negative or too large, the number of nodes must fit in an int",
                     error_sz);
    }
  }
  int npin = nnode ? nnode : npnt;
  pinned   = std::vector<bool>(std::max(npnt, nnode), rigid);

  // handle pins if user did not specify rigid
  if (!rigid) {
    // process pinid
    for (int i = 0; i < (int)pinid.size(); i++) {
      // check range
      if (pinid[i] < 0 || pinid[i] >= npin) {
        return comperr(error, "pinid out of range", error_sz);
      }

      // set
      pinned[pinid[i]] = true;
    }

    // process pinrange
    for (int i = 0; i < (int)pinrange.size(); i += 2) {
      // check range
      if (pinrange[i] < 0 ||
          pinrange[i] >= npin ||
          pinrange[i + 1] < 0 ||
          pinrange[i + 1] >= npin) {
        return comperr(error, "pinrange out of range", error_sz);
      }

      // set
      for (int k = pinrange[i]; k <= pinrange[i + 1]; k++) { pinned[k] = true; }
    }

    // process pingrid
    if (dflex->dim >= 2) {
      for (int i = 0; i < (int)pingrid.size(); i += dflex->dim) {
        // check range
        for (int k = 0; k < dflex->dim; k++) {
          if (pingrid[i + k] < 0 || pingrid[i + k] >= count_check[k]) {
            return comperr(error, "pingrid out of range", error_sz);
          }
        }

        // set
        if (dflex->dim == 2) {
          pinned[GridID(pingrid[i], pingrid[i + 1])] = true;
        } else if (dflex->dim == 3) {
          pinned[GridID(pingrid[i], pingrid[i + 1], pingrid[i + 2])] = true;
        }
      }

      // process pingridrange
      for (int i = 0; i < (int)pingridrange.size(); i += 2 * dflex->dim) {
        // check range
        for (int k = 0; k < 2 * dflex->dim; k++) {
          if (pingridrange[i + k] < 0 || pingridrange[i + k] >= count_check[k % dflex->dim]) {
            return comperr(error, "pingridrange out of range", error_sz);
          }
        }

        // set
        if (dflex->dim == 2) {
          for (int ix = pingridrange[i]; ix <= pingridrange[i + 2]; ix++) {
            for (int iy = pingridrange[i + 1]; iy <= pingridrange[i + 3]; iy++) {
              pinned[GridID(ix, iy)] = true;
            }
          }
        } else if (dflex->dim == 3) {
          for (int ix = pingridrange[i]; ix <= pingridrange[i + 3]; ix++) {
            for (int iy = pingridrange[i + 1]; iy <= pingridrange[i + 4]; iy++) {
              for (int iz = pingridrange[i + 2]; iz <= pingridrange[i + 5]; iz++) {
                pinned[GridID(ix, iy, iz)] = true;
              }
            }
          }
        }
      }
    }

    // center of radial body is always pinned
    if (doftype == mjFCOMPDOF_RADIAL) { pinned[0] = true; }

    // check if all or none are pinned
    bool allpin = true, nopin = true;
    for (int i = 0; i < npin; i++) {
      if (pinned[i]) {
        nopin = false;
      } else {
        allpin = false;
      }
    }

    // adjust rigid and centered
    if (allpin) {
      rigid = true;
    } else if (nopin) {
      centered = true;
    }
  }

  // remove unreferenced for direct, mesh, gmsh
  if (direct) {
    // find used
    used = std::vector<bool>(npnt, false);
    for (int i = 0; i < (int)element.size(); i++) { used[element[i]] = true; }

    // construct reindex
    bool             hasunused = false;
    std::vector<int> reindex(npnt, 0);
    for (int i = 0; i < npnt; i++) {
      if (!used[i]) {
        hasunused = true;
        for (int k = i + 1; k < npnt; k++) { reindex[k]--; }
      }
    }

    // reindex elements if unused present
    if (hasunused) {
      for (int i = 0; i < (int)element.size(); i++) { element[i] += reindex[element[i]]; }

      // compact point, texcoord, pinned arrays
      int new_npnt = 0;
      for (int i = 0; i < npnt; i++) {
        if (used[i]) {
          point[3 * new_npnt + 0] = point[3 * i + 0];
          point[3 * new_npnt + 1] = point[3 * i + 1];
          point[3 * new_npnt + 2] = point[3 * i + 2];

          if (!texcoord.empty() && elemtexcoord.empty()) {
            texcoord[2 * new_npnt + 0] = texcoord[2 * i + 0];
            texcoord[2 * new_npnt + 1] = texcoord[2 * i + 1];
          }

          if (!nnode) { pinned[new_npnt] = pinned[i]; }
          new_npnt++;
        }
      }

      // resize arrays
      point.resize(3 * new_npnt);
      if (!texcoord.empty() && elemtexcoord.empty()) { texcoord.resize(2 * new_npnt); }
      if (!nnode) { pinned.resize(new_npnt); }
      used.assign(new_npnt, true);

      // update count
      npnt = new_npnt;
    }
  }

  // nothing to remove for auto-generated types
  else {
    used = std::vector<bool>(npnt, true);
  }

  // create flex, copy parameters
  mjCFlex* flex = model->AddFlex();
  mjsFlex* pf   = &flex->spec;
  int      id   = flex->id;

  *flex = def.Flex();
  flex->PointToLocal();

  // a single yield strain is also the bending yield strain of non-interpolated 1D rods and 2D
  // shells (including interpolated shells)
  bool interp = IsInterpolated(doftype);
  if (yield_single && !pf->elastic2d && (interp || (pf->dim != 1 && pf->dim != 2))) {
    pf->stressyield[1] = 0;
  }

  flex->model     = model;
  flex->id        = id;
  flex->classname = def.name.empty() ? "main" : def.name;
  mjs_setName(pf->element, name.c_str());
  mjs_setInt(pf->elem, element.data(), element.size());
  mjs_setFloat(pf->texcoord, texcoord.data(), texcoord.size());
  mjs_setInt(pf->elemtexcoord, elemtexcoord.data(), elemtexcoord.size());
  if (!centered) { mjs_setDouble(pf->vert, point.data(), point.size()); }

  // rigid: set parent name, nothing else to do
  if (rigid) {
    mjs_appendString(pf->vertbody, mjs_getName(body->element)->c_str());
    return true;
  }

  // compute body mass and inertia matching specs
  double bodymass    = mass / npnt;
  double bodyinertia = bodymass * (2.0 * inertiabox * inertiabox) / 3.0;

  // overwrite plugin name
  if (plugin.active && plugin_instance_name.empty()) {
    plugin_instance_name                          = "flexcomp_" + name;
    static_cast<mjCPlugin*>(plugin.element)->name = plugin_instance_name;
  }

  // create bodies, construct flex vert and vertbody
  for (int i = 0; i < npnt; i++) {
    // not used: skip
    if (!used[i]) { continue; }

    // pinned or trilinear or quadratic: parent body
    if (IsInterpolated(doftype) || pinned[i]) {
      mjs_appendString(pf->vertbody, mjs_getName(body->element)->c_str());

      // add plugin
      if (plugin.active) { AttachPlugin(body, plugin, plugin_instance_name); }
    }

    // not pinned and not interpolated: new body
    else {
      // add new body at vertex coordinates
      mjsBody* pb = mjs_addBody(body, nullptr);

      // set frame and inertial
      pb->pos[0] = point[3 * i];
      pb->pos[1] = point[3 * i + 1];
      pb->pos[2] = point[3 * i + 2];
      mjuu_zerovec(pb->ipos, 3);
      pb->mass             = bodymass;
      pb->inertia[0]       = bodyinertia;
      pb->inertia[1]       = bodyinertia;
      pb->inertia[2]       = bodyinertia;
      pb->explicitinertial = true;

      // add radial slider
      if (doftype == mjFCOMPDOF_RADIAL) {
        mjsJoint* jnt = mjs_addJoint(pb, nullptr);

        // set properties
        jnt->type = mjJNT_SLIDE;
        mjuu_setvec(jnt->pos, 0, 0, 0);
        mjuu_copyvec(jnt->axis, pb->pos, 3);
        mjuu_normvec(jnt->axis, 3);
      }

      // add three orthogonal sliders
      else if (doftype == mjFCOMPDOF_FULL) {
        AddSlideJoints(pb, 3);
      }

      // add two orthogonal sliders (x and y only)
      else if (doftype == mjFCOMPDOF_2D) {
        AddSlideJoints(pb, 2);
      }

      // construct body name, add to vertbody
      char txt[100];
      mju::sprintf_arr(txt, "%s_%d", name.c_str(), i);
      mjs_setName(pb->element, txt);
      mjs_appendString(pf->vertbody, mjs_getName(pb->element)->c_str());

      // clear flex vertex coordinates if allocated
      if (!centered) {
        point[3 * i]     = 0;
        point[3 * i + 1] = 0;
        point[3 * i + 2] = 0;
      }

      // add plugin
      if (plugin.active) { AttachPlugin(pb, plugin, plugin_instance_name); }
    }
  }

  // add per-edge twist hinge bodies and joints for 1D elastic open rods
  if (pf->dim == 1 &&
      !rigid &&
      pf->young > 0 &&
      pf->section == mjFLEXSECTION_BOX &&
      doftype != mjFCOMPDOF_FULL) {
    return comperr(
        error,
        "1D flexcomp elasticity with box section requires dof='full' so per-edge twist joints can "
        "be created",
        error_sz);
  }
  if (pf->dim == 1 && !rigid && doftype == mjFCOMPDOF_FULL && pf->young > 0) {
    std::vector<int> chain_verts;
    if (ExtractOpenRodChainElem(npnt, element, chain_verts)) {
      int  nedge        = static_cast<int>(chain_verts.size()) - 1;
      bool root_clamped = (pinned[chain_verts[0]] && pinned[chain_verts[1]]);
      // a pinned last edge clamps the tail like the root (at least 3 edges, so that the free
      // first edge's joint can still be found from the second edge's, see mjCFlex::Compile)
      bool tail_clamped =
          nedge >= 3 && pinned[chain_verts[nedge - 1]] && pinned[chain_verts[nedge]];
      double polar = pf->section == mjFLEXSECTION_BOX ? (pf->sectionsize[0] * pf->sectionsize[0] +
                                                         pf->sectionsize[1] * pf->sectionsize[1]) /
                                                            3
                                                      : pf->radius * pf->radius / 2;
      double edgemass     = mass / nedge;
      double twistinertia = edgemass * polar > mjMINVAL ? edgemass * polar : bodymass;
      int    e_start      = root_clamped ? 1 : 0;
      int    e_end        = tail_clamped ? nedge - 1 : nedge;
      mjsBody* world      = mjs_findBody(&model->spec, "world");
      for (int e = e_start; e < e_end; e++) {
        mjsBody* pb = mjs_addBody(world, 0);
        mjuu_setvec(pb->pos, 0, 0, 0);
        mjuu_zerovec(pb->ipos, 3);
        pb->mass             = 1e-9;
        pb->inertia[0]       = mjMAX(1e-9, twistinertia);
        pb->inertia[1]       = mjMAX(1e-9, twistinertia);
        pb->inertia[2]       = mjMAX(1e-9, twistinertia);
        pb->explicitinertial = true;

        mjsJoint* jnt = mjs_addJoint(pb, 0);
        jnt->type     = mjJNT_HINGE;
        mjuu_setvec(jnt->pos, 0, 0, 0);
        mjuu_setvec(jnt->axis, 1, 0, 0);

        char txt[100];
        if (e < nedge - 1) {
          mju::sprintf_arr(txt, "%s_twist_%d", name.c_str(), e);
        } else {
          mju::sprintf_arr(txt, "%s_twist", name.c_str());
        }
        mjs_setName(pb->element, txt);
        mjs_setName(jnt->element, txt);
      }
    }
  }

  // create nodal mesh for trilinear/quadratic interpolation
  if (IsInterpolated(doftype)) {
    flex->spec.order = doftype == mjFCOMPDOF_TRILINEAR ? 1 : 2;

    if (cellcount[0] >= 0) {
      flex->spec.cellcount[0] = cellcount[0];
      flex->spec.cellcount[1] = cellcount[1];
      flex->spec.cellcount[2] = cellcount[2];
    }

    // total number of nodes with shared boundaries
    int nx = flex->spec.cellcount[0] * flex->spec.order + 1;
    int ny = flex->spec.cellcount[1] * flex->spec.order + 1;
    int nz = flex->spec.cellcount[2] * flex->spec.order + 1;

    if (dflex->elastic2d) {
      // shell mode: shrink-wrapped coarse surface cage (boundary nodes only, no interior nodes)
      std::vector<int>                surf_tris;
      std::vector<double>             cage_pos;
      std::vector<std::array<int, 4>> cage_quads;
      std::vector<int>                grid_to_cage;
      ExtractBoundaryTriangles(pf->dim, element, surf_tris);
      ShrinkWrapCage(nx, ny, nz, minmax, point, surf_tris, cage_pos, cage_quads, grid_to_cage);
      int nc = BoxSurfaceNodeCount(nx, ny, nz);

      // area-lumped mass weight per cage node from wrapped quads
      std::vector<double> node_area(nc, 0.0);
      for (const auto& q : cage_quads) {
        const double* p0    = cage_pos.data() + 3 * q[0];
        const double* p1    = cage_pos.data() + 3 * q[1];
        const double* p2    = cage_pos.data() + 3 * q[2];
        const double* p3    = cage_pos.data() + 3 * q[3];
        double        e1[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
        double        e2[3] = {p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]};
        double        cr[3];
        mjuu_crossvec(cr, e1, e2);
        double qa = 0.5 * std::sqrt(mjuu_dot3(cr, cr));
        for (int k = 0; k < 4; k++) { node_area[q[k]] += 0.25 * qa; }
      }

      // check if any boundary node is pinned -> force centered=false
      if (centered) {
        for (int gi = 0; gi < nx && centered; gi++) {
          for (int gj = 0; gj < ny && centered; gj++) {
            for (int gk = 0; gk < nz && centered; gk++) {
              int c = grid_to_cage[(gi * ny + gj) * nz + gk];
              if (c >= 0 && pinned[(gi * ny + gj) * nz + gk]) { centered = false; }
            }
          }
        }
      }

      std::vector<double>   node(3 * nc, 0.0);
      std::vector<mjsBody*> node_bodies;
      for (int gi = 0; gi < nx; gi++) {
        for (int gj = 0; gj < ny; gj++) {
          for (int gk = 0; gk < nz; gk++) {
            int gidx = (gi * ny + gj) * nz + gk;
            int c    = grid_to_cage[gidx];
            if (c < 0) { continue; }
            double px = cage_pos[3 * c + 0];
            double py = cage_pos[3 * c + 1];
            double pz = cage_pos[3 * c + 2];

            if (pinned[gidx]) {
              node[3 * c + 0] = px;
              node[3 * c + 1] = py;
              node[3 * c + 2] = pz;
              mjs_appendString(pf->nodebody, mjs_getName(body->element)->c_str());
              continue;
            }

            double npos[3]   = {px, py, pz};
            double node_mass = node_area[c] > mjMINVAL ? node_area[c] : 1.0;
            node_bodies.push_back(
                AddNodeBody(body, pf, name, gi, gj, gk, npos, node_mass, inertiabox));
          }
        }
      }

      NormalizeBodyMasses(node_bodies, mass);
      if (!centered) { mjs_setDouble(pf->node, node.data(), node.size()); }
    } else {
      // volume mode: 3D lattice with empty-cell pruning
      int ngrid = nx * ny * nz;
      try {
        MarkEmptyCells(flex, point.data(), minmax, nx, ny, nz);
      } catch (mjCError err) { return comperr(error, err.message, error_sz); }

      if (centered) {
        for (int i = 0; i < ngrid; i++) {
          if (pinned[i]) {
            centered = false;
            break;
          }
        }
      }

      std::vector<double>   node(3 * ngrid, 0);
      int                   idx = 0;
      std::vector<mjsBody*> node_bodies;

      for (int gi = 0; gi < nx; gi++) {
        for (int gj = 0; gj < ny; gj++) {
          for (int gk = 0; gk < nz; gk++) {
            double s  = (double)gi / (flex->spec.cellcount[0] * flex->spec.order);
            double t  = (double)gj / (flex->spec.cellcount[1] * flex->spec.order);
            double u  = (double)gk / (flex->spec.cellcount[2] * flex->spec.order);
            double px = minmax[0] + s * (minmax[3] - minmax[0]);
            double py = minmax[1] + t * (minmax[4] - minmax[1]);
            double pz = minmax[2] + u * (minmax[5] - minmax[2]);

            if (pinned[idx]) {
              node[3 * idx + 0] = px;
              node[3 * idx + 1] = py;
              node[3 * idx + 2] = pz;
              mjs_appendString(pf->nodebody, mjs_getName(body->element)->c_str());
              idx++;
              continue;
            }

            double npos[3] = {px, py, pz};
            double node_mass;
            try {
              node_mass = flex->NodeMassWeight(gi, gj, gk);
            } catch (mjCError err) { return comperr(error, err.message, error_sz); }
            node_bodies.push_back(
                AddNodeBody(body, pf, name, gi, gj, gk, npos, node_mass, inertiabox));

            idx++;
          }
        }
      }

      NormalizeBodyMasses(node_bodies, mass);

      if (!centered) { mjs_setDouble(pf->node, node.data(), node.size()); }
    }
  }

  if (!centered || IsInterpolated(doftype)) { mjs_setDouble(pf->vert, point.data(), point.size()); }

  // create equality constraints
  if (equality) {
    // equality 1=edge(mjEQ_FLEX), 3=strain(mjEQ_FLEXSTRAIN); 2 (vert) was removed
    if (equality == 1) {
      mjsEquality* pe = mjs_addEquality(&model->spec, &def.spec);
      mjs_setDefault(pe->element, &model->Default()->spec);
      pe->type   = mjEQ_FLEX;
      pe->active = true;
      mjs_setString(pe->name1, name.c_str());
    } else if (equality == 3) {
      // volume mode: create one strain constraint per non-empty 3D cell
      int cell_cx = flex->spec.cellcount[0];
      int cell_cy = flex->spec.cellcount[1];
      int cell_cz = flex->spec.cellcount[2];
      for (int ci = 0; ci < cell_cx; ci++) {
        for (int cj = 0; cj < cell_cy; cj++) {
          for (int ck = 0; ck < cell_cz; ck++) {
            // skip empty cells
            if (!flex->cell_empty.empty() &&
                flex->cell_empty[ci * cell_cy * cell_cz + cj * cell_cz + ck]) {
              continue;
            }
            mjsEquality* pe = mjs_addEquality(&model->spec, &def.spec);
            mjs_setDefault(pe->element, &model->Default()->spec);
            pe->type   = mjEQ_FLEXSTRAIN;
            pe->active = true;
            mjs_setString(pe->name1, name.c_str());
            pe->data[0] = ci;
            pe->data[1] = cj;
            pe->data[2] = ck;
          }
        }
      }
    }
  }

  return true;
}


// get point id from grid coordinates
int mjCFlexcomp::GridID(int ix, int iy) {
  if (IsInterpolated(doftype)) {
    int order = doftype == mjFCOMPDOF_TRILINEAR ? 1 : 2;
    int cy    = cellcount[0] >= 0 ? cellcount[1] : 1;
    return ix * (cy * order + 1) + iy;
  }
  return ix * count[1] + iy;
}
int mjCFlexcomp::GridID(int ix, int iy, int iz) {
  if (IsInterpolated(doftype)) {
    int order = doftype == mjFCOMPDOF_TRILINEAR ? 1 : 2;
    int cy    = cellcount[0] >= 0 ? cellcount[1] : 1;
    int cz    = cellcount[0] >= 0 ? cellcount[2] : 1;
    int ny    = cy * order + 1;
    int nz    = cz * order + 1;
    return ix * ny * nz + iy * nz + iz;
  }
  return ix * count[1] * count[2] + iy * count[2] + iz;
}


// append points, elements and texcoords of a procedural mesh spec; 1D meshes
// only have nodes, consecutive nodes are connected and closed loops wrap around
static void AppendMeshSpec(const mjsMesh&       mesh,
                           int                  dim,
                           bool                 closed,
                           std::vector<double>& point,
                           std::vector<int>&    element,
                           std::vector<float>&  texcoord) {
  point.insert(point.end(), mesh.usernode->begin(), mesh.usernode->end());
  texcoord.insert(texcoord.end(), mesh.usertexcoord->begin(), mesh.usertexcoord->end());
  if (dim == 1) {
    int n     = mesh.usernode->size() / 3;
    int nedge = closed ? n : n - 1;
    for (int i = 0; i < nedge; i++) {
      element.push_back(i);
      element.push_back((i + 1) % n);
    }
  } else {
    const std::vector<int>& elem = dim == 3 ? *mesh.usertet : *mesh.userface;
    element.insert(element.end(), elem.begin(), elem.end());
  }
}


// whether a grid or disc needs texture coordinates: to render a material, or as the material
// axes of a 2D membrane whose shear modulus is given (gen_texcoord: it may be given later)
static bool NeedTexcoord(const mjsFlex* flex, int dim, mjtDof doftype, bool gen_texcoord) {
  bool interp = IsInterpolated(doftype);
  bool axes   = dim == 2 && !interp && (gen_texcoord || (flex->shear > 0 && flex->elastic2d >= 2));
  return !flex->material->empty() || axes;
}


// make grid
bool mjCFlexcomp::MakeGrid(char* error, int error_sz) {
  int  dim     = def.Flex().spec.dim;
  bool needtex = texcoord.empty() && NeedTexcoord(def.spec.flex, dim, doftype, gen_texcoord);

  if (dim == 0) {
    if (type == mjFCOMPTYPE_CIRCLE) {
      mjCMesh mesh;
      mesh.MakeCircle(count, spacing);
      point.insert(point.end(), mesh.spec.usernode->begin(), mesh.spec.usernode->end());
    } else {
      for (int ix = 0; ix < count[0]; ix++) {
        for (int iy = 0; iy < count[1]; iy++) {
          for (int iz = 0; iz < count[2]; iz++) {
            point.push_back(spacing[0] * (ix - 0.5 * (count[0] - 1)));
            point.push_back(spacing[1] * (iy - 0.5 * (count[1] - 1)));
            point.push_back(spacing[2] * (iz - 0.5 * (count[2] - 1)));
          }
        }
      }
    }
    int n = static_cast<int>(point.size()) / 3;
    element.reserve(n);
    for (int i = 0; i < n; i++) { element.push_back(i); }
    if (element.empty()) { return comperr(error, "No elements were created in grid", error_sz); }
    return true;
  }

  bool    circle = dim == 1 && type == mjFCOMPTYPE_CIRCLE;
  mjCMesh mesh;
  if (circle) {
    mesh.MakeCircle(count, spacing);
  } else {
    mesh.MakeGrid(count, spacing, dim, needtex);
  }
  AppendMeshSpec(mesh.spec, dim, circle, point, element, texcoord);

  // check elements
  if (element.empty()) { return comperr(error, "No elements were created in grid", error_sz); }

  return true;
}


// make 2d square or disc
bool mjCFlexcomp::MakeSquare(char* error, int error_sz) {
  if (has_dim && def.spec.flex->dim == 0) {
    for (int ix = 0; ix < count[0]; ix++) {
      double nx = count[0] > 1 ? 2.0 * ix / (count[0] - 1) - 1.0 : 0.0;
      for (int iy = 0; iy < count[1]; iy++) {
        double ny = count[1] > 1 ? 2.0 * iy / (count[1] - 1) - 1.0 : 0.0;
        if (type == mjFCOMPTYPE_DISC && nx * nx + ny * ny > 1.0 + 1e-12) { continue; }
        point.push_back(spacing[0] * (ix - 0.5 * (count[0] - 1)));
        point.push_back(spacing[1] * (iy - 0.5 * (count[1] - 1)));
        point.push_back(0);
      }
    }
    int n = static_cast<int>(point.size()) / 3;
    element.reserve(n);
    for (int i = 0; i < n; i++) { element.push_back(i); }
    if (element.empty()) { return comperr(error, "No elements were created in grid", error_sz); }
    return true;
  }

  // set 2D
  def.spec.flex->dim = 2;
  bool needtex       = texcoord.empty() && NeedTexcoord(def.spec.flex, 2, doftype, gen_texcoord);

  mjCMesh mesh;
  if (type == mjFCOMPTYPE_DISC) {
    mesh.MakeDisc(count, spacing, needtex);
  } else {
    mesh.MakeGrid(count, spacing, 2, needtex);
  }
  AppendMeshSpec(mesh.spec, 2, /*closed=*/false, point, element, texcoord);

  // check elements
  if (element.empty()) { return comperr(error, "No elements were created in grid", error_sz); }

  return true;
}


// make 2d or 3d box, ellipsoid or cylinder
bool mjCFlexcomp::MakeBox(char* error, int error_sz, int dim, bool open) {
  if (dim == 0) {
    def.spec.flex->dim = 0;
    for (int ix = 0; ix < count[0]; ix++) {
      double nx = count[0] > 1 ? 2.0 * ix / (count[0] - 1) - 1.0 : 0.0;
      for (int iy = 0; iy < count[1]; iy++) {
        double ny = count[1] > 1 ? 2.0 * iy / (count[1] - 1) - 1.0 : 0.0;
        if (type == mjFCOMPTYPE_CYLINDER && nx * nx + ny * ny > 1.0 + 1e-12) { continue; }
        for (int iz = 0; iz < count[2]; iz++) {
          double nz = count[2] > 1 ? 2.0 * iz / (count[2] - 1) - 1.0 : 0.0;
          if (type == mjFCOMPTYPE_ELLIPSOID && nx * nx + ny * ny + nz * nz > 1.0 + 1e-12) {
            continue;
          }
          point.push_back(spacing[0] * (ix - 0.5 * (count[0] - 1)));
          point.push_back(spacing[1] * (iy - 0.5 * (count[1] - 1)));
          point.push_back(spacing[2] * (iz - 0.5 * (count[2] - 1)));
        }
      }
    }
    int n = static_cast<int>(point.size()) / 3;
    element.reserve(n);
    for (int i = 0; i < n; i++) { element.push_back(i); }
    if (element.empty()) { return comperr(error, "No elements were created in box", error_sz); }
    return true;
  }

  bool needtex = texcoord.empty() && !def.spec.flex->material->empty();

  // set dimension
  def.spec.flex->dim = dim;

  mjCMesh mesh;
  if (type == mjFCOMPTYPE_CYLINDER) {
    mesh.MakeCylinder(count, spacing, dim, needtex, open);
  } else if (type == mjFCOMPTYPE_ELLIPSOID) {
    mesh.MakeEllipsoid(count, spacing, dim, needtex, open);
  } else {
    mesh.MakeBox(count, spacing, dim, needtex, open);
  }
  AppendMeshSpec(mesh.spec, dim, /*closed=*/false, point, element, texcoord);

  // check elements
  if (element.empty()) { return comperr(error, "No elements were created in box", error_sz); }

  return true;
}


// map points of a compiled mesh from its inertial frame back to the asset frame, i.e. undo the
// translation to the center of mass and the rotation to the principal axes; the user
// transformations (scale, refpos, refquat) remain applied, as for geoms
static void ToAssetFrame(std::vector<double>& point, const double pos[3], const double quat[4]) {
  double neg[4] = {quat[0], -quat[1], -quat[2], -quat[3]};
  double mat[9];
  mjuu_quat2mat(mat, neg);
  for (size_t i = 0; i + 2 < point.size(); i += 3) {
    mjuu_mulvecmatT(&point[i], &point[i], mat);
    for (int j = 0; j < 3; j++) { point[i + j] += pos[j]; }
  }
}


// make mesh
bool mjCFlexcomp::MakeMesh(
    mjCModel* model, mjsCompiler* compiler, char* error, int error_sz, const mjVFS* vfs) {
  mjCMesh                  local_mesh;
  mjCMesh*                 cmesh = nullptr;
  std::unique_ptr<mjCMesh> unscaled;

  if (!mesh.empty()) {
    // use mesh asset
    cmesh = static_cast<mjCMesh*>(model->FindObject(mjOBJ_MESH, mesh));
    if (!cmesh) {
      snprintf(error, error_sz, "mesh '%s' not found", mesh.c_str());
      return false;
    }

    if (cmesh->instancemap_ != decltype(cmesh->instancemap_){1, 0, 0, 0, 1, 0, 0, 0, 1}) {
      unscaled               = std::make_unique<mjCMesh>(*cmesh);
      unscaled->model        = cmesh->model;
      unscaled->compiler     = cmesh->compiler;
      unscaled->instancemap_ = {1, 0, 0, 0, 1, 0, 0, 0, 1};
      cmesh                  = unscaled.get();
    }

    try {
      cmesh->Compile(vfs);
    } catch (mjCError err) { return comperr(error, err.message, error_sz); }
  } else {
    // strip path
    if (!file.empty() && model->spec.strippath) { file = mjuu_stripLocalPath(file); }

    // file is required
    if (file.empty()) { return comperr(error, "File is required", error_sz); }

    // load resource
    std::string filename = mjuu_combinePaths(mjs_getString(compiler->meshdir), file);
    mjResource* resource = nullptr;

    if (type == mjFCOMPTYPE_GMSH) {
      mjs_setString(local_mesh.spec.content_type, "model/vnd.gmsh");
      local_mesh.CopyFromSpec();
    } else if (mjCMesh::IsMSH(filename)) {
      return comperr(error, "legacy MSH files are not supported in flexcomp", error_sz);
    }

    try {
      resource = mjCBase::LoadResource(mjs_getString(model->spec.modelfiledir), filename, vfs);
    } catch (mjCError err) {
      if (file_or_mesh) {
        std::string msg = "'" + file + "' is neither a mesh asset nor a file: " + err.message;
        return comperr(error, msg.c_str(), error_sz);
      }
      return comperr(error, err.message, error_sz);
    }

    // load mesh
    try {
      local_mesh.LoadFromResource(resource, true);
      mju_closeResource(resource);
    } catch (mjCError err) {
      mju_closeResource(resource);
      return comperr(error, err.message, error_sz);
    }
    cmesh = &local_mesh;
  }

  // 0D point cloud from mesh vertices/nodes
  if (has_dim && def.spec.flex->dim == 0) {
    if (!cmesh->Node().empty()) {
      point.assign(cmesh->Node().begin(), cmesh->Node().end());
    } else if (!cmesh->Vert().empty()) {
      point.assign(cmesh->Vert().begin(), cmesh->Vert().end());
    } else {
      return comperr(error, "Vertex data required", error_sz);
    }
    if (!mesh.empty()) { ToAssetFrame(point, cmesh->GetPosPtr(), cmesh->GetQuatPtr()); }
    int n = static_cast<int>(point.size()) / 3;
    if (cmesh->HasTexcoord() && static_cast<int>(cmesh->Texcoord().size()) == 2 * n) {
      texcoord = cmesh->Texcoord();
    }
    element.reserve(n);
    for (int i = 0; i < n; i++) { element.push_back(i); }
    return true;
  }

  // volumetric mesh (e.g. from GMSH)
  if (!cmesh->Tet().empty()) {
    if (has_dim && def.spec.flex->dim != 3) {
      return comperr(error,
                     type == mjFCOMPTYPE_GMSH
                         ? "flexcomp dim does not match GMSH mesh dimensionality"
                         : "flexcomp dim does not match mesh dimensionality",
                     error_sz);
    }
    def.spec.flex->dim = 3;

    if (cmesh->Node().empty()) {
      return comperr(error,
                     type == mjFCOMPTYPE_GMSH ? "GMSH mesh has no nodes" : "mesh has no nodes",
                     error_sz);
    }
    point.assign(cmesh->Node().begin(), cmesh->Node().end());
    if (!mesh.empty()) { ToAssetFrame(point, cmesh->GetPosPtr(), cmesh->GetQuatPtr()); }
    element.assign(cmesh->Tet().begin(), cmesh->Tet().end());

    // face texcoord indices refer to surface faces, not to tetrahedra: only keep
    // texcoords given per node
    if (cmesh->HasTexcoord() && cmesh->Texcoord().size() == 2 * (point.size() / 3)) {
      texcoord = cmesh->Texcoord();
    }
    return true;
  }

  if (type == mjFCOMPTYPE_GMSH) {
    if (has_dim && def.spec.flex->dim != 2) {
      return comperr(error, "flexcomp dim does not match GMSH mesh dimensionality", error_sz);
    }
    def.spec.flex->dim = 2;
  }

  // check dim
  if (def.spec.flex->dim < 1) {
    return comperr(error, "Flex dim must be at least 1 for mesh", error_sz);
  }

  // check sizes
  if (cmesh->Vert().empty() || cmesh->Face().empty()) {
    if (type == mjFCOMPTYPE_GMSH) {
      return comperr(error, "unsupported GMSH mesh dimensionality", error_sz);
    }
    return comperr(error, "Vertex and face data required", error_sz);
  }

  // copy vertices; faces index the vertices, which may have been deduplicated, not the nodes
  point.assign(cmesh->Vert().begin(), cmesh->Vert().end());
  if (!mesh.empty()) { ToAssetFrame(point, cmesh->GetPosPtr(), cmesh->GetQuatPtr()); }

  if (cmesh->HasTexcoord()) { texcoord = cmesh->Texcoord(); }

  // copy faces or create 3D mesh
  if (def.spec.flex->dim == 2) {
    element = cmesh->Face();
    if (cmesh->HasTexcoord()) { elemtexcoord = cmesh->FaceTexcoord(); }
  } else if (def.spec.flex->dim == 1) {
    // extract edge pairs from degenerate triangles (i1, i2, i2)
    const std::vector<int>& face = cmesh->Face();
    const std::vector<int>& ftc  = cmesh->FaceTexcoord();
    element.clear();
    element.reserve(face.size() * 2 / 3);
    if (cmesh->HasTexcoord() && !ftc.empty()) {
      elemtexcoord.clear();
      elemtexcoord.reserve(ftc.size() * 2 / 3);
    }
    for (size_t i = 0; i < face.size(); i += 3) {
      element.push_back(face[i]);
      element.push_back(face[i + 1]);
      if (cmesh->HasTexcoord() && i + 1 < ftc.size()) {
        elemtexcoord.push_back(ftc[i]);
        elemtexcoord.push_back(ftc[i + 1]);
      }
    }
  } else {
    if (!has_origin) {
      return comperr(error, "origin must be specified for mesh flexcomps if dim=3", error_sz);
    }
    point.insert(point.begin() + 0, origin[0]);
    point.insert(point.begin() + 1, origin[1]);
    point.insert(point.begin() + 2, origin[2]);
    const std::vector<int>& face = cmesh->Face();
    const std::vector<int>& ftc  = cmesh->FaceTexcoord();
    if (cmesh->HasTexcoord()) {
      texcoord.insert(texcoord.begin(), {0.0f, 0.0f});
      elemtexcoord.clear();
    }
    for (int i = 0; i < (int)face.size(); i += 3) {
      // only add tetrahedra with positive volume
      int    tet[3] = {face[i + 0] + 1, face[i + 1] + 1, face[i + 2] + 1};
      double edge1[3], edge2[3], edge3[3];
      for (int j = 0; j < 3; j++) {
        edge1[j] = point[3 * tet[0] + j] - origin[j];
        edge2[j] = point[3 * tet[1] + j] - origin[j];
        edge3[j] = point[3 * tet[2] + j] - origin[j];
      }
      double normal[3];
      mjuu_crossvec(normal, edge1, edge2);
      if (mjuu_dot3(normal, edge3) < mjMINVAL) { continue; }
      element.push_back(0);
      element.push_back(tet[0]);
      element.push_back(tet[1]);
      element.push_back(tet[2]);
      if (cmesh->HasTexcoord() && !ftc.empty()) {
        elemtexcoord.push_back(0);
        elemtexcoord.push_back(ftc[i + 0] + 1);
        elemtexcoord.push_back(ftc[i + 1] + 1);
        elemtexcoord.push_back(ftc[i + 2] + 1);
      }
    }
  }

  return true;
}


// load points and elements from GMSH file or mesh asset
bool mjCFlexcomp::MakeGMSH(
    mjCModel* model, mjsCompiler* compiler, char* error, int error_sz, const mjVFS* vfs) {
  type = mjFCOMPTYPE_GMSH;
  return MakeMesh(model, compiler, error, error_sz, vfs);
}


//-------------------------- nonlinear elasticity --------------------------------------------------

// simplex connectivity
constexpr int eledge[3][6][2] = {
    {{0, 1}, {-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}},
    {{1, 2}, {2, 0},   {0, 1},   {-1, -1}, {-1, -1}, {-1, -1}},
    {{0, 1}, {1, 2},   {2, 0},   {2, 3},   {0, 3},   {1, 3}  }
};

namespace {

struct Stencil2D {
  static constexpr int kNumEdges          = 3;
  static constexpr int kNumVerts          = 3;
  static constexpr int kNumFaces          = 2;
  static constexpr int edge[kNumEdges][2] = {
      {1, 2},
      {2, 0},
      {0, 1}
  };
  static constexpr int face[kNumVerts][2] = {
      {1, 2},
      {2, 0},
      {0, 1}
  };
  static constexpr int edge2face[kNumEdges][2] = {
      {1, 2},
      {2, 0},
      {0, 1}
  };
  int vertices[kNumVerts];
  int edges[kNumEdges];
};

struct Stencil3D {
  static constexpr int kNumEdges          = 6;
  static constexpr int kNumVerts          = 4;
  static constexpr int kNumFaces          = 3;
  static constexpr int face[kNumVerts][3] = {
      {2, 1, 0},
      {0, 1, 3},
      {1, 2, 3},
      {2, 0, 3}
  };
  static constexpr int edge2face[kNumEdges][2] = {
      {2, 3},
      {1, 3},
      {2, 1},
      {1, 0},
      {0, 2},
      {0, 3}
  };
  int vertices[kNumVerts];
  int edges[kNumEdges];
};

template <typename T>
inline double ComputeVolume(const double* x, const int v[T::kNumVerts]);

template <>
inline double ComputeVolume<Stencil2D>(const double* x, const int v[Stencil2D::kNumVerts]) {
  double        normal[3];
  const double* x0       = x + 3 * v[0];
  const double* x1       = x + 3 * v[1];
  const double* x2       = x + 3 * v[2];
  double        edge1[3] = {x1[0] - x0[0], x1[1] - x0[1], x1[2] - x0[2]};
  double        edge2[3] = {x2[0] - x0[0], x2[1] - x0[1], x2[2] - x0[2]};
  mjuu_crossvec(normal, edge1, edge2);
  return mjuu_normvec(normal, 3) / 2;
}

template <>
inline double ComputeVolume<Stencil3D>(const double* x, const int v[Stencil3D::kNumVerts]) {
  double        normal[3];
  const double* x0       = x + 3 * v[0];
  const double* x1       = x + 3 * v[1];
  const double* x2       = x + 3 * v[2];
  const double* x3       = x + 3 * v[3];
  double        edge1[3] = {x1[0] - x0[0], x1[1] - x0[1], x1[2] - x0[2]};
  double        edge2[3] = {x2[0] - x0[0], x2[1] - x0[1], x2[2] - x0[2]};
  double        edge3[3] = {x3[0] - x0[0], x3[1] - x0[1], x3[2] - x0[2]};
  mjuu_crossvec(normal, edge1, edge2);
  return mjuu_dot3(normal, edge3) / 6;
}

// compute metric tensor of edge lengths inner product
template <typename T>
void inline MetricTensor(double*      metric,
                         int          idx,
                         double       mu,
                         double       la,
                         const double basis[T::kNumEdges][9],
                         int          stride = 21) {
  double trE[T::kNumEdges]                 = {0};
  double trEE[T::kNumEdges * T::kNumEdges] = {0};
  double k[T::kNumEdges * T::kNumEdges];

  // compute first invariant i.e. trace(strain)
  for (int e = 0; e < T::kNumEdges; e++) {
    for (int i = 0; i < 3; i++) { trE[e] += basis[e][4 * i]; }
  }

  // compute second invariant i.e. trace(strain^2)
  for (int ed1 = 0; ed1 < T::kNumEdges; ed1++) {
    for (int ed2 = 0; ed2 < T::kNumEdges; ed2++) {
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
          trEE[T::kNumEdges * ed1 + ed2] += basis[ed1][3 * i + j] * basis[ed2][3 * j + i];
        }
      }
    }
  }

  // assembly of strain metric tensor
  for (int ed1 = 0; ed1 < T::kNumEdges; ed1++) {
    for (int ed2 = 0; ed2 < T::kNumEdges; ed2++) {
      k[T::kNumEdges * ed1 + ed2] = mu * trEE[T::kNumEdges * ed1 + ed2] + la * trE[ed2] * trE[ed1];
    }
  }

  // copy to triangular representation
  int id = 0;
  for (int ed1 = 0; ed1 < T::kNumEdges; ed1++) {
    for (int ed2 = ed1; ed2 < T::kNumEdges; ed2++) {
      metric[stride * idx + id++] = k[T::kNumEdges * ed1 + ed2];
    }
  }

  if (id != T::kNumEdges * (T::kNumEdges + 1) / 2) {
    throw mjCError(nullptr, "incorrect stiffness matrix size");
  }
}

// compute local basis
template <typename T>
void inline ComputeBasis(double        basis[9],
                         const double* x,
                         const int     v[T::kNumVerts],
                         const int     faceL[T::kNumFaces],
                         const int     faceR[T::kNumFaces],
                         double        volume);

template <>
void inline ComputeBasis<Stencil2D>(double        basis[9],
                                    const double* x,
                                    const int     v[Stencil2D::kNumVerts],
                                    const int     faceL[Stencil2D::kNumFaces],
                                    const int     faceR[Stencil2D::kNumFaces],
                                    double        volume) {
  double basisL[3], basisR[3];
  double normal[3];

  const double* xL0       = x + 3 * v[faceL[0]];
  const double* xL1       = x + 3 * v[faceL[1]];
  const double* xR0       = x + 3 * v[faceR[0]];
  const double* xR1       = x + 3 * v[faceR[1]];
  double        edgesL[3] = {xL0[0] - xL1[0], xL0[1] - xL1[1], xL0[2] - xL1[2]};
  double        edgesR[3] = {xR1[0] - xR0[0], xR1[1] - xR0[1], xR1[2] - xR0[2]};

  mjuu_crossvec(normal, edgesR, edgesL);
  mjuu_normvec(normal, 3);
  mjuu_crossvec(basisL, normal, edgesL);
  mjuu_crossvec(basisR, edgesR, normal);

  // we use as basis the symmetrized tensor products of the edge normals of the
  // other two edges; this is shown in Weischedel "A discrete geometric view on
  // shear-deformable shell models" in the remark at the end of section 4.1;
  // equivalent to linear finite elements but in a coordinate-free formulation.

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      basis[3 * i + j] = (basisL[i] * basisR[j] + basisR[i] * basisL[j]) / (8 * volume * volume);
    }
  }
}

// compute local basis
template <>
void inline ComputeBasis<Stencil3D>(double        basis[9],
                                    const double* x,
                                    const int     v[Stencil3D::kNumVerts],
                                    const int     faceL[Stencil3D::kNumFaces],
                                    const int     faceR[Stencil3D::kNumFaces],
                                    double        volume) {
  const double* xL0       = x + 3 * v[faceL[0]];
  const double* xL1       = x + 3 * v[faceL[1]];
  const double* xL2       = x + 3 * v[faceL[2]];
  const double* xR0       = x + 3 * v[faceR[0]];
  const double* xR1       = x + 3 * v[faceR[1]];
  const double* xR2       = x + 3 * v[faceR[2]];
  double        edgesL[6] = {xL1[0] - xL0[0],
                             xL1[1] - xL0[1],
                             xL1[2] - xL0[2],
                             xL2[0] - xL0[0],
                             xL2[1] - xL0[1],
                             xL2[2] - xL0[2]};
  double        edgesR[6] = {xR1[0] - xR0[0],
                             xR1[1] - xR0[1],
                             xR1[2] - xR0[2],
                             xR2[0] - xR0[0],
                             xR2[1] - xR0[1],
                             xR2[2] - xR0[2]};

  double normalL[3], normalR[3];
  mjuu_crossvec(normalL, edgesL, edgesL + 3);
  mjuu_crossvec(normalR, edgesR, edgesR + 3);

  // we use as basis the symmetrized tensor products of the area normals of the
  // two faces not adjacent to the edge; this is the 3D equivalent to the basis
  // proposed in Weischedel "A discrete geometric view on shear-deformable shell
  // models" in the remark at the end of section 4.1. This is also equivalent to
  // linear finite elements but in a coordinate-free formulation.

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      basis[3 * i + j] =
          (normalL[i] * normalR[j] + normalR[i] * normalL[j]) / (36 * 2 * volume * volume);
    }
  }
}

// in-plane material frame (d1, d2) of a triangle, from its texture coordinates: d1 is the unit
// tangent along which u increases at constant v, and d2 completes the right-handed frame with the
// normal; returns false if the triangle or its texture coordinates are degenerate
bool MaterialFrame2D(double        d1[3],
                     double        d2[3],
                     const double* x,
                     const int     v[3],
                     const float*  texcoord,
                     const int     elemtexcoord[3]) {
  // texture coordinates are floats: edges which are parallel within their precision are degenerate
  static constexpr double kMinSin = 1e-6;

  // edges and normal of the triangle
  const double* x0    = x + 3 * v[0];
  const double* x1    = x + 3 * v[1];
  const double* x2    = x + 3 * v[2];
  double        e1[3] = {x1[0] - x0[0], x1[1] - x0[1], x1[2] - x0[2]};
  double        e2[3] = {x2[0] - x0[0], x2[1] - x0[1], x2[2] - x0[2]};
  double        normal[3];
  mjuu_crossvec(normal, e1, e2);
  double area2 = std::sqrt(mjuu_dot3(normal, normal));
  if (!(area2 > 0)) { return false; }

  // edges in texture space
  const float* t0  = texcoord + 2 * elemtexcoord[0];
  const float* t1  = texcoord + 2 * elemtexcoord[1];
  const float* t2  = texcoord + 2 * elemtexcoord[2];
  double       du1 = (double)t1[0] - t0[0], dv1 = (double)t1[1] - t0[1];
  double       du2 = (double)t2[0] - t0[0], dv2 = (double)t2[1] - t0[1];

  // relative test, which also fails for non-finite texture coordinates
  double det   = du1 * dv2 - du2 * dv1;
  double scale = (du1 * du1 + dv1 * dv1) * (du2 * du2 + dv2 * dv2);
  if (!(det * det > kMinSin * kMinSin * scale)) { return false; }

  // derivative of the position with respect to u at constant v, up to a positive factor
  double sign = det > 0 ? 1 : -1;
  for (int i = 0; i < 3; i++) { d1[i] = sign * (dv2 * e1[i] - dv1 * e2[i]); }
  double norm = std::sqrt(mjuu_dot3(d1, d1));
  if (!(norm > 0)) { return false; }
  for (int i = 0; i < 3; i++) { d1[i] /= norm; }

  // d2 = unit normal x d1
  mjuu_crossvec(d2, normal, d1);
  for (int i = 0; i < 3; i++) { d2[i] /= area2; }
  return true;
}

// compute stiffness for a single element
//   thickness: shell thickness for triangles, unused for tetrahedra
//   shear, d1, d2: in-plane shear modulus of triangles in the material frame (d1, d2); 0: isotropic
template <typename T>
void inline ComputeStiffness(std::vector<double>&       stiffness,
                             const std::vector<double>& body_pos,
                             const int*                 v,
                             int                        t,
                             double                     E,
                             double                     nu,
                             double                     thickness = 1,
                             double                     shear     = 0,
                             const double*              d1        = nullptr,
                             const double*              d2        = nullptr) {
  // element measure: triangle area times thickness, or tetrahedron volume
  double volume  = ComputeVolume<T>(body_pos.data(), v);
  double measure = std::abs(volume) * (T::kNumVerts == 3 ? thickness : 1);

  // Lamé parameters, plane stress for triangles (thin shells)
  double mu     = E / (2 * (1 + nu));
  double lambda = T::kNumVerts == 3 ? E * nu / (1 - nu * nu) : E * nu / ((1 + nu) * (1 - 2 * nu));

  // with s = L^2 - L0^2, sum_e s_e basis_e = 2 * (Green strain), so the energy s' K s / 4 is
  // measure * (mu * tr(strain^2) + la * tr(strain)^2): Saint Venant-Kirchhoff needs la = lambda / 2
  double mu_k = mu * measure;
  double la_k = lambda / 2 * measure;

  // local geometric quantities
  double basis[T::kNumEdges][9] = {{0}};

  // compute edge basis
  for (int e = 0; e < T::kNumEdges; e++) {
    ComputeBasis<T>(basis[e],
                    body_pos.data(),
                    v,
                    T::face[T::edge2face[e][0]],
                    T::face[T::edge2face[e][1]],
                    volume);
  }

  // compute metric tensor
  MetricTensor<T>(stiffness.data(), t, mu_k, la_k, basis, T::kNumVerts == 4 ? 24 : 21);

  // orthotropic membrane: the shear modulus in the frame (d1, d2) is G = shear instead of mu,
  // which adds 2 * (G - mu) * measure * E_12^2 to the energy; with q_e = d1' basis_e d2,
  // 2 * E_12 = sum_e s_e q_e, so the metric gains the rank-1 term 2 * (G - mu) * measure * q q'
  if (T::kNumVerts == 3 && shear > 0 && d1 && d2) {
    double q[T::kNumEdges] = {0};
    for (int e = 0; e < T::kNumEdges; e++) {
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) { q[e] += d1[i] * basis[e][3 * i + j] * d2[j]; }
      }
    }
    double delta_g = 2 * (shear - mu) * measure;
    int    id      = 0;
    for (int ed1 = 0; ed1 < T::kNumEdges; ed1++) {
      for (int ed2 = ed1; ed2 < T::kNumEdges; ed2++) {
        stiffness[21 * t + id++] += delta_g * q[ed1] * q[ed2];
      }
    }
  }
}

// ratio of the smallest to the largest eigenvalue of the stretching metric of a triangle (the
// leading 3x3 block of its stiffness, in squared edge lengths), which decreases as angle^4 for a
// sliver; returns 1 if the metric is not finite, which is the case for a degenerate triangle;
// the metric is positive definite: a smallest eigenvalue below roundoff is clamped to 0
double MetricEigenvalueRatio(const double* k) {
  double mat[9] = {k[0], k[1], k[2], k[1], k[3], k[4], k[2], k[4], k[5]};
  for (double value : mat) {
    if (!std::isfinite(value)) { return 1; }
  }
  double eigval[3], eigvec[9], quat[4];
  mjuu_eig3(eigval, eigvec, quat, mat);
  double largest = std::max({eigval[0], eigval[1], eigval[2]});
  return largest > 0 ? std::max(0.0, std::min({eigval[0], eigval[1], eigval[2]})) / largest : 1;
}

// stable Neo-Hookean quadratic metric and three signed-volume/cubic coefficients
void ComputeSNH(std::vector<double>&       stiffness,
                const std::vector<double>& body_pos,
                const int*                 v,
                int                        t,
                double                     young,
                double                     poisson) {
  double  volume  = ComputeVolume<Stencil3D>(body_pos.data(), v);
  double  mu      = young / (2 * (1 + poisson));
  double  lambda  = young * poisson / ((1 + poisson) * (1 - 2 * poisson));
  double  volume0 = std::abs(volume);
  double* k       = stiffness.data() + 24 * t;

  // retain the first-fundamental-form edge basis used by the StVK formulation
  double basis[6][9];
  for (int e = 0; e < 6; e++) {
    ComputeBasis<Stencil3D>(basis[e],
                            body_pos.data(),
                            v,
                            Stencil3D::face[Stencil3D::edge2face[e][0]],
                            Stencil3D::face[Stencil3D::edge2face[e][1]],
                            volume);
  }

  // E = s' K s / 4 + gamma det(D(s)) + beta (J-1)^2, s = L^2 - L0^2.
  // K uses the same trace contractions as StVK: mu*V0*(tr(B_e B_f)-tr(B_e)tr(B_f)).
  MetricTensor<Stencil3D>(stiffness.data(), t, mu * volume0, -mu * volume0, basis, 24);
  k[21] = -mu / (72 * volume0);
  k[22] = volume0 * (lambda + 2 * mu) / 2;
  k[23] = 1 / (6 * volume);
}

}  // namespace

// create map from triangles to vertices and edges and from edges to vertices
static void CreateFlapStencil(std::vector<StencilFlap>& flaps,
                              const std::vector<int>&   simplex,
                              const std::vector<int>&   edgeidx,
                              const mjCBase*            flex) {
  constexpr int kTriEdges = Stencil2D::kNumEdges;
  constexpr int kTriVerts = Stencil2D::kNumVerts;
  const auto&   tri_edge  = Stencil2D::edge;

  // populate stencil
  int                    ne = 0;
  int                    nt = simplex.size() / kTriVerts;
  std::vector<Stencil2D> elements(nt);
  for (int t = 0; t < nt; t++) {
    for (int v = 0; v < kTriVerts; v++) { elements[t].vertices[v] = simplex[kTriVerts * t + v]; }
  }

  // map from edge vertices to their index in `edges` vector
  std::unordered_map<std::pair<int, int>, int, PairHash> edge_indices;

  // loop over all triangles
  for (int t = 0; t < nt; t++) {
    int* v = elements[t].vertices;

    // compute edges to vertices map for fast computations
    for (int e = 0; e < kTriEdges; e++) {
      auto pair = std::pair(std::min(v[tri_edge[e][0]], v[tri_edge[e][1]]),
                            std::max(v[tri_edge[e][0]], v[tri_edge[e][1]]));

      // if edge is already present in the vector only store its index
      auto [it, inserted] = edge_indices.insert({pair, ne});

      if (inserted) {
        StencilFlap flap;
        // store the edge vertices in the same (min, max) order as the edge
        // pair: the engine applies the bending coefficients, which depend on
        // this order, to the vertices listed in flex_edge
        flap.vertices[0] = pair.first;
        flap.vertices[1] = pair.second;
        flap.vertices[2] = v[(tri_edge[e][1] + 1) % 3];
        flap.vertices[3] = -1;
        flaps.push_back(flap);
        elements[t].edges[e] = ne++;
      } else {
        elements[t].edges[e]          = it->second;
        flaps[it->second].vertices[3] = v[(tri_edge[e][1] + 1) % 3];
      }

      // double check that the edge indices are consistent
      if (!edgeidx.empty()) {
        if (elements[t].edges[e] != edgeidx[kTriEdges * t + e]) {
          throw mjCError(flex, "edge indices do not match in CreateFlapStencil");
        }
      }
    }
  }
}

// triangulate shrink-wrapped box-surface quads along shorter diagonals and build edge/flap topology
static void TriangulateCage(const int                              cellnum[3],
                            const std::vector<double>&             cage_pos,
                            const std::vector<std::array<int, 4>>& cage_quads,
                            std::vector<mjtByte>&                  cage_diag,
                            std::vector<int>&                      cage_elem,
                            std::vector<int>&                      cage_elemedge,
                            std::vector<StencilFlap>&              flaps,
                            std::vector<int>&                      tri_quad_id) {
  int nq = static_cast<int>(cage_quads.size());
  cage_diag.assign(nq, 0);
  tri_quad_id.clear();
  tri_quad_id.reserve(2 * nq);
  for (int qi = 0; qi < nq; qi++) {
    const auto&   q   = cage_quads[qi];
    const double* p0  = cage_pos.data() + 3 * q[0];
    const double* p1  = cage_pos.data() + 3 * q[1];
    const double* p2  = cage_pos.data() + 3 * q[2];
    const double* p3  = cage_pos.data() + 3 * q[3];
    double        d02 = (p2[0] - p0[0]) * (p2[0] - p0[0]) +
                        (p2[1] - p0[1]) * (p2[1] - p0[1]) +
                        (p2[2] - p0[2]) * (p2[2] - p0[2]);
    double        d13 = (p3[0] - p1[0]) * (p3[0] - p1[0]) +
                        (p3[1] - p1[1]) * (p3[1] - p1[1]) +
                        (p3[2] - p1[2]) * (p3[2] - p1[2]);
    cage_diag[qi]     = (d02 <= d13 + 1e-12 * std::max(1.0, std::max(d02, d13))) ? 0 : 1;
    tri_quad_id.push_back(qi);
    tri_quad_id.push_back(qi);
  }

  int              ntri  = 2 * nq;
  int              nedge = 3 * nq;
  int              nn    = nq + 2;
  std::vector<int> cage_edge(2 * nedge);
  std::vector<int> cage_edgeflap(2 * nedge);
  std::vector<int> scratch(17 * nn);
  cage_elem.assign(3 * ntri, 0);
  cage_elemedge.assign(3 * ntri, 0);
  static_assert(sizeof(mjtBool) == sizeof(mjtByte));
  mj_flexCageTopo(cellnum,
                  reinterpret_cast<const mjtBool*>(cage_diag.data()),
                  cage_elem.data(),
                  cage_elemedge.data(),
                  cage_edge.data(),
                  cage_edgeflap.data(),
                  scratch.data());

  flaps.resize(nedge);
  for (int e = 0; e < nedge; e++) {
    flaps[e].vertices[0] = cage_edge[2 * e + 0];
    flaps[e].vertices[1] = cage_edge[2 * e + 1];
    flaps[e].vertices[2] = cage_edgeflap[2 * e + 0];
    flaps[e].vertices[3] = cage_edgeflap[2 * e + 1];
  }
}


// bind each high-res vertex linearly to 4 coarse cage nodes (closest cage triangle + best
// non-coplanar 4th cage node) with exact rest reconstruction sum_k w_k * p_{n_k} == x_v
static void BindVerticesToCage(const std::vector<double>& vertxpos,
                               int                        nvert,
                               const std::vector<double>& cage_pos,
                               int                        nnode,
                               const std::vector<int>&    cage_elem,
                               std::vector<int>&          vertnode,
                               std::vector<double>&       vertweight,
                               std::vector<int>&          vertcell) {
  int ntri = static_cast<int>(cage_elem.size()) / 3;
  vertnode.assign(4 * nvert, 0);
  vertweight.assign(4 * nvert, 0.0);
  vertcell.assign(nvert, 0);
  if (nvert <= 0 || ntri <= 0 || nnode <= 0) { return; }

  double bmin[3] = {cage_pos[0], cage_pos[1], cage_pos[2]};
  double bmax[3] = {cage_pos[0], cage_pos[1], cage_pos[2]};
  for (int c = 1; c < nnode; c++) {
    for (int a = 0; a < 3; a++) {
      bmin[a] = std::min(bmin[a], cage_pos[3 * c + a]);
      bmax[a] = std::max(bmax[a], cage_pos[3 * c + a]);
    }
  }
  double dx = bmax[0] - bmin[0], dy = bmax[1] - bmin[1], dz = bmax[2] - bmin[2];
  double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (diag <= mjMINVAL) { diag = 1.0; }

  double area2_tol = 1e-12 * diag * diag;
  double denom_tol = area2_tol * area2_tol;

  std::vector<double> tri_n(3 * ntri, 0.0);
  std::vector<double> tri_c(3 * ntri, 0.0);
  for (int t = 0; t < ntri; t++) {
    const double* p0    = cage_pos.data() + 3 * cage_elem[3 * t + 0];
    const double* p1    = cage_pos.data() + 3 * cage_elem[3 * t + 1];
    const double* p2    = cage_pos.data() + 3 * cage_elem[3 * t + 2];
    double        e1[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    double        e2[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
    double        nrm[3];
    mjuu_crossvec(nrm, e1, e2);
    double nlen = std::sqrt(mjuu_dot3(nrm, nrm));
    if (nlen > area2_tol) {
      tri_n[3 * t + 0] = nrm[0] / nlen;
      tri_n[3 * t + 1] = nrm[1] / nlen;
      tri_n[3 * t + 2] = nrm[2] / nlen;
    }
    for (int a = 0; a < 3; a++) { tri_c[3 * t + a] = (p0[a] + p1[a] + p2[a]) / 3.0; }
  }

  ShellTriBVH bvh;
  bvh.Build(cage_pos.data(), cage_elem.data(), ntri, area2_tol);

  for (int vi = 0; vi < nvert; vi++) {
    const double* x = vertxpos.data() + 3 * vi;
    double        q[3];
    int           ti = 0;
    bvh.ClosestPoint(x, q, &ti);
    vertcell[vi] = ti;

    int           n0 = cage_elem[3 * ti + 0];
    int           n1 = cage_elem[3 * ti + 1];
    int           n2 = cage_elem[3 * ti + 2];
    const double* p0 = cage_pos.data() + 3 * n0;
    const double* p1 = cage_pos.data() + 3 * n1;
    const double* p2 = cage_pos.data() + 3 * n2;
    const double* nh = tri_n.data() + 3 * ti;
    const double* tc = tri_c.data() + 3 * ti;

    double ab[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    double ac[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
    double ap[3] = {x[0] - p0[0], x[1] - p0[1], x[2] - p0[2]};
    double d00   = mjuu_dot3(ab, ab);
    double d01   = mjuu_dot3(ab, ac);
    double d11   = mjuu_dot3(ac, ac);
    double denom = d00 * d11 - d01 * d01;

    auto set_binding =
        [&](int i0, int i1, int i2, int i3, double w0, double w1, double w2, double w3) {
          vertnode[4 * vi + 0]   = i0;
          vertnode[4 * vi + 1]   = i1;
          vertnode[4 * vi + 2]   = i2;
          vertnode[4 * vi + 3]   = i3;
          vertweight[4 * vi + 0] = w0;
          vertweight[4 * vi + 1] = w1;
          vertweight[4 * vi + 2] = w2;
          vertweight[4 * vi + 3] = w3;
        };

    if (denom <= denom_tol) {
      set_binding(n0, n0, n0, n0, 1.0, 0.0, 0.0, 0.0);
      continue;
    }

    auto solve_bary = [&](const double r[3], double& u, double& v) {
      double r_ab = mjuu_dot3(r, ab);
      double r_ac = mjuu_dot3(r, ac);
      u           = (d11 * r_ab - d01 * r_ac) / denom;
      v           = (d00 * r_ac - d01 * r_ab) / denom;
    };

    double h = mjuu_dot3(ap, nh);
    if (std::abs(h) <= 1e-12 * diag) {
      double u, v;
      solve_bary(ap, u, v);
      set_binding(n0, n1, n2, n0, 1.0 - u - v, u, v, 0.0);
    } else {
      int    best_n3    = -1;
      double best_score = std::numeric_limits<double>::infinity();
      double best_leb   = std::numeric_limits<double>::infinity();
      double best_w[4]  = {1.0, 0.0, 0.0, 0.0};
      for (double thresh : {0.05 * diag, 1e-6 * diag, 1e-12 * diag}) {
        for (int c = 0; c < nnode; c++) {
          const double* p3    = cage_pos.data() + 3 * c;
          double        d3[3] = {p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]};
          double        h3    = mjuu_dot3(d3, nh);
          if (std::abs(h3) <= thresh) { continue; }
          double w3     = h / h3;
          double res[3] = {ap[0] - w3 * d3[0], ap[1] - w3 * d3[1], ap[2] - w3 * d3[2]};
          double u, v;
          solve_bary(res, u, v);
          double w0    = 1.0 - u - v - w3;
          double leb   = std::abs(w0) + std::abs(u) + std::abs(v) + std::abs(w3);
          double dt[3] = {p3[0] - tc[0], p3[1] - tc[1], p3[2] - tc[2]};
          double score = leb + 0.25 * std::sqrt(mjuu_dot3(dt, dt)) / diag;
          if (score < best_score) {
            best_score = score;
            best_leb   = leb;
            best_n3    = c;
            best_w[0]  = w0;
            best_w[1]  = u;
            best_w[2]  = v;
            best_w[3]  = w3;
          }
        }
        if (best_n3 >= 0 && best_leb <= 4.0) { break; }
      }

      // cap extrapolation amplification: if no 4-node affine fit has bounded Lebesgue norm (e.g. a
      // vertex far outside a thin 1-cell cage), fall back to convex projection onto closest point q
      if (best_n3 < 0 || best_leb > 4.0) {
        double aq[3] = {q[0] - p0[0], q[1] - p0[1], q[2] - p0[2]};
        double u, v;
        solve_bary(aq, u, v);
        u = std::clamp(u, 0.0, 1.0);
        v = std::clamp(v, 0.0, 1.0);
        if (u + v > 1.0) {
          double s  = 1.0 / (u + v);
          u        *= s;
          v        *= s;
        }
        set_binding(n0, n1, n2, n0, 1.0 - u - v, u, v, 0.0);
      } else {
        set_binding(n0, n1, n2, best_n3, best_w[0], best_w[1], best_w[2], best_w[3]);
      }
    }

    // snap roundoff-level weights to exact zero so contact stencils stay compiler-independent
    double* w       = vertweight.data() + 4 * vi;
    double  wsum    = 0.0;
    bool    snapped = false;
    for (int j = 0; j < 4; j++) {
      if (w[j] != 0.0 && std::abs(w[j]) <= 1e-12) {
        w[j]    = 0.0;
        snapped = true;
      }
      wsum += w[j];
    }
    if (snapped && std::abs(wsum) > 1e-12) {
      double inv = 1.0 / wsum;
      for (int j = 0; j < 4; j++) { w[j] *= inv; }
    }
  }
}

// compute area-weighted dependent-normal Crouzeix-Raviart 2D shell bending data:
//   bending[0 .. nedge-1]:       rest dihedral angle theta_0 per edge (0 for boundary edges)
//   bending[nedge + 6*t + 0..5]: upper triangle [M00, M01, M02, M11, M12, M22] of the 3x3 SPD
//                                bending stiffness matrix M_T = A_T B_T^T C_bend B_T per triangle,
//                                indexed in the order of edgeidx[3*t + 0..2]
//   rigidity: plate bending rigidity D = E t^3 / (12 (1 - nu^2))
static void ComputeShellBending(std::vector<double>&            bending,
                                const double*                   pos,
                                const std::vector<int>&         elem,
                                const std::vector<int>&         edgeidx,
                                const std::vector<StencilFlap>& flaps,
                                double                          rigidity,
                                double                          poisson) {
  int ntri  = static_cast<int>(elem.size()) / 3;
  int nedge = static_cast<int>(flaps.size());
  bending.assign(nedge + mjSHELL_BEND_SIZE * ntri, 0.0);

  // precompute triangle rest areas and unit normals
  std::vector<double> tri_area(ntri, 0.0);
  std::vector<double> tri_nrm(3 * ntri, 0.0);
  for (int t = 0; t < ntri; t++) {
    const double* p0    = pos + 3 * elem[3 * t + 0];
    const double* p1    = pos + 3 * elem[3 * t + 1];
    const double* p2    = pos + 3 * elem[3 * t + 2];
    double        e1[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    double        e2[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
    double        cr[3];
    mjuu_crossvec(cr, e1, e2);
    double len = sqrt(mjuu_dot3(cr, cr));
    if (len > mjMINVAL) {
      tri_area[t]        = 0.5 * len;
      tri_nrm[3 * t + 0] = cr[0] / len;
      tri_nrm[3 * t + 1] = cr[1] / len;
      tri_nrm[3 * t + 2] = cr[2] / len;
    }
  }

  // map each edge to the two incident triangles corresponding to flaps[e].vertices[2] and [3]
  std::vector<int> edge_tris(2 * nedge, -1);
  for (int t = 0; t < ntri; t++) {
    for (int k = 0; k < 3; k++) {
      int ei  = edgeidx[3 * t + k];
      int opp = elem[3 * t + k];
      if (flaps[ei].vertices[2] == opp && edge_tris[2 * ei + 0] < 0) {
        edge_tris[2 * ei + 0] = t;
      } else if (flaps[ei].vertices[3] == opp && edge_tris[2 * ei + 1] < 0) {
        edge_tris[2 * ei + 1] = t;
      }
    }
  }

  // rest dihedral angles matching mj_dihedralAngleGrad(x0, x1, x2, x3)
  for (int e = 0; e < nedge; e++) {
    const int* v = flaps[e].vertices;
    if (v[3] < 0) { continue; }
    const double* x0    = pos + 3 * v[0];
    const double* x1    = pos + 3 * v[1];
    const double* x2    = pos + 3 * v[2];
    const double* x3    = pos + 3 * v[3];
    double        e0[3] = {x1[0] - x0[0], x1[1] - x0[1], x1[2] - x0[2]};
    double        e1[3] = {x2[0] - x0[0], x2[1] - x0[1], x2[2] - x0[2]};
    double        e2[3] = {x3[0] - x0[0], x3[1] - x0[1], x3[2] - x0[2]};
    double        n1[3], n2[3], n1xn2[3];
    mjuu_crossvec(n1, e0, e1);
    mjuu_crossvec(n2, e2, e0);
    double L2    = mjuu_dot3(e0, e0);
    double n1_sq = mjuu_dot3(n1, n1);
    double n2_sq = mjuu_dot3(n2, n2);
    if (L2 <= mjMINVAL * mjMINVAL || n1_sq <= mjMINVAL * mjMINVAL || n2_sq <= mjMINVAL * mjMINVAL) {
      continue;
    }
    mjuu_crossvec(n1xn2, n1, n2);
    double s   = mjuu_dot3(n1xn2, e0) / sqrt(L2);
    double c   = mjuu_dot3(n1, n2);
    double th0 = atan2(s, c);
    if (std::isfinite(th0)) { bending[e] = th0; }
  }

  // per-triangle 3x3 SPD bending stiffness M_T = A_T * B_T^T * C_bend * B_T
  for (int t = 0; t < ntri; t++) {
    double A_T = tri_area[t];
    if (A_T <= mjMINVAL) { continue; }
    const double* p0 = pos + 3 * elem[3 * t + 0];
    const double* p1 = pos + 3 * elem[3 * t + 1];
    const double* p2 = pos + 3 * elem[3 * t + 2];

    // local orthonormal 2D frame (u_hat, v_hat, n_hat)
    double u_hat[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    double u_len    = sqrt(mjuu_dot3(u_hat, u_hat));
    if (u_len <= mjMINVAL) { continue; }
    u_hat[0]            /= u_len;
    u_hat[1]            /= u_len;
    u_hat[2]            /= u_len;
    const double* n_hat  = tri_nrm.data() + 3 * t;
    double        v_hat[3];
    mjuu_crossvec(v_hat, n_hat, u_hat);

    double dp2[3]       = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
    double pts_2d[3][2] = {
        {0.0, 0.0},
        {u_len, 0.0},
        {mjuu_dot3(dp2, u_hat), mjuu_dot3(dp2, v_hat)}
    };

    // shape-operator strain map B (3x3): [s_uu, s_vv, s_uv]^T = B * dtheta_T
    // area-weighted CR1: w_k = A_T / (A_T + A_{T_k}) => 2*w_k/h_k = l_k / (A_T + A_{T_k})
    double B[3][3] = {{0}};
    for (int k = 0; k < 3; k++) {
      int ei = edgeidx[3 * t + k];
      if (flaps[ei].vertices[3] < 0) { continue; }
      int side = (edge_tris[2 * ei + 0] == t) ? 0 : (edge_tris[2 * ei + 1] == t ? 1 : -1);
      if (side < 0) { continue; }
      int t_other = edge_tris[2 * ei + (1 - side)];
      if (t_other < 0) { continue; }
      double area_sum = A_T + tri_area[t_other];
      if (area_sum <= mjMINVAL) { continue; }

      int    a_l = eledge[1][k][0];
      int    b_l = eledge[1][k][1];
      double ex  = pts_2d[b_l][0] - pts_2d[a_l][0];
      double ey  = pts_2d[b_l][1] - pts_2d[a_l][1];
      double lk  = sqrt(ex * ex + ey * ey);
      if (lk <= mjMINVAL) { continue; }
      double nu_u = ey / lk;
      double nu_v = -ex / lk;

      // align dihedral sign with triangle t's normal so all 3 edges share a consistent convention
      const int*    fv     = flaps[ei].vertices;
      const double* fx0    = pos + 3 * fv[0];
      const double* fx1    = pos + 3 * fv[1];
      double        fe0[3] = {fx1[0] - fx0[0], fx1[1] - fx0[1], fx1[2] - fx0[2]};
      double        n_flap[3];
      if (side == 0) {
        const double* fx2    = pos + 3 * fv[2];
        double        fe1[3] = {fx2[0] - fx0[0], fx2[1] - fx0[1], fx2[2] - fx0[2]};
        mjuu_crossvec(n_flap, fe0, fe1);
      } else {
        const double* fx3    = pos + 3 * fv[3];
        double        fe2[3] = {fx3[0] - fx0[0], fx3[1] - fx0[1], fx3[2] - fx0[2]};
        mjuu_crossvec(n_flap, fe2, fe0);
      }
      double sgn   = (mjuu_dot3(n_hat, n_flap) >= 0.0) ? 1.0 : -1.0;
      double coeff = sgn * lk / area_sum;

      B[0][k] = coeff * nu_u * nu_u;
      B[1][k] = coeff * nu_v * nu_v;
      B[2][k] = coeff * nu_u * nu_v;
    }

    double M[6];
    double scale = A_T * rigidity;
    int    idx   = 0;
    bool   ok    = true;
    for (int i = 0; i < 3; i++) {
      for (int j = i; j < 3; j++) {
        double val = scale * (B[0][i] * B[0][j] +
                              B[1][i] * B[1][j] +
                              poisson * (B[0][i] * B[1][j] + B[1][i] * B[0][j]) +
                              2.0 * (1.0 - poisson) * B[2][i] * B[2][j]);
        if (!std::isfinite(val)) { ok = false; }
        M[idx++] = val;
      }
    }
    if (ok) {
      double* out = bending.data() + nedge + mjSHELL_BEND_SIZE * t;
      for (int i = 0; i < 6; i++) { out[i] = M[i]; }
    }
  }
}

// bend angle tolerance of a straight 1D flex vertex in the reference configuration
static constexpr double kRodStraightTol = 1e-4;

// curvature binormal kb = 2 e0 x e1 / (|e0||e1| + e0.e1) of hinge (xa, xv, xb), with e0 = xv - xa
// and e1 = xb - xv, and optionally the edge lengths; returns false if the hinge is degenerate
static bool RodCurvatureBinormal(const double* xa,
                                 const double* xv,
                                 const double* xb,
                                 double        kb[3],
                                 double*       l0_out,
                                 double*       l1_out) {
  double e0[3] = {xv[0] - xa[0], xv[1] - xa[1], xv[2] - xa[2]};
  double e1[3] = {xb[0] - xv[0], xb[1] - xv[1], xb[2] - xv[2]};
  double l0    = sqrt(mjuu_dot3(e0, e0));
  double l1    = sqrt(mjuu_dot3(e1, e1));
  double denom = l0 * l1 + mjuu_dot3(e0, e1);
  if (l0 < mjMINVAL || l1 < mjMINVAL || denom < mjMINVAL) { return false; }
  double cross[3];
  mjuu_crossvec(cross, e0, e1);
  double scl = 2.0 / denom;
  kb[0]      = scl * cross[0];
  kb[1]      = scl * cross[1];
  kb[2]      = scl * cross[2];
  if (l0_out) { *l0_out = l0; }
  if (l1_out) { *l1_out = l1; }
  return true;
}

// compute isotropic rod bending and torsion data for a 1D flex, following Bergou et al., "Discrete
// Elastic Rods", https://www.cs.columbia.edu/cg/pdfs/143-rods.pdf. Every vertex shared by exactly
// two edges is a hinge with bending stiffness k = EI / (|e_prev| + |e_next|); vertices with other
// valences carry no bending energy.
//   EI: bending rigidity, Young's modulus times the second moment of area of the cross-section
//   GJ: torsional rigidity, shear modulus times the torsion constant of the cross-section
// Hinges bent by more than kRodStraightTol in the reference configuration are curved. Adjacent
// curved hinges are stored as a pair across every edge they share, splitting the bending stiffness
// of each hinge evenly among its pairs and adding dihedral torsion stiffness kt = GJ / (2 |e|)
// across the shared edge e; all other hinges are stored singly.
//   layout: bending[0] = number of records, then per record
//           single hinge: [v_prev, v, v_next, -1, k, 0, |kb0|, 0, 0, 0], |kb0| = 0 if straight
//           hinge pair:   [v0, v1, v2, v3, k1 / n1, k2 / n2, |kb0_1|, |kb0_2|, kt cos(dphi0),
//                         kt sin(dphi0)] for hinges v1 and v2, with n the number of pairs of a
//                         hinge and dphi0 the reference dihedral angle between kb0_1 and kb0_2
//                         about the shared edge (v1, v2)
// returns 1 on success, or 0 with the id of the first degenerate vertex in *bad
static int ComputeRodBending(std::vector<double>&                    bending,
                             const double*                           pos,
                             int                                     nvert,
                             const std::vector<std::pair<int, int>>& edges,
                             double                                  EI1,
                             double                                  EI2,
                             double                                  GJ,
                             double                                  psi0,
                             bool                                    der_chain,
                             int                                     preferred_start,
                             int*                                    bad) {
  *bad = -1;

  // vertex adjacency
  std::vector<std::vector<int>> neighbors(nvert);
  for (const auto& e : edges) {
    neighbors[e.first].push_back(e.second);
    neighbors[e.second].push_back(e.first);
  }

  // hinge stiffness and reference curvature
  std::vector<double> stiffness(nvert, 0);
  std::vector<double> dstiffness(nvert, 0);
  std::vector<double> torsion(nvert, 0);
  std::vector<double> curvature(nvert, 0);
  for (int v = 0; v < nvert; v++) {
    if (neighbors[v].size() != 2) { continue; }
    const double* xa = pos + 3 * neighbors[v][0];
    const double* xv = pos + 3 * v;
    const double* xb = pos + 3 * neighbors[v][1];
    double        kb[3], l0, l1;
    if (!RodCurvatureBinormal(xa, xv, xb, kb, &l0, &l1)) {
      *bad = v;
      return 0;
    }
    stiffness[v]  = EI1 / (l0 + l1);
    dstiffness[v] = (EI2 - EI1) / (l0 + l1);
    torsion[v]    = GJ / (l0 + l1);

    // reference curvature binormal magnitude 2*tan(phi/2), approximately the bend angle phi
    double norm = sqrt(mjuu_dot3(kb, kb));
    if (norm > kRodStraightTol) { curvature[v] = norm; }
  }

  // open-chain DER rod with explicit per-edge twist DOFs (or box cross-section): emit ordered
  // single hinges along the chain
  if (der_chain) {
    std::vector<int> chain_verts;
    if (ExtractOpenRodChain(nvert, edges, preferred_start, chain_verts)) {
      bending.assign(1, 0);
      for (size_t h = 0; h + 2 < chain_verts.size(); h++) {
        int v = chain_verts[h + 1];
        bending.push_back(chain_verts[h]);
        bending.push_back(v);
        bending.push_back(chain_verts[h + 2]);
        bending.push_back(-1);
        bending.push_back(stiffness[v]);
        bending.push_back(dstiffness[v]);
        bending.push_back(curvature[v]);
        bending.push_back(-1);
        bending.push_back(torsion[v]);
        bending.push_back(psi0);
        bending[0]++;
      }
      return 1;
    }
  }

  // number of pairs of each hinge (twistless closed loops / raw 1D flexes)
  std::vector<int> npair(nvert, 0);
  if (EI1 == EI2 && psi0 == 0) {
    for (const auto& e : edges) {
      if (curvature[e.first] > 0 && curvature[e.second] > 0) {
        npair[e.first]++;
        npair[e.second]++;
      }
    }
  }

  // hinge pairs across edges shared by curved hinges
  bending.assign(1, 0);
  for (const auto& e : edges) {
    if (EI1 != EI2 || psi0 != 0) { break; }
    int v1 = e.first;
    int v2 = e.second;
    if (curvature[v1] == 0 || curvature[v2] == 0) { continue; }
    int    v0 = neighbors[v1][0] == v2 ? neighbors[v1][1] : neighbors[v1][0];
    int    v3 = neighbors[v2][0] == v1 ? neighbors[v2][1] : neighbors[v2][0];
    double kb1[3], kb2[3], l1;
    RodCurvatureBinormal(pos + 3 * v0, pos + 3 * v1, pos + 3 * v2, kb1, nullptr, &l1);
    RodCurvatureBinormal(pos + 3 * v1, pos + 3 * v2, pos + 3 * v3, kb2, nullptr, nullptr);
    double t[3] = {pos[3 * v2 + 0] - pos[3 * v1 + 0],
                   pos[3 * v2 + 1] - pos[3 * v1 + 1],
                   pos[3 * v2 + 2] - pos[3 * v1 + 2]};
    mjuu_normvec(t, 3);
    double r0a = curvature[v1];
    double r0b = curvature[v2];
    double cross[3];
    mjuu_crossvec(cross, kb1, kb2);
    double cos_dphi0 = mjuu_dot3(kb1, kb2) / (r0a * r0b);
    double sin_dphi0 = mjuu_dot3(cross, t) / (r0a * r0b);
    double kt        = GJ / (2 * l1);

    bending.push_back(v0);
    bending.push_back(v1);
    bending.push_back(v2);
    bending.push_back(v3);
    bending.push_back(stiffness[v1] / npair[v1]);
    bending.push_back(stiffness[v2] / npair[v2]);
    bending.push_back(r0a);
    bending.push_back(r0b);
    bending.push_back(kt * cos_dphi0);
    bending.push_back(kt * sin_dphi0);
    bending[0]++;
  }

  // single hinges: straight, or curved without curved neighbors
  for (int v = 0; v < nvert; v++) {
    if (neighbors[v].size() != 2 || npair[v] > 0) { continue; }
    bending.push_back(neighbors[v][0]);
    bending.push_back(v);
    bending.push_back(neighbors[v][1]);
    bending.push_back(-1);
    bending.push_back(stiffness[v]);
    bending.push_back(dstiffness[v]);
    bending.push_back(curvature[v]);
    bending.push_back(-1);
    bending.push_back(torsion[v]);
    bending.push_back(psi0);
    bending[0]++;
  }
  return 1;
}

//----------------------------- linear elasticity --------------------------------------------------

namespace {

// Gauss Legendre quadrature points in 1 dimension on the interval [a, b]
void quadratureGaussLegendre(
    double* points, double* weights, const int order, const double a, const double b) {
  // x is on [-1, 1], p on [a, b]
  double p0   = (a + b) / 2.;
  double dpdx = (b - a) / 2;

  if (order == 1) {
    points[0]  = p0;
    weights[0] = 2.0 * dpdx;
  } else if (order == 2) {
    points[0]  = -dpdx / sqrt(3) + p0;
    points[1]  = dpdx / sqrt(3) + p0;
    weights[0] = dpdx;
    weights[1] = dpdx;
  } else if (order == 3) {
    points[0]  = p0;
    points[1]  = -dpdx * sqrt(3. / 5.) + p0;
    points[2]  = dpdx * sqrt(3. / 5.) + p0;
    weights[0] = 8. / 9. * dpdx;
    weights[1] = 5. / 9. * dpdx;
    weights[2] = 5. / 9. * dpdx;
  } else if (order == 4) {
    double s30 = sqrt(30.0);
    double x1  = sqrt((3.0 - 2.0 * sqrt(6.0 / 5.0)) / 7.0);
    double x2  = sqrt((3.0 + 2.0 * sqrt(6.0 / 5.0)) / 7.0);
    double w1  = (18.0 + s30) / 36.0 * dpdx;
    double w2  = (18.0 - s30) / 36.0 * dpdx;
    points[0]  = -dpdx * x2 + p0;
    points[1]  = -dpdx * x1 + p0;
    points[2]  = dpdx * x1 + p0;
    points[3]  = dpdx * x2 + p0;
    weights[0] = w2;
    weights[1] = w1;
    weights[2] = w1;
    weights[3] = w2;
  } else if (order == 5) {
    double s70 = sqrt(70.0);
    double x1  = sqrt(5.0 - 2.0 * sqrt(10.0 / 7.0)) / 3.0;
    double x2  = sqrt(5.0 + 2.0 * sqrt(10.0 / 7.0)) / 3.0;
    double w0  = (128.0 / 225.0) * dpdx;
    double w1  = (322.0 + 13.0 * s70) / 900.0 * dpdx;
    double w2  = (322.0 - 13.0 * s70) / 900.0 * dpdx;
    points[0]  = p0;
    points[1]  = -dpdx * x1 + p0;
    points[2]  = dpdx * x1 + p0;
    points[3]  = -dpdx * x2 + p0;
    points[4]  = dpdx * x2 + p0;
    weights[0] = w0;
    weights[1] = w1;
    weights[2] = w1;
    weights[3] = w2;
    weights[4] = w2;
  } else if (order == 8) {
    static constexpr double kX[4] = {
        0.183434642495649805,
        0.525532409916328986,
        0.796666477413626740,
        0.960289856497536232,
    };
    static constexpr double kW[4] = {
        0.362683783378361983,
        0.313706645877887287,
        0.222381034453374471,
        0.101228536290376259,
    };
    for (int i = 0; i < 4; i++) {
      points[2 * i + 0]  = -dpdx * kX[i] + p0;
      points[2 * i + 1]  = dpdx * kX[i] + p0;
      weights[2 * i + 0] = kW[i] * dpdx;
      weights[2 * i + 1] = kW[i] * dpdx;
    }
  } else {
    throw mjCError(nullptr,
                   "Unsupported integration order %d (expected 1, 2, 3, 4, 5, or 8).",
                   nullptr,
                   order);
  }
}

// evaluate 1-dimensional basis function
double phi(const double s, const int i, const int order) {
  if (order == 1) {
    return i == 0 ? 1 - s : s;
  } else if (order == 2) {
    switch (i) {
      case 0:
        return 2 * s * s - 3 * s + 1;
      case 1:
        return 4 * (s - s * s);
      case 2:
        return 2 * s * s - s;
      default:
        throw mjCError(nullptr, "invalid index %d", nullptr, i);
    }
  } else {
    throw mjCError(nullptr, "Order must be 1 or 2.");
  }
}

// evaluate gradient of 1-dimensional basis function
double dphi(const double s, const int i, const int order) {
  if (order == 1) {
    return i == 0 ? -1 : 1;
  } else if (order == 2) {
    switch (i) {
      case 0:
        return 4 * s - 3;
      case 1:
        return 4 * (1 - 2 * s);
      case 2:
        return 4 * s - 1;
      default:
        throw mjCError(nullptr, "invalid index %d, must be 0, 1, or 2", nullptr, i);
    }
  } else {
    throw mjCError(nullptr, "Order must be 1 or 2.");
  }
}

typedef std::array<std::array<double, 3>, 3> Matrix;

// symmetrize a tensor
Matrix inline sym(const Matrix& tensor) {
  Matrix eps;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) { eps[i][j] = (tensor[i][j] + tensor[j][i]) / 2; }
  }
  return eps;
}

// compute tensor inner product
Matrix inline inner(const Matrix& tensor1, const Matrix& tensor2) {
  Matrix inner;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      inner[i][j] = tensor1[i][0] * tensor2[0][j] +
                    tensor1[i][1] * tensor2[1][j] +
                    tensor1[i][2] * tensor2[2][j];
    }
  }
  return inner;
}

// compute trace of a tensor
double inline trace(const Matrix& tensor) {
  return tensor[0][0] + tensor[1][1] + tensor[2][2];
}


// Finite Cell Method (FCM) subcell quadrature parameters
constexpr int    kFcmSubdiv   = 2;
constexpr double kFcmAlphaMin = 1e-6;
// minimum fraction of the full-cell nodal mass weight (w_full) assigned to
// each node of an active cut cell: prevents near-zero nodal mass and inertia
// and bounds the generalized eigenvalue ratio K_ii / m_i on sliver cells
constexpr double kFcmMassMin = 2e-2;


// build composite Gauss-Legendre rule on [0, 1] with kFcmSubdiv panels of order + 1 points
void CompositeGaussLegendre(int order, double* qpts, double* qwts) {
  int nbasis = order + 1;
  for (int sub = 0; sub < kFcmSubdiv; sub++) {
    quadratureGaussLegendre(qpts + sub * nbasis,
                            qwts + sub * nbasis,
                            nbasis,
                            static_cast<double>(sub) / kFcmSubdiv,
                            static_cast<double>(sub + 1) / kFcmSubdiv);
  }
}


// compute the linear stiffness matrix for a 3D hexahedral element
void inline ComputeLinearStiffness(std::vector<double>&       K,
                                   const double*              pos,
                                   double                     E,
                                   double                     nu,
                                   int                        order,
                                   const std::vector<double>* alphas = nullptr) {
  int nbasis = order + 1;
  int n      = pow(nbasis, 3);
  int ndof   = 3 * n;

  // compute element transformation
  double dx      = (pos + 3 * (n - 1))[0] - pos[0];
  double dy      = (pos + 3 * (n - 1))[1] - pos[1];
  double dz      = (pos + 3 * (n - 1))[2] - pos[2];
  double detJ    = dx * dy * dz;
  double invJ[3] = {1.0 / dx, 1.0 / dy, 1.0 / dz};

  // compute stiffness matrix
  std::vector<std::array<double, 3>> F(n);
  double                             la = E * nu / (1 + nu) / (1 - 2 * nu);
  double                             mu = E / (2 * (1 + nu));

  if (alphas && !alphas->empty()) {
    int                 nq_axis = kFcmSubdiv * nbasis;
    std::vector<double> points(nq_axis);
    std::vector<double> weight(nq_axis);
    CompositeGaussLegendre(order, points.data(), weight.data());

    // precompute 1D basis function values and derivatives at quadrature points
    std::vector<double> phi_tab(nbasis * nq_axis);
    std::vector<double> dphi_tab(nbasis * nq_axis);
    for (int b = 0; b < nbasis; b++) {
      for (int p = 0; p < nq_axis; p++) {
        phi_tab[b * nq_axis + p]  = phi(points[p], b, order);
        dphi_tab[b * nq_axis + p] = dphi(points[p], b, order);
      }
    }

    // accumulate integrated gradient outer products G[i * n + j][a][b] for j >=
    // i
    std::vector<Matrix> G(n * n);
    for (auto& m : G) { m.fill({0, 0, 0}); }

    int q_idx = 0;
    for (int ps = 0; ps < nq_axis; ps++) {
      for (int pt = 0; pt < nq_axis; pt++) {
        for (int pu = 0; pu < nq_axis; pu++) {
          double alpha = (*alphas)[q_idx++];
          double dvol  = weight[ps] * weight[pt] * weight[pu] * detJ * alpha;
          int    dof   = 0;

          for (int bx = 0; bx < nbasis; bx++) {
            double ph_s  = phi_tab[bx * nq_axis + ps];
            double dph_s = invJ[0] * dphi_tab[bx * nq_axis + ps];
            for (int by = 0; by < nbasis; by++) {
              double ph_t  = phi_tab[by * nq_axis + pt];
              double dph_t = invJ[1] * dphi_tab[by * nq_axis + pt];
              double st_x  = dph_s * ph_t;
              double st_y  = ph_s * dph_t;
              double st_z  = ph_s * ph_t * invJ[2];
              for (int bz = 0; bz < nbasis; bz++) {
                double ph_u  = phi_tab[bz * nq_axis + pu];
                double dph_u = dphi_tab[bz * nq_axis + pu];
                F[dof++]     = {st_x * ph_u, st_y * ph_u, st_z * dph_u};
              }
            }
          }

          for (int i = 0; i < n; i++) {
            double f0 = dvol * F[i][0];
            double f1 = dvol * F[i][1];
            double f2 = dvol * F[i][2];
            for (int j = i; j < n; j++) {
              Matrix& gij  = G[i * n + j];
              gij[0][0]   += f0 * F[j][0];
              gij[0][1]   += f0 * F[j][1];
              gij[0][2]   += f0 * F[j][2];
              gij[1][0]   += f1 * F[j][0];
              gij[1][1]   += f1 * F[j][1];
              gij[1][2]   += f1 * F[j][2];
              gij[2][0]   += f2 * F[j][0];
              gij[2][1]   += f2 * F[j][1];
              gij[2][2]   += f2 * F[j][2];
            }
          }
        }
      }
    }

    for (int i = 0; i < n; i++) {
      for (int j = i + 1; j < n; j++) {
        const Matrix& gij = G[i * n + j];
        Matrix&       gji = G[j * n + i];
        for (int a = 0; a < 3; a++) {
          for (int b = 0; b < 3; b++) { gji[a][b] = gij[b][a]; }
        }
      }
    }

    for (int i = 0; i < n; i++) {
      for (int j = 0; j < n; j++) {
        const Matrix& gij   = G[i * n + j];
        double        dot_g = mu * (gij[0][0] + gij[1][1] + gij[2][2]);
        for (int k = 0; k < 3; k++) {
          for (int l = 0; l < 3; l++) {
            double val = la * gij[k][l] + mu * gij[l][k] + (k == l ? dot_g : 0.0);
            K[ndof * (3 * i + k) + 3 * j + l] -= val;
          }
        }
      }
    }
    return;
  }

  // compute quadrature points for full cell
  std::vector<double> points(nbasis);  // quadrature points
  std::vector<double> weight(nbasis);  // quadrature weights
  quadratureGaussLegendre(points.data(), weight.data(), nbasis, 0, 1);

  // loop over quadrature points
  for (int ps = 0; ps < nbasis; ps++) {
    for (int pt = 0; pt < nbasis; pt++) {
      for (int pu = 0; pu < nbasis; pu++) {
        double s    = points[ps];
        double t    = points[pt];
        double u    = points[pu];
        double dvol = weight[ps] * weight[pt] * weight[pu] * detJ;
        int    dof  = 0;

        // cartesian product of basis functions
        for (int bx = 0; bx < nbasis; bx++) {
          for (int by = 0; by < nbasis; by++) {
            for (int bz = 0; bz < nbasis; bz++) {
              std::array<double, 3> gradient;
              gradient[0] = dphi(s, bx, order) * phi(t, by, order) * phi(u, bz, order);
              gradient[1] = phi(s, bx, order) * dphi(t, by, order) * phi(u, bz, order);
              gradient[2] = phi(s, bx, order) * phi(t, by, order) * dphi(u, bz, order);
              F[dof++]    = gradient;
            }
          }
        }

        if (dof != n) {  // SHOULD NOT OCCUR
          throw mjCError(nullptr, "incorrect number of basis functions");
        }

        // tensor contraction of the gradients of elastic strains
        // lambda * div(u) * div(v) + 2*mu * sym(grad(u)) : sym(grad(v))
        for (int i = 0; i < n; i++) {
          for (int j = 0; j < n; j++) {
            Matrix du;
            Matrix dv;
            du.fill({0, 0, 0});
            dv.fill({0, 0, 0});
            for (int k = 0; k < 3; k++) {
              for (int l = 0; l < 3; l++) {
                du[k][0]                           = invJ[0] * F[i][0];
                du[k][1]                           = invJ[1] * F[i][1];
                du[k][2]                           = invJ[2] * F[i][2];
                dv[l][0]                           = invJ[0] * F[j][0];
                dv[l][1]                           = invJ[1] * F[j][1];
                dv[l][2]                           = invJ[2] * F[j][2];
                K[ndof * (3 * i + k) + 3 * j + l] -= la * trace(du) * trace(dv) * dvol;
                K[ndof * (3 * i + k) + 3 * j + l] -= 2 * mu * trace(inner(sym(du), sym(dv))) * dvol;
                mjuu_zerovec(du[k].data(), 3);
                mjuu_zerovec(dv[l].data(), 3);
              }
            }
          }
        }
      }
    }
  }
}

}  // namespace


// Eigendecompose cell stiffness matrix and store scaled eigenvectors.
// K_cell is n×n stored (negative convention: K_stored = -K_physical).
// Output layout in `out`:
//   [0]: neig (as double)
//   [1 .. neig*n]: sqrt(λ_phys_i) * v_i, row-major
// Modes with eigenvalue below a relative threshold are discarded (rigid body
// modes and numerical zeros).
// Returns number of retained eigenmodes.
static int EigendecomposeStiffness(const double* K_cell_data, double* out, int ndof) {
  // copy K_cell for in-place decomposition
  std::vector<double> mat(K_cell_data, K_cell_data + ndof * ndof);
  std::vector<double> eigval(ndof);
  std::vector<double> eigvec(ndof * ndof);

  mjuu_eigendecompose(mat.data(), eigval.data(), eigvec.data(), ndof);

  // K_stored = -K_physical, so physical eigenvalue = -eigval[i]
  // retain modes where physical eigenvalue > threshold
  double max_eigval = 0;
  for (int i = 0; i < ndof; i++) { max_eigval = std::max(max_eigval, std::abs(eigval[i])); }

  double threshold = max_eigval * 1e-8;
  int    neig      = 0;
  for (int i = 0; i < ndof; i++) {
    double lambda_phys = -eigval[i];  // negate to get physical eigenvalue
    if (lambda_phys > threshold) {
      // store sqrt(λ) * eigenvector (column i of eigvec matrix)
      double  scale = std::sqrt(lambda_phys);
      double* w     = out + 1 + neig * ndof;
      for (int j = 0; j < ndof; j++) { w[j] = scale * eigvec[j * ndof + i]; }
      neig++;
    }
  }

  out[0] = static_cast<double>(neig);
  return neig;
}


//------------------ class mjCFlex implementation --------------------------------------------------

// constructor
mjCFlex::mjCFlex(mjCModel* _model, mjCDef* _def) {
  mjs_defaultFlex(&spec);
  elemtype = mjOBJ_FLEX;

  // clear internal variables
  nvert       = 0;
  nnode       = 0;
  nedge       = 0;
  nelem       = 0;
  plasticadr_ = -1;
  plasticnum_ = 0;
  rigid       = false;
  centered    = false;

  // reset to default if given
  if (_def) { *this = _def->Flex(); }

  // set model, def
  model = _model;
  if (_model) compiler = &_model->spec.compiler;
  classname = (_def ? _def->name : (_model ? "main" : ""));

  PointToLocal();
  CopyFromSpec();
}


mjCFlex::mjCFlex(const mjCFlex& other) {
  *this = other;
}


mjCFlex& mjCFlex::operator=(const mjCFlex& other) {
  if (this != &other) {
    this->spec                    = other.spec;
    *static_cast<mjCFlex_*>(this) = static_cast<const mjCFlex_&>(other);
    *static_cast<mjsFlex*>(this)  = static_cast<const mjsFlex&>(other);
    plasticadr_                   = -1;
    plasticnum_                   = 0;
  }
  PointToLocal();
  return *this;
}


void mjCFlex::ResetId() {
  id          = -1;
  plasticadr_ = -1;
  plasticnum_ = 0;
}


void mjCFlex::ForgetKeyframes(const std::vector<std::string>& names, bool keep) {
  for (auto it = plastic_.begin(); it != plastic_.end();) {
    bool found = std::find(names.begin(), names.end(), it->first) != names.end();
    if (found != keep) {
      it = plastic_.erase(it);
    } else {
      ++it;
    }
  }
}

int mjCFlex::PlasticNum() const {
  bool compiled  = !stiffness.empty() || !bending.empty();
  bool is_interp = compiled ? interpolated : !spec_nodebody_.empty();
  if (is_interp) {
    double yld0 = compiled ? stressyield[0] : spec.stressyield[0];
    double yld1 = compiled ? stressyield[1] : spec.stressyield[1];
    double yng  = compiled ? young : spec.young;
    int    el2d = compiled ? elastic2d : spec.elastic2d;
    double thk  = compiled ? thickness : spec.thickness;
    if (yng <= 0) { return 0; }
    bool strain_eq = has_strain_eq;
    if (!strain_eq && model) {
      for (auto* equality : model->Equalities()) {
        if (equality->spec.type == mjEQ_FLEXSTRAIN && *equality->spec.name1 == name) {
          strain_eq = true;
          break;
        }
      }
    }
    int cx = spec.cellcount[0], cy = spec.cellcount[1], cz = spec.cellcount[2];
    if (cx <= 0 || cy <= 0 || cz <= 0) { return 0; }
    if (el2d == 0) {
      if (yld0 <= 0 || strain_eq) { return 0; }
      return 6 * cx * cy * cz;
    }
    if (thk <= 0) { return 0; }
    if (compiled) {
      int mode = PlasticMode();
      int nq   = NumCells();
      int pnum = 0;
      if (mode & 2) { pnum += 3 * (2 * nq); }
      if (mode & 1) { pnum += 3 * nq; }
      return pnum;
    }
    int ord = spec.order > 0 ? spec.order : 1;
    int ex = cx * ord, ey = cy * ord, ez = cz * ord;
    int nquad = 2 * (ex * ey + ey * ez + ex * ez);
    int pnum  = 0;
    if ((el2d & 2) && yld0 > 0) { pnum += 3 * (2 * nquad); }
    if ((el2d & 1) && yld1 > 0) { pnum += 3 * nquad; }
    return pnum;
  }
  if (compiled) {
    // 1D flexes: open DER rod chains store 6*nedge (t, u) reference frames followed by nhinge
    // unwrapped reference twists, plus 3*nhinge (w1_p, w2_p, dtheta_p) when plastic; non-DER 1D
    // rods store nvert curvature offsets followed by nedge dihedral torsion offsets when plastic
    if (dim == 1) {
      if (bending.empty()) { return 0; }
      bool is_der = bending.size() >= 1 + mjROD_HINGE_SIZE &&
                    bending[0] > 0 &&
                    bending[1 + 3] < 0 &&
                    (bending[1 + 9] != 0 ||
                     bending[1 + 7] >= 0 ||
                     bending[1 + mjROD_HINGE_SIZE * ((int)bending[0] - 1) + 7] >= 0);
      if (is_der) {
        int nhinge = (int)bending[0];
        return 6 * (nhinge + 1) + nhinge + ((PlasticMode() & 1) ? 3 * nhinge : 0);
      }
      return (PlasticMode() & 1) ? (nvert + nedge) : 0;
    }
    return PlasticStretchNum() + (PlasticMode() & 1 ? nedge : 0);
  }
  bool rgd = !spec_vert_.empty() && spec_vertbody_.size() == 1;
  if (!rgd && spec.dim == 1 && spec.young > 0 && spec_nodebody_.empty()) {
    bool has_twist = false;
    if (model) {
      // flexcomp names the per-edge twist hinges <name>_twist_0, ..., <name>_twist, omitting the
      // first for a clamped root and the last for a clamped tail
      auto is_twist_body = [&](const mjCBase* obj) {
        if (!obj) { return false; }
        const mjCBody* body = static_cast<const mjCJoint*>(obj)->body;
        return body &&
               body->parent == model->Bodies()[0] &&
               body->joints.size() == 1 &&
               body->geoms.empty() &&
               body->bodies.empty();
      };
      for (const char* suffix : {"_twist", "_twist_0", "_twist_1"}) {
        const mjCBase* twist =
            !name.empty() ? model->FindObject(mjOBJ_JOINT, name + suffix) : nullptr;
        if (is_twist_body(twist) && static_cast<const mjCJoint*>(twist)->spec.type == mjJNT_HINGE) {
          has_twist = true;
        }
      }
    }
    int nvert_u = spec_vert_.empty() ? (int)spec_vertbody_.size() : (int)spec_vert_.size() / 3;
    if (nvert_u <= 0 || spec_elem_.size() < 4 || spec_elem_.size() % 2 != 0) { return 0; }
    for (int v : spec_elem_) {
      if (v < 0 || v >= nvert_u) { return 0; }
    }
    if (spec.section == mjFLEXSECTION_BOX || has_twist) {
      std::vector<int> chain_verts;
      if (ExtractOpenRodChainElem(nvert_u, spec_elem_, chain_verts)) {
        int nedge_u = static_cast<int>(chain_verts.size()) - 1;
        int nhinge  = nedge_u - 1;
        return 6 * nedge_u + nhinge + (spec.stressyield[1] > 0 ? 3 * nhinge : 0);
      }
    }
    if (spec.stressyield[1] > 0) {
      std::unordered_set<std::pair<int, int>, PairHash> unique_edges;
      std::vector<int>                                  deg(nvert_u, 0);
      for (size_t i = 0; i < spec_elem_.size(); i += 2) {
        int u = spec_elem_[i], v = spec_elem_[i + 1];
        if (u == v) { continue; }
        if (unique_edges.insert({std::min(u, v), std::max(u, v)}).second) {
          deg[u]++;
          deg[v]++;
        }
      }
      bool has_hinge = false;
      for (int d : deg) {
        if (d == 2) {
          has_hinge = true;
          break;
        }
      }
      if (has_hinge) { return nvert_u + (int)unique_edges.size(); }
    }
    return 0;
  }
  if (rgd || !spec_nodebody_.empty() || spec.dim < 2 || spec.young <= 0) { return 0; }
  int  pnum = PlasticStretchNum();
  bool bend =
      spec.dim == 2 && spec.thickness > 0 && (spec.elastic2d & 1) && spec.stressyield[1] > 0;
  if (bend) {
    int num_elem = (int)spec_elem_.size() / (spec.dim + 1);
    std::unordered_set<std::pair<int, int>, PairHash> unique_edges;
    for (int f = 0; f < num_elem; f++) {
      const int* v = spec_elem_.data() + 3 * f;
      for (int e = 0; e < 3; e++) {
        int v0 = v[eledge[1][e][0]];
        int v1 = v[eledge[1][e][1]];
        unique_edges.insert({std::min(v0, v1), std::max(v0, v1)});
      }
    }
    pnum += (int)unique_edges.size();
  }
  return pnum;
}

// number of stretching plastic state entries of a non-interpolated or shell-cage flex, compiled
// or not; they come first, followed by the bending entries
int mjCFlex::PlasticStretchNum() const {
  if (!stiffness.empty() || !bending.empty()) {
    if (interpolated) { return elastic2d && (PlasticMode() & 2) ? 3 * (2 * NumCells()) : 0; }
    return (PlasticMode() & 2) ? (dim == 2 ? 3 : 6) * nelem : 0;
  }
  if (!spec_nodebody_.empty()) {
    if (!spec.elastic2d ||
        !(spec.elastic2d & 2) ||
        spec.young <= 0 ||
        spec.thickness <= 0 ||
        spec.stressyield[0] <= 0) {
      return 0;
    }
    int cx = spec.cellcount[0], cy = spec.cellcount[1], cz = spec.cellcount[2];
    if (cx <= 0 || cy <= 0 || cz <= 0) { return 0; }
    int ord = spec.order > 0 ? spec.order : 1;
    int ex = cx * ord, ey = cy * ord, ez = cz * ord;
    int nquad = 2 * (ex * ey + ey * ez + ex * ez);
    return 3 * (2 * nquad);
  }
  bool rgd = !spec_vert_.empty() && spec_vertbody_.size() == 1;
  if (rgd || spec.young <= 0 || spec.stressyield[0] <= 0) { return 0; }
  bool shell = spec.dim == 2 && spec.thickness > 0 && spec.elastic2d >= 2;
  if (!shell && spec.dim != 3) { return 0; }
  return (spec.dim == 2 ? 3 : 6) * ((int)spec_elem_.size() / (spec.dim + 1));
}

// plastic modes of a compiled flex (1: bending, 2: stretching): a mode has plastic state,
// stretching first, if and only if its yield strain is positive
int mjCFlex::PlasticMode() const {
  if (rigid) { return 0; }
  if (interpolated && !elastic2d) { return PlasticNum() > 0 ? 2 : 0; }
  int  mode        = 0;
  bool has_stretch = false;
  if (interpolated) {
    int nce = 2 * NumCells();
    for (int t = 0; t < nce && 21 * t < static_cast<int>(stiffness.size()); t++) {
      if (stiffness[21 * t] != 0) {
        has_stretch = true;
        break;
      }
    }
  } else if (dim >= 2 && !stiffness.empty() && stiffness[0] != 0) {
    has_stretch = true;
  }
  if (has_stretch && stressyield[0] > 0) { mode |= 2; }
  if ((dim == 2 || elastic2d) && !bending.empty() && thickness > 0 && stressyield[1] > 0) {
    mode |= 1;
  }
  if (dim == 1 && !interpolated && !bending.empty() && stressyield[1] > 0) { mode |= 1; }
  return mode;
}

void mjCFlex::PointToLocal() {
  spec.element      = static_cast<mjsElement*>(this);
  spec.material     = &spec_material_;
  spec.vertbody     = &spec_vertbody_;
  spec.nodebody     = &spec_nodebody_;
  spec.vert         = &spec_vert_;
  spec.node         = &spec_node_;
  spec.texcoord     = &spec_texcoord_;
  spec.elemtexcoord = &spec_elemtexcoord_;
  spec.elem         = &spec_elem_;
  spec.info         = &info;
  material          = nullptr;
  vertbody          = nullptr;
  nodebody          = nullptr;
  vert              = nullptr;
  node              = nullptr;
  texcoord          = nullptr;
  elemtexcoord      = nullptr;
  elem              = nullptr;
}


void mjCFlex::NameSpace(const mjCModel* m) {
  mjCBase::NameSpace(m);
  for (auto& bodyname : spec_vertbody_) {
    if (!bodyname.empty() && bodyname != "world") { bodyname = m->prefix + bodyname + m->suffix; }
  }
  for (auto& bodyname : spec_nodebody_) {
    if (!bodyname.empty() && bodyname != "world") { bodyname = m->prefix + bodyname + m->suffix; }
  }
  if (model != m) {
    for (auto& mat : spec_material_) {
      if (!mat.empty()) { mat = m->prefix + mat + m->suffix; }
    }
  }
}


bool mjCFlex::HasTreeReference() const {
  auto intree = [](const std::string& bodyname) {
    return !bodyname.empty() && bodyname != "world";
  };
  return std::any_of(spec_vertbody_.begin(), spec_vertbody_.end(), intree) ||
         std::any_of(spec_nodebody_.begin(), spec_nodebody_.end(), intree);
}


void mjCFlex::CopyFromSpec() {
  *static_cast<mjsFlex*>(this) = spec;

  spec.info     = &info;
  material_     = spec_material_;
  vertbody_     = spec_vertbody_;
  nodebody_     = spec_nodebody_;
  vert_         = spec_vert_;
  node_         = spec_node_;
  texcoord_     = spec_texcoord_;
  elemtexcoord_ = spec_elemtexcoord_;
  elem_         = spec_elem_;

  // clear precompiled asset. TODO: use asset cache
  nedge = 0;
  edge.clear();
  shell.clear();

  // clear state derived by a previous compile: the spec may have changed since
  // (e.g. elastic2d, young, vertices, elements or its equality constraints)
  flaps.clear();
  stiffness.clear();
  bending.clear();
  cell_empty.clear();
  cell_full.clear();
  cell_vol.clear();
  cell_alphas.clear();
  has_strain_eq = false;
  rigid         = false;
  centered      = false;
}


bool mjCFlex::HasTexcoord() const {
  return !texcoord_.empty();
}


void mjCFlex::ResolveReferences(const mjCModel* m) {
  interpolated = !nodebody_.empty();
  vertbodyid.clear();
  nodebodyid.clear();
  for (const auto& vertbody : vertbody_) {
    mjCBody* pbody = static_cast<mjCBody*>(m->FindObject(mjOBJ_BODY, vertbody));
    if (pbody) {
      vertbodyid.push_back(pbody->id);
    } else {
      throw mjCError(this, "unknown body '%s' in flex", vertbody.c_str());
    }
  }
  for (const auto& nodebody : nodebody_) {
    mjCBase* pbody = m->FindObject(mjOBJ_BODY, nodebody);
    if (pbody) {
      nodebodyid.push_back(pbody->id);
    } else {
      throw mjCError(this, "unknown body '%s' in flex", nodebody.c_str());
    }
  }
}


// gauge of the lowest frame or body which contains the bodies of the vertices and nodes
mjCGauge mjCFlex::BodyGauge() const {
  std::vector<const mjCBase*> bodies;
  for (const std::vector<std::string>* names : {&spec_vertbody_, &spec_nodebody_}) {
    for (const std::string& bodyname : *names) {
      if (const mjCBase* body = model->FindObject(mjOBJ_BODY, bodyname)) { bodies.push_back(body); }
    }
  }
  return LowestContainerGauge(bodies);
}


// scale the compiled copy: vertex and node positions, given in the coordinates of their bodies, by
// the gauges of those bodies, and the properties of the flex by the gauge of the lowest frame or
// body which contains them all
void mjCFlex::ApplyGauge() {
  auto points = [&](std::vector<double>& pos, const std::vector<int>& bodyid) {
    for (int i = 0; i < pos.size() / 3 && !bodyid.empty(); i++) {
      int b = bodyid[bodyid.size() == 1 ? 0 : i];
      model->Bodies()[b]->ContentGauge().Point(pos.data() + 3 * i);
    }
  };
  points(vert_, vertbodyid);
  points(node_, nodebodyid);

  const mjCGauge g = BodyGauge();
  if (g.IsIdentity()) { return; }
  const double fl  = g.Shape(1);
  radius          *= fl;
  thickness       *= fl;
  sectionsize[0]  *= fl;
  sectionsize[1]  *= fl;
  margin          *= fl;
  gap             *= fl;
  adhesion        *= g.Force(-1, 1);
  solimp[2]       *= fl;
  friction[1]     *= fl;
  friction[2]     *= fl;
  young           *= g.Force(-1, 1);
  shear           *= g.Force(-1, 1);
  viscosity       *= g.Force(-1, 1);
  restdensity     *= g.Shape(-3, 1);
  edgestiffness   *= g.Force(0, 1);
  edgedamping     *= g.Force(0, 1);
}


// Mirrors mj_flexSimple: only fixed-frame XYZ translations use the cached bending factor.
bool mjCFlex::IsSimple() const {
  for (int bid : vertbodyid) {
    const mjCBody* weld = model->Bodies()[model->Bodies()[bid]->weldid];
    if (!weld->joints.empty()) {
      if (weld->joints.size() != 3) return false;
      for (int j = 0; j < 3; j++) {
        const mjCJoint* joint = weld->joints[j];
        if (joint->type != mjJNT_SLIDE) return false;
        for (int k = 0; k < 3; k++) {
          // Match the precision of the engine's compiled axes, including in float builds.
          if (std::abs(static_cast<mjtNum>(joint->axis[k]) - (j == k)) > mjEPS) return false;
        }
      }
    }
    for (const mjCBody* ancestor = weld->parent; ancestor; ancestor = ancestor->parent) {
      if (!ancestor->joints.empty()) return false;
    }
  }
  return true;
}


namespace {

struct CacheDigest128 {
  std::uint64_t h1 = 14695981039346656037ULL;
  std::uint64_t h2 = 0x517cc1b727220a95ULL;

  void MixBytes(const void* data, std::size_t n) {
    const auto* p = static_cast<const std::uint8_t*>(data);
    for (std::size_t i = 0; i < n; ++i) {
      h1 = (h1 ^ p[i]) * 1099511628211ULL;
      h2 = (h2 ^ static_cast<std::uint64_t>(p[i] + 0x9eU)) * 0xd6e8feb86659fd93ULL;
    }
    h1 ^= h1 >> 31;
    h2 ^= h2 >> 29;
  }

  template <typename T>
  void AddVal(const T& v) {
    MixBytes(&v, sizeof(v));
  }

  void AddDouble(double x) {
    double c = (x == 0.0) ? 0.0 : x;
    MixBytes(&c, sizeof(c));
  }

  void AddDoubleVec(const std::vector<double>& v) {
    AddVal(v.size());
    for (double x : v) { AddDouble(x); }
  }

  void AddBoolVec(const std::vector<bool>& v) {
    AddVal(v.size());
    for (bool b : v) {
      std::uint8_t c = b ? 1 : 0;
      AddVal(c);
    }
  }

  template <typename T>
  void AddPodVec(const std::vector<T>& v) {
    AddVal(v.size());
    if (!v.empty()) { MixBytes(v.data(), v.size() * sizeof(T)); }
  }

  std::string Format(const char* prefix) const {
    char suffix[40];
    std::snprintf(suffix,
                  sizeof(suffix),
                  "#%016llx%016llx",
                  static_cast<unsigned long long>(h1),
                  static_cast<unsigned long long>(h2));
    return std::string(prefix) + suffix;
  }
};

struct QuantizedPositive {
  int          exp = 0;
  std::int64_t sig = 0;

  bool operator==(const QuantizedPositive& o) const { return exp == o.exp && sig == o.sig; }
};

// quantize a positive double to ~1e-9 relative precision, folding power-of-2
// boundaries so 1.0 - 1e-15 and 1.0 map to the same representation
QuantizedPositive QuantizePositive(double x) {
  int          exp = 0;
  double       m   = std::frexp(x, &exp);  // m in [0.5, 1.0)
  std::int64_t sig = static_cast<std::int64_t>(std::llround(m * 1e9));
  if (sig >= 1000000000LL) {
    sig  = 500000000LL;
    exp += 1;
  }
  return {exp, sig};
}

// synthetic resource for content-addressed flex cache entries (never stale)
mjResource MakeFlexCacheResource(const std::string& key) {
  static constexpr mjpResourceProvider kProvider = []() {
    mjpResourceProvider provider{};
    provider.modified = [](const mjResource*, const char*) { return 0; };
    return provider;
  }();
  mjResource resource{};
  resource.name         = const_cast<char*>(key.c_str());
  resource.timestamp[0] = '\0';
  resource.provider     = &kProvider;
  return resource;
}

struct StiffnessCacheSig {
  double                           young         = 0.0;
  double                           poisson       = 0.0;
  int                              order         = 0;
  std::array<int, 3>               cellcount     = {0, 0, 0};
  bool                             has_strain_eq = false;
  std::vector<double>              nodexpos_local;
  std::vector<bool>                cell_empty;
  std::vector<std::vector<double>> cell_alphas;

  std::size_t ExtraBytes() const {
    std::size_t bytes = sizeof(double) * nodexpos_local.size() +
                        cell_empty.size() / 8 +
                        sizeof(std::vector<double>) * cell_alphas.size();
    for (const auto& alphas : cell_alphas) { bytes += sizeof(double) * alphas.size(); }
    return bytes;
  }
};

struct StiffnessCacheView {
  double                                  young;
  double                                  poisson;
  int                                     order;
  std::array<int, 3>                      cellcount;
  bool                                    has_strain_eq;
  const std::vector<double>&              nodexpos_local;
  const std::vector<bool>&                cell_empty;
  const std::vector<std::vector<double>>& cell_alphas;

  bool Matches(const StiffnessCacheSig& o) const {
    return young == o.young &&
           poisson == o.poisson &&
           order == o.order &&
           cellcount == o.cellcount &&
           has_strain_eq == o.has_strain_eq &&
           nodexpos_local == o.nodexpos_local &&
           cell_empty == o.cell_empty &&
           cell_alphas == o.cell_alphas;
  }

  std::string DigestKey() const {
    CacheDigest128 d;
    d.AddDouble(young);
    d.AddDouble(poisson);
    d.AddVal(order);
    d.AddVal(cellcount[0]);
    d.AddVal(cellcount[1]);
    d.AddVal(cellcount[2]);
    d.AddVal(static_cast<std::uint8_t>(has_strain_eq));
    d.AddDoubleVec(nodexpos_local);
    d.AddBoolVec(cell_empty);
    d.AddVal(cell_alphas.size());
    for (const auto& alphas : cell_alphas) { d.AddDoubleVec(alphas); }
    return d.Format("mjCFlex:stiffness:");
  }

  StiffnessCacheSig ToOwned() const {
    return {
        young,
        poisson,
        order,
        cellcount,
        has_strain_eq,
        nodexpos_local,
        cell_empty,
        cell_alphas,
    };
  }
};

struct CachedStiffness {
  StiffnessCacheSig   sig;
  std::vector<double> stiffness;
};

struct FcmCacheSig {
  int                              fdim            = 0;
  int                              order           = 0;
  std::array<int, 3>               cellcount       = {0, 0, 0};
  int                              ne              = 0;
  std::array<QuantizedPositive, 3> aspect          = {};
  QuantizedPositive                submicron_scale = {};
  std::vector<int>                 elems;
  std::vector<std::int64_t>        coords;

  bool operator==(const FcmCacheSig& o) const {
    return fdim == o.fdim &&
           order == o.order &&
           cellcount == o.cellcount &&
           ne == o.ne &&
           aspect == o.aspect &&
           submicron_scale == o.submicron_scale &&
           elems == o.elems &&
           coords == o.coords;
  }

  std::string DigestKey() const {
    CacheDigest128 d;
    d.AddVal(fdim);
    d.AddVal(order);
    d.AddVal(cellcount[0]);
    d.AddVal(cellcount[1]);
    d.AddVal(cellcount[2]);
    d.AddVal(ne);
    for (const auto& q : aspect) {
      d.AddVal(q.exp);
      d.AddVal(q.sig);
    }
    d.AddVal(submicron_scale.exp);
    d.AddVal(submicron_scale.sig);
    d.AddPodVec(elems);
    d.AddPodVec(coords);
    return d.Format("mjCFlex:fcm:");
  }

  std::size_t ExtraBytes() const {
    return sizeof(int) * elems.size() + sizeof(std::int64_t) * coords.size();
  }
};

struct CachedFcmGeometry {
  FcmCacheSig                      sig;
  std::vector<bool>                cell_empty;
  std::vector<bool>                cell_full;
  std::vector<double>              cell_vol;
  std::vector<std::vector<double>> cell_alphas;
};

// build canonical FCM signature preserving aspect ratio and triangle winding;
// returns false if inputs are out of quantizable range so caching is skipped
bool BuildFcmCacheSig(const double* vpos,
                      const int*    elems,
                      int           ne,
                      int           fdim,
                      int           order,
                      const int     cellcount[3],
                      const double  minmax[6],
                      FcmCacheSig*  out) {
  if (fdim < 1 || fdim > 3) { return false; }
  double dx = minmax[3] - minmax[0];
  double dy = minmax[4] - minmax[1];
  double dz = minmax[5] - minmax[2];
  if (!std::isfinite(dx) ||
      !std::isfinite(dy) ||
      !std::isfinite(dz) ||
      dx <= mjMINVAL ||
      dy <= mjMINVAL ||
      dz <= mjMINVAL) {
    return false;
  }
  double max_ext = std::max({dx, dy, dz});
  int    nvpe    = fdim + 1;
  int    max_vid = -1;
  for (int i = 0; i < ne * nvpe; ++i) {
    if (elems[i] < 0) { return false; }
    if (elems[i] > max_vid) { max_vid = elems[i]; }
  }

  out->fdim      = fdim;
  out->order     = std::max(1, order);
  out->cellcount = {cellcount[0], cellcount[1], cellcount[2]};
  out->ne        = ne;
  out->aspect    = {
      QuantizePositive(dx / max_ext),
      QuantizePositive(dy / max_ext),
      QuantizePositive(dz / max_ext),
  };
  // IsClosedSurfaceMesh (fdim == 2) and integrate_tet_collection (fdim >= 2)
  // clamp their weld scale floor to 1e-6; distinguish tiny sub-micron meshes
  // from uniformly scaled >= 1e-6 copies
  out->submicron_scale =
      (fdim >= 2 && max_ext < 1e-6) ? QuantizePositive(max_ext) : QuantizedPositive{};

  double inv_d[3] = {1.0 / dx, 1.0 / dy, 1.0 / dz};
  out->elems.clear();
  out->elems.reserve(static_cast<std::size_t>(ne) * nvpe);
  out->coords.clear();
  std::vector<int> remap(static_cast<std::size_t>(max_vid) + 1, -1);
  int              next_id = 0;

  for (int e = 0; e < ne; ++e) {
    int vids[4];
    for (int v = 0; v < nvpe; ++v) { vids[v] = elems[e * nvpe + v]; }
    if (fdim == 3) { std::sort(vids, vids + 4); }
    for (int v = 0; v < nvpe; ++v) {
      int vid = vids[v];
      int rid = remap[vid];
      if (rid < 0) {
        std::int64_t qc[3];
        for (int d = 0; d < 3; ++d) {
          double u = (vpos[3 * vid + d] - minmax[d]) * inv_d[d];
          if (!std::isfinite(u) || std::abs(u) > 1e8) { return false; }
          qc[d] = static_cast<std::int64_t>(std::llround(u * 1e9));
        }
        rid        = next_id++;
        remap[vid] = rid;
        out->coords.push_back(qc[0]);
        out->coords.push_back(qc[1]);
        out->coords.push_back(qc[2]);
      }
      out->elems.push_back(rid);
    }
  }
  return true;
}

bool LoadFcmFromCache(mjCCache*                         cache,
                      const std::string&                key,
                      const FcmCacheSig&                sig,
                      std::vector<bool>&                cell_empty,
                      std::vector<bool>&                cell_full,
                      std::vector<double>&              cell_vol,
                      std::vector<std::vector<double>>& cell_alphas) {
  auto load_fn = [&](const void* data) {
    const auto* cached = static_cast<const CachedFcmGeometry*>(data);
    if (!(cached->sig == sig)) { return false; }
    cell_empty  = cached->cell_empty;
    cell_full   = cached->cell_full;
    cell_vol    = cached->cell_vol;
    cell_alphas = cached->cell_alphas;
    return true;
  };
  mjResource dummy_resource = MakeFlexCacheResource(key);
  return cache->PopulateData(key, &dummy_resource, load_fn, &mjCCacheTag::kFlexFcm);
}

void StoreFcmInCache(mjCCache*                               cache,
                     const std::string&                      key,
                     FcmCacheSig&&                           sig,
                     const std::vector<bool>&                cell_empty,
                     const std::vector<bool>&                cell_full,
                     const std::vector<double>&              cell_vol,
                     const std::vector<std::vector<double>>& cell_alphas) {
  if (!cache || cache->Capacity() == 0 || cell_empty.empty()) return;

  auto* cached        = new CachedFcmGeometry();
  cached->sig         = std::move(sig);
  cached->cell_empty  = cell_empty;
  cached->cell_full   = cell_full;
  cached->cell_vol    = cell_vol;
  cached->cell_alphas = cell_alphas;

  std::size_t size = sizeof(*cached) +
                     cached->sig.ExtraBytes() +
                     cell_empty.size() / 8 +
                     cell_full.size() / 8 +
                     sizeof(double) * cell_vol.size() +
                     sizeof(std::vector<double>) * cell_alphas.size();
  for (const auto& alphas : cell_alphas) { size += sizeof(double) * alphas.size(); }

  std::shared_ptr<const void> cached_data(cached, [](const void* data) {
    delete static_cast<const CachedFcmGeometry*>(data);
  });

  mjResource dummy_resource = MakeFlexCacheResource(key);
  cache->Insert("", key, &dummy_resource, cached_data, size, &mjCCacheTag::kFlexFcm);
}

StiffnessCacheView MakeStiffnessView(double                                  young,
                                     double                                  poisson,
                                     int                                     order,
                                     const int                               cellcount[3],
                                     bool                                    has_strain_eq,
                                     const std::vector<double>&              nodexpos_local,
                                     const std::vector<bool>&                cell_empty,
                                     const std::vector<std::vector<double>>& cell_alphas) {
  return {
      has_strain_eq ? 1e1 : young,
      has_strain_eq ? 0.3 : poisson,
      order,
      {cellcount[0], cellcount[1], cellcount[2]},
      has_strain_eq,
      nodexpos_local,
      cell_empty,
      cell_alphas,
  };
}

}  // namespace


bool mjCFlex::LoadCachedStiffness(const std::vector<double>& nodexpos_local) {
  mjCCache* cache = reinterpret_cast<mjCCache*>(mj_getCache()->impl_);
  if (!cache || cache->Capacity() == 0) return false;

  StiffnessCacheView view = MakeStiffnessView(young,
                                              poisson,
                                              spec.order,
                                              spec.cellcount,
                                              has_strain_eq,
                                              nodexpos_local,
                                              cell_empty,
                                              cell_alphas);

  std::string key     = view.DigestKey();
  auto        load_fn = [this, &view](const void* data) {
    const auto* cached = static_cast<const CachedStiffness*>(data);
    if (!view.Matches(cached->sig)) { return false; }
    stiffness = cached->stiffness;
    return true;
  };

  mjResource dummy_resource = MakeFlexCacheResource(key);
  return cache->PopulateData(key, &dummy_resource, load_fn, &mjCCacheTag::kFlexStiffness);
}


void mjCFlex::CacheStiffness(const std::vector<double>& nodexpos_local) {
  mjCCache* cache = reinterpret_cast<mjCCache*>(mj_getCache()->impl_);
  if (!cache || cache->Capacity() == 0 || stiffness.empty()) return;

  StiffnessCacheView view = MakeStiffnessView(young,
                                              poisson,
                                              spec.order,
                                              spec.cellcount,
                                              has_strain_eq,
                                              nodexpos_local,
                                              cell_empty,
                                              cell_alphas);

  auto*       cached = new CachedStiffness{view.ToOwned(), stiffness};
  std::string key    = view.DigestKey();
  std::size_t size = sizeof(*cached) + cached->sig.ExtraBytes() + sizeof(double) * stiffness.size();

  std::shared_ptr<const void> cached_data(cached, [](const void* data) {
    delete static_cast<const CachedStiffness*>(data);
  });

  mjResource dummy_resource = MakeFlexCacheResource(key);
  cache->Insert("", key, &dummy_resource, cached_data, size, &mjCCacheTag::kFlexStiffness);
}


// compiler
void mjCFlex::Compile(const mjVFS* vfs) {
  CopyFromSpec();
  interpolated = !nodebody_.empty();

  // set nelem; check sizes
  if (dim < 0 || dim > 3) { throw mjCError(this, "dim must be 0, 1, 2 or 3"); }
  if (condim != 1 && condim != 3 && condim != 4 && condim != 6) {
    throw mjCError(this, "invalid condim in flex");
  }
  if (!std::isfinite(adhesion) || adhesion < 0 || !std::isfinite(static_cast<mjtNum>(adhesion))) {
    throw mjCError(this, "flex adhesion must be finite and non-negative");
  }
  if (!std::isfinite(gap) || gap < 0 || !std::isfinite(static_cast<mjtNum>(gap))) {
    throw mjCError(this, "flex gap must be finite and non-negative");
  }
  if (adhesionside < 0 || adhesionside > 2) {
    throw mjCError(this, "flex adhesionside must be 0 (both), 1 (pos), or 2 (neg)");
  }
  if (elem_.empty()) { throw mjCError(this, "elem is empty"); }
  if (elem_.size() % (dim + 1)) { throw mjCError(this, "elem size must be multiple of (dim+1)"); }
  if (vertbody_.empty() && !interpolated) {
    throw mjCError(this, "vertbody and nodebody are both empty");
  }
  if (vert_.size() % 3) { throw mjCError(this, "vert size must be a multiple of 3"); }
  if (dim == 0) {
    if (radius <= 0) { throw mjCError(this, "dim=0 flex requires positive radius"); }
    if (interpolated || spec.order > 0) {
      throw mjCError(this, "dim=0 flex does not support interpolation");
    }
    if (elastic2d) { throw mjCError(this, "2d elasticity is not supported for dim=0 flex"); }
    if (elastic3d) { throw mjCError(this, "3d elasticity is not supported for dim=0 flex"); }
    if (young > 0 || shear > 0 || damping > 0) {
      throw mjCError(this, "elasticity is not supported for dim=0 flex");
    }
    if (edgestiffness != 0 || edgedamping != 0) {
      throw mjCError(this, "edge stiffness and damping are not supported for dim=0 flex");
    }
    if (stressyield[0] > 0 || stressyield[1] > 0) {
      throw mjCError(this, "yield is not supported for dim=0 flex");
    }
  }
  if (edgestiffness != 0 && dim > 1) {
    throw mjCError(this, "edge stiffness only available for dim=1, please use <elasticity>");
  }
  nelem = (int)elem_.size() / (dim + 1);

  // elastic2d checks
  if (elastic2d) {
    if (thickness <= 0) { throw mjCError(this, "2d elasticity requires positive thickness"); }
    if (poisson < 0.0 || poisson >= 0.5) {
      throw mjCError(this, "Poisson ratio must be in [0, 0.5)");
    }
    if (dim < 2 || (dim != 2 && !interpolated)) {
      throw mjCError(this, "2d elasticity requires 2d flex");
    }
  }

  // elastic3d checks
  if (elastic3d < 0 || elastic3d > 1) {
    throw mjCError(this, "elastic3d must be 0 (StVK) or 1 (SNH)");
  }
  if (elastic3d == 1 && (dim != 3 || interpolated)) {
    throw mjCError(this, "stable Neo-Hookean elasticity requires a non-interpolated 3d flex");
  }
  if (elastic3d == 1 && model->option.integrator != mjINT_DISCRETE) {
    throw mjCError(this, "stable Neo-Hookean elasticity requires integrator='discrete'");
  }

  // yield checks
  if (stressyield[0] < 0 || stressyield[1] < 0) {
    throw mjCError(this, "yield cannot be negative");
  }
  if (stressyield[1] > 0 && !elastic2d && (interpolated || (dim != 1 && dim != 2))) {
    throw mjCError(this, "bending yield requires a 1d rod or 2d shell flex");
  }

  // set nvert, rigid, centered; check size
  if (vert_.empty()) {
    centered = true;
    nvert    = (int)vertbody_.size();
  } else {
    nvert = (int)vert_.size() / 3;
    // an interpolated flex moves with its nodes: a single vertbody is the frame of all vertices
    if (vertbody_.size() == 1) {
      rigid = !interpolated;
    } else if (vertbody_.size() != nvert) {
      throw mjCError(this, "vertbody size must be 1 or nvert");
    }
  }
  if (nvert < dim + 1) { throw mjCError(this, "not enough vertices"); }

  // set nnode
  nnode = static_cast<int>(nodebody_.size());
  if (nnode && !spec.order) {
    throw mjCError(this, "Interpolation order must be explicitly specified (dof is missing)");
  }

  // check node compatibility with count and dof
  if (spec.order > 0) {
    if (spec.cellcount[0] == 0 || spec.cellcount[1] == 0 || spec.cellcount[2] == 0) {
      throw mjCError(this, "cellcount cannot be 0 in any dimension when interpolation order > 0");
    }

    int node_count[3];
    for (int k = 0; k < 3; k++) {
      bool valid    = spec.cellcount[k] > 0 && spec.cellcount[k] <= (INT_MAX - 1) / spec.order;
      node_count[k] = valid ? spec.cellcount[k] * spec.order + 1 : -1;
    }
    int expected_nodes = elastic2d
                             ? BoxSurfaceNodeCount(node_count[0], node_count[1], node_count[2])
                             : mjuu_gridSize(node_count);
    if (expected_nodes < 0) {
      throw mjCError(this,
                     "cellcount is negative or too large, the number of nodes must fit in an int");
    }
    if (nnode != expected_nodes) {
      std::string msg = "number of nodes (" +
                        std::to_string(nnode) +
                        ") does not match cellcount and dof expected (" +
                        std::to_string(expected_nodes) +
                        ")";
      throw mjCError(this, msg.c_str());
    }
  }

  // check elem vertex ids
  for (const auto& elem : elem_) {
    if (elem < 0 || elem >= nvert) { throw mjCError(this, "elem vertex id out of range"); }
  }
  if (dim == 0) {
    if (nelem != nvert) {
      throw mjCError(this, "dim=0 flex requires one element per vertex (elem[i] == i)");
    }
    for (int i = 0; i < nelem; i++) {
      if (elem_[i] != i) {
        throw mjCError(this, "dim=0 flex requires identity element indices (elem[i] == i)");
      }
    }
  }

  // check texcoord
  if (texcoord_.size() % 2) { throw mjCError(this, "texcoord size must be even"); }
  if (!texcoord_.empty() && texcoord_.size() != 2 * nvert && elemtexcoord_.empty()) {
    throw mjCError(this, "two texture coordinates per vertex expected");
  }
  if (!elemtexcoord_.empty()) {
    if (texcoord_.empty()) { throw mjCError(this, "elemtexcoord requires texcoord"); }
    if ((int)elemtexcoord_.size() != (dim + 1) * nelem) {
      throw mjCError(this, "elemtexcoord size must be (dim+1)*nelem");
    }
    int ntexcoord = static_cast<int>(texcoord_.size() / 2);
    for (int tc : elemtexcoord_) {
      if (tc < 0 || tc >= ntexcoord) { throw mjCError(this, "elemtexcoord index out of range"); }
    }
  }

  // no elemtexcoord: copy from elements
  if (elemtexcoord_.empty() && !texcoord_.empty()) { elemtexcoord_ = elem_; }

  // resolve material name(s)
  if (!material_.empty() && material_.size() != 1 && (int)material_.size() != nelem) {
    throw mjCError(this, "material size must be 0, 1 or nelem");
  }
  elemmatid_.assign(nelem, -1);
  if (!material_.empty()) {
    std::vector<int> resolved(material_.size(), -1);
    for (size_t i = 0; i < material_.size(); i++) {
      if (!material_[i].empty()) {
        mjCBase* pmat = model->FindObject(mjOBJ_MATERIAL, material_[i]);
        if (!pmat) { throw mjCError(this, "unknown material '%s' in flex", material_[i].c_str()); }
        resolved[i] = pmat->id;
      }
    }
    for (int e = 0; e < nelem; e++) {
      elemmatid_[e] = (resolved.size() == 1) ? resolved[0] : resolved[e];
    }
  }

  // box-section rods replace radius with the minor half-size below; reject an explicit radius
  // that would be silently overwritten (checked before the gauge, which scales both alike)
  mjsFlex default_flex;
  mjs_defaultFlex(&default_flex);
  const double box_minor = std::min(sectionsize[0], sectionsize[1]);
  const bool   box_radius_ok =
      radius == default_flex.radius || std::abs(radius - box_minor) <= 1e-6 * std::abs(box_minor);
  const double user_radius = radius;

  // resolve body ids
  ResolveReferences(model);
  ApplyGauge();

  // process elements
  for (int e = 0; e < (int)elem_.size() / (dim + 1); e++) {
    // make sorted copy of element
    std::vector<int> el;
    el.assign(elem_.begin() + e * (dim + 1), elem_.begin() + (e + 1) * (dim + 1));
    std::sort(el.begin(), el.end());

    // check for repeated vertices
    for (int k = 0; k < dim; k++) {
      if (el[k] == el[k + 1]) { throw mjCError(this, "repeated vertex in element"); }
    }
  }

  // determine rigid if not already set
  if (!rigid && !interpolated) {
    rigid = true;
    for (unsigned i = 1; i < vertbodyid.size(); i++) {
      if (vertbodyid[i] != vertbodyid[0]) {
        rigid = false;
        break;
      }
    }
  }

  // fluid viscosity checks
  if (!std::isfinite(viscosity) ||
      viscosity < 0 ||
      !std::isfinite(static_cast<mjtNum>(viscosity))) {
    throw mjCError(this, "fluid viscosity must be finite and non-negative");
  }
  if (viscosity > 0) {
    if (dim != 0) { throw mjCError(this, "fluid viscosity is only supported for dim=0 flex"); }
    if (rigid) { throw mjCError(this, "fluid viscosity is not supported for rigid flex"); }
  }

  // fluid rest density checks
  if (!std::isfinite(restdensity) ||
      restdensity < 0 ||
      !std::isfinite(static_cast<mjtNum>(restdensity))) {
    throw mjCError(this, "fluid restdensity must be finite and non-negative");
  }
  if (restdensity > 0) {
    if (dim != 0) { throw mjCError(this, "fluid restdensity is only supported for dim=0 flex"); }
    if (rigid) { throw mjCError(this, "fluid restdensity is not supported for rigid flex"); }
  }

  // determine centered if not already set
  if (!centered) {
    const std::vector<double>& coords = interpolated ? node_ : vert_;
    centered                          = true;
    for (double coord : coords) {
      if (coord != 0) {
        centered = false;
        break;
      }
    }
  }

  // true if body has no geoms or child bodies and only slide joints (exact count if > 0)
  auto is_free_slide_only = [](const mjCBody* body, int required_joints = 0) {
    bool count_ok = required_joints > 0 ? static_cast<int>(body->joints.size()) == required_joints
                                        : !body->joints.empty();
    if (!count_ok || !body->geoms.empty() || !body->bodies.empty()) { return false; }
    for (const mjCJoint* jnt : body->joints) {
      if (jnt->spec.type != mjJNT_SLIDE) { return false; }
    }
    return true;
  };

  // disallow joint damping on free flex vertex/node bodies
  if (!rigid) {
    const std::vector<int>&      bodyids = interpolated ? nodebodyid : vertbodyid;
    std::unordered_map<int, int> body_count;
    for (int bid : bodyids) { body_count[bid]++; }
    for (int bid : bodyids) {
      if (body_count[bid] != 1) continue;
      mjCBody* pbody = model->Bodies()[bid];
      if (!is_free_slide_only(pbody)) { continue; }
      for (const mjCJoint* jnt : pbody->joints) {
        bool has_damping = (jnt->spec.springdamper[0] > 0 && jnt->spec.springdamper[1] > 0);
        for (int p = 0; p <= mjNPOLY; p++) {
          if (jnt->spec.damping[p] != 0) {
            has_damping = true;
            break;
          }
        }
        if (has_damping) {
          throw mjCError(this,
                         "flex vertex/node body '%s' cannot have joint damping; "
                         "use flex elasticity or edge damping instead",
                         pbody->name.c_str());
        }
      }
    }
  }

  // compute global vertex and node positions
  auto global_positions = [this](int                        count,
                                 const std::vector<int>&    bodyid,
                                 const std::vector<double>& local_pos,
                                 bool                       add_offset) {
    std::vector<double> xpos(3 * count);
    for (int i = 0; i < count; i++) {
      int b = bodyid.size() == 1 ? bodyid[0] : bodyid[i];
      mjuu_copyvec(xpos.data() + 3 * i, model->Bodies()[b]->xpos0, 3);
      if (add_offset) {
        double offset[3];
        mjuu_rotVecQuat(offset, local_pos.data() + 3 * i, model->Bodies()[b]->xquat0);
        mjuu_addtovec(xpos.data() + 3 * i, offset, 3);
      }
    }
    return xpos;
  };
  vertxpos = global_positions(nvert, vertbodyid, vert_, !centered || interpolated);

  if (interpolated) {
    // this should happen in ResolveReferences but we need a body id in this loop to compute
    // the global vertex position, this is a hack since it is the id of the parent body
    vertbodyid.assign(nvert, -1);
  }

  std::vector<double> nodexpos = global_positions(nnode, nodebodyid, node_, !centered);

  // compute unrotated node positions for stiffness computation
  double              R0[9]          = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // identity by default
  std::vector<double> nodexpos_local = ComputeUnrotatedNodePositions(nodexpos, R0);

  // reorder tetrahedra so right-handed face orientation is outside
  // faces are (0,1,2); (0,2,3); (0,3,1); (1,3,2)
  if (dim == 3) {
    for (int e = 0; e < nelem; e++) {
      const int* edata  = elem_.data() + e * (dim + 1);
      double*    v0     = vertxpos.data() + 3 * edata[0];
      double*    v1     = vertxpos.data() + 3 * edata[1];
      double*    v2     = vertxpos.data() + 3 * edata[2];
      double*    v3     = vertxpos.data() + 3 * edata[3];
      double     v01[3] = {v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
      double     v02[3] = {v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};
      double     v03[3] = {v3[0] - v0[0], v3[1] - v0[1], v3[2] - v0[2]};

      // detect wrong orientation
      double nrm[3];
      mjuu_crossvec(nrm, v01, v02);
      if (mjuu_dot3(nrm, v03) > 0) {
        // flip orientation
        std::swap(elem_[e * (dim + 1) + 1], elem_[e * (dim + 1) + 2]);
        if (!elemtexcoord_.empty()) {
          std::swap(elemtexcoord_[e * (dim + 1) + 1], elemtexcoord_[e * (dim + 1) + 2]);
        }
      }
    }
  }

  // create edges
  if (dim > 0) {
    edgeidx_.assign(elem_.size() * kNumEdges[dim] / (dim + 1), 0);

    // map from edge vertices to their index in `edges` vector
    std::unordered_map<std::pair<int, int>, int, PairHash> edge_indices;

    // insert local edges into global vector
    for (unsigned f = 0; f < elem_.size() / (dim + 1); f++) {
      int* v = elem_.data() + f * (dim + 1);
      for (int e = 0; e < kNumEdges[dim]; e++) {
        auto pair = std::pair(std::min(v[eledge[dim - 1][e][0]], v[eledge[dim - 1][e][1]]),
                              std::max(v[eledge[dim - 1][e][0]], v[eledge[dim - 1][e][1]]));

        // if edge is already present in the vector only store its index
        auto [it, inserted] = edge_indices.insert({pair, nedge});

        if (inserted) {
          edge.push_back(pair);
          edgeidx_[f * kNumEdges[dim] + e] = nedge++;
        } else {
          edgeidx_[f * kNumEdges[dim] + e] = it->second;
        }
      }
    }

    // set size
    nedge = (int)edge.size();
  } else {
    edgeidx_.clear();
    nedge = 0;
  }

  // create flap stencil
  if (dim == 2) { CreateFlapStencil(flaps, elem_, edgeidx_, this); }

  // compute elasticity
  if (shear < 0) { throw mjCError(this, "shear modulus must be non-negative"); }
  if (young > 0) {
    if (poisson < 0 || poisson >= 0.5) {
      throw mjCError(this, "Poisson ratio must be in [0, 0.5)");
    }

    // an explicit shear modulus makes the membrane of a non-interpolated 2D flex orthotropic, with
    // material axes given by the texture coordinates
    if (shear > 0 && !interpolated && dim == 2 && elastic2d >= 2) {
      if (stressyield[0] > 0) {
        throw mjCError(this, "shear modulus of a 2d flex is not supported with stretching yield");
      }
      if (texcoord_.empty()) {
        throw mjCError(this,
                       "shear modulus of a 2d flex requires texcoord, which defines the material "
                       "axes");
      }
    }

    // Mocap poses do not supply velocities, so they cannot define elastic damping or the
    // implicit shift consistently. Dynamic articulated attachments have ordinary Jacobians.
    // Undamped 1D rod bending allows mocap attachments: its forces depend only on positions,
    // and its implicit stiffness shift treats mocap vertices as fixed over the step, like
    // tendon springs attached to mocap bodies.
    if (!rigid && !interpolated && (dim > 1 || damping > 0)) {
      for (int bid : vertbodyid) {
        for (const mjCBody* body = model->Bodies()[bid]; body; body = body->parent) {
          if (body->mocap) {
            throw mjCError(this,
                           "flex elasticity does not support mocap attachments, body '%s'",
                           body->name.c_str());
          }
        }
      }
    }

    // allocate per-element stretching stiffness
    if (!interpolated && dim > 1) { stiffness.assign((dim == 3 ? 24 : 21) * nelem, 0); }

    // geometrically nonlinear elasticity
    int    nsliver      = 0;
    double sliver_ratio = 1;
    for (unsigned int t = 0; t < nelem; t++) {
      if (interpolated) { continue; }
      if (dim == 2 && elastic2d >= 2 && thickness > 0) {
        const int* v = elem_.data() + (dim + 1) * t;
        double     d1[3], d2[3];
        if (shear > 0 && !MaterialFrame2D(d1,
                                          d2,
                                          vertxpos.data(),
                                          v,
                                          texcoord_.data(),
                                          elemtexcoord_.data() + 3 * t)) {
          throw mjCError(this,
                         "degenerate triangle or texcoord in element %d, cannot define the "
                         "material axes",
                         nullptr,
                         t);
        }
        ComputeStiffness<Stencil2D>(stiffness,
                                    vertxpos,
                                    v,
                                    t,
                                    young,
                                    poisson,
                                    thickness,
                                    shear,
                                    shear > 0 ? d1 : nullptr,
                                    shear > 0 ? d2 : nullptr);

        // single precision does not resolve the smallest eigenvalue of the metric of a sliver
        if (!rigid) {
          double ratio = MetricEigenvalueRatio(stiffness.data() + 21 * t);
          if (ratio < std::numeric_limits<float>::epsilon()) {
            nsliver++;
            sliver_ratio = std::min(sliver_ratio, ratio);
          }
        }
      } else if (dim == 3) {
        if (elastic3d == 1) {
          ComputeSNH(stiffness, vertxpos, elem_.data() + 4 * t, t, young, poisson);
        } else {
          ComputeStiffness<Stencil3D>(stiffness, vertxpos, elem_.data() + 4 * t, t, young, poisson);
        }
      }
    }
    if (nsliver) {
      char counts[100];
      std::snprintf(counts, sizeof(counts), "%d of %d", nsliver, nelem);
      char ratio[100];
      std::snprintf(ratio, sizeof(ratio), "%.3g", sliver_ratio);
      model->AddWarning("flex '" +
                            name +
                            "' has sliver triangles (" +
                            counts +
                            "), whose stretching stiffness is too ill-conditioned for single "
                            "precision (smallest eigenvalue ratio " +
                            ratio +
                            "): forces on them are inaccurate in single precision, as in MuJoCo "
                            "Warp; remesh to remove them",
                        this);
    }

    // rod bending and torsion stiffness (1D, not interpolated or rigid)
    if (dim == 1 && !interpolated && !rigid) {
      double I1 = 0, I2 = 0, J = 0, psi0 = 0;
      if (section == mjFLEXSECTION_CIRCLE) {
        if (radius <= 0) {
          throw mjCError(this, "1D flex elasticity with circle section requires positive radius");
        }
        I1 = mjPI * pow(radius, 4) / 4;
        I2 = I1;
        J  = 2 * I1;
      } else if (section == mjFLEXSECTION_BOX) {
        if (sectionsize[0] <= 0 || sectionsize[1] <= 0) {
          throw mjCError(this, "1D flex elasticity with box section requires positive sectionsize");
        }
        // half-sizes a >= b: I1 is the weak axis, I2 is the strong axis; slot 9 stores +b when
        // sectionsize[0] >= sectionsize[1] (psi0 = 0) and -b when sectionsize[0] < sectionsize[1]
        // (psi0 = pi/2), from which runtime consumers recover both psi0 and (a, b)
        double a = std::max(sectionsize[0], sectionsize[1]);
        double b = std::min(sectionsize[0], sectionsize[1]);
        I1       = 4.0 * a * b * b * b / 3.0;
        I2       = 4.0 * b * a * a * a / 3.0;
        J        = a * b * b * b * (16.0 / 3.0 - 3.36 * (b / a) * (1.0 - pow(b / a, 4) / 12.0));
        psi0     = (sectionsize[0] < sectionsize[1]) ? -b : b;

        // collisions without an oriented-box pair (and rendering without box frames) fall back
        // to capsules: give them the minor half-size, so the contact geometry follows the section
        if (!box_radius_ok) {
          char values[100];
          std::snprintf(values, sizeof(values), "%g, got %g", box_minor, user_radius);
          throw mjCError(this,
                         "1D flex with box section uses the minor half-size of sectionsize as "
                         "radius; remove radius or set it to that value (%s)",
                         values);
        }
        radius = b;
      } else {
        throw mjCError(this, "unknown 1D flex section %d", nullptr, section);
      }
      // per-edge twist hinges: flexcomp omits <name>_twist_0 for a clamped root and <name>_twist
      // for a clamped tail, so one of these exists whenever any does
      auto is_twist_body = [&](const mjCBase* obj) {
        if (!obj) { return false; }
        const mjCBody* body = static_cast<const mjCJoint*>(obj)->body;
        return body &&
               body->parent == model->Bodies()[0] &&
               body->joints.size() == 1 &&
               body->geoms.empty() &&
               body->bodies.empty();
      };
      bool has_twist = false;
      for (const char* suffix : {"_twist", "_twist_0", "_twist_1"}) {
        mjCBase* jobj = name.empty() ? nullptr : model->FindObject(mjOBJ_JOINT, name + suffix);
        if (is_twist_body(jobj)) { has_twist = true; }
      }
      bool   der_chain       = (section == mjFLEXSECTION_BOX) || has_twist;
      int    preferred_start = elem_.empty() ? -1 : elem_[0];
      double G               = shear > 0 ? shear : young / (2 * (1 + poisson));
      int    bad;
      if (!ComputeRodBending(bending,
                             vertxpos.data(),
                             nvert,
                             edge,
                             young * I1,
                             young * I2,
                             G * J,
                             psi0,
                             der_chain,
                             preferred_start,
                             &bad)) {
        throw mjCError(this, "degenerate 1D flex hinge at vertex %d", nullptr, bad);
      }
      if (bending[0] == 0) { bending.clear(); }

      // open-chain DER validation and per-edge twist joint binding
      if (der_chain) {
        int  nhinge     = bending.empty() ? 0 : (int)bending[0];
        bool open_chain = (nhinge > 0 && edge.size() == static_cast<size_t>(nhinge + 1));
        for (int h = 0; h < nhinge && open_chain; h++) {
          const double* hinge = bending.data() + 1 + mjROD_HINGE_SIZE * h;
          if (hinge[3] >= 0) { open_chain = false; }
          if (h > 0) {
            const double* prev = bending.data() + 1 + mjROD_HINGE_SIZE * (h - 1);
            if ((int)hinge[0] != (int)prev[1] || (int)hinge[1] != (int)prev[2]) {
              open_chain = false;
            }
          }
        }
        if (open_chain) {
          const double* first = bending.data() + 1;
          const double* last  = bending.data() + 1 + mjROD_HINGE_SIZE * (nhinge - 1);
          if ((int)last[1] == (int)first[0] || (int)last[2] == (int)first[0]) {
            open_chain = false;
          }
        }
        if (section == mjFLEXSECTION_BOX && !open_chain) {
          throw mjCError(this, "1D flex elasticity with box section requires an open chain");
        }

        int nbound = 0;
        if (open_chain) {
          const double* last = bending.data() + 1 + mjROD_HINGE_SIZE * (nhinge - 1);
          bool root_clamped  = (vertbodyid[(int)bending[1 + 0]] == vertbodyid[(int)bending[1 + 1]]);
          bool tail_clamped  = nhinge >= 2 && vertbodyid[(int)last[1]] == vertbodyid[(int)last[2]];
          int  e_start       = root_clamped ? 1 : 0;
          int  e_end         = tail_clamped ? nhinge - 1 : nhinge;

          // bind the per-edge twist hinges by name: either every unclamped edge has one or none
          // does; the engine finds edge 0's joint as the joint of edge 1 minus one, so the
          // compiler checks that convention (it holds for flexcomp, which adds them in order)
          auto twist_name = [&](int e) {
            return (e < nhinge) ? (name + "_twist_" + std::to_string(e)) : (name + "_twist");
          };
          if (!name.empty()) {
            std::vector<int> twist_id(nhinge + 1, -1);
            for (int e = 0; e <= nhinge; e++) {
              std::string jname = twist_name(e);
              mjCBase*    jobj  = model->FindObject(mjOBJ_JOINT, jname);
              if (!is_twist_body(jobj)) { continue; }
              mjCJoint* jnt = static_cast<mjCJoint*>(jobj);
              if (jnt->type != mjJNT_HINGE) {
                throw mjCError(this, "1D flex twist joint '%s' must be a hinge", jname.c_str());
              }
              if (e < e_start || e > e_end) {
                throw mjCError(this,
                               "1D flex twist joint '%s' given for an edge clamped by its pinned "
                               "vertices",
                               jname.c_str());
              }
              twist_id[e] = jnt->id;
              nbound++;
            }
            if (nbound) {
              for (int e = e_start; e <= e_end; e++) {
                if (twist_id[e] < 0) {
                  throw mjCError(this,
                                 "1D flex with per-edge twist joints is missing joint '%s'",
                                 twist_name(e).c_str());
                }
              }
              if (e_start == 0 && twist_id[0] != twist_id[1] - 1) {
                throw mjCError(this,
                               "1D flex twist joint '%s' must immediately precede the twist joint "
                               "of the second edge",
                               twist_name(0).c_str());
              }
              for (int e = 1; e <= nhinge; e++) {
                bending[1 + mjROD_HINGE_SIZE * (e - 1) + 7] = twist_id[e];
              }
            }
          }

          // without twist joints the material frame of a box section would stay locked to its
          // reference (theta = 0): flexcomp creates them for open elastic rods
          if (section == mjFLEXSECTION_BOX && !nbound) {
            if (name.empty()) {
              throw mjCError(
                  this,
                  "1D flex elasticity with box section requires a named flex with per-edge twist "
                  "joints");
            }
            std::string needed = (e_start == e_end)
                                     ? twist_name(e_start)
                                     : (twist_name(e_start) + ", ..., " + twist_name(e_end));
            throw mjCError(this,
                           "1D flex elasticity with box section requires per-edge twist joints %s "
                           "(created by flexcomp with dof='full' for named open rods)",
                           needed.c_str());
          }
        }
      }
    }

    // bending stiffness (2D only)
    if (dim == 2 && (elastic2d == 1 || elastic2d == 3) && !interpolated) {
      // plate bending rigidity
      double rigidity = young * thickness * thickness * thickness / (12 * (1 - poisson * poisson));
      ComputeShellBending(bending, vertxpos.data(), elem_, edgeidx_, flaps, rigidity, poisson);

      // store 2D shell thickness in unused slot stiffness[6] (stiffness[0:6] holds 2D stretch
      // metric)
      if (stressyield[1] > 0 && !stiffness.empty()) { stiffness[6] = thickness; }
    }
  }

  // create shell fragments
  CreateShell();

  // recompute cell_empty and FCM quadrature weights from vertex/element
  // geometry (volume mode only) (survives XML round-trips where flexcomp data
  // is lost)
  if (interpolated && !elastic2d && cell_empty.empty()) {
    if (mjuu_gridSize(spec.cellcount) >= 1) {
      // as in flexcomp: vertices in the frame of the grid, cells dividing the box of the nodes
      std::vector<double> vertxpos_local(3 * nvert);
      for (int j = 0; j < nvert; j++) {
        mjuu_mulvecmat(vertxpos_local.data() + 3 * j, vertxpos.data() + 3 * j, R0);
      }
      double minmax[6] = {mjMAXVAL, mjMAXVAL, mjMAXVAL, -mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
      for (int i = 0; i < nnode; i++) {
        for (int k = 0; k < 3; k++) {
          minmax[k]     = std::min(minmax[k], nodexpos_local[3 * i + k]);
          minmax[k + 3] = std::max(minmax[k + 3], nodexpos_local[3 * i + k]);
        }
      }
      ComputeCellEmpty(vertxpos_local.data(), elem_.data(), nelem, dim, minmax);

      // the grid rotation is measured on the first non-empty cell
      nodexpos_local = ComputeUnrotatedNodePositions(nodexpos, R0);
    }
  }

  // disallow free flex node bodies on interior shell nodes or empty-cell-only
  // volume nodes (checked once all flexes have resolved their node bodies and
  // empty cells, since multiple flexes may share a cage)
  if (!model->Flexes().empty() && this == model->Flexes().back()) {
    std::unordered_set<int> supported_bodies;
    for (const mjCFlex* f : model->Flexes()) {
      if (!f->interpolated || f->rigid) {
        for (int bid : f->vertbodyid) { supported_bodies.insert(bid); }
        for (int bid : f->nodebodyid) { supported_bodies.insert(bid); }
        continue;
      }
      if (f->elastic2d) {
        for (int bid : f->nodebodyid) { supported_bodies.insert(bid); }
        continue;
      }
      int cx = f->spec.cellcount[0], cy = f->spec.cellcount[1], cz = f->spec.cellcount[2];
      int nx = cx * f->spec.order + 1;
      int ny = cy * f->spec.order + 1;
      int nz = cz * f->spec.order + 1;

      std::unordered_map<int, int> body_count;
      for (int bid : f->nodebodyid) { body_count[bid]++; }
      for (const auto& [bid, count] : body_count) {
        if (count > 1) { supported_bodies.insert(bid); }
      }

      for (int gi = 0; gi < nx; gi++) {
        for (int gj = 0; gj < ny; gj++) {
          for (int gk = 0; gk < nz; gk++) {
            int idx = gi * ny * nz + gj * nz + gk;
            if (!f->NodeInEmptyCells(gi, gj, gk)) { supported_bodies.insert(f->nodebodyid[idx]); }
          }
        }
      }
    }

    auto has_free_node_body = [&](int bid) {
      if (bid <= 0 || supported_bodies.count(bid)) { return false; }
      return is_free_slide_only(model->Bodies()[bid]);
    };

    for (mjCFlex* f : model->Flexes()) {
      if (!f->interpolated || f->rigid || f->elastic2d) { continue; }
      int cx = f->spec.cellcount[0], cy = f->spec.cellcount[1], cz = f->spec.cellcount[2];
      int nx = cx * f->spec.order + 1;
      int ny = cy * f->spec.order + 1;
      int nz = cz * f->spec.order + 1;

      for (int gi = 0; gi < nx; gi++) {
        for (int gj = 0; gj < ny; gj++) {
          for (int gk = 0; gk < nz; gk++) {
            int idx = gi * ny * nz + gj * nz + gk;
            if (!has_free_node_body(f->nodebodyid[idx])) { continue; }
            throw mjCError(f,
                           "volumetric flex '%s' has unpinned node %d in "
                           "empty cell with free DOFs",
                           f->name.c_str(),
                           idx);
          }
        }
      }
    }
  }

  // disallow joints on the parent/ancestor body of an unpinned 3-slider flex
  if (!rigid) {
    const mjCBody* common_parent    = nullptr;
    bool           all_free_sliders = true;
    int            num_active       = 0;
    auto           check_body       = [&](int bid) {
      const mjCBody* pbody  = bid > 0 ? model->Bodies()[bid] : nullptr;
      const mjCBody* parent = (pbody && is_free_slide_only(pbody, 3)) ? pbody->parent : nullptr;
      if (!parent || (common_parent && parent != common_parent)) {
        all_free_sliders = false;
        return false;
      }
      common_parent = parent;
      num_active++;
      return true;
    };

    if (!interpolated || elastic2d) {
      const std::vector<int>& bodyids = interpolated ? nodebodyid : vertbodyid;
      for (int bid : bodyids) {
        if (!check_body(bid)) { break; }
      }
    } else {
      int cx = spec.cellcount[0], cy = spec.cellcount[1], cz = spec.cellcount[2];
      int nx = cx * spec.order + 1;
      int ny = cy * spec.order + 1;
      int nz = cz * spec.order + 1;
      for (int gi = 0; gi < nx && all_free_sliders; gi++) {
        for (int gj = 0; gj < ny && all_free_sliders; gj++) {
          for (int gk = 0; gk < nz && all_free_sliders; gk++) {
            if (NodeInEmptyCells(gi, gj, gk)) { continue; }
            check_body(nodebodyid[gi * ny * nz + gj * nz + gk]);
          }
        }
      }
    }

    if (all_free_sliders && num_active > 0 && common_parent && common_parent->id > 0) {
      for (const mjCBody* anc = common_parent; anc && anc->id > 0; anc = anc->parent) {
        if (!anc->joints.empty()) {
          throw mjCError(this,
                         "body '%s' has joints but no flex vertices/nodes are pinned to it",
                         anc->name.c_str());
        }
      }
    }
  }

  // check if any strain equality references this flex (the equalities may
  // have been added or removed since the flex was made)
  for (auto* equality : model->Equalities()) {
    if (equality->spec.type == mjEQ_FLEXSTRAIN && *equality->spec.name1 == name) {
      has_strain_eq = true;
      break;
    }
  }

  // clear cage arrays before compiling
  vertnode_.clear();
  vertweight_.clear();
  cage_diag_.clear();
  std::vector<int> cage_elem;

  // compute elasticity for interpolated elements
  if (interpolated && elastic2d) {
    if (spec.order > 1) {
      throw mjCError(this,
                     "quadratic interpolation is not supported with elastic2d; use dof='trilinear' "
                     "with a finer cellcount");
    }
    if (has_strain_eq) {
      throw mjCError(this,
                     "flex strain equality is not supported for interpolated shell flex '%s'; use "
                     "elastic2d='both' instead",
                     name.c_str());
    }
    // shell mode: triangulated shrink-wrapped coarse surface cage using standard 2D triangle
    // stretching (21/tri) and area-weighted Crouzeix-Raviart (CR1) bending on the cage nodes
    int nx = spec.cellcount[0] * spec.order + 1;
    int ny = spec.cellcount[1] * spec.order + 1;
    int nz = spec.cellcount[2] * spec.order + 1;

    std::vector<int>                grid_to_cage;
    std::vector<std::array<int, 4>> cage_quads;
    std::vector<int>                cage_elemedge;
    std::vector<StencilFlap>        cage_flaps;
    std::vector<int>                tri_quad_id;
    BuildBoxSurfaceQuads(nx, ny, nz, grid_to_cage, cage_quads);
    TriangulateCage(spec.cellcount,
                    nodexpos,
                    cage_quads,
                    cage_diag_,
                    cage_elem,
                    cage_elemedge,
                    cage_flaps,
                    tri_quad_id);

    int nctri = static_cast<int>(cage_elem.size()) / 3;

    stiffness.clear();
    bending.clear();

    if (young > 0 && thickness > 0) {
      if (elastic2d & 2) {
        if (shear > 0 && stressyield[0] > 0) {
          throw mjCError(this, "shear modulus of a 2d flex is not supported with stretching yield");
        }
        stiffness.assign(21 * nctri, 0.0);
        for (int t = 0; t < nctri; t++) {
          const int* v = cage_elem.data() + 3 * t;
          if (std::abs(ComputeVolume<Stencil2D>(nodexpos.data(), v)) <= mjMINVAL) { continue; }
          double d1[3], d2[3];
          bool   use_shear = false;
          if (shear > 0) {
            const auto&   q     = cage_quads[tri_quad_id[t]];
            const double* p0    = nodexpos.data() + 3 * q[0];
            const double* p1    = nodexpos.data() + 3 * q[1];
            const double* p2    = nodexpos.data() + 3 * q[2];
            const double* p3    = nodexpos.data() + 3 * q[3];
            double        t1[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
            double        t2[3] = {p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]};
            double        nrm[3];
            mjuu_crossvec(nrm, t1, t2);
            double l1 = mjuu_normvec(t1, 3);
            double ln = mjuu_normvec(nrm, 3);
            if (l1 > mjMINVAL && ln > mjMINVAL) {
              mjuu_copyvec(d1, t1, 3);
              mjuu_crossvec(d2, nrm, d1);
              mjuu_normvec(d2, 3);
              use_shear = true;
            } else {
              // fallback using triangle edges
              double e1[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
              mjuu_crossvec(nrm, t1, e1);
              if (l1 > mjMINVAL && mjuu_normvec(nrm, 3) > mjMINVAL) {
                mjuu_copyvec(d1, t1, 3);
                mjuu_crossvec(d2, nrm, d1);
                mjuu_normvec(d2, 3);
                use_shear = true;
              }
            }
          }
          ComputeStiffness<Stencil2D>(stiffness,
                                      nodexpos,
                                      v,
                                      t,
                                      young,
                                      poisson,
                                      thickness,
                                      use_shear ? shear : 0.0,
                                      use_shear ? d1 : nullptr,
                                      use_shear ? d2 : nullptr);
          for (int k = 0; k < 21; k++) {
            if (!std::isfinite(stiffness[21 * t + k])) {
              std::fill(stiffness.data() + 21 * t, stiffness.data() + 21 * (t + 1), 0.0);
              break;
            }
          }
        }
      }
      if (elastic2d & 1) {
        double rigidity =
            young * thickness * thickness * thickness / (12 * (1 - poisson * poisson));
        ComputeShellBending(bending,
                            nodexpos.data(),
                            cage_elem,
                            cage_elemedge,
                            cage_flaps,
                            rigidity,
                            poisson);
        if (stressyield[1] > 0) {
          if (stiffness.empty()) { stiffness.assign(21 * nctri, 0.0); }
          stiffness[6] = thickness;
        }
      }
    }
  } else {
    // volume mode: linear stiffness for 3D cells (cached)
    bool need_stiffness   = interpolated && (has_strain_eq || young > 0);
    bool stiffness_cached = false;
    if (need_stiffness) { stiffness_cached = LoadCachedStiffness(nodexpos_local); }

    if (!stiffness_cached && need_stiffness) {
      double K_young   = has_strain_eq ? 1e1 : young;
      double K_poisson = has_strain_eq ? 0.3 : poisson;

      int cx        = spec.cellcount[0];
      int cy        = spec.cellcount[1];
      int cz        = spec.cellcount[2];
      int ny_global = cy * spec.order + 1;
      int nz_global = cz * spec.order + 1;
      int npe       = pow(spec.order + 1, 3);
      int nelem_fe  = cx * cy * cz;
      int ndof_elem = 3 * npe;

      stiffness.assign(nelem_fe * ndof_elem * ndof_elem, 0);

      std::vector<double> K_full_cell;
      bool                has_K_full_cell = false;
      std::vector<double> out_full_cell;
      bool                has_out_full_cell = false;

      for (int fe = 0; fe < nelem_fe; fe++) {
        int ci = fe / (cy * cz);
        int cj = (fe / cz) % cy;
        int ck = fe % cz;
        if (!cell_empty.empty() && cell_empty[fe]) { continue; }

        std::vector<double> elem_pos(3 * npe);
        int                 local = 0;
        for (int li = 0; li <= spec.order; li++) {
          for (int lj = 0; lj <= spec.order; lj++) {
            for (int lk = 0; lk <= spec.order; lk++) {
              int gi     = ci * spec.order + li;
              int gj     = cj * spec.order + lj;
              int gk     = ck * spec.order + lk;
              int global = gi * ny_global * nz_global + gj * nz_global + gk;
              mjuu_copyvec(elem_pos.data() + 3 * local, nodexpos_local.data() + 3 * global, 3);
              local++;
            }
          }
        }

        std::vector<double>        K_elem(ndof_elem * ndof_elem, 0);
        const std::vector<double>* alphas =
            (fe < static_cast<int>(cell_alphas.size()) && !cell_alphas[fe].empty())
                ? &cell_alphas[fe]
                : nullptr;
        if (!alphas) {
          if (!has_K_full_cell) {
            K_full_cell.assign(ndof_elem * ndof_elem, 0);
            ComputeLinearStiffness(K_full_cell,
                                   elem_pos.data(),
                                   K_young,
                                   K_poisson,
                                   spec.order,
                                   nullptr);
            has_K_full_cell = true;
          }
          K_elem = K_full_cell;
        } else {
          ComputeLinearStiffness(K_elem, elem_pos.data(), K_young, K_poisson, spec.order, alphas);
        }

        double* out = stiffness.data() + fe * ndof_elem * ndof_elem;
        if (has_strain_eq) {
          std::fill(out, out + ndof_elem * ndof_elem, 0.0);
          if (!alphas) {
            if (!has_out_full_cell) {
              out_full_cell.assign(ndof_elem * ndof_elem, 0.0);
              EigendecomposeStiffness(K_elem.data(), out_full_cell.data(), ndof_elem);
              has_out_full_cell = true;
            }
            std::copy(out_full_cell.begin(), out_full_cell.end(), out);
          } else {
            EigendecomposeStiffness(K_elem.data(), out, ndof_elem);
          }
        } else {
          std::copy(K_elem.begin(), K_elem.end(), out);
        }
      }
      CacheStiffness(nodexpos_local);
    }
  }

  // create bounding volume hierarchy
  CreateBVH();

  // compute bounding box coordinates
  vert0_.assign(3 * nvert, 0);
  vertcell_.assign(nvert, -1);

  if (interpolated && !elastic2d && nnode > 0) {
    // volume mode: compute vert0_ in the unrotated local frame
    std::vector<double> vertxpos_local(3 * nvert);
    for (int j = 0; j < nvert; j++) {
      mjuu_mulvecmat(vertxpos_local.data() + 3 * j, vertxpos.data() + 3 * j, R0);
    }

    double lo[3] = {1e30, 1e30, 1e30};
    double hi[3] = {-1e30, -1e30, -1e30};
    for (int i = 0; i < nnode; i++) {
      for (int k = 0; k < 3; k++) {
        lo[k] = std::min(lo[k], nodexpos_local[3 * i + k]);
        hi[k] = std::max(hi[k], nodexpos_local[3 * i + k]);
      }
    }

    for (int k = 0; k < 3; k++) { size[k] = (hi[k] - lo[k]) / 2; }

    for (int j = 0; j < nvert; j++) {
      for (int k = 0; k < 3; k++) {
        double extent = hi[k] - lo[k];
        if (extent > mjMINVAL) {
          vert0_[3 * j + k] = (vertxpos_local[3 * j + k] - lo[k]) / extent;
        } else {
          vert0_[3 * j + k] = 0.5;
        }
      }
    }

    std::unique_ptr<mjtBool[]> cellempty;
    if (!cell_empty.empty()) {
      cellempty = std::make_unique<mjtBool[]>(cell_empty.size());
      std::copy(cell_empty.begin(), cell_empty.end(), cellempty.get());
    }
    for (int j = 0; j < nvert; j++) {
      mjtNum coord[3];
      for (int k = 0; k < 3; k++) { coord[k] = static_cast<mjtNum>(vert0_[3 * j + k]); }
      vertcell_[j] = mju_flexActiveCell(coord, spec.cellcount, cellempty.get());
    }
  } else {
    // non-interpolated or shell mode: use BVH bounding box for vert0_ and size
    const mjtNum* bvh = tree.Bvh().data();
    size[0]           = bvh[3] - radius;
    size[1]           = bvh[4] - radius;
    size[2]           = bvh[5] - radius;
    for (int j = 0; j < nvert; j++) {
      for (int k = 0; k < 3; k++) {
        if (size[k] > mjMINVAL) {
          vert0_[3 * j + k] = (vertxpos[3 * j + k] - bvh[k]) / (2 * size[k]) + 0.5;
        } else {
          vert0_[3 * j + k] = 0.5;
        }
      }
    }
    if (interpolated && elastic2d && nnode > 0) {
      BindVerticesToCage(vertxpos,
                         nvert,
                         nodexpos,
                         nnode,
                         cage_elem,
                         vertnode_,
                         vertweight_,
                         vertcell_);
    }
  }

  // store node positions in unrotated (body-local) frame
  // this ensures the runtime displacement refpos - R^{-1}*x is zero at rest
  node0_ = std::move(nodexpos_local);
}


// compute unrotated node positions for stiffness computation and node0_
//
// the runtime corotational code extracts rotation R from the deformation
// gradient and computes displacement as R^{-1}*x - refpos; at rest R = R0
// (the total grid rotation), so refpos must equal R0^{-1}*nodexpos to get
// zero displacement at rest; additionally, the stiffness eigenvectors must
// be computed from axis-aligned positions to preserve the diagonal Jacobian
// assumption in ComputeLinearStiffness.
std::vector<double> mjCFlex::ComputeUnrotatedNodePositions(const std::vector<double>& nodexpos,
                                                           double* R0_out) const {
  std::vector<double> nodexpos_local(3 * nnode);
  if (interpolated && !elastic2d && nnode > 0) {
    int ny_global = spec.cellcount[1] * spec.order + 1;
    int nz_global = spec.cellcount[2] * spec.order + 1;

    // find first non-empty cell
    int  cx = spec.cellcount[0], cy = spec.cellcount[1], cz = spec.cellcount[2];
    int  ref_ci = 0, ref_cj = 0, ref_ck = 0;
    bool found = false;
    for (int ci = 0; ci < cx && !found; ci++) {
      for (int cj = 0; cj < cy && !found; cj++) {
        for (int ck = 0; ck < cz && !found; ck++) {
          int cell_idx = ci * cy * cz + cj * cz + ck;
          if (cell_empty.empty() || !cell_empty[cell_idx]) {
            ref_ci = ci;
            ref_cj = cj;
            ref_ck = ck;
            found  = true;
          }
        }
      }
    }

    // corner indices of the reference cell (order=1 corners at local 0,0,0
    // and at offsets along each parametric axis)
    int g000 = (ref_ci * spec.order) * ny_global * nz_global +
               (ref_cj * spec.order) * nz_global +
               (ref_ck * spec.order);
    int g100 = ((ref_ci * spec.order) + spec.order) * ny_global * nz_global +
               (ref_cj * spec.order) * nz_global +
               (ref_ck * spec.order);
    int g010 = (ref_ci * spec.order) * ny_global * nz_global +
               ((ref_cj * spec.order) + spec.order) * nz_global +
               (ref_ck * spec.order);
    int g001 = (ref_ci * spec.order) * ny_global * nz_global +
               (ref_cj * spec.order) * nz_global +
               ((ref_ck * spec.order) + spec.order);

    // edge vectors (columns of the deformation gradient F = R * S)
    // we store them as rows in R0 to use mjuu_mulvecmat for applying R0^{-1}
    double R0[9];
    for (int d = 0; d < 3; d++) {
      R0[0 + d] = nodexpos[3 * g100 + d] - nodexpos[3 * g000 + d];
      R0[3 + d] = nodexpos[3 * g010 + d] - nodexpos[3 * g000 + d];
      R0[6 + d] = nodexpos[3 * g001 + d] - nodexpos[3 * g000 + d];
    }

    // normalize to get rotation matrix columns (valid for regular grids)
    mjuu_normvec(R0 + 0, 3);
    mjuu_normvec(R0 + 3, 3);
    mjuu_normvec(R0 + 6, 3);

    // assert R0 is orthonormal (rows are the normalized edge vectors)
    for (int a = 0; a < 3; a++) {
      for (int b = a; b < 3; b++) {
        double dot      = mjuu_dot3(R0 + 3 * a, R0 + 3 * b);
        double expected = (a == b) ? 1.0 : 0.0;
        if (std::abs(dot - expected) > 1e-8) {
          throw mjCError(this, "flex grid rotation R0 is not orthonormal");
        }
      }
    }

    // output R0 if requested
    if (R0_out) { mjuu_copyvec(R0_out, R0, 9); }

    // apply inverse rotation to each nodexpos to get local-frame positions
    for (int i = 0; i < nnode; i++) {
      const double* p = nodexpos.data() + 3 * i;
      double*       q = nodexpos_local.data() + 3 * i;
      mjuu_mulvecmat(q, p, R0);
    }
  } else {
    nodexpos_local = nodexpos;
  }
  return nodexpos_local;
}

// relative cell core shrink margin for pruning tiny-cut sliver cells
// (must match kMaxExtrap in mju_cellLookup in engine_util_misc.c)
constexpr double kSliverMargin = 0.02;

// test if a 3D triangle (v0, v1, v2) intersects an axis-aligned box [bmin,
// bmax]
static bool TriangleIntersectsBox(const double v0[3],
                                  const double v1[3],
                                  const double v2[3],
                                  const double bmin[3],
                                  const double bmax[3]) {
  double c[3] = {
      0.5 * (bmin[0] + bmax[0]),
      0.5 * (bmin[1] + bmax[1]),
      0.5 * (bmin[2] + bmax[2]),
  };
  double e[3] = {
      0.5 * (bmax[0] - bmin[0]),
      0.5 * (bmax[1] - bmin[1]),
      0.5 * (bmax[2] - bmin[2]),
  };
  double eps  = 1e-9 * std::max({e[0], e[1], e[2], 1e-6});
  e[0]       += eps;
  e[1]       += eps;
  e[2]       += eps;

  double u0[3] = {v0[0] - c[0], v0[1] - c[1], v0[2] - c[2]};
  double u1[3] = {v1[0] - c[0], v1[1] - c[1], v1[2] - c[2]};
  double u2[3] = {v2[0] - c[0], v2[1] - c[1], v2[2] - c[2]};

  // 1. box face normals (AABB overlap)
  for (int d = 0; d < 3; d++) {
    double lo = std::min({u0[d], u1[d], u2[d]});
    double hi = std::max({u0[d], u1[d], u2[d]});
    if (lo > e[d] || hi < -e[d]) { return false; }
  }

  double f[3][3] = {
      {u1[0] - u0[0], u1[1] - u0[1], u1[2] - u0[2]},
      {u2[0] - u1[0], u2[1] - u1[1], u2[2] - u1[2]},
      {u0[0] - u2[0], u0[1] - u2[1], u0[2] - u2[2]},
  };

  // 2. 9 cross-product axes a_ij = e_i x f_j
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      double a[3] = {0, 0, 0};
      int    i1   = (i + 1) % 3;
      int    i2   = (i + 2) % 3;
      a[i1]       = -f[j][i2];
      a[i2]       = f[j][i1];
      double p0   = mjuu_dot3(a, u0);
      double p1   = mjuu_dot3(a, u1);
      double p2   = mjuu_dot3(a, u2);
      double r    = e[i1] * std::abs(a[i1]) + e[i2] * std::abs(a[i2]);
      if (std::min({p0, p1, p2}) > r || std::max({p0, p1, p2}) < -r) { return false; }
    }
  }

  // 3. triangle normal n = f[0] x f[1]
  double n[3];
  mjuu_crossvec(n, f[0], f[1]);
  double d0 = mjuu_dot3(n, u0);
  double r  = e[0] * std::abs(n[0]) + e[1] * std::abs(n[1]) + e[2] * std::abs(n[2]);
  if (std::abs(d0) > r) { return false; }

  return true;
}

// test if a 3D segment (v0, v1) intersects an axis-aligned box [bmin, bmax]
static bool SegmentIntersectsBox(const double v0[3],
                                 const double v1[3],
                                 const double bmin[3],
                                 const double bmax[3]) {
  return TriangleIntersectsBox(v0, v1, v1, bmin, bmax);
}

namespace {

struct TetCellData {
  double v[4][3];
  double v0[3];
  double invM[3][3];
  double lo[3];
  double hi[3];
  int    boundary_mask = 0xF;
};

}  // namespace

static bool PointInTet(const double x[3], const TetCellData& tet) {
  for (int d = 0; d < 3; d++) {
    if (x[d] < tet.lo[d] || x[d] > tet.hi[d]) { return false; }
  }
  double           dx[3]    = {x[0] - tet.v0[0], x[1] - tet.v0[1], x[2] - tet.v0[2]};
  double           l1       = mjuu_dot3(tet.invM[0], dx);
  double           l2       = mjuu_dot3(tet.invM[1], dx);
  double           l3       = mjuu_dot3(tet.invM[2], dx);
  double           l0       = 1.0 - l1 - l2 - l3;
  constexpr double kBaryTol = -1e-7;
  return l0 >= kBaryTol && l1 >= kBaryTol && l2 >= kBaryTol && l3 >= kBaryTol;
}

static bool TetIntersectsBox(const double       v0[3],
                             const double       v1[3],
                             const double       v2[3],
                             const double       v3[3],
                             const TetCellData* tet,
                             const double       bmin[3],
                             const double       bmax[3]) {
  if (TriangleIntersectsBox(v0, v1, v2, bmin, bmax) ||
      TriangleIntersectsBox(v0, v1, v3, bmin, bmax) ||
      TriangleIntersectsBox(v0, v2, v3, bmin, bmax) ||
      TriangleIntersectsBox(v1, v2, v3, bmin, bmax)) {
    return true;
  }
  if (tet) {
    double c[3] = {
        0.5 * (bmin[0] + bmax[0]),
        0.5 * (bmin[1] + bmax[1]),
        0.5 * (bmin[2] + bmax[2]),
    };
    if (PointInTet(c, *tet)) { return true; }
  }
  return false;
}


// evaluate shifted Legendre polynomials P_r(2s - 1) and their exact
// antiderivatives int_0^s P_r(2*sigma - 1) d(sigma) on [0, 1] for r = 0..4
static inline void EvalShiftedLegendre1D(double s, double P[5], double intP[5]) {
  double x  = 2.0 * s - 1.0;
  double x2 = x * x;
  P[0]      = 1.0;
  P[1]      = x;
  P[2]      = 0.5 * (3.0 * x2 - 1.0);
  P[3]      = 0.5 * x * (5.0 * x2 - 3.0);
  P[4]      = 0.125 * (35.0 * x2 * x2 - 30.0 * x2 + 3.0);
  double P5 = 0.125 * x * (63.0 * x2 * x2 - 70.0 * x2 + 15.0);

  intP[0] = s;
  intP[1] = (P[2] - P[0]) / 6.0;
  intP[2] = (P[3] - P[1]) / 10.0;
  intP[3] = (P[4] - P[2]) / 14.0;
  intP[4] = (P5 - P[3]) / 18.0;
}

// build the 1D weighted minimum-norm moment-fitting projector H = V^T (V W V^T)^{-1}
// mapping exact shifted Legendre moments mu_r (r = 0..2*order) on [0, 1] to
// quadrature multipliers alpha_k at the nq_axis composite Gauss-Legendre nodes
static void BuildLegendreMomentProjector(int           order,
                                         const double* qpts,
                                         const double* qwts,
                                         double        H[6][5]) {
  int    nbasis  = order + 1;
  int    nq_axis = kFcmSubdiv * nbasis;
  int    nmom    = 2 * order + 1;
  double V[5][6] = {};
  for (int k = 0; k < nq_axis; k++) {
    double P[5], intP[5];
    EvalShiftedLegendre1D(qpts[k], P, intP);
    for (int r = 0; r < nmom; r++) { V[r][k] = P[r]; }
  }

  // Gram matrix G = V * W * V^T and augmented identity for Gauss-Jordan inverse
  double G[5][10] = {};
  for (int r = 0; r < nmom; r++) {
    for (int c = 0; c < nmom; c++) {
      double sum = 0.0;
      for (int k = 0; k < nq_axis; k++) { sum += qwts[k] * V[r][k] * V[c][k]; }
      G[r][c] = sum;
    }
    G[r][nmom + r] = 1.0;
  }

  for (int i = 0; i < nmom; i++) {
    int piv = i;
    for (int r = i + 1; r < nmom; r++) {
      if (std::abs(G[r][i]) > std::abs(G[piv][i])) { piv = r; }
    }
    if (piv != i) {
      for (int c = 0; c < 2 * nmom; c++) { std::swap(G[i][c], G[piv][c]); }
    }
    double inv_diag = 1.0 / G[i][i];
    for (int c = 0; c < 2 * nmom; c++) { G[i][c] *= inv_diag; }
    for (int r = 0; r < nmom; r++) {
      if (r == i) continue;
      double factor = G[r][i];
      for (int c = 0; c < 2 * nmom; c++) { G[r][c] -= factor * G[i][c]; }
    }
  }

  for (int k = 0; k < nq_axis; k++) {
    for (int r = 0; r < nmom; r++) {
      double sum = 0.0;
      for (int c = 0; c < nmom; c++) { sum += V[c][k] * G[c][nmom + r]; }
      H[k][r] = sum;
    }
  }
}

// clip a 3D convex polygon against an axis-aligned half-space
// sign * p[axis] <= sign * bound (sign = +1 for p[axis] <= bound, -1 for p[axis] >= bound)
static int ClipPolygonAxis(
    const double in_pts[][3], int n_in, int axis, double bound, double sign, double out_pts[][3]) {
  if (n_in < 3) return 0;
  int    n_out  = 0;
  double d_prev = sign * (in_pts[n_in - 1][axis] - bound);
  for (int i = 0; i < n_in; i++) {
    const double* p_prev = in_pts[(i + n_in - 1) % n_in];
    const double* p_curr = in_pts[i];
    double        d_curr = sign * (p_curr[axis] - bound);
    if (d_curr <= 0.0) {
      if (d_prev > 0.0) {
        double t = d_prev / (d_prev - d_curr);
        for (int d = 0; d < 3; d++) { out_pts[n_out][d] = p_prev[d] + t * (p_curr[d] - p_prev[d]); }
        out_pts[n_out][axis] = bound;
        n_out++;
      }
      for (int d = 0; d < 3; d++) { out_pts[n_out][d] = p_curr[d]; }
      n_out++;
    } else if (d_prev <= 0.0) {
      double t = d_prev / (d_prev - d_curr);
      for (int d = 0; d < 3; d++) { out_pts[n_out][d] = p_prev[d] + t * (p_curr[d] - p_prev[d]); }
      out_pts[n_out][axis] = bound;
      n_out++;
    }
    d_prev = d_curr;
  }
  return n_out;
}

// accumulate exact shifted Legendre moments M[a][b][c] over a positively-oriented
// tetrahedron (v0, v1, v2, v3) (in local cell coordinates [0, 1]^3) clipped to
// the unit cube [0, 1]^3 via 3D Divergence Theorem + Duffy Gauss-Legendre quadrature
static void AccumulateClippedTetMoments(const double  v0[3],
                                        const double  v1[3],
                                        const double  v2[3],
                                        const double  v3[3],
                                        int           boundary_mask,
                                        double        sign_weight,
                                        int           nmom,
                                        int           n_duffy,
                                        const double* duffy_pts,
                                        const double* duffy_wts,
                                        int           n_duffy_cap,
                                        const double* duffy_cap_pts,
                                        const double* duffy_cap_wts,
                                        double        M[5][5][5]) {
  constexpr double kClipEps = 1e-12;
  double           min_s    = std::min({v0[0], v1[0], v2[0], v3[0]});
  double           max_s    = std::max({v0[0], v1[0], v2[0], v3[0]});
  double           min_t    = std::min({v0[1], v1[1], v2[1], v3[1]});
  double           max_t    = std::max({v0[1], v1[1], v2[1], v3[1]});
  double           min_u    = std::min({v0[2], v1[2], v2[2], v3[2]});
  double           max_u    = std::max({v0[2], v1[2], v2[2], v3[2]});

  if (max_s <= kClipEps ||
      min_s >= 1.0 - kClipEps ||
      max_t <= kClipEps ||
      min_t >= 1.0 - kClipEps ||
      max_u <= kClipEps ||
      min_u >= 1.0 - kClipEps) {
    return;
  }

  auto clip_tu = [](double buf0[16][3], int n, double buf1[16][3]) {
    n = ClipPolygonAxis(buf0, n, 1, 0.0, -1.0, buf1);
    n = ClipPolygonAxis(buf1, n, 1, 1.0, +1.0, buf0);
    n = ClipPolygonAxis(buf0, n, 2, 0.0, -1.0, buf1);
    return ClipPolygonAxis(buf1, n, 2, 1.0, +1.0, buf0);
  };

  auto integrate_clipped_poly = [&](const double poly[][3], int npoly, bool on_s1_cap) {
    if (npoly < 3) return;
    int           nq    = on_s1_cap ? n_duffy_cap : n_duffy;
    const double* q_pts = on_s1_cap ? duffy_cap_pts : duffy_pts;
    const double* q_wts = on_s1_cap ? duffy_cap_wts : duffy_wts;
    const double* p0    = poly[0];
    for (int m = 1; m + 1 < npoly; m++) {
      const double* p1 = poly[m];
      const double* p2 = poly[m + 1];
      double        nx = (p1[1] - p0[1]) * (p2[2] - p0[2]) - (p1[2] - p0[2]) * (p2[1] - p0[1]);
      if (std::abs(nx) <= 1e-16) continue;
      double flux_scale = sign_weight * nx;

      for (int ia = 0; ia < nq; ia++) {
        double alpha = q_pts[ia];
        double wa    = flux_scale * alpha * q_wts[ia];
        double c0    = 1.0 - alpha;
        for (int ib = 0; ib < nq; ib++) {
          double beta = q_pts[ib];
          double w    = wa * q_wts[ib];
          double c1   = alpha * (1.0 - beta);
          double c2   = alpha * beta;

          double t = c0 * p0[1] + c1 * p1[1] + c2 * p2[1];
          double u = c0 * p0[2] + c1 * p1[2] + c2 * p2[2];
          double Pt[5], Pu[5], dummy[5];
          EvalShiftedLegendre1D(t, Pt, dummy);
          EvalShiftedLegendre1D(u, Pu, dummy);

          if (on_s1_cap) {
            // At s = 1, intP[0](1) = 1 and intP[a >= 1](1) = 0 identically.
            for (int b = 0; b < nmom; b++) {
              double wb = w * Pt[b];
              for (int c = 0; c < nmom; c++) { M[0][b][c] += wb * Pu[c]; }
            }
          } else {
            double s = c0 * p0[0] + c1 * p1[0] + c2 * p2[0];
            double Ps[5], intPs[5];
            EvalShiftedLegendre1D(s, Ps, intPs);
            for (int a = 0; a < nmom; a++) {
              double wa_s = w * intPs[a];
              for (int b = 0; b < nmom; b++) {
                double wab = wa_s * Pt[b];
                for (int c = 0; c < nmom; c++) { M[a][b][c] += wab * Pu[c]; }
              }
            }
          }
        }
      }
    }
  };

  // 1. Outward-oriented exterior boundary faces of positively-oriented tetrahedron (v0, v1, v2,
  // v3):
  //    (v0, v2, v1), (v0, v1, v3), (v0, v3, v2), (v1, v2, v3)
  const double* faces[4][3] = {
      {v0, v2, v1},
      {v0, v1, v3},
      {v0, v3, v2},
      {v1, v2, v3},
  };

  for (int f = 0; f < 4; f++) {
    const double* a      = faces[f][0];
    const double* b      = faces[f][1];
    const double* c      = faces[f][2];
    double        min_fs = std::min({a[0], b[0], c[0]});
    if (!(boundary_mask & (1 << f)) && min_fs < 1.0 - kClipEps) continue;
    if (std::max({a[0], b[0], c[0]}) <= kClipEps ||
        min_fs >= 1.0 + kClipEps ||
        std::max({a[1], b[1], c[1]}) <= kClipEps ||
        std::min({a[1], b[1], c[1]}) >= 1.0 - kClipEps ||
        std::max({a[2], b[2], c[2]}) <= kClipEps ||
        std::min({a[2], b[2], c[2]}) >= 1.0 - kClipEps) {
      continue;
    }
    double nx = (b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]);
    if (std::abs(nx) <= 1e-16) continue;

    double buf0[16][3], buf1[16][3];
    for (int d = 0; d < 3; d++) {
      buf0[0][d] = a[d];
      buf0[1][d] = b[d];
      buf0[2][d] = c[d];
    }
    int n = 3;
    // Faces lying in the s = 1 plane are integrated as part of the cap: their
    // s-coordinate is not used, and clipping them against s <= 1 with zero
    // tolerance would drop the whole face when a vertex rounds to 1 + eps.
    // Faces that merely touch the plane and extend beyond it are clipped as
    // usual (their in-cell area is zero).
    double max_fs    = std::max({a[0], b[0], c[0]});
    bool   on_s1_cap = min_fs >= 1.0 - kClipEps && max_fs <= 1.0 + kClipEps;
    if (!on_s1_cap) {
      n = ClipPolygonAxis(buf0, n, 0, 0.0, -1.0, buf1);
      n = ClipPolygonAxis(buf1, n, 0, 1.0, +1.0, buf0);
    }
    n = clip_tu(buf0, n, buf1);
    integrate_clipped_poly(buf0, n, on_s1_cap);
  }

  // 2. Cap polygon on the plane s = 1 when the tetrahedron strictly straddles s = 1
  if (min_s < 1.0 - kClipEps && max_s > 1.0 + kClipEps) {
    const double* verts[4] = {v0, v1, v2, v3};
    int           idx_le[4], idx_gt[4];
    int           n_le = 0, n_gt = 0;
    for (int i = 0; i < 4; i++) {
      if (verts[i][0] <= 1.0) {
        idx_le[n_le++] = i;
      } else {
        idx_gt[n_gt++] = i;
      }
    }
    if (n_le > 0 && n_gt > 0) {
      auto edge_point = [&](int i, int j, double out[3]) {
        const double* pi = verts[i];
        const double* pj = verts[j];
        double        t  = (1.0 - pi[0]) / (pj[0] - pi[0]);
        out[0]           = 1.0;
        out[1]           = pi[1] + t * (pj[1] - pi[1]);
        out[2]           = pi[2] + t * (pj[2] - pi[2]);
      };

      double buf0[16][3], buf1[16][3];
      int    n = 0;
      if (n_le == 1) {
        for (int k = 0; k < 3; k++) { edge_point(idx_le[0], idx_gt[k], buf0[n++]); }
      } else if (n_gt == 1) {
        for (int k = 0; k < 3; k++) { edge_point(idx_le[k], idx_gt[0], buf0[n++]); }
      } else {
        // n_le == 2, n_gt == 2: cyclic perimeter order around K_{2,2}
        edge_point(idx_le[0], idx_gt[0], buf0[0]);
        edge_point(idx_le[0], idx_gt[1], buf0[1]);
        edge_point(idx_le[1], idx_gt[1], buf0[2]);
        edge_point(idx_le[1], idx_gt[0], buf0[3]);
        n = 4;
      }

      // orient cap polygon with outward normal +e_s (positive 2D area in (t, u))
      double area2 = 0.0;
      for (int m = 1; m + 1 < n; m++) {
        area2 += (buf0[m][1] - buf0[0][1]) * (buf0[m + 1][2] - buf0[0][2]) -
                 (buf0[m][2] - buf0[0][2]) * (buf0[m + 1][1] - buf0[0][1]);
      }
      if (area2 < 0.0) {
        for (int i = 1, j = n - 1; i < j; i++, j--) {
          std::swap(buf0[i][0], buf0[j][0]);
          std::swap(buf0[i][1], buf0[j][1]);
          std::swap(buf0[i][2], buf0[j][2]);
        }
      }

      n = clip_tu(buf0, n, buf1);
      integrate_clipped_poly(buf0, n, true);
    }
  }
}

// test if a triangle mesh (fdim == 2) is a closed, consistently-oriented surface
// after welding coincident 3D vertex positions
static bool IsClosedSurfaceMesh(const double* vpos,
                                const int*    elems,
                                int           ne,
                                const double  minmax[6]) {
  if (ne < 4) return false;
  double max_ext = std::max({
      minmax[3] - minmax[0],
      minmax[4] - minmax[1],
      minmax[5] - minmax[2],
      1e-6,
  });
  double inv_tol = 1e9 / max_ext;

  struct QuantVert {
    std::int64_t x, y, z;
    bool         operator==(const QuantVert& o) const { return x == o.x && y == o.y && z == o.z; }
  };
  struct QuantVertHash {
    std::size_t operator()(const QuantVert& v) const {
      std::size_t h  = std::hash<std::int64_t>{}(v.x);
      h             ^= std::hash<std::int64_t>{}(v.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
      h             ^= std::hash<std::int64_t>{}(v.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
      return h;
    }
  };

  std::unordered_map<QuantVert, int, QuantVertHash> welded_id;
  welded_id.reserve(ne * 2);
  auto get_welded_id = [&](int vid) {
    QuantVert q{
        static_cast<std::int64_t>(std::llround((vpos[3 * vid + 0] - minmax[0]) * inv_tol)),
        static_cast<std::int64_t>(std::llround((vpos[3 * vid + 1] - minmax[1]) * inv_tol)),
        static_cast<std::int64_t>(std::llround((vpos[3 * vid + 2] - minmax[2]) * inv_tol)),
    };
    auto [it, inserted] = welded_id.emplace(q, static_cast<int>(welded_id.size()));
    return it->second;
  };

  std::unordered_map<std::pair<int, int>, std::pair<int, int>, PairHash> edge_counts;
  edge_counts.reserve(ne * 2);
  int n_nondegen = 0;
  for (int e = 0; e < ne; e++) {
    int w[3] = {
        get_welded_id(elems[3 * e + 0]),
        get_welded_id(elems[3 * e + 1]),
        get_welded_id(elems[3 * e + 2]),
    };
    if (w[0] == w[1] || w[1] == w[2] || w[2] == w[0]) continue;
    n_nondegen++;
    for (int k = 0; k < 3; k++) {
      int   u       = w[k];
      int   v       = w[(k + 1) % 3];
      auto  key     = std::minmax(u, v);
      int   sign    = (u < v) ? 1 : -1;
      auto& entry   = edge_counts[key];
      entry.first  += 1;
      entry.second += sign;
    }
  }
  if (n_nondegen < 4) return false;
  for (const auto& [key, counts] : edge_counts) {
    if (counts.first < 2 || (counts.first % 2) != 0 || counts.second != 0) { return false; }
  }
  return true;
}


// identify cells with no mesh content and compute FCM subcell quadrature
// weights
void mjCFlex::ComputeCellEmpty(
    const double* vpos, const int* elems, int ne, int fdim, const double minmax[6]) {
  int cx     = spec.cellcount[0];
  int cy     = spec.cellcount[1];
  int cz     = spec.cellcount[2];
  int ncells = mjuu_gridSize(spec.cellcount);
  if (ncells <= 0) {
    cell_empty.clear();
    cell_full.clear();
    cell_vol.clear();
    cell_alphas.clear();
    return;
  }

  double dx = minmax[3] - minmax[0];
  double dy = minmax[4] - minmax[1];
  double dz = minmax[5] - minmax[2];

  cell_empty.assign(ncells, false);
  cell_full.assign(ncells, true);
  cell_vol.assign(ncells, 1.0);
  cell_alphas.assign(ncells, {});

  int nvpe = fdim + 1;
  if (nvpe <= 0 || ne <= 0) { return; }

  auto cellIdxLo = [](double coord, double lo, double d, int nc) {
    if (d <= 0) return 0;
    double eps = 1e-9 * d;
    int    c   = static_cast<int>(std::floor((coord - eps - lo) / d * nc));
    return std::max(0, std::min(nc - 1, c));
  };
  auto cellIdxHi = [](double coord, double lo, double d, int nc) {
    if (d <= 0) return 0;
    double eps = 1e-9 * d;
    int    c   = static_cast<int>(std::floor((coord + eps - lo) / d * nc));
    return std::max(0, std::min(nc - 1, c));
  };
  auto cell_range = [&](const double elo[3], const double ehi[3], int c0[3], int c1[3]) {
    c0[0] = cellIdxLo(elo[0], minmax[0], dx, cx);
    c1[0] = cellIdxHi(ehi[0], minmax[0], dx, cx);
    c0[1] = cellIdxLo(elo[1], minmax[1], dy, cy);
    c1[1] = cellIdxHi(ehi[1], minmax[1], dy, cy);
    c0[2] = cellIdxLo(elo[2], minmax[2], dz, cz);
    c1[2] = cellIdxHi(ehi[2], minmax[2], dz, cz);
  };

  // fallback to AABB overlap if any grid box dimension is degenerate
  if (dx <= mjMINVAL || dy <= mjMINVAL || dz <= mjMINVAL) {
    std::vector<bool> has_element(ncells, false);
    for (int e = 0; e < ne; e++) {
      double elo[3] = {1e30, 1e30, 1e30};
      double ehi[3] = {-1e30, -1e30, -1e30};
      for (int v = 0; v < nvpe; v++) {
        int vid = elems[nvpe * e + v];
        for (int j = 0; j < 3; j++) {
          elo[j] = std::min(elo[j], vpos[3 * vid + j]);
          ehi[j] = std::max(ehi[j], vpos[3 * vid + j]);
        }
      }
      int c0[3], c1[3];
      cell_range(elo, ehi, c0, c1);
      for (int ci = c0[0]; ci <= c1[0]; ci++) {
        for (int cj = c0[1]; cj <= c1[1]; cj++) {
          for (int ck = c0[2]; ck <= c1[2]; ck++) {
            has_element[ci * cy * cz + cj * cz + ck] = true;
          }
        }
      }
    }
    if (ncells > 1) {
      for (int c = 0; c < ncells; c++) {
        cell_empty[c] = !has_element[c];
        cell_full[c]  = has_element[c];
        cell_vol[c]   = has_element[c] ? 1.0 : 0.0;
      }
    }
    return;
  }

  mjCCache*   cache     = reinterpret_cast<mjCCache*>(mj_getCache()->impl_);
  bool        use_cache = false;
  FcmCacheSig fcm_sig;
  std::string fcm_cache_key;
  if (cache != nullptr &&
      cache->Capacity() > 0 &&
      BuildFcmCacheSig(vpos, elems, ne, fdim, spec.order, spec.cellcount, minmax, &fcm_sig)) {
    fcm_cache_key = fcm_sig.DigestKey();
    if (LoadFcmFromCache(cache,
                         fcm_cache_key,
                         fcm_sig,
                         cell_empty,
                         cell_full,
                         cell_vol,
                         cell_alphas)) {
      return;
    }
    use_cache = true;
  }

  double hx = dx / cx;
  double hy = dy / cy;
  double hz = dz / cz;
  double mx = (cx > 1) ? kSliverMargin * hx : 0.0;
  double my = (cy > 1) ? kSliverMargin * hy : 0.0;
  double mz = (cz > 1) ? kSliverMargin * hz : 0.0;

  int                 order   = std::max(1, spec.order);
  int                 nbasis  = order + 1;
  int                 nq_axis = kFcmSubdiv * nbasis;
  int                 nq_cell = nq_axis * nq_axis * nq_axis;
  int                 nmom    = 2 * order + 1;
  std::vector<double> qpts(nq_axis);
  std::vector<double> qwts(nq_axis);
  CompositeGaussLegendre(order, qpts.data(), qwts.data());

  double H[6][5] = {};
  BuildLegendreMomentProjector(order, qpts.data(), qwts.data(), H);

  int    n_duffy          = (order == 1) ? 5 : 8;
  double duffy_pts[8]     = {};
  double duffy_wts[8]     = {};
  int    n_duffy_cap      = 2 * order + 1;
  double duffy_cap_pts[5] = {};
  double duffy_cap_wts[5] = {};
  quadratureGaussLegendre(duffy_pts, duffy_wts, n_duffy, 0.0, 1.0);
  quadratureGaussLegendre(duffy_cap_pts, duffy_cap_wts, n_duffy_cap, 0.0, 1.0);

  double inv_hx = 1.0 / hx;
  double inv_hy = 1.0 / hy;
  double inv_hz = 1.0 / hz;

  auto moments_to_cell_quad = [&](const double M[5][5][5], int c) {
    double vol_exact = M[0][0][0];
    cell_empty[c]    = false;
    if (vol_exact >= 1.0 - 1e-7) {
      cell_full[c] = true;
      cell_vol[c]  = 1.0;
      cell_alphas[c].clear();
    } else if (vol_exact <= 1e-12) {
      cell_full[c] = false;
      cell_vol[c]  = kFcmAlphaMin;
      cell_alphas[c].assign(nq_cell, kFcmAlphaMin);
    } else {
      double T1[5][5][6] = {};
      for (int a = 0; a < nmom; a++) {
        for (int b = 0; b < nmom; b++) {
          for (int pu = 0; pu < nq_axis; pu++) {
            double s = 0.0;
            for (int mc = 0; mc < nmom; mc++) { s += M[a][b][mc] * H[pu][mc]; }
            T1[a][b][pu] = s;
          }
        }
      }
      double T2[5][6][6] = {};
      for (int a = 0; a < nmom; a++) {
        for (int pt = 0; pt < nq_axis; pt++) {
          for (int pu = 0; pu < nq_axis; pu++) {
            double s = 0.0;
            for (int mb = 0; mb < nmom; mb++) { s += T1[a][mb][pu] * H[pt][mb]; }
            T2[a][pt][pu] = s;
          }
        }
      }
      std::vector<double> alphas(nq_cell);
      int                 q_idx = 0;
      for (int ps = 0; ps < nq_axis; ps++) {
        for (int pt = 0; pt < nq_axis; pt++) {
          for (int pu = 0; pu < nq_axis; pu++) {
            double s = 0.0;
            for (int ma = 0; ma < nmom; ma++) { s += T2[ma][pt][pu] * H[ps][ma]; }
            alphas[q_idx++] = kFcmAlphaMin + (1.0 - kFcmAlphaMin) * s;
          }
        }
      }
      cell_full[c]   = false;
      cell_vol[c]    = kFcmAlphaMin + (1.0 - kFcmAlphaMin) * std::min(1.0, vol_exact);
      cell_alphas[c] = std::move(alphas);
    }
  };

  std::vector<bool> has_element(ncells, false);
  std::vector<bool> has_core(ncells, false);

  auto rasterize_bbox =
      [&](const double elo[3], const double ehi[3], auto intersects, auto on_hit) {
        int c0[3], c1[3];
        cell_range(elo, ehi, c0, c1);
        for (int ci = c0[0]; ci <= c1[0]; ci++) {
          double bmin_x = minmax[0] + ci * hx;
          double bmax_x = bmin_x + hx;
          for (int cj = c0[1]; cj <= c1[1]; cj++) {
            double bmin_y = minmax[1] + cj * hy;
            double bmax_y = bmin_y + hy;
            for (int ck = c0[2]; ck <= c1[2]; ck++) {
              double bmin_z  = minmax[2] + ck * hz;
              double bmax_z  = bmin_z + hz;
              double bmin[3] = {bmin_x, bmin_y, bmin_z};
              double bmax[3] = {bmax_x, bmax_y, bmax_z};
              if (intersects(bmin, bmax)) {
                int c          = ci * cy * cz + cj * cz + ck;
                has_element[c] = true;
                double cmin[3] = {bmin_x + mx, bmin_y + my, bmin_z + mz};
                double cmax[3] = {bmax_x - mx, bmax_y - my, bmax_z - mz};
                if (intersects(cmin, cmax)) { has_core[c] = true; }
                on_hit(c);
              }
            }
          }
        }
      };
  auto has_any_core = [&]() {
    for (bool core : has_core) {
      if (core) return true;
    }
    return false;
  };
  auto finalize_binary_occupancy = [&](bool any_core) {
    for (int c = 0; c < ncells; c++) {
      bool active   = any_core ? has_core[c] : has_element[c];
      bool empty    = (ncells > 1) && !active;
      cell_empty[c] = empty;
      cell_full[c]  = !empty;
      cell_vol[c]   = empty ? 0.0 : 1.0;
      cell_alphas[c].clear();
    }
  };

  auto integrate_tet_collection = [&](auto get_tet_verts) {
    std::vector<TetCellData>      valid_tets;
    std::vector<std::vector<int>> cell_tets(ncells);
    double                        vol_scale = hx * hy * hz;
    double                        bbox_eps  = 1e-7 * std::max({hx, hy, hz});

    for (int e = 0; e < ne; e++) {
      const double *v0, *v1, *v2, *v3;
      get_tet_verts(e, v0, v1, v2, v3);

      double elo[3], ehi[3];
      for (int j = 0; j < 3; j++) {
        elo[j] = std::min({v0[j], v1[j], v2[j], v3[j]});
        ehi[j] = std::max({v0[j], v1[j], v2[j], v3[j]});
      }

      double d1[3] = {v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
      double d2[3] = {v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};
      double d3[3] = {v3[0] - v0[0], v3[1] - v0[1], v3[2] - v0[2]};
      double c1[3], c2[3], c3[3];
      mjuu_crossvec(c1, d2, d3);
      mjuu_crossvec(c2, d3, d1);
      mjuu_crossvec(c3, d1, d2);
      double det = mjuu_dot3(d1, c1);

      int                tet_id  = -1;
      const TetCellData* tet_ptr = nullptr;
      if (std::abs(det) > 1e-14 * vol_scale) {
        TetCellData td;
        mjuu_copyvec(td.v[0], v0, 3);
        if (det > 0.0) {
          mjuu_copyvec(td.v[1], v1, 3);
          mjuu_copyvec(td.v[2], v2, 3);
        } else {
          mjuu_copyvec(td.v[1], v2, 3);
          mjuu_copyvec(td.v[2], v1, 3);
        }
        mjuu_copyvec(td.v[3], v3, 3);
        mjuu_copyvec(td.v0, v0, 3);
        double inv_det = 1.0 / det;
        for (int j = 0; j < 3; j++) {
          td.invM[0][j] = c1[j] * inv_det;
          td.invM[1][j] = c2[j] * inv_det;
          td.invM[2][j] = c3[j] * inv_det;
          td.lo[j]      = elo[j] - bbox_eps;
          td.hi[j]      = ehi[j] + bbox_eps;
        }
        tet_id = static_cast<int>(valid_tets.size());
        valid_tets.push_back(td);
        tet_ptr = &valid_tets.back();
      }

      rasterize_bbox(
          elo,
          ehi,
          [&](const double bmin[3], const double bmax[3]) {
            return TetIntersectsBox(v0, v1, v2, v3, tet_ptr, bmin, bmax);
          },
          [&](int c) {
            if (tet_id >= 0) { cell_tets[c].push_back(tet_id); }
          });
    }

    bool any_core = has_any_core();
    if (valid_tets.empty()) {
      finalize_binary_occupancy(any_core);
      return;
    }

    // Cancel shared interior faces with opposite orientation across valid_tets
    double max_ext = std::max({dx, dy, dz, 1e-6});
    double inv_tol = 1e9 / max_ext;
    struct QuantVert {
      std::int64_t x, y, z;
      bool         operator==(const QuantVert& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct QuantVertHash {
      std::size_t operator()(const QuantVert& v) const {
        std::size_t h  = std::hash<std::int64_t>{}(v.x);
        h             ^= std::hash<std::int64_t>{}(v.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h             ^= std::hash<std::int64_t>{}(v.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
        return h;
      }
    };
    struct FaceKey {
      int  a, b, c;
      bool operator==(const FaceKey& o) const { return a == o.a && b == o.b && c == o.c; }
    };
    struct FaceKeyHash {
      std::size_t operator()(const FaceKey& f) const {
        std::size_t h  = std::hash<int>{}(f.a);
        h             ^= std::hash<int>{}(f.b) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h             ^= std::hash<int>{}(f.c) + 0x9e3779b9 + (h << 6) + (h >> 2);
        return h;
      }
    };
    struct FaceMatch {
      int count    = 0;
      int sign_sum = 0;
      int tid0     = -1;
      int f0       = -1;
      int tid1     = -1;
      int f1       = -1;
    };

    std::unordered_map<QuantVert, int, QuantVertHash> welded_id;
    welded_id.reserve(valid_tets.size() * 2);
    auto get_welded_id = [&](const double p[3]) {
      QuantVert q{
          static_cast<std::int64_t>(std::llround((p[0] - minmax[0]) * inv_tol)),
          static_cast<std::int64_t>(std::llround((p[1] - minmax[1]) * inv_tol)),
          static_cast<std::int64_t>(std::llround((p[2] - minmax[2]) * inv_tol)),
      };
      auto [it, inserted] = welded_id.emplace(q, static_cast<int>(welded_id.size()));
      return it->second;
    };

    static constexpr int kTetFaces[4][3] = {
        {0, 2, 1},
        {0, 1, 3},
        {0, 3, 2},
        {1, 2, 3},
    };
    std::unordered_map<FaceKey, FaceMatch, FaceKeyHash> face_map;
    face_map.reserve(valid_tets.size() * 4);
    for (int tid = 0; tid < static_cast<int>(valid_tets.size()); tid++) {
      const TetCellData& td   = valid_tets[tid];
      int                w[4] = {
          get_welded_id(td.v[0]),
          get_welded_id(td.v[1]),
          get_welded_id(td.v[2]),
          get_welded_id(td.v[3]),
      };
      for (int f = 0; f < 4; f++) {
        int u0 = w[kTetFaces[f][0]];
        int u1 = w[kTetFaces[f][1]];
        int u2 = w[kTetFaces[f][2]];
        int s0 = u0, s1 = u1, s2 = u2, sign = 1;
        if (s0 > s1) {
          std::swap(s0, s1);
          sign = -sign;
        }
        if (s1 > s2) {
          std::swap(s1, s2);
          sign = -sign;
        }
        if (s0 > s1) {
          std::swap(s0, s1);
          sign = -sign;
        }
        auto& entry = face_map[FaceKey{s0, s1, s2}];
        if (entry.count == 0) {
          entry.tid0 = tid;
          entry.f0   = f;
        } else if (entry.count == 1) {
          entry.tid1 = tid;
          entry.f1   = f;
        }
        entry.count    += 1;
        entry.sign_sum += sign;
      }
    }
    for (const auto& [key, entry] : face_map) {
      if (entry.count == 2 && entry.sign_sum == 0) {
        valid_tets[entry.tid0].boundary_mask &= ~(1 << entry.f0);
        valid_tets[entry.tid1].boundary_mask &= ~(1 << entry.f1);
      }
    }

    for (int ci = 0; ci < cx; ci++) {
      double bmin_x = minmax[0] + ci * hx;
      for (int cj = 0; cj < cy; cj++) {
        double bmin_y = minmax[1] + cj * hy;
        for (int ck = 0; ck < cz; ck++) {
          double bmin_z = minmax[2] + ck * hz;
          int    c      = ci * cy * cz + cj * cz + ck;
          bool   active = any_core ? has_core[c] : has_element[c];
          if (!active) {
            if (ncells > 1) {
              cell_empty[c] = true;
              cell_full[c]  = false;
              cell_vol[c]   = 0.0;
            } else {
              cell_empty[c] = false;
              cell_full[c]  = false;
              cell_vol[c]   = kFcmAlphaMin;
              cell_alphas[c].assign(nq_cell, kFcmAlphaMin);
            }
            continue;
          }

          const auto& tets_c            = cell_tets[c];
          double      bmin[3]           = {bmin_x, bmin_y, bmin_z};
          double      bmax[3]           = {bmin_x + hx, bmin_y + hy, bmin_z + hz};
          bool        has_boundary_face = false;
          for (int tid : tets_c) {
            const TetCellData& td = valid_tets[tid];
            if (td.boundary_mask == 0) continue;
            for (int f = 0; f < 4; f++) {
              if (!(td.boundary_mask & (1 << f))) continue;
              if (TriangleIntersectsBox(td.v[kTetFaces[f][0]],
                                        td.v[kTetFaces[f][1]],
                                        td.v[kTetFaces[f][2]],
                                        bmin,
                                        bmax)) {
                has_boundary_face = true;
                break;
              }
            }
            if (has_boundary_face) break;
          }
          if (!has_boundary_face) {
            cell_empty[c] = false;
            cell_full[c]  = true;
            cell_vol[c]   = 1.0;
            cell_alphas[c].clear();
            continue;
          }

          double M[5][5][5] = {};
          for (int tid : tets_c) {
            const TetCellData& td = valid_tets[tid];
            double             lv[4][3];
            for (int k = 0; k < 4; k++) {
              lv[k][0] = (td.v[k][0] - bmin_x) * inv_hx;
              lv[k][1] = (td.v[k][1] - bmin_y) * inv_hy;
              lv[k][2] = (td.v[k][2] - bmin_z) * inv_hz;
            }
            AccumulateClippedTetMoments(lv[0],
                                        lv[1],
                                        lv[2],
                                        lv[3],
                                        td.boundary_mask,
                                        1.0,
                                        nmom,
                                        n_duffy,
                                        duffy_pts,
                                        duffy_wts,
                                        n_duffy_cap,
                                        duffy_cap_pts,
                                        duffy_cap_wts,
                                        M);
          }

          moments_to_cell_quad(M, c);
        }
      }
    }
  };

  if (fdim == 3) {
    integrate_tet_collection(
        [&](int e, const double*& v0, const double*& v1, const double*& v2, const double*& v3) {
          v0 = vpos + 3 * elems[4 * e + 0];
          v1 = vpos + 3 * elems[4 * e + 1];
          v2 = vpos + 3 * elems[4 * e + 2];
          v3 = vpos + 3 * elems[4 * e + 3];
        });
  } else if (fdim == 2) {
    double origin[3] = {
        0.5 * (minmax[0] + minmax[3]),
        0.5 * (minmax[1] + minmax[4]),
        0.5 * (minmax[2] + minmax[5]),
    };
    double vol_scale = hx * hy * hz;
    double total_det = 0.0;
    bool   has_pos   = false;
    bool   has_neg   = false;
    bool   is_closed = IsClosedSurfaceMesh(vpos, elems, ne, minmax);
    if (is_closed) {
      for (int e = 0; e < ne; e++) {
        const double* a     = vpos + 3 * elems[3 * e + 0];
        const double* b     = vpos + 3 * elems[3 * e + 1];
        const double* c     = vpos + 3 * elems[3 * e + 2];
        double        d1[3] = {a[0] - origin[0], a[1] - origin[1], a[2] - origin[2]};
        double        d2[3] = {b[0] - origin[0], b[1] - origin[1], b[2] - origin[2]};
        double        d3[3] = {c[0] - origin[0], c[1] - origin[1], c[2] - origin[2]};
        double        c1[3];
        mjuu_crossvec(c1, d2, d3);
        double det  = mjuu_dot3(d1, c1);
        total_det  += det;
        if (det > 1e-14 * vol_scale) has_pos = true;
        if (det < -1e-14 * vol_scale) has_neg = true;
      }
      if (std::abs(total_det) <= 1e-12 * vol_scale) { is_closed = false; }
    }

    // If the closed surface is star-shaped with respect to the bounding-box
    // center (all non-degenerate cones have the same orientation sign), the
    // cones (origin, a, b, c) form an exact tetrahedral partition of the
    // interior, identical to fdim == 3.
    if (is_closed && !(has_pos && has_neg)) {
      integrate_tet_collection(
          [&](int e, const double*& v0, const double*& v1, const double*& v2, const double*& v3) {
            v0 = origin;
            v1 = vpos + 3 * elems[3 * e + 0];
            v2 = vpos + 3 * elems[3 * e + 1];
            v3 = vpos + 3 * elems[3 * e + 2];
          });
      if (use_cache) {
        StoreFcmInCache(cache,
                        fcm_cache_key,
                        std::move(fcm_sig),
                        cell_empty,
                        cell_full,
                        cell_vol,
                        cell_alphas);
      }
      return;
    }

    std::vector<TriCellData>      tris(ne);
    std::vector<std::vector<int>> cell_tris(ncells);
    for (int e = 0; e < ne; e++) {
      const double* v0 = vpos + 3 * elems[3 * e + 0];
      const double* v1 = vpos + 3 * elems[3 * e + 1];
      const double* v2 = vpos + 3 * elems[3 * e + 2];
      mjuu_copyvec(tris[e].a, v0, 3);
      mjuu_copyvec(tris[e].b, v1, 3);
      mjuu_copyvec(tris[e].c, v2, 3);

      double elo[3], ehi[3];
      for (int j = 0; j < 3; j++) {
        elo[j] = std::min({v0[j], v1[j], v2[j]});
        ehi[j] = std::max({v0[j], v1[j], v2[j]});
      }

      rasterize_bbox(
          elo,
          ehi,
          [&](const double bmin[3], const double bmax[3]) {
            return TriangleIntersectsBox(v0, v1, v2, bmin, bmax);
          },
          [&](int c) { cell_tris[c].push_back(e); });
    }

    // Build Fast Winding Number BVH (Barill et al. 2018) once for the mesh
    FastWindingBVH winding_bvh;
    winding_bvh.Build(tris);

    // Cells intersecting the shrunken core (has_core) are always active
    // (including open sheets). WindingNumber is only evaluated once per
    // connected component of non-intersected cells (propagated from adjacent
    // !has_element neighbors) to keep hollow interiors of closed shells, plus
    // on pure sliver cells (has_element && !has_core).
    constexpr double  kWindingThreshold = 0.5 - 1e-5;
    bool              any_inside        = is_closed;
    std::vector<bool> is_cut_cell(ncells, false);

    for (int ci = 0; ci < cx; ci++) {
      double bmin_x = minmax[0] + ci * hx;
      for (int cj = 0; cj < cy; cj++) {
        double bmin_y = minmax[1] + cj * hy;
        for (int ck = 0; ck < cz; ck++) {
          double bmin_z = minmax[2] + ck * hz;
          int    c      = ci * cy * cz + cj * cz + ck;

          if (!has_element[c] || (!has_core[c] && ncells > 1)) {
            bool inside = false;
            if (!has_element[c] && ck > 0 && !has_element[c - 1]) {
              inside = cell_full[c - 1];
            } else if (!has_element[c] && cj > 0 && !has_element[c - cz]) {
              inside = cell_full[c - cz];
            } else if (!has_element[c] && ci > 0 && !has_element[c - cy * cz]) {
              inside = cell_full[c - cy * cz];
            } else {
              double center[3] = {bmin_x + 0.5 * hx, bmin_y + 0.5 * hy, bmin_z + 0.5 * hz};
              inside           = std::abs(winding_bvh.Evaluate(center)) >= kWindingThreshold;
            }
            if (!has_element[c]) {
              if (inside) {
                any_inside    = true;
                cell_empty[c] = false;
                cell_full[c]  = true;
                cell_vol[c]   = 1.0;
              } else {
                cell_empty[c] = (ncells > 1);
                cell_full[c]  = false;
                cell_vol[c]   = (ncells > 1) ? 0.0 : kFcmAlphaMin;
                if (ncells == 1) { cell_alphas[c].assign(nq_cell, kFcmAlphaMin); }
              }
              continue;
            } else if (!inside) {
              // surface only grazes outer sliver margin from outside: prune
              // cell
              cell_empty[c] = true;
              cell_full[c]  = false;
              cell_vol[c]   = 0.0;
              continue;
            }
          }

          if (is_closed) {
            is_cut_cell[c] = true;
            continue;
          }

          // Fallback for open/non-watertight triangle soups, which have no
          // closed boundary for the divergence theorem to integrate over:
          // classify each composite Gauss point with the FastWindingBVH
          // indicator (|w| >= 0.5) and give it full or kFcmAlphaMin weight.
          // This is the only path that still uses point sampling, and it is
          // kept deliberately for such meshes.
          const auto& tris_c                                      = cell_tris[c];
          bool        sub_cut[kFcmSubdiv][kFcmSubdiv][kFcmSubdiv] = {};
          bool        sub_in[kFcmSubdiv][kFcmSubdiv][kFcmSubdiv]  = {};
          for (int si = 0; si < kFcmSubdiv; si++) {
            double smin_x = bmin_x + (si * hx) / kFcmSubdiv;
            double smax_x = bmin_x + ((si + 1) * hx) / kFcmSubdiv;
            for (int sj = 0; sj < kFcmSubdiv; sj++) {
              double smin_y = bmin_y + (sj * hy) / kFcmSubdiv;
              double smax_y = bmin_y + ((sj + 1) * hy) / kFcmSubdiv;
              for (int sk = 0; sk < kFcmSubdiv; sk++) {
                double smin[3] = {smin_x, smin_y, bmin_z + (sk * hz) / kFcmSubdiv};
                double smax[3] = {smax_x, smax_y, bmin_z + ((sk + 1) * hz) / kFcmSubdiv};
                bool   cut     = false;
                for (int tid : tris_c) {
                  if (TriangleIntersectsBox(tris[tid].a, tris[tid].b, tris[tid].c, smin, smax)) {
                    cut = true;
                    break;
                  }
                }
                sub_cut[si][sj][sk] = cut;
                if (!cut) {
                  double sc[3]       = {0.5 * (smin[0] + smax[0]),
                                        0.5 * (smin[1] + smax[1]),
                                        0.5 * (smin[2] + smax[2])};
                  sub_in[si][sj][sk] = std::abs(winding_bvh.Evaluate(sc)) >= kWindingThreshold;
                }
              }
            }
          }

          std::vector<double> alphas(nq_cell, kFcmAlphaMin);
          int                 n_inside = 0;
          double              vol      = 0.0;
          int                 q_idx    = 0;

          for (int ps = 0; ps < nq_axis; ps++) {
            int    si      = ps / nbasis;
            double x_coord = bmin_x + qpts[ps] * hx;
            double ws      = qwts[ps];
            for (int pt = 0; pt < nq_axis; pt++) {
              int    sj      = pt / nbasis;
              double y_coord = bmin_y + qpts[pt] * hy;
              double wst     = ws * qwts[pt];
              for (int pu = 0; pu < nq_axis; pu++) {
                int    sk     = pu / nbasis;
                double w_q    = wst * qwts[pu];
                bool   inside = false;
                if (!sub_cut[si][sj][sk]) {
                  inside = sub_in[si][sj][sk];
                } else {
                  double x_q[3] = {x_coord, y_coord, bmin_z + qpts[pu] * hz};
                  inside        = std::abs(winding_bvh.Evaluate(x_q)) >= kWindingThreshold;
                }
                if (inside) {
                  alphas[q_idx] = 1.0;
                  n_inside++;
                  any_inside = true;
                }
                vol += w_q * alphas[q_idx];
                q_idx++;
              }
            }
          }

          cell_empty[c] = false;
          if (n_inside == nq_cell) {
            cell_full[c] = true;
            cell_vol[c]  = 1.0;
          } else {
            cell_full[c]   = false;
            cell_vol[c]    = vol;
            cell_alphas[c] = std::move(alphas);
          }
        }
      }
    }

    if (is_closed) {
      struct MomentGrid {
        double M[5][5][5] = {};
      };
      std::vector<MomentGrid> cell_moments(ncells);
      double                  orient = (total_det >= 0.0) ? 1.0 : -1.0;

      for (int e = 0; e < ne; e++) {
        const double* a = tris[e].a;
        const double* b = tris[e].b;
        const double* c = tris[e].c;

        double d1[3] = {a[0] - origin[0], a[1] - origin[1], a[2] - origin[2]};
        double d2[3] = {b[0] - origin[0], b[1] - origin[1], b[2] - origin[2]};
        double d3[3] = {c[0] - origin[0], c[1] - origin[1], c[2] - origin[2]};
        double c1[3];
        mjuu_crossvec(c1, d2, d3);
        double det = mjuu_dot3(d1, c1);

        // A triangle coplanar with origin forms a flat cone with no volume, but
        // its surface face (a, b, c) still carries boundary flux: the three
        // radial faces skipped under boundary_mask = 0x8 sum to exactly this
        // face, so dropping the triangle leaves the neighbors' skipped radial
        // faces uncancelled. Keep it with the mesh orientation: for both
        // det > 0 and det < 0 the signed flux of face (v1, v2, v3) equals
        // orient times the outward flux of (a, b, c).
        bool          positive = (det > 0.0) || std::abs(det) <= 1e-14 * vol_scale;
        double        sign_w   = positive ? orient : -orient;
        const double* tv[4]    = {
            origin,
            positive ? a : b,
            positive ? b : a,
            c,
        };

        double elo[3], ehi[3];
        for (int j = 0; j < 3; j++) {
          elo[j] = std::min({origin[j], a[j], b[j], c[j]});
          ehi[j] = std::max({origin[j], a[j], b[j], c[j]});
        }

        int c_lo[3], c_hi[3];
        cell_range(elo, ehi, c_lo, c_hi);

        for (int ci = c_lo[0]; ci <= c_hi[0]; ci++) {
          double bmin_x = minmax[0] + ci * hx;
          for (int cj = c_lo[1]; cj <= c_hi[1]; cj++) {
            double bmin_y = minmax[1] + cj * hy;
            for (int ck = c_lo[2]; ck <= c_hi[2]; ck++) {
              int cell_idx = ci * cy * cz + cj * cz + ck;
              if (!is_cut_cell[cell_idx]) continue;
              double bmin_z = minmax[2] + ck * hz;
              double lv[4][3];
              for (int k = 0; k < 4; k++) {
                lv[k][0] = (tv[k][0] - bmin_x) * inv_hx;
                lv[k][1] = (tv[k][1] - bmin_y) * inv_hy;
                lv[k][2] = (tv[k][2] - bmin_z) * inv_hz;
              }
              AccumulateClippedTetMoments(lv[0],
                                          lv[1],
                                          lv[2],
                                          lv[3],
                                          0x8,
                                          sign_w,
                                          nmom,
                                          n_duffy,
                                          duffy_pts,
                                          duffy_wts,
                                          n_duffy_cap,
                                          duffy_cap_pts,
                                          duffy_cap_wts,
                                          cell_moments[cell_idx].M);
            }
          }
        }
      }

      for (int c = 0; c < ncells; c++) {
        if (!is_cut_cell[c]) continue;
        moments_to_cell_quad(cell_moments[c].M, c);
      }
    }

    // if surface is open and encloses no volume, fallback to has_core /
    // has_element with full occupancy
    if (!any_inside) { finalize_binary_occupancy(has_any_core()); }
  } else {
    for (int e = 0; e < ne; e++) {
      const double* v0 = vpos + 3 * elems[2 * e + 0];
      const double* v1 = vpos + 3 * elems[2 * e + 1];
      double        elo[3], ehi[3];
      for (int j = 0; j < 3; j++) {
        elo[j] = std::min(v0[j], v1[j]);
        ehi[j] = std::max(v0[j], v1[j]);
      }
      rasterize_bbox(
          elo,
          ehi,
          [&](const double bmin[3], const double bmax[3]) {
            return SegmentIntersectsBox(v0, v1, bmin, bmax);
          },
          [](int) {});
    }
    finalize_binary_occupancy(has_any_core());
  }
  if (use_cache) {
    StoreFcmInCache(cache,
                    fcm_cache_key,
                    std::move(fcm_sig),
                    cell_empty,
                    cell_full,
                    cell_vol,
                    cell_alphas);
  }
}


// inclusive cell-index range along one axis adjacent to grid node g
static void NodeCellRange(int g, int order, int nc, int& cmin, int& cmax) {
  cmin = std::max(0, g == 0 ? 0 : (g - 1) / order);
  cmax = std::min(nc - 1, g / order);
}


// return true if all cells adjacent to node (gi, gj, gk) are empty
bool mjCFlex::NodeInEmptyCells(int gi, int gj, int gk) const {
  if (cell_empty.empty() || spec.order <= 0) { return false; }
  int cx    = spec.cellcount[0];
  int cy    = spec.cellcount[1];
  int cz    = spec.cellcount[2];
  int order = spec.order;
  int ci_min, ci_max, cj_min, cj_max, ck_min, ck_max;
  NodeCellRange(gi, order, cx, ci_min, ci_max);
  NodeCellRange(gj, order, cy, cj_min, cj_max);
  NodeCellRange(gk, order, cz, ck_min, ck_max);

  for (int ci = ci_min; ci <= ci_max; ci++) {
    for (int cj = cj_min; cj <= cj_max; cj++) {
      for (int ck = ck_min; ck <= ck_max; ck++) {
        if (!cell_empty[ci * cy * cz + cj * cz + ck]) { return false; }
      }
    }
  }
  return true;
}


// compute positive mass-lumping basis function on [0, 1] with exact
// Simpson/trilinear integrals
static inline double MassBasis1D(double s, int l, int order) {
  if (order == 1) { return (l == 0) ? (1.0 - s) : s; }
  if (l == 0) { return 0.5 * (1.0 - s) * (1.0 - s); }
  if (l == 1) { return 0.5 + s * (1.0 - s); }
  return 0.5 * s * s;
}


// compute FCM volume-weighted nodal mass weight for node (gi, gj, gk)
double mjCFlex::NodeMassWeight(int gi, int gj, int gk) const {
  int cx      = spec.cellcount[0];
  int cy      = spec.cellcount[1];
  int cz      = spec.cellcount[2];
  int order   = std::max(1, spec.order);
  int nbasis  = order + 1;
  int nq_axis = kFcmSubdiv * nbasis;

  double qpts[6];
  double qwts[6];
  CompositeGaussLegendre(order, qpts, qwts);
  double m1d[3][6] = {};
  for (int l = 0; l < nbasis; l++) {
    for (int p = 0; p < nq_axis; p++) { m1d[l][p] = qwts[p] * MassBasis1D(qpts[p], l, order); }
  }

  const double  massP1[2] = {0.5, 0.5};
  const double  massP2[3] = {1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0};
  const double* full_w    = (order == 1) ? massP1 : massP2;

  int ci_min, ci_max, cj_min, cj_max, ck_min, ck_max;
  NodeCellRange(gi, order, cx, ci_min, ci_max);
  NodeCellRange(gj, order, cy, cj_min, cj_max);
  NodeCellRange(gk, order, cz, ck_min, ck_max);

  double weight = 0.0;
  for (int ci = ci_min; ci <= ci_max; ci++) {
    for (int cj = cj_min; cj <= cj_max; cj++) {
      for (int ck = ck_min; ck <= ck_max; ck++) {
        int c = ci * cy * cz + cj * cz + ck;
        if (!cell_empty.empty() && cell_empty[c]) { continue; }
        int    li     = gi - ci * order;
        int    lj     = gj - cj * order;
        int    lk     = gk - ck * order;
        double w_full = full_w[li] * full_w[lj] * full_w[lk];
        if (c >= static_cast<int>(cell_alphas.size()) || cell_alphas[c].empty()) {
          weight += w_full;
        } else {
          const std::vector<double>& alphas   = cell_alphas[c];
          const double*              ms       = m1d[li];
          const double*              mt       = m1d[lj];
          const double*              mu       = m1d[lk];
          double                     c_weight = 0.0;
          int                        q_idx    = 0;
          for (int ps = 0; ps < nq_axis; ps++) {
            double ws = ms[ps];
            for (int pt = 0; pt < nq_axis; pt++) {
              double wst = ws * mt[pt];
              for (int pu = 0; pu < nq_axis; pu++) { c_weight += wst * mu[pu] * alphas[q_idx++]; }
            }
          }
          weight += std::max(c_weight, kFcmMassMin * w_full);
        }
      }
    }
  }
  return weight;
}


// create flex BVH
void mjCFlex::CreateBVH() {
  int nbvh = 0;

  // allocate element bounding boxes
  elemaabb_.resize(6 * nelem);
  tree.AllocateBoundingVolumes(nelem);

  // construct element bounding boxes, add to hierarchy
  for (int e = 0; e < nelem; e++) {
    const int* edata = elem_.data() + e * (dim + 1);

    // skip inactive in 3D
    if (dim == 3 && elemlayer[e] >= activelayers) { continue; }

    // compute min and max along each global axis
    double xmin[3], xmax[3];
    mjuu_copyvec(xmin, vertxpos.data() + 3 * edata[0], 3);
    mjuu_copyvec(xmax, vertxpos.data() + 3 * edata[0], 3);
    for (int i = 1; i <= dim; i++) {
      for (int j = 0; j < 3; j++) {
        xmin[j] = std::min(xmin[j], vertxpos[3 * edata[i] + j]);
        xmax[j] = std::max(xmax[j], vertxpos[3 * edata[i] + j]);
      }
    }

    // compute aabb (center, size)
    elemaabb_[6 * e + 0] = 0.5 * (xmax[0] + xmin[0]);
    elemaabb_[6 * e + 1] = 0.5 * (xmax[1] + xmin[1]);
    elemaabb_[6 * e + 2] = 0.5 * (xmax[2] + xmin[2]);
    elemaabb_[6 * e + 3] = 0.5 * (xmax[0] - xmin[0]) + radius;
    elemaabb_[6 * e + 4] = 0.5 * (xmax[1] - xmin[1]) + radius;
    elemaabb_[6 * e + 5] = 0.5 * (xmax[2] - xmin[2]) + radius;

    // add bounding volume for this element
    // contype and conaffinity are set to nonzero to force bvh generation
    const double* aabb = elemaabb_.data() + 6 * e;
    tree.AddBoundingVolume(e, 1, 1, aabb, nullptr, aabb);
    nbvh++;
  }

  if (!nbvh) {
    throw mjCError(this,
                   "flex has no collidable elements: activelayers must be positive, and a 3D flex "
                   "must have a face which belongs to only one element");
  }

  // create hierarchy
  tree.RemoveInactiveVolumes(nbvh);
  tree.CreateBVH(model, this);
}


// create shells
void mjCFlex::CreateShell() {
  if (dim == 0) {
    shell.clear();
    elemlayer.assign(nelem, 0);
    return;
  }

  std::vector<std::vector<int>> fragspec(
      nelem * (dim + 1));  // [sorted frag vertices, elem, original frag vertices]
  std::vector<std::vector<int>> connectspec;  // [elem1, elem2, common sorted frag vertices]

  std::vector<bool> border(nelem, false);                  // is element on the border
  std::vector<bool> borderfrag(nelem * (dim + 1), false);  // is fragment on the border

  // make fragspec
  for (int e = 0; e < nelem; e++) {
    int n = e * (dim + 1);

    // element vertices in original (unsorted) order
    std::vector<int> el;
    el.assign(elem_.begin() + n, elem_.begin() + n + dim + 1);

    auto add_frag = [&](int slot, std::initializer_list<int> verts) {
      auto& dst = fragspec[n + slot];
      dst.insert(dst.end(), verts);
      dst.push_back(e);
      dst.insert(dst.end(), verts);
    };

    // line: 2 vertex fragments
    if (dim == 1) {
      add_frag(0, {el[0]});
      add_frag(1, {el[1]});
    }

    // triangle: 3 edge fragments
    else if (dim == 2) {
      add_frag(0, {el[0], el[1]});
      add_frag(2, {el[1], el[2]});
      add_frag(1, {el[2], el[0]});
    }

    // tetrahedron: 4 face fragments (outward for negatively-oriented tets; slot order 0, 2, 1, 3)
    else {
      add_frag(0, {el[0], el[1], el[2]});
      add_frag(2, {el[0], el[2], el[3]});
      add_frag(1, {el[0], el[3], el[1]});
      add_frag(3, {el[1], el[3], el[2]});
    }
  }

  // sort first segment of each fragspec
  if (dim > 1) {
    for (int n = 0; n < nelem * (dim + 1); n++) {
      std::sort(fragspec[n].begin(), fragspec[n].begin() + dim);
    }
  }

  // sort fragspec
  std::sort(fragspec.begin(), fragspec.end());

  // make border and connectspec, record borderfrag
  int cnt = 1;
  for (int n = 1; n < nelem * (dim + 1); n++) {
    // extract frag vertices, without elem
    std::vector<int> previous = {fragspec[n - 1].begin(), fragspec[n - 1].begin() + dim};
    std::vector<int> current  = {fragspec[n].begin(), fragspec[n].begin() + dim};

    // same sequential fragments
    if (previous == current) {
      // found pair of elements connected by common fragment
      std::vector<int> connect;
      connect.insert(connect.end(), fragspec[n - 1][dim]);
      connect.insert(connect.end(), fragspec[n][dim]);
      connect.insert(connect.end(), fragspec[n].begin(), fragspec[n].begin() + dim);
      connectspec.push_back(connect);

      // count same sequential fragments
      cnt++;
    }

    // different sequential fragments
    else {
      // found border fragment
      if (cnt == 1) {
        border[fragspec[n - 1][dim]] = true;
        borderfrag[n - 1]            = true;
      }

      // reset count
      cnt = 1;
    }
  }

  // last fragment is border
  if (cnt == 1) {
    int n                        = nelem * (dim + 1);
    border[fragspec[n - 1][dim]] = true;
    borderfrag[n - 1]            = true;
  }

  // create shell
  for (unsigned i = 0; i < borderfrag.size(); i++) {
    if (borderfrag[i]) {
      // add fragment vertices, in original order
      shell.insert(shell.end(), fragspec[i].begin() + dim + 1, fragspec[i].end());
    }
  }

  // compute elemlayer (distance from border) via value iteration in 3D
  if (dim < 3) {
    elemlayer = std::vector<int>(nelem, 0);
  } else {
    elemlayer = std::vector<int>(nelem, nelem + 1);  // init with greater than max value
    for (int e = 0; e < nelem; e++) {
      if (border[e]) {
        elemlayer[e] = 0;  // set border elements to 0
      }
    }

    bool change = true;
    while (change) {  // repeat while changes are happening
      change = false;

      // process edges of element connectivity graph
      for (const auto& connect : connectspec) {
        int e1 = connect[0];  // get element pair for this edge
        int e2 = connect[1];
        if (elemlayer[e1] > elemlayer[e2] + 1) {
          elemlayer[e1] = elemlayer[e2] + 1;  // better value found for e1: update
          change        = true;
        } else if (elemlayer[e2] > elemlayer[e1] + 1) {
          elemlayer[e2] = elemlayer[e1] + 1;  // better value found for e2: update
          change        = true;
        }
      }
    }

    for (int e = 0; e < nelem; e++) {
      if (elemlayer[e] > nelem) {
        throw mjCError(this,
                       "3D flex element has no path to a boundary face; every 3D component must "
                       "have a face which belongs to only one element");
      }
    }
  }
}
