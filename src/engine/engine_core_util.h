// Copyright 2025 DeepMind Technologies Limited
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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_CORE_UTIL_H_
#define MUJOCO_SRC_ENGINE_ENGINE_CORE_UTIL_H_

#include <stdint.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_util_blas.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"

#ifdef __cplusplus
extern "C" {
#endif


//-------------------------- model properties ------------------------------------------------------

// determine type of friction cone
MJAPI int mj_isPyramidal(const mjModel* m);

// determine type of constraint Jacobian
MJAPI int mj_isSparse(const mjModel* m);

// determine type of solver
MJAPI int mj_isDual(const mjModel* m);

// return 1 if body is the root of a free rigid subtree: a free joint with fixed descendants
mjtBool mj_isFreeBody(const mjModel* m, int body);

// return 1 if the 3 translational cdof axes starting at dof da form the 3x3 identity matrix
static inline int mju_cdofSlideIsEye(const mjtNum* cdof, int da) {
  const mjtNum* c0 = cdof + 6*(da+0) + 3;
  const mjtNum* c1 = cdof + 6*(da+1) + 3;
  const mjtNum* c2 = cdof + 6*(da+2) + 3;
  return c0[0] == 1 && c0[1] == 0 && c0[2] == 0 &&
         c1[0] == 0 && c1[1] == 1 && c1[2] == 0 &&
         c2[0] == 0 && c2[1] == 0 && c2[2] == 1;
}


//-------------------------- Jacobian-related ------------------------------------------------------

// multiply Jacobian by vector
MJAPI void mj_mulJacVec(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec);

// multiply JacobianT by vector
MJAPI void mj_mulJacTVec(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec);


//-------------------------- sparse chains ---------------------------------------------------------

// merge dof chains for two bodies
int mj_mergeChain(const mjModel* m, int* chain, int b1, int b2, int flg_skipcommon);

// get body chain
int mj_bodyChain(const mjModel* m, int body, int* chain);

// lowest common ancestor of two bodies
int mj_bodyLCA(const mjModel* m, int b1, int b2);

// body id of a wrap object, or -1 if none
int mj_wrapBodyId(const mjModel* m, int wrap_index);


//-------------------------- Jacobians -------------------------------------------------------------

// compute 3/6-by-nv Jacobian of global point attached to given body
MJAPI void mj_jac(const mjModel* m, const mjData* d,
                  mjtNum* jacp, mjtNum* jacr, const mjtNum point[3], int body);

// compute body frame Jacobian
MJAPI void mj_jacBody(const mjModel* m, const mjData* d,
                      mjtNum* jacp, mjtNum* jacr, int body);

// compute body center-of-mass Jacobian
MJAPI void mj_jacBodyCom(const mjModel* m, const mjData* d,
                         mjtNum* jacp, mjtNum* jacr, int body);

// compute subtree center-of-mass Jacobian
MJAPI void mj_jacSubtreeCom(const mjModel* m, mjData* d, mjtNum* jacp, int body);

// compute geom Jacobian
MJAPI void mj_jacGeom(const mjModel* m, const mjData* d,
                      mjtNum* jacp, mjtNum* jacr, int geom);

// compute site Jacobian
MJAPI void mj_jacSite(const mjModel* m, const mjData* d,
                      mjtNum* jacp, mjtNum* jacr, int site);

// compute translation Jacobian of point, and rotation Jacobian of axis
MJAPI void mj_jacPointAxis(const mjModel* m, mjData* d,
                           mjtNum* jacPoint, mjtNum* jacAxis,
                           const mjtNum point[3], const mjtNum axis[3], int body);

// compute 3/6-by-nv sparse Jacobian of global point attached to given body
void mj_jacSparse(const mjModel* m, const mjData* d,
                  mjtNum* jacp, mjtNum* jacr, const mjtNum* point, int body,
                  int NV, const int* chain, int flg_skipcommon);

// compute 3/6-by-NV sparse Jacobian time derivative of global point attached to given body
MJAPI void mj_jacDotSparse(const mjModel* m, const mjData* d,
                           mjtNum* jacp, mjtNum* jacr, const mjtNum* point, int body,
                           int NV, const int* chain, int flg_skipcommon);

// dense or sparse Jacobian difference for two body points: pos2 - pos1, global
MJAPI int mj_jacDifPair(const mjModel* m, const mjData* d, int* chain,
                        int b1, int b2, const mjtNum pos1[3], const mjtNum pos2[3],
                        mjtNum* jac1p, mjtNum* jac2p, mjtNum* jacdifp,
                        mjtNum* jac1r, mjtNum* jac2r, mjtNum* jacdifr,
                        int issparse, int flg_skipcommon);

// sort dynamic welded bodies by treeid (which orders tree_dofadr) and merge duplicates
// (summing weights when non-NULL); return unique count if all distinct welded bodies lie in
// distinct trees and fit in maxn, else -1
int mj_jacDisjointBodies(const mjModel* m, int n, const int* body, const mjtNum* weight,
                         int* out_bw, mjtNum* out_w, int maxn);

// dense or sparse weighted sum of multiple body Jacobians at same point
MJAPI int mj_jacSum(const mjModel* m, mjData* d, int* chain,
                    int n, const int* body, const mjtNum* weight,
                    const mjtNum point[3], mjtNum* jacp, mjtNum* jacr, int flg_rot);

// compute element vertices and barycentric weights for a contact point, return #vertices
int mj_elemVertWeight(const mjModel* m, const mjData* d, int f, int e, int v,
                      const mjtNum point[3], int* vertid, mjtNum* weight);

// compute bodies and weights of one side of a contact, return number of bodies
//   the weights interpolate the side at the contact point; weight can be NULL
MJAPI int mj_contactBodyWeight(const mjModel* m, const mjData* d,
                               const mjContact* con, int side, int* body,
                               mjtNum* weight);

// compute 3/6-by-nv Jacobian time derivative of global point attached to given body
MJAPI void mj_jacDot(const mjModel* m, const mjData* d,
                     mjtNum* jacp, mjtNum* jacr, const mjtNum point[3], int body);

// compute subtree angular momentum matrix
MJAPI void mj_angmomMat(const mjModel* m, mjData* d, mjtNum* mat, int body);


//-------------------------- coordinate transformation ---------------------------------------------

// compute object 6D velocity in object-centered frame, world/local orientation
MJAPI void mj_objectVelocity(const mjModel* m, const mjData* d,
                             int objtype, int objid, mjtNum res[6], int flg_local);

// compute material surface velocity of a geom at a point, in world frame
void mj_geomSurfaceVelocity(const mjModel* m, const mjData* d, int geomid,
                            const mjtNum point[3], mjtNum linear[3], mjtNum angular[3]);

// compute object 6D acceleration in object-centered frame, world/local orientation
MJAPI void mj_objectAcceleration(const mjModel* m, const mjData* d,
                                 int objtype, int objid, mjtNum res[6], int flg_local);

// map from body local to global Cartesian coordinates
MJAPI void mj_local2Global(mjData* d, mjtNum xpos[3], mjtNum xmat[9],
                           const mjtNum pos[3], const mjtNum quat[4],
                           int body, mjtByte sameframe);


//-------------------------- miscellaneous ---------------------------------------------------------

// fast-path eligibility for standard flex attachment mappings
int mj_flexBodySimple(const mjModel* m, int body);
MJAPI int mj_flexSimple(const mjModel* m, int f);

// gather J*vec in world coordinates for standard and interpolated flexes; scatter adds
// scale*J'*vec to forces (requires kinematics, comPos, and flexvert_xpos for general attachments)
MJAPI void mj_flexGather(const mjModel* m, mjData* d, int f, mjtNum* res, const mjtNum* vec);
MJAPI void mj_flexScatter(const mjModel* m, mjData* d, int f, mjtNum* res,
                          const mjtNum* vec, mjtNum scale);

// island-local variants for non-interpolated flexes (island < 0 uses global DOF indexing)
void mj_flexGatherIsland(const mjModel* m, const mjData* d, int f, int island,
                         mjtNum* res, const mjtNum* vec);
void mj_flexScatterIsland(const mjModel* m, const mjData* d, int f, int island,
                          mjtNum* res, const mjtNum* vec, mjtNum scale);

// gather/scatter world vectors directly on the flex_node bodies of an interpolated flex
void mj_flexNodeGather(const mjModel* m, const mjData* d, int f, mjtNum* res, const mjtNum* vec);
void mj_flexNodeScatter(const mjModel* m, const mjData* d, int f, mjtNum* res,
                        const mjtNum* vec, mjtNum scale);

// gather global node positions and velocities
MJAPI void mju_flexGatherState(const mjModel* m, const mjData* d, int f, mjtNum* xpos, mjtNum* vel);


//---------------------------- flex interpolation --------------------------------------------------
// Vertex interpolation of interpolated flexes (flex_interp != 0):
//   flex_interp > 0: 3D Lagrange basis of order flex_interp in the vertex's active cell.
//   flex_interp < 0: 4-node linear barycentric binding onto a shrink-wrapped coarse triangle cage.

// maximum number of lattice node weights of an interpolated point:
// 27 for a quadratic 3D cell (3x3x3); up to 4 per vertex (12 per triangle contact) for a shell cage
#define mjMAXFLEXINTERPW 27

// world position of (global) lattice node n of interpolated flex f
MJAPI void mj_flexNodePos(const mjModel* m, const mjData* d, int f, int n, mjtNum pos[3]);

// complete a lattice node vector (3*nodenum) in place (no-op; shell cages have no interior nodes)
void mj_flexInterpNodes(const mjModel* m, int f, mjtNum* nodevec);

// vertex vectors (3*vertnum) of interpolated flex f from its node vector
MJAPI void mj_flexInterpVert(const mjModel* m, int f, const mjtNum* nodevec, mjtNum* vertvec);

// lattice node weights of a point at [0,1]^3 reference coordinates coord of a volumetric
// interpolated flex f in its active cell (mju_flexActiveCell); return number of weights
MJAPI int mj_flexInterpWeights(const mjModel* m, int f, const mjtNum coord[3],
                               int* node, mjtNum* weight);

// node weights of local vertex v of interpolated flex f (works for both volume and shell modes);
// return number of weights (<= mjMAXFLEXINTERPW)
MJAPI int mj_flexVertWeights(const mjModel* m, int f, int v, int* node, mjtNum* weight);


// get a representative body from a flex contact side
int mj_flexBody(const mjModel* m, const mjContact* con, int side);

// extract 6D force:torque for one contact, in contact frame
MJAPI void mj_contactForce(const mjModel* m, const mjData* d, int id, mjtNum result[6]);

// count the number of length limit violations for tendon i (0, 1 or 2)
int mj_tendonLimit(const mjModel* m, const mjtNum* ten_length, int i);

// cable (spatial tendon i with spring range [0, L], L > 0): pull-only spring-damper forces and
// tension derivatives w.r.t. length and velocity (all outputs optional); return 0 if not a cable
MJAPI int mj_tendonCable(const mjModel* m, const mjData* d, int i, mjtNum* frc,
                         mjtNum* frc_spring, mjtNum* frc_damper, mjtNum* dTdx, mjtNum* dTdv);

// compute spring and damper forces along tendon i, zero when disabled
void mj_tendonSpringDamper(const mjModel* m, const mjData* d, int i,
                           mjtNum* frc_spring, mjtNum* frc_damper);

// return actuator damping contribution to joint or tendon
MJAPI mjtNum mj_actuatorDamping(const mjModel* m, mjtObj type, int id, mjtNum poly[mjNPOLY]);

// return actuator armature contribution to joint or tendon
MJAPI mjtNum mj_actuatorArmature(const mjModel* m, mjtObj type, int id);

// return 1 if an actuator attached to joint id applies its gravity compensation
int mj_jointHasActuatorGravcomp(const mjModel* m, int id);

// return gravity compensation force in actuator space for actuator i, 0 if inactive
mjtNum mj_actuatorGravcomp(const mjModel* m, const mjData* d, int i);

// return 1 if any actuator attached to joint or tendon has nonzero damping
int mj_actuatorHasDamping(const mjModel* m, mjtObj type, int id);

// return 1 if any actuator attached to joint or tendon has efficiency < 1
int mj_actuatorHasEfficiency(const mjModel* m, mjtObj type, int id);

// compute symmetric and asymmetric loss coefficients from (eta_f, eta_b) in (0, 1]
void mj_actuatorEfficiencyMu(const mjtNum eta[2], mjtNum* mu_avg, mjtNum* mu_dif);

// return DC motor winding resistance at the current temperature
mjtNum mj_dcmotorResistance(const mjModel* m, const mjData* d, int id);

// unpack geom_fluid_coefs into interaction flag, drag, lift, virtual mass, and virtual inertia
void mj_readFluidGeomInteraction(const mjtNum* geom_fluid_coefs,
                                 mjtNum* geom_fluid_coef,
                                 mjtNum* blunt_drag_coef,
                                 mjtNum* slender_drag_coef,
                                 mjtNum* ang_drag_coef,
                                 mjtNum* kutta_lift_coef,
                                 mjtNum* magnus_lift_coef,
                                 mjtNum virtual_mass[3],
                                 mjtNum virtual_inertia[3]);

// high-level warning function: count warnings in mjData, print only the first time
MJAPI void mj_warning(mjData* d, int warning, int info);


//-------------------------- effective-metric predicates -------------------------------------------

// the selected integrator performs the constraint solve in the effective metric
int mj_isMetric(const mjModel* m);

// IPC flex contact mode is active (per-flex ipc="true" or deprecated flag ipc)
MJAPI int mj_isIPC(const mjModel* m);

// does the active metric step populate the qH backbone factor (efm_diag or nefmK)
int mj_effUseQH(const mjData* d);

// do the tendon and actuator classes enter the metric (excluded under solver=PGS only;
// noslip atop a primal solver keeps them)
int mj_effCouplings(const mjModel* m);

// tendon i has a spring: nonzero stiffness or stiffness polynomial
int mj_tendonHasStiffness(const mjModel* m, int i);

// tendon i has a damper: nonzero damping, damping polynomial, or a damped attached actuator
int mj_tendonHasDamping(const mjModel* m, int i);

// flex f has a nonzero stretch stiffness record; for volume-mode interpolated flexes,
// any cell counts (empty cells carry an all-zero block)
int mj_flexHasStiffness(const mjModel* m, int f);

// does flex f contribute elastic stiffness to the metric
int mj_effFlexStiffPossible(const mjModel* m, int f);

// does flex f contribute 0D SPH viscosity to the metric
int mj_effFlexViscPossible(const mjModel* m, int f);

// does flex f have 0D SPH pressure enabled
int mj_flexHasPressure(const mjModel* m, int f);

// does any flex have 0D SPH pressure enabled
int mj_hasFlexPressure(const mjModel* m);

// does flex f need the implicit metric treatment: elastic stiffness or 0D SPH viscosity
MJAPI int mj_effFlexPossible(const mjModel* m, int f);

// does any flex need the implicit metric treatment: elastic stiffness or 0D SPH viscosity
int mj_effFlexAny(const mjModel* m);

// damping of flex f in the metric: flex_damping clamped at 0
mjtNum mj_effFlexDamping(const mjModel* m, int f);

// can this tendon contribute to the metric (model-level; mirrored by island discovery
// and the sleep wake rule)
MJAPI int mj_effTendonPossible(const mjModel* m, int i);

// can this actuator contribute to the metric (model-level type check)
int mj_effActuatorPossible(const mjModel* m, int i);

// runtime option validation for the discrete integrator: mjERROR on unsupported combinations
void mj_checkDiscrete(const mjModel* m);


//-------------------------- flex elasticity -------------------------------------------------------

// lazily assemble the unscaled Cartesian stretch stiffness for a standard 2D or 3D flex
// SNH projects each material Hessian to PSD before pulling back and assembling
// stores symmetric diagonal blocks per vertex and oriented off-diagonal blocks per edge
void mj_flexHessian(const mjModel* m, mjData* d, int f);

// add scale * cached Hessian * vec to res; vectors use flex-local Cartesian vertex order
void mj_flexHessianMul(const mjModel* m, const mjData* d, int f, mjtNum* res,
                       const mjtNum* vec, mjtNum scale);

// number of coarse surface quads / triangles / edges on a shell cage flex (flex_interp < 0)
int mj_flexCageQuadNum(const mjModel* m, int f);
MJAPI int mj_flexCageElemNum(const mjModel* m, int f);
MJAPI int mj_flexCageEdgeNum(const mjModel* m, int f);

// reconstruct coarse shell cage topology from cellnum (cx, cy, cz) and per-quad diagonal flags;
// elem (3*2*Q), elemedge (3*2*Q), edge (2*3*Q), edgeflap (2*3*Q) are optional (NULL to skip);
// scratch must hold 17*(Q+2) ints when any edge output is non-NULL (may be NULL if only elem)
MJAPI void mj_flexCageTopo(const int cellnum[3], const mjtBool* diag,
                           int* elem, int* elemedge, int* edge, int* edgeflap,
                           int* scratch);

// stack-allocate and reconstruct requested shell cage topology arrays for flex f on d's stack;
// caller must hold a mj_markStack(d) frame (internal scratch is freed before returning)
void mj_flexCageTopoStack(const mjModel* m, mjData* d, int f,
                          int** elem, int** elemedge, int** edge, int** edgeflap);

// compute rest edge lengths of a shell cage flex from m->flex_node0 (length: 3*Q)
void mj_flexCageEdgeLen0(const mjModel* m, int f, const int* edge, int nedge, mjtNum* len0);

// assemble the unscaled Cartesian stretch Hessian of a shrink-wrapped shell cage (flex_interp < 0)
// into caller-provided diag (6*nodenum) and offdiag (9*cageedgenum) using caller-provided topology
void mj_flexCageHessian(const mjModel* m, const mjData* d, int f, const mjtNum* xpos,
                        const int* elem, const int* elemedge, const int* edge,
                        const mjtNum* rest, mjtNum* diagonal, mjtNum* offdiag);

// add scale * cage Hessian * vec to res; vectors use flex-local Cartesian node order
void mj_flexCageHessianMul(const mjModel* m, int f, const int* edge, int nedge,
                           const mjtNum* diagonal, const mjtNum* offdiag,
                           mjtNum* res, const mjtNum* vec, mjtNum scale);


//-------------------------- 2D shell bending ------------------------------------------------------

// 2D shell flex_bending layout (size: edgenum + mjSHELL_BEND_SIZE * elemnum, shared by both
// standard 2D flexes and shrink-wrapped shell cages with flex_interp < 0):
//   [0 .. edgenum-1]:                     rest dihedral angle theta_0 per edge (0 on boundary)
//   [edgenum + 6*t + 0..5]:               upper triangle [M00, M01, M02, M11, M12, M22] of the
//                                         3x3 SPD area-weighted Crouzeix-Raviart bending matrix
//                                         M_T for triangle t, indexed by elemedge[3*t + 0..2]
#define mjSHELL_BEND_SIZE 6

// wrap an angle into [-pi, pi]
static inline mjtNum mj_wrapAngle(mjtNum a) {
  const mjtNum pi = mjPI;
  if (a > pi || a < -pi) {
    a -= 2*pi * mju_floor((a + pi) / (2*pi));
  }
  return a;
}


// signed dihedral angle theta in [-pi, pi] between triangles (x0, x1, x2) and (x1, x0, x3) across
// shared edge (x0, x1), and its exact gradient grad[0..3] with respect to (x0, x1, x2, x3);
// regularizes nearly collapsed flaps (altitude/edge < 1e-3); returns 0 if completely degenerate
int mj_dihedralAngleGrad(const mjtNum x0[3], const mjtNum x1[3],
                         const mjtNum x2[3], const mjtNum x3[3],
                         mjtNum* theta_out, mjtNum grad[4][3]);

// collect the up-to-6 unique local vertex ids of triangle t's 2D bending patch (its 3 vertices
// plus the opposite flap vertices of its interior edges) into patch[0..np-1]; returns np
static inline int mj_shellBendPatch(const int elem[3], const int eedge[3],
                                    const int* edgeflap, int patch[6]) {
  int np = 3;
  patch[0] = elem[0];
  patch[1] = elem[1];
  patch[2] = elem[2];
  for (int k = 0; k < 3; k++) {
    const int* flap = edgeflap + 2*eedge[k];
    if (flap[1] < 0) {
      continue;
    }
    int opp = -1;
    if (flap[0] == elem[k]) {
      opp = flap[1];
    } else if (flap[1] == elem[k]) {
      opp = flap[0];
    } else {
      continue;
    }
    int found = 0;
    for (int i = 0; i < np; i++) {
      if (patch[i] == opp) {
        found = 1;
        break;
      }
    }
    if (!found && np < 6) {
      patch[np++] = opp;
    }
  }
  return np;
}


//-------------------------- 1D rod bending --------------------------------------------------------

// per-record data layout in flex_bending for 1D flexes, after a leading record count; a record is a
// single hinge (v0, v1, v2) or a pair of adjacent curved hinges (v0, v1, v2) and (v1, v2, v3):
//   single: [v0, v1, v2, -1, k1, k2 - k1, kb0, twist_jnt, kt, box_b], energy k (|kb| - kb0)^2, with
//           kb0 = |kb| in the reference (0 if straight, then the energy is k |kb|^2); k2 - k1 != 0
//           for anisotropic sections, twist_jnt is the twist hinge of edge h + 1 (edge 0's joint
//           when free is twist_jnt[0] - 1, validated by the compiler; use mj_rodChainTwistJnt),
//           kt = GJ / (l0 + l1) is the torsional stiffness, and
//           box_b encodes the box section minor half-size b and initial weak-axis angle psi0
//           (0 for circle, +b for psi0 = 0, -b for psi0 = pi/2)
//   pair:   [v0, v1, v2, v3, w0, w1, kb0_a, kb0_b, kt cos(dphi0), kt sin(dphi0)], energy
//           w0 (|om_a| - kb0_a)^2 + w1 (|om_b| - kb0_b)^2 + kt |R(dphi0) n_a - n_b|^2, with
//           om_a, om_b the curvature binormals of both hinges in a frame orthogonal to the shared
//           edge (v1, v2), n_a, n_b their smoothed unit directions, and dphi0 the reference
//           dihedral angle between them about the shared edge
// k = EI / (l0 + l1) is the bending stiffness of each hinge and kt = GJ / (2 l) is the torsional
// stiffness of the shared edge; adjacent curved hinges are paired across every shared edge,
// splitting the bending stiffness of each hinge evenly among its pairs (w0, w1).
#define mjROD_HINGE_SIZE 10

// number of vertices of a 1D rod bending record: 3 (single hinge) or 4 (hinge pair)
static inline int mj_rodHingeVert(const mjtNum* hinge) {
  return hinge[3] < 0 ? 3 : 4;
}

// curvature binormal kb = 2 e0 x e1 / (|e0||e1| + e0.e1) of hinge (xa, xv, xb), with
// e0 = xv - xa and e1 = xb - xv, and its Jacobian J (3x9, columns xa, xv, xb);
// returns 0 if the hinge is degenerate or fully folded
int mj_rodHinge(const mjtNum xa[3], const mjtNum xv[3], const mjtNum xb[3],
                mjtNum kb[3], mjtNum J[27]);

// weights of the single hinge energy in kb space, all including the factor 2k:
//   g:  gradient dE/d(kb)
//   Wk: Hessian d2E/d(kb)2, projected to PSD (exact at the reference)
//   Wd: Rayleigh damping weight, restricted to the rate of |kb| (rotation invariant)
// a curved reference (kb0 > 0) is smoothed at kb = 0; each output is optional
void mj_rodHingeWeights(mjtNum g[3], mjtNum Wk[9], mjtNum Wd[9],
                        const mjtNum kb[3], mjtNum k, mjtNum kb0);

// curvature binormals om[4] of hinges (x0, x1, x2) and (x1, x2, x3) in a frame orthogonal to the
// edge (x1, x2), and their Jacobian J (4x12, columns x0..x3, frame held fixed: the energy does not
// depend on the frame); returns 0 if either hinge or the shared edge is degenerate
int mj_rodPair(const mjtNum x0[3], const mjtNum x1[3], const mjtNum x2[3], const mjtNum x3[3],
               mjtNum om[4], mjtNum J[48]);

// weights of the hinge pair energy in om space:
//   g:  gradient dE/d(om)
//   Wk: Hessian d2E/d(om)2, projected to PSD (exact at the reference)
//   Wd: Rayleigh damping weight, orthogonal to rotations about the shared edge
// the energy is smoothed at om = 0; each output is optional
void mj_rodPairWeights(mjtNum g[4], mjtNum Wk[16], mjtNum Wd[16],
                       const mjtNum om[4], mjtNum w0, mjtNum w1, const mjtNum prm[4]);

// evaluate a 1D DER rod chain of single hinges with time-parallel reference directors and per-edge
// twist hinge DOFs; returns 1 if handled
//   each edge carries its tangent (3) and reference director (3) across steps by minimal-rotation
//   parallel transport in d->plastic + flex_plasticadr[f] (6*nedge numbers), followed by the
//   unwrapped reference twist of each hinge (nhinge numbers), and when flex_plasticmode[f] & 1,
//   the plastic material curvature and twist offsets (w1_p, w2_p, dtheta_p) per hinge (3*nhinge
//   numbers); ktheta_out (optional, nedge numbers) receives the bending stiffness d2E/dtheta_e^2
//   of each twist angle, clamped at 0 per hinge side; state_out (optional) receives the updated
//   time-parallel frame and reference twist state (6*nedge + nhinge numbers)
MJAPI int mj_rodChain(const mjModel* m, mjData* d, int f, mjtNum* energy_out,
                      mjtNum* frc, mjtNum* qfrc_out,
                      mjtNum* Wk_out, mjtNum* Wd_out, mjtNum* ktheta_out,
                      mjtNum* state_out);

// effective rest curvature kb0 of a non-DER single rod hinge (including plastic offset if active)
mjtNum mj_rodSingleKb0(const mjModel* m, const mjData* d, int f, const mjtNum* hinge,
                       int has_twist);

// effective rest parameters prm[4] of a non-DER rod hinge pair (including plastic offsets)
void mj_rodPairPrm(const mjModel* m, const mjData* d, int f, int h, const mjtNum* hinge,
                   int has_twist, mjtNum prm[4]);

// advance plastic bending and twist state of a 1D flex rod via return mapping
void mj_rodPlasticReturn(const mjModel* m, mjData* d, int f, const mjtNum* qvel);

// potential energy (bending and twist) of a 1D flex rod
mjtNum mj_rodEnergy(const mjModel* m, mjData* d, int f);

// size of the state of a 1D rod in d->plastic (DER: 6*nedge + nhinge [+ 3*nhinge if plastic];
// non-DER: vertnum + edgenum if plastic; or 0 if none)
int mj_rodStateSize(const mjModel* m, int f);

// return 1 if 1D flex f is an open DER rod chain with per-edge twist DOFs or box section, 0 else
MJAPI int mj_rodHasTwist(const mjModel* m, int f);

// cross-section half-sizes (a >= b) of a 1D DER rod with a box section; returns 1 if box, 0 else
MJAPI int mj_rodBoxSize(const mjModel* m, int f, mjtNum size[2]);

// per-element 3x3 rotation matrices [m1, m2, t] and half-sizes (a >= b) of a 1D box-section rod;
// returns 1 if handled, 0 otherwise
MJAPI int mj_rodBoxEdge(const mjModel* m, const mjData* d, int f, mjtNum* elem_mat, mjtNum size[2]);

// center, 3x3 rotation matrix [m1, m2, t], and half-sizes (a, b, L/2) of element e of a 1D
// box-section rod; returns 1 if handled, 0 otherwise
MJAPI int mj_rodBoxElem(const mjModel* m, const mjData* d, int f, int e,
                        mjtNum pos[3], mjtNum mat[9], mjtNum size[3]);

// twist hinge joint ID of element e of a 1D rod (-1 if none), and optional orientation sign (+-1)
MJAPI int mj_rodEdgeTwistJnt(const mjModel* m, int f, int e, int* sgn_out);

// clamped first (root) and last (tail) edges of the 1D DER rod chain of flex f: both vertices of
// the edge on one body (the tail needs at least two hinges)
void mj_rodClampedEnds(const mjModel* m, int f, int* root, int* tail);

// twist hinge joint ID of chain edge c (0 <= c <= nhinge) of a 1D rod, or -1 if none
MJAPI int mj_rodChainTwistJnt(const mjModel* m, int f, int c);

// dof address of the twist hinge of chain edge c of a 1D rod, or -1 if none
int mj_rodChainTwistDof(const mjModel* m, int f, int c);

// element of 1D flex f incident to its flex-local vertex v (for a DER rod chain, the element of
// the chain edge leaving v, or the last one at the far end), -1 if none
MJAPI int mj_rodVertElem(const mjModel* m, int f, int v);

// add rotational lever-arm Jacobian terms (axial twist roll, and the pitch/yaw vertex couple of the
// cross-section) for a 1D DER rod on side (0 or 1) of a contact
void mj_rodContactJac(const mjModel* m, const mjData* d, const mjContact* con, int side,
                      int NV, const int* chain, mjtNum* jacdifp, mjtNum* jacdifr);

// element-local geometry, quadratic edge response, and stiffness contractions shared by
// passive forces and both solver paths; keep the helpers visible to the compiler so the
// small edge loops can be optimized together with their callers

// local edges for triangles and tetrahedra, in the compiler's stiffness ordering
static const int mj_stretchEdges[2][6][2] = {
  {{1, 2}, {2, 0}, {0, 1}, {0, 0}, {0, 0}, {0, 0}},
  {{0, 1}, {1, 2}, {2, 0}, {2, 3}, {0, 3}, {1, 3}}
};


// x_i - x_j: half the squared-length gradient at vertex i
static inline void mj_stretchEdgeVectors(mjtNum edgevec[6][3], const mjtNum* xpos,
                                         const int* vert, int dim) {
  int nedge = dim == 2 ? 3 : 6;
  const int (*edge)[2] = mj_stretchEdges[dim-2];
  for (int e = 0; e < nedge; e++) {
    for (int x = 0; x < 3; x++) {
      edgevec[e][x] = xpos[3*vert[edge[e][0]]+x] - xpos[3*vert[edge[e][1]]+x];
    }
  }
}


// unpack the symmetric quadratic metric (the first 21 numbers for tetrahedra)
static inline void mj_stretchMetric(mjtNum metric[36], const mjtNum* packed, int nedge) {
  int id = 0;
  for (int a = 0; a < nedge; a++) {
    for (int b = a; b < nedge; b++) {
      metric[nedge*a + b] = packed[id];
      metric[nedge*b + a] = packed[id++];
    }
  }
}


// multiply packed symmetric 3x3 edge metric directly without unpacking
static inline void mj_stretchTension3(mjtNum t[3], const mjtNum* p, const mjtNum s[3]) {
  mjtNum s0 = s[0], s1 = s[1], s2 = s[2];
  t[0] = p[0]*s0 + p[1]*s1 + p[2]*s2;
  t[1] = p[1]*s0 + p[3]*s1 + p[4]*s2;
  t[2] = p[2]*s0 + p[4]*s1 + p[5]*s2;
}


// multiply packed symmetric 6x6 edge metric directly without unpacking
static inline void mj_stretchTension6(mjtNum t[6], const mjtNum* p, const mjtNum s[6]) {
  mjtNum s0 = s[0], s1 = s[1], s2 = s[2], s3 = s[3], s4 = s[4], s5 = s[5];
  t[0] = p[0]*s0 + p[1]*s1 + p[2]*s2 + p[3]*s3 + p[4]*s4 + p[5]*s5;
  t[1] = p[1]*s0 + p[6]*s1 + p[7]*s2 + p[8]*s3 + p[9]*s4 + p[10]*s5;
  t[2] = p[2]*s0 + p[7]*s1 + p[11]*s2 + p[12]*s3 + p[13]*s4 + p[14]*s5;
  t[3] = p[3]*s0 + p[8]*s1 + p[12]*s2 + p[15]*s3 + p[16]*s4 + p[17]*s5;
  t[4] = p[4]*s0 + p[9]*s1 + p[13]*s2 + p[16]*s3 + p[18]*s4 + p[19]*s5;
  t[5] = p[5]*s0 + p[10]*s1 + p[14]*s2 + p[17]*s3 + p[19]*s4 + p[20]*s5;
}


// multiply the symmetric edge metric, also used for damping and stiffness-vector products
static inline void mj_stretchTension(mjtNum tension[6], const mjtNum metric[36],
                                     const mjtNum elongation[6], int nedge) {
  for (int e = 0; e < nedge; e++) {
    tension[e] = 0;
    for (int a = 0; a < nedge; a++) {
      tension[e] += metric[nedge*e + a]*elongation[a];
    }
  }
}


// quadratic energy s' K s / 4: its edge tension is K s, for both StVK and SNH
static inline void mj_stretchElasticity(mjtNum metric[36], mjtNum tension[6],
                                        const mjtNum* packed, const mjtNum elongation[6],
                                        int nedge) {
  mj_stretchMetric(metric, packed, nedge);
  mj_stretchTension(tension, metric, elongation, nedge);
}


// accumulate world-frame vertex forces, independently of the body Jacobians
static inline void mj_stretchForce(mjtNum* force, const int* vert, const mjtNum tension[6],
                                   mjtNum edgevec[6][3], int dim) {
  int nedge = dim == 2 ? 3 : 6;
  const int (*edge)[2] = mj_stretchEdges[dim-2];
  for (int e = 0; e < nedge; e++) {
    for (int i = 0; i < 2; i++) {
      for (int x = 0; x < 3; x++) {
        mjtNum gradient = i == 0 ? edgevec[e][x] : -edgevec[e][x];
        force[3*vert[edge[e][i]]+x] -= tension[e]*gradient;
      }
    }
  }
}


//-------------------------- Stable Neo-Hookean tetrahedra -----------------------------------------

// standard 3D elements use a 24-number flex_stiffness record. StVK stores its
// packed quadratic metric in [0:21] and zeros in [21:24]. For SNH the record
// stores:
//   [0:21] symmetric K, [21] gamma = -mu / (72 * V0), [22] beta = V0*(lambda+2
//   mu)/2, [23] 1/det(Dm), where V0 = abs(det(Dm))/6 and mu,lambda are the Lame
//   parameters.
// Energy: s' K s / 4 + gamma P(s) + beta (J-1)^2, with s_e = L_e^2 - L0_e^2.
// P(s) is the determinant of the Gram-matrix difference D(s), defined in
// mj_snhCubic. This is exactly V0*[mu/2*(tr(F'F)-3) - mu*(J-1) +
// (lambda+mu)/2*(J-1)^2]. No division by current volume is needed, even at
// collapse or inversion. The nonzero cubic coefficient in [21] identifies SNH
// without an extra mjModel field.

// add twice the gradient of gamma P(s) to the edge tension
void mj_snhCubic(mjtNum tension[6], const mjtNum s[6], mjtNum gamma);

// signed volume ratio and its four world-space vertex gradients
static inline mjtNum mj_snhVolume(mjtNum grad[4][3], mjtNum edgevec[6][3],
                                  const mjtNum k[24]) {
  // edges from vertex 0 to vertices 1,2,3 in mj_stretchEdges ordering
  mjtNum a[3], b[3], c[3];
  for (int x = 0; x < 3; x++) {
    a[x] = -edgevec[0][x];
    b[x] =  edgevec[2][x];
    c[x] = -edgevec[4][x];
  }
  mju_cross(grad[1], b, c);
  mju_cross(grad[2], c, a);
  mju_cross(grad[3], a, b);
  mjtNum J = k[23]*mju_dot3(a, grad[1]);
  for (int x = 0; x < 3; x++) {
    grad[0][x] = 0;
    for (int v = 1; v < 4; v++) {
      grad[v][x] *= k[23];
      grad[0][x] -= grad[v][x];
    }
  }
  return J;
}


//-------------------------- uniform spatial hash --------------------------------------------------

// stateless arena-allocated O(N) uniform spatial hash grid
typedef struct mjSpatialHash_ {
  int npoint;             // number of indexed points
  int nbuckets;           // power-of-two hash table size
  int mask;               // nbuckets - 1
  mjtNum cell_size;       // build cell size
  double origin[3];       // coordinate shift for precision at large coordinates (first finite point)
  double inv_cell;        // 1 / inflated_cell_size
  int* cell_start;        // [nbuckets + 1] CSR offsets into order[], sorted_coord[], sorted_pos[]
  int* order;             // [npoint] original point indices grouped by hash bucket
  int64_t* sorted_coord;  // [3*npoint] integer cell coords in bucket-contiguous order
  mjtNum* sorted_pos;     // [3*npoint] positions in bucket-contiguous order
} mjSpatialHash;

// callback for each pair (i, j) within Euclidean distance <= radius
typedef void (*mjfSpatialPair)(int i, int j, mjtNum d2, void* ctx);

// build uniform spatial hash on mjData's arena stack (caller owns mj_markStack / mj_freeStack)
MJAPI void mj_spatialHashBuild(mjData* d, mjSpatialHash* hash, const mjtNum* pos,
                               int npoint, mjtNum cell_size);

// visit every unordered pair (i < j) in hash with Euclidean distance <= radius (<= hash->cell_size)
MJAPI void mj_spatialHashPairs(const mjSpatialHash* hash, mjtNum radius,
                               mjfSpatialPair cb, void* ctx);

// visit every cross-pair (i in query_pos, j in hash) with Euclidean distance <= radius
// (<= hash->cell_size)
MJAPI void mj_spatialHashQueryPairs(const mjSpatialHash* hash, const mjtNum* query_pos,
                                    int nquery, mjtNum radius, mjfSpatialPair cb, void* ctx);


#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_CORE_UTIL_H_
