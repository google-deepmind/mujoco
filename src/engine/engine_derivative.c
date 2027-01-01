// Copyright 2022 DeepMind Technologies Limited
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

#include "engine/engine_derivative.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_sleep.h"
#include "engine/engine_support.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"


//------------------------- derivatives of spatial algebra -----------------------------------------


// derivatives of cross product, Da and Db are 3x3
static void mjd_cross(const mjtNum a[3], const mjtNum b[3],
                      mjtNum* restrict Da, mjtNum* restrict Db) {
  // derivative w.r.t a
  if (Da) {
    mju_zero(Da, 9);
    Da[1] =  b[2];
    Da[2] = -b[1];
    Da[3] = -b[2];
    Da[5] =  b[0];
    Da[6] =  b[1];
    Da[7] = -b[0];
  }

  // derivative w.r.t b
  if (Db) {
    mju_zero(Db, 9);
    Db[1] = -a[2];
    Db[2] =  a[1];
    Db[3] =  a[2];
    Db[5] = -a[0];
    Db[6] = -a[1];
    Db[7] =  a[0];
  }
}


// derivative of mju_crossMotion w.r.t velocity
static void mjd_crossMotion_vel(mjtNum D[36], const mjtNum v[6]) {
  mju_zero(D, 36);

  // res[0] = -vel[2]*v[1] + vel[1]*v[2]
  D[0+2] = -v[1];
  D[0+1] = v[2];

  // res[1] =  vel[2]*v[0] - vel[0]*v[2]
  D[6+2] = v[0];
  D[6+0] = -v[2];

  // res[2] = -vel[1]*v[0] + vel[0]*v[1]
  D[12+1] = -v[0];
  D[12+0] = v[1];

  // res[3] = -vel[2]*v[4] + vel[1]*v[5] - vel[5]*v[1] + vel[4]*v[2]
  D[18+2] = -v[4];
  D[18+1] = v[5];
  D[18+5] = -v[1];
  D[18+4] = v[2];

  // res[4] =  vel[2]*v[3] - vel[0]*v[5] + vel[5]*v[0] - vel[3]*v[2]
  D[24+2] = v[3];
  D[24+0] = -v[5];
  D[24+5] = v[0];
  D[24+3] = -v[2];

  // res[5] = -vel[1]*v[3] + vel[0]*v[4] - vel[4]*v[0] + vel[3]*v[1]
  D[30+1] = -v[3];
  D[30+0] = v[4];
  D[30+4] = -v[0];
  D[30+3] = v[1];
}


// derivative of mju_crossForce w.r.t. velocity
static void mjd_crossForce_vel(mjtNum D[36], const mjtNum f[6]) {
  mju_zero(D, 36);

  // res[0] = -vel[2]*f[1] + vel[1]*f[2] - vel[5]*f[4] + vel[4]*f[5]
  D[0+2] = -f[1];
  D[0+1] = f[2];
  D[0+5] = -f[4];
  D[0+4] = f[5];

  // res[1] =  vel[2]*f[0] - vel[0]*f[2] + vel[5]*f[3] - vel[3]*f[5]
  D[6+2] = f[0];
  D[6+0] = -f[2];
  D[6+5] = f[3];
  D[6+3] = -f[5];

  // res[2] = -vel[1]*f[0] + vel[0]*f[1] - vel[4]*f[3] + vel[3]*f[4]
  D[12+1] = -f[0];
  D[12+0] = f[1];
  D[12+4] = -f[3];
  D[12+3] = f[4];

  // res[3] = -vel[2]*f[4] + vel[1]*f[5]
  D[18+2] = -f[4];
  D[18+1] = f[5];

  // res[4] =  vel[2]*f[3] - vel[0]*f[5]
  D[24+2] = f[3];
  D[24+0] = -f[5];

  // res[5] = -vel[1]*f[3] + vel[0]*f[4]
  D[30+1] = -f[3];
  D[30+0] = f[4];
}


// derivative of mju_crossForce w.r.t. force
static void mjd_crossForce_frc(mjtNum D[36], const mjtNum vel[6]) {
  mju_zero(D, 36);

  // res[0] = -vel[2]*f[1] + vel[1]*f[2] - vel[5]*f[4] + vel[4]*f[5]
  D[0+1] = -vel[2];
  D[0+2] = vel[1];
  D[0+4] = -vel[5];
  D[0+5] = vel[4];

  // res[1] =  vel[2]*f[0] - vel[0]*f[2] + vel[5]*f[3] - vel[3]*f[5]
  D[6+0] = vel[2];
  D[6+2] = -vel[0];
  D[6+3] = vel[5];
  D[6+5] = -vel[3];

  // res[2] = -vel[1]*f[0] + vel[0]*f[1] - vel[4]*f[3] + vel[3]*f[4]
  D[12+0] = -vel[1];
  D[12+1] = vel[0];
  D[12+3] = -vel[4];
  D[12+4] = vel[3];

  // res[3] = -vel[2]*f[4] + vel[1]*f[5]
  D[18+4] = -vel[2];
  D[18+5] = vel[1];

  // res[4] =  vel[2]*f[3] - vel[0]*f[5]
  D[24+3] = vel[2];
  D[24+5] = -vel[0];

  // res[5] = -vel[1]*f[3] + vel[0]*f[4]
  D[30+3] = -vel[1];
  D[30+4] = vel[0];
}


// derivative of mju_mulInertVec w.r.t vel
static void mjd_mulInertVec_vel(mjtNum D[36], const mjtNum i[10]) {
  mju_zero(D, 36);

  // res[0] = i[0]*v[0] + i[3]*v[1] + i[4]*v[2] - i[8]*v[4] + i[7]*v[5]
  D[0+0] = i[0];
  D[0+1] = i[3];
  D[0+2] = i[4];
  D[0+4] = -i[8];
  D[0+5] = i[7];

  // res[1] = i[3]*v[0] + i[1]*v[1] + i[5]*v[2] + i[8]*v[3] - i[6]*v[5]
  D[6+0] = i[3];
  D[6+1] = i[1];
  D[6+2] = i[5];
  D[6+3] = i[8];
  D[6+5] = -i[6];

  // res[2] = i[4]*v[0] + i[5]*v[1] + i[2]*v[2] - i[7]*v[3] + i[6]*v[4]
  D[12+0] = i[4];
  D[12+1] = i[5];
  D[12+2] = i[2];
  D[12+3] = -i[7];
  D[12+4] = i[6];

  // res[3] = i[8]*v[1] - i[7]*v[2] + i[9]*v[3]
  D[18+1] = i[8];
  D[18+2] = -i[7];
  D[18+3] = i[9];

  // res[4] = i[6]*v[2] - i[8]*v[0] + i[9]*v[4]
  D[24+2] = i[6];
  D[24+0] = -i[8];
  D[24+4] = i[9];

  // res[5] = i[7]*v[0] - i[6]*v[1] + i[9]*v[5]
  D[30+0] = i[7];
  D[30+1] = -i[6];
  D[30+5] = i[9];
}


// derivative of mju_subQuat w.r.t inputs
void mjd_subQuat(const mjtNum qa[4], const mjtNum qb[4], mjtNum Da[9], mjtNum Db[9]) {
  // no outputs, quick return
  if (!Da && !Db) {
    return;
  }

  // compute axis-angle quaternion difference
  mjtNum axis[3];
  mju_subQuat(axis, qa, qb);

  // normalize axis, get half-angle
  mjtNum half_angle = mju_normalize3(axis)/2;

  // identity
  mjtNum Da_tmp[9] = {
    1, 0, 0,
    0, 1, 0,
    0, 0, 1
  };

  // add term linear in cross product matrix K
  mjtNum K[9] = {
    0, -axis[2], axis[1],
    axis[2], 0, -axis[0],
    -axis[1], axis[0], 0
  };
  mju_addToScl(Da_tmp, K, half_angle, 9);

  // add term linear in K * K
  mjtNum KK[9];
  mji_mulMatMat3(KK, K, K);
  mjtNum coef = 1 - (half_angle < (mjtNum)6e-8 ? 1 : half_angle / mju_tan(half_angle));
  mju_addToScl(Da_tmp, KK, coef, 9);

  if (Da) {
    mju_copy9(Da, Da_tmp);
  }

  if (Db) {  // Db = -Da^T
    mju_transpose(Db, Da_tmp, 3, 3);
    mju_scl(Db, Db, -1.0, 9);
  }
}


// derivatives of mju_quatIntegrate w.r.t inputs
//  reference: https://arxiv.org/abs/1711.02508, Eq. 183
void mjd_quatIntegrate(const mjtNum vel[3], mjtNum scale,
                       mjtNum Dquat[9], mjtNum Dvel[9], mjtNum Dscale[3]) {
  // scaled velocity
  mjtNum s[3] = {scale*vel[0], scale*vel[1], scale*vel[2]};

  // 3 basis matrices
  mjtNum eye[9] = {
    1, 0, 0,
    0, 1, 0,
    0, 0, 1
  };
  mjtNum cross[9] = {
    0,     s[2], -s[1],
   -s[2],  0,     s[0],
    s[1], -s[0],  0
  };
  mjtNum outer[9] = {
    s[0]*s[0], s[0]*s[1], s[0]*s[2],
    s[1]*s[0], s[1]*s[1], s[1]*s[2],
    s[2]*s[0], s[2]*s[1], s[2]*s[2]
  };

  // squared norm, norm of s
  mjtNum xx = mju_dot3(s, s);
  mjtNum x = mju_sqrt(xx);

  // 4 coefficients: a=cos(x), b=sin(x)/x, c=(1-cos(x))/x^2, d=(x-sin(x))/x^3
  mjtNum a = mju_cos(x);
  mjtNum b, c, d;

  // x is not small: use full expressions
  if (mju_abs(x) > 1.0f/32) {
    b = mju_sin(x) / x;
    c = (1 - a) / xx;
    d = (1 - b) / xx;
  }

  // |x| <= 1/32: use 6th order Taylor expansion (Horner form)
  else {
    b =  1 + xx/6  * (xx/20 * (1 - xx/42) - 1);
    c = (1 + xx/12 * (xx/30 * (1 - xx/56) - 1)) / 2;
    d = (1 + xx/20 * (xx/42 * (1 - xx/72) - 1)) / 6;
  }

  // derivatives
  mjtNum Dvel_[9];
  for (int i=0; i < 9; i++) {
    if (Dquat)          Dquat[i] = a*eye[i] + b*cross[i] + c*outer[i];
    if (Dvel || Dscale) Dvel_[i] = b*eye[i] + c*cross[i] + d*outer[i];
  }
  if (Dvel) mju_scl(Dvel, Dvel_, scale, 9);
  if (Dscale) mji_mulMatVec3(Dscale, Dvel_, vel);
}


//------------------------- dense derivatives of component functions -------------------------------
// no longer used, except in tests

// derivative of cvel, cdof_dot w.r.t qvel (dense version)
static void mjd_comVel_vel_dense(const mjModel* m, const mjData* d,
                                 mjtNum* Dcvel, mjtNum* Dcdofdot) {
  int nv = m->nv, nbody = m->nbody;
  mjtNum mat[36];

  // clear Dcvel
  mju_zero(Dcvel, nbody*6*nv);

  // forward pass over bodies: accumulate Dcvel, set Dcdofdot
  for (int i=1; i < nbody; i++) {
    // Dcvel = Dcvel_parent
    mju_copy(Dcvel+i*6*nv, Dcvel+m->body_parentid[i]*6*nv, 6*nv);

    // Dcvel += D(cdof * qvel),  Dcdofdot = D(cvel x cdof)
    for (int j=m->body_dofadr[i]; j < m->body_dofadr[i]+m->body_dofnum[i]; j++) {
      switch ((mjtJoint) m->jnt_type[m->dof_jntid[j]]) {
      case mjJNT_FREE:
        // Dcdofdot = 0
        mju_zero(Dcdofdot+j*6*nv, 18*nv);

        // Dcvel += cdof * (D qvel)
        for (int k=0; k < 6; k++) {
          Dcvel[i*6*nv + k*nv + j+0] += d->cdof[(j+0)*6 + k];
          Dcvel[i*6*nv + k*nv + j+1] += d->cdof[(j+1)*6 + k];
          Dcvel[i*6*nv + k*nv + j+2] += d->cdof[(j+2)*6 + k];
        }

        // continue with rotations
        j += 3;
        mjFALLTHROUGH;

      case mjJNT_BALL:
        // Dcdofdot = D crossMotion(cvel, cdof)
        for (int k=0; k < 3; k++) {
          mjd_crossMotion_vel(mat, d->cdof+6*(j+k));
          mju_mulMatMat(Dcdofdot+(j+k)*6*nv, mat, Dcvel+i*6*nv, 6, 6, nv);
        }

        // Dcvel += cdof * (D qvel)
        for (int k=0; k < 6; k++) {
          Dcvel[i*6*nv + k*nv + j+0] += d->cdof[(j+0)*6 + k];
          Dcvel[i*6*nv + k*nv + j+1] += d->cdof[(j+1)*6 + k];
          Dcvel[i*6*nv + k*nv + j+2] += d->cdof[(j+2)*6 + k];
        }

        // adjust for 3-dof joint
        j += 2;
        break;

      default:
        // Dcdofdot = D crossMotion(cvel, cdof) * Dcvel
        mjd_crossMotion_vel(mat, d->cdof+6*j);
        mju_mulMatMat(Dcdofdot+j*6*nv, mat, Dcvel+i*6*nv, 6, 6, nv);

        // Dcvel += cdof * (D qvel)
        for (int k=0; k < 6; k++) {
          Dcvel[i*6*nv + k*nv + j] += d->cdof[j*6+k];
        }
      }
    }
  }
}


// subtract (d qfrc_bias / d qvel) from qDeriv (dense version)
void mjd_rne_vel_dense(const mjModel* m, mjData* d) {
  int nv = m->nv, nbody = m->nbody;
  mjtNum mat[36], mat1[36], mat2[36], dmul[36], tmp[6];

  mj_markStack(d);
  mjtNum* Dcvel = mjSTACKALLOC(d, nbody*6*nv, mjtNum);
  mjtNum* Dcdofdot = mjSTACKALLOC(d, nv*6*nv, mjtNum);
  mjtNum* Dcacc = mjSTACKALLOC(d, nbody*6*nv, mjtNum);
  mjtNum* Dcfrcbody = mjSTACKALLOC(d, nbody*6*nv, mjtNum);
  mjtNum* row = mjSTACKALLOC(d, nv, mjtNum);

  // compute Dcvel and Dcdofdot
  mjd_comVel_vel_dense(m, d, Dcvel, Dcdofdot);

  // clear Dcacc
  mju_zero(Dcacc, nbody*6*nv);

  // forward pass over bodies: accumulate Dcacc, set Dcfrcbody
  for (int i=1; i < nbody; i++) {
    // Dcacc = Dcacc_parent
    mju_copy(Dcacc + i*6*nv, Dcacc + m->body_parentid[i]*6*nv, 6*nv);

    // Dcacc += D(cdofdot * qvel)
    for (int j=m->body_dofadr[i]; j < m->body_dofadr[i]+m->body_dofnum[i]; j++) {
      // Dcacc += cdofdot * (D qvel)
      for (int k=0; k < 6; k++) {
        Dcacc[i*6*nv + k*nv + j] += d->cdof_dot[j*6+k];
      }

      // Dcacc += (D cdofdot) * qvel
      mju_addToScl(Dcacc+i*6*nv, Dcdofdot+j*6*nv, d->qvel[j], 6*nv);
    }

    //---------- Dcfrcbody = D(cinert * cacc + cvel x (cinert * cvel))

    // Dcfrcbody = (D mul / D cacc) * Dcacc
    mjd_mulInertVec_vel(dmul, d->cinert+10*i);
    mju_mulMatMat(Dcfrcbody+i*6*nv, dmul, Dcacc+i*6*nv, 6, 6, nv);

    // mat = (D cross / D cvel) + (D cross / D mul) * (D mul / D cvel)
    mju_mulInertVec(tmp, d->cinert+10*i, d->cvel+i*6);
    mjd_crossForce_vel(mat, tmp);
    mjd_crossForce_frc(mat1, d->cvel+i*6);
    mju_mulMatMat(mat2, mat1, dmul, 6, 6, 6);
    mju_addTo(mat, mat2, 36);

    // Dcfrcbody += mat * Dcvel  (use body 0 as temp)
    mju_mulMatMat(Dcfrcbody, mat, Dcvel+i*6*nv, 6, 6, nv);
    mju_addTo(Dcfrcbody+i*6*nv, Dcfrcbody, 6*nv);
  }

  // clear world Dcfrcbody, for style
  mju_zero(Dcfrcbody, 6*nv);

  // backward pass over bodies: accumulate Dcfrcbody
  for (int i=nbody-1; i > 0; i--) {
    if (m->body_parentid[i]) {
      mju_addTo(Dcfrcbody+m->body_parentid[i]*6*nv, Dcfrcbody+i*6*nv, 6*nv);
    }
  }

  // qDeriv -= D(cdof * cfrc_body)
  for (int i=0; i < nv; i++) {
    for (int k=0; k < 6; k++) {
      // compute D(cdof * cfrc_body), store in row
      mju_scl(row, Dcfrcbody + (m->dof_bodyid[i]*6+k)*nv, d->cdof[i*6+k], nv);

      // dense to sparse: qDeriv -= row
      int end = m->D_rowadr[i] + m->D_rownnz[i];
      for (int adr=m->D_rowadr[i]; adr < end; adr++) {
        d->qDeriv[adr] -= row[m->D_colind[adr]];
      }
    }
  }

  mj_freeStack(d);
}


//------------------------- sparse derivatives of component functions ------------------------------

// compute 2 * body Coriolis matrix B = [A, 0; -q_x, 0] stored as [A (3x3 row-major), q (3)],
// where q = 2*(I*v)_lin and A = w_x*J - J*w_x - (J*w)_x + 2*((u.h)*I_3 - u*h');
// reference: Singh, Russell & Wensing, IEEE RA-L 2022 (arXiv:2105.05102), Eq. (28)
static void bodyCoriolis2(mjtNum* restrict B, const mjtNum I[10], const mjtNum v[6]) {
  mjtNum w0 = v[0], w1 = v[1], w2 = v[2];
  mjtNum u0 = v[3], u1 = v[4], u2 = v[5];
  mjtNum i0 = I[0], i1 = I[1], i2 = I[2], i3 = I[3], i4 = I[4], i5 = I[5];
  mjtNum h0 = I[6], h1 = I[7], h2 = I[8], mass = I[9];

  // angular momentum J*w
  mjtNum Jw0 = i0*w0 + i3*w1 + i4*w2;
  mjtNum Jw1 = i3*w0 + i1*w1 + i5*w2;
  mjtNum Jw2 = i4*w0 + i5*w1 + i2*w2;

  // W = w_x * J
  mjtNum W00 = -w2*i3 + w1*i4;
  mjtNum W01 = -w2*i1 + w1*i5;
  mjtNum W02 = -w2*i5 + w1*i2;
  mjtNum W10 =  w2*i0 - w0*i4;
  mjtNum W11 =  w2*i3 - w0*i5;
  mjtNum W12 =  w2*i4 - w0*i2;
  mjtNum W20 = -w1*i0 + w0*i3;
  mjtNum W21 = -w1*i3 + w0*i1;
  mjtNum W22 = -w1*i4 + w0*i5;

  mjtNum uh0 = u0*h0, uh1 = u1*h1, uh2 = u2*h2;

  // A = (W + W') - (J*w)_x + 2*((u.h)*I_3 - u*h')
  B[0] = 2*(W00 + uh1 + uh2);
  B[1] = W01 + W10 + Jw2 - 2*u0*h1;
  B[2] = W02 + W20 - Jw1 - 2*u0*h2;
  B[3] = W01 + W10 - Jw2 - 2*u1*h0;
  B[4] = 2*(W11 + uh0 + uh2);
  B[5] = W12 + W21 + Jw0 - 2*u1*h2;
  B[6] = W02 + W20 + Jw1 - 2*u2*h0;
  B[7] = W12 + W21 - Jw0 - 2*u2*h1;
  B[8] = 2*(W22 + uh0 + uh1);

  // q = 2*(mass*u + w x h)
  B[9]  = 2*(mass*u0 + w1*h2 - w2*h1);
  B[10] = 2*(mass*u1 + w2*h0 - w0*h2);
  B[11] = 2*(mass*u2 + w0*h1 - w1*h0);
}


// compute res = B*s + I*vdot using 12-scalar B = [A, 0; -q_x, 0] and 10-scalar I
static inline void rneCoriolisMulAdd(mjtNum* restrict res, const mjtNum B[12], const mjtNum I[10],
                                     const mjtNum s[6], const mjtNum vdot[6]) {
  mjtNum Iv[6];
  mju_mulInertVec(Iv, I, vdot);
  mjtNum w0 = s[0], w1 = s[1], w2 = s[2];
  res[0] = Iv[0] + B[0]*w0 + B[1]*w1 + B[2]*w2;
  res[1] = Iv[1] + B[3]*w0 + B[4]*w1 + B[5]*w2;
  res[2] = Iv[2] + B[6]*w0 + B[7]*w1 + B[8]*w2;
  res[3] = Iv[3] + w1*B[11] - w2*B[10];
  res[4] = Iv[4] + w2*B[9]  - w0*B[11];
  res[5] = Iv[5] + w0*B[10] - w1*B[9];
}


// compute angular (only nonzero) part of B'*s for 12-scalar B = [A, 0; -q_x, 0]
static inline void coriolisTranspose3(mjtNum* restrict res, const mjtNum B[12],
                                      const mjtNum s[6]) {
  mjtNum s0 = s[0], s1 = s[1], s2 = s[2], s3 = s[3], s4 = s[4], s5 = s[5];
  res[0] = B[0]*s0 + B[3]*s1 + B[6]*s2 + B[10]*s5 - B[11]*s4;
  res[1] = B[1]*s0 + B[4]*s1 + B[7]*s2 + B[11]*s3 - B[9]*s5;
  res[2] = B[2]*s0 + B[5]*s1 + B[8]*s2 + B[9]*s4  - B[10]*s3;
}


// subtract d qfrc_bias / d qvel from qDeriv using IDSVA (arXiv:2105.05102, Alg. 1):
//   dtau_a / dqvel_b = (2*BC_a'*s_a) . s_b + (I_a*s_a) . (psidot_b + sdot_b)   b < body_dofadr[bi]
//   dtau_a / dqvel_b = s_a . (2*BC_b*s_b + I_b*(psidot_b + sdot_b))            b >= body_dofadr[bi]
//   reuses d->crb for I_i^C and d->cdof_dot for psidot; requires valid d->crb
static void mjd_rne_vel(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  int nv = sleep_filter ? d->nv_awake : m->nv;
  if (!nv) {
    return;
  }

  const int* body_parentid = m->body_parentid;
  const int* body_dofadr   = m->body_dofadr;
  const int* body_treeid   = m->body_treeid;
  const int* dof_bodyid    = m->dof_bodyid;
  const int* dof_jntid     = m->dof_jntid;
  const int* jnt_type      = m->jnt_type;
  const int* D_rownnz      = m->D_rownnz;
  const int* D_rowadr      = m->D_rowadr;
  const int* D_diag        = m->D_diag;
  const int* D_colind      = m->D_colind;
  const int* body_awake    = d->body_awake_ind;
  const int* dof_awake     = d->dof_awake_ind;

  const mjtNum* cinert   = d->cinert;
  const mjtNum* crb      = d->crb;
  const mjtNum* cvel     = d->cvel;
  const mjtNum* cdof     = d->cdof;
  const mjtNum* cdof_dot = d->cdof_dot;
  const mjtNum* qvel     = d->qvel;
  mjtNum* qDeriv         = d->qDeriv;

  mj_markStack(d);
  mjtNum* BC    = mjSTACKALLOC(d, 12*m->nbody, mjtNum);  // composite 2*B_i^C
  mjtNum* spdot = mjSTACKALLOC(d, 6*m->nv, mjtNum);      // psidot_j + sdot_j
  mjtNum* t2    = mjSTACKALLOC(d, 6*m->nv, mjtNum);      // 2*BC_j*s_j + crb_j*spdot_j

  // compute body Coriolis factors 2*B_i for dynamic awake bodies
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? body_awake[b] : b;
    if (body_treeid[i] < 0) {
      continue;
    }
    bodyCoriolis2(BC + 12*i, cinert + 10*i, cvel + 6*i);
  }

  // backward pass: accumulate composite 2*B_i^C into same-tree dynamic parents
  for (int b=nbody-1; b > 0; b--) {
    int i = sleep_filter ? body_awake[b] : b;
    int tid = body_treeid[i];
    int p = body_parentid[i];
    if (tid < 0 || body_treeid[p] != tid) {
      continue;
    }
    mju_addTo(BC + 12*p, BC + 12*i, 12);
  }

  // per-dof terms: spdot = psidot + sdot, t2 = 2*BC*s + crb*spdot
  for (int v=0; v < nv; v++) {
    int j = sleep_filter ? dof_awake[v] : v;
    int bi = dof_bodyid[j];
    const mjtNum* B = BC + 12*bi;
    const mjtNum* I = crb + 10*bi;

    switch ((mjtJoint) jnt_type[dof_jntid[j]]) {
    case mjJNT_FREE:
      // world-frame translation: s_ang = 0, psidot = sdot = 0, so spdot = t2 = 0
      mju_zero(spdot + 6*j, 18);
      mju_zero(t2 + 6*j, 18);
      j += 3;
      v += 3;
      mjFALLTHROUGH;

    case mjJNT_BALL: {
      // joint spatial velocity v_J = sum_{k=0..2} s_{j+k} * qvel_{j+k}
      mjtNum vj[6];
      mju_mulDofVec(vj, cdof + 6*j, qvel + j, 3);
      for (int k=0; k < 3; k++) {
        int jk = j + k;
        mjtNum vx[6];
        mju_crossMotion(vx, vj, cdof + 6*jk);
        mju_addScl(spdot + 6*jk, vx, cdof_dot + 6*jk, 2, 6);
        rneCoriolisMulAdd(t2 + 6*jk, B, I, cdof + 6*jk, spdot + 6*jk);
      }
      v += 2;
      break;
    }

    case mjJNT_SLIDE:
      mju_scl(spdot + 6*j, cdof_dot + 6*j, 2, 6);
      mju_mulInertVec(t2 + 6*j, I, spdot + 6*j);
      break;

    case mjJNT_HINGE:
      mju_scl(spdot + 6*j, cdof_dot + 6*j, 2, 6);
      rneCoriolisMulAdd(t2 + 6*j, B, I, cdof + 6*j, spdot + 6*j);
      break;

    default:
      mjERROR("unknown joint type");
    }
  }

  // row-sequential projection into D sparsity
  for (int v=0; v < nv; v++) {
    int a = sleep_filter ? dof_awake[v] : v;
    int bi = dof_bodyid[a];
    const mjtNum* sa = cdof + 6*a;

    int start = D_rowadr[a];
    int split = start + D_diag[body_dofadr[bi]];
    int end = start + D_rownnz[a];

    // strict ancestor bodies (b < body_dofadr[bi]); skip t1/t4 on root bodies
    if (start < split) {
      mjtNum t1[6], t4[3];
      mju_mulInertVec(t1, crb + 10*bi, sa);
      coriolisTranspose3(t4, BC + 12*bi, sa);
      mjtNum t10 = t1[0], t11 = t1[1], t12 = t1[2], t13 = t1[3], t14 = t1[4], t15 = t1[5];
      mjtNum t40 = t4[0], t41 = t4[1], t42 = t4[2];
      for (int adr=start; adr < split; adr++) {
        int b = D_colind[adr];
        const mjtNum* sb = cdof + 6*b;
        const mjtNum* sp = spdot + 6*b;
        qDeriv[adr] -= t40*sb[0] + t41*sb[1] + t42*sb[2] +
                       t10*sp[0] + t11*sp[1] + t12*sp[2] +
                       t13*sp[3] + t14*sp[4] + t15*sp[5];
      }
    }

    // same body and strict descendant bodies (b >= body_dofadr[bi]; shared BC and symmetric crb)
    mjtNum sa0 = sa[0], sa1 = sa[1], sa2 = sa[2], sa3 = sa[3], sa4 = sa[4], sa5 = sa[5];
    for (int adr=split; adr < end; adr++) {
      const mjtNum* tb = t2 + 6*D_colind[adr];
      qDeriv[adr] -= sa0*tb[0] + sa1*tb[1] + sa2*tb[2] +
                     sa3*tb[3] + sa4*tb[4] + sa5*tb[5];
    }
  }

  mj_freeStack(d);
}


// 3x3 sub-blocks of (d qfrc_bias / d qvel) for a free rigid subtree
//   outputs the two 3x3 blocks lin and rot such that the rotational columns
//   of the full 6x6 bias Jacobian B are  [-mass*lin; rot]  (linear columns are zero)
//
// derivation: let R = xmat, s = subtree_com - xpos, w = R*qvel[rot], and Iw be the
// composite world inertia about the subtree CoM. with qacc = 0,
// the CoM acceleration is w x (w x s) and the world bias force/torque at the CoM are
//   f = mass * w x (w x s),   tau = w x Iw*w
// projected onto the joint coordinates: bias = [f;  R'*(s x f + tau)]. differentiating
// w.r.t. the rotational dofs (through w = R*qvel[rot]), with K = [w x s]_x + [w]_x [s]_x:
//   d f / d w   = -mass * K            =>  lin = K * R
//   d tau / d w = [w]_x Iw - [Iw*w]_x  =>  rot = R' * (-mass*[s]_x K + d tau/d w) * R
static void freeBias_vel_blocks(mjtNum mass, const mjtNum R[9], const mjtNum Iw[9],
                                const mjtNum s[3], const mjtNum qvel_rot[3],
                                mjtNum lin[9], mjtNum rot[9]) {
  // world-frame angular velocity
  mjtNum w[3];
  mji_mulMatVec3(w, R, qvel_rot);

  // intermediate vectors: ws = w x s  (CoM offset velocity),  Iww = Iw * w  (angular momentum)
  mjtNum ws[3], Iww[3];
  mji_cross(ws, w, s);
  mji_mulMatVec3(Iww, Iw, w);

  // K = [w x s]_x + [w]_x [s]_x = s w^T - (w . s) I + [ws]_x
  mjtNum w_dot_s = w[0]*s[0] + w[1]*s[1] + w[2]*s[2];
  mjtNum K[9];
  K[0] = s[0]*w[0] - w_dot_s;
  K[1] = s[0]*w[1] - ws[2];
  K[2] = s[0]*w[2] + ws[1];

  K[3] = s[1]*w[0] + ws[2];
  K[4] = s[1]*w[1] - w_dot_s;
  K[5] = s[1]*w[2] - ws[0];

  K[6] = s[2]*w[0] - ws[1];
  K[7] = s[2]*w[1] + ws[0];
  K[8] = s[2]*w[2] - w_dot_s;

  // lin = K * R
  mji_mulMatMat3(lin, K, R);

  // C = -mass * [s]_x K + [w]_x Iw - [Iww]_x,  column by column
  // the last term (-[Iww]_x) is the negated cross-product matrix, added via ternaries
  mjtNum C[9];
  for (int c=0; c < 3; c++) {
    mjtNum s_x_K_row0 = s[1]*K[6+c] - s[2]*K[3+c];
    mjtNum s_x_K_row1 = s[2]*K[c] - s[0]*K[6+c];
    mjtNum s_x_K_row2 = s[0]*K[3+c] - s[1]*K[c];

    mjtNum w_x_Iw_row0 = w[1]*Iw[6+c] - w[2]*Iw[3+c];
    mjtNum w_x_Iw_row1 = w[2]*Iw[c] - w[0]*Iw[6+c];
    mjtNum w_x_Iw_row2 = w[0]*Iw[3+c] - w[1]*Iw[c];

    C[c]   = -mass * s_x_K_row0 + w_x_Iw_row0 + (c == 1 ? Iww[2] : (c == 2 ? -Iww[1] : 0));
    C[3+c] = -mass * s_x_K_row1 + w_x_Iw_row1 + (c == 0 ? -Iww[2] : (c == 2 ? Iww[0] : 0));
    C[6+c] = -mass * s_x_K_row2 + w_x_Iw_row2 + (c == 0 ? Iww[1] : (c == 1 ? -Iww[0] : 0));
  }

  // rot = R^T * C * R
  mjtNum tmp[9];
  mji_mulMatTMat3(tmp, R, C);
  mji_mulMatMat3(rot, tmp, R);
}


// 6x6 block B = d qfrc_bias / d qvel for a free rigid subtree
//   assembles the full 6x6 from the 3x3 sub-blocks computed by freeBias_vel_blocks
//   rows/cols ordered like the free joint dofs: [linear(3); rotational(3)]
//   linear columns are zero: the bias force does not depend on linear velocity
//   requires valid d->crb, computed by mj_crb
void mjd_freeBias_vel(const mjModel* m, const mjData* d, int jnt, mjtNum B[36]) {
  int body = m->jnt_bodyid[jnt];
  int adr = m->jnt_dofadr[jnt];
  const mjtNum* crb = d->crb + 10*body;
  mjtNum mass = crb[9];

  // composite world inertia about the subtree CoM, already accumulated by mj_crb
  mjtNum Iw[9] = {crb[0], crb[3], crb[4],
                  crb[3], crb[1], crb[5],
                  crb[4], crb[5], crb[2]};
  mjtNum s[3], lin[9], rot[9];
  mju_sub3(s, d->subtree_com + 3*body, d->xpos + 3*body);
  freeBias_vel_blocks(mass, d->xmat + 9*body, Iw, s, d->qvel + adr + 3, lin, rot);

  mju_zero(B, 36);
  for (int r=0; r < 3; r++) {
    for (int c=0; c < 3; c++) {
      B[6*(r+0) + 3+c] = -mass * lin[3*r+c];
      B[6*(r+3) + 3+c] = rot[3*r+c];
    }
  }
}


// 6x6 block A = M - h * (d qfrc_smooth / d qvel) for the free joint of a rigid subtree
//   returns 1 and writes A if jnt is the free joint of an awake rigid subtree, 0 otherwise
//   requires valid d->qDeriv rows for the block, computed with flg_bias = 0; the bias
//   derivative excluded from qDeriv is added here via mjd_freeBias_vel
int mjd_freeMhat(const mjModel* m, const mjData* d, int jnt, mjtNum h, mjtNum A[36],
                 int flg_discrete) {
  int body = m->jnt_bodyid[jnt];
  int adr = m->jnt_dofadr[jnt];

  // must be a free rigid subtree, awake
  if (!mj_isFreeBody(m, body) || !d->tree_awake[m->dof_treeid[adr]]) {
    return 0;
  }

  // A = M block (gather from sparse lower triangle)
  mju_zero(A, 36);
  for (int r=0; r < 6; r++) {
    int rowadr = m->M_rowadr[adr+r];
    int rownnz = m->M_rownnz[adr+r];
    for (int k=0; k < rownnz; k++) {
      int c = m->M_colind[rowadr+k] - adr;
      A[6*r+c] = A[6*c+r] = d->M[rowadr+k];
    }
  }

  // discrete: the metric block is M + diag + fluid, assembled from the efm arrays
  // (qDeriv is not computed under discrete)
  if (flg_discrete) {
    // per-dof diagonal metric terms
    if (d->efm_diag) {
      for (int r=0; r < 6; r++) {
        A[6*r+r] += d->efm_diag[adr+r];
      }
    }

    // fluid drag blocks in this joint's rows of M's pattern
    if (d->efm_fluid) {
      for (int r=0; r < 6; r++) {
        int rowadr = m->M_rowadr[adr+r];
        int rownnz = m->M_rownnz[adr+r];
        for (int k=0; k < rownnz; k++) {
          int c = m->M_colind[rowadr+k] - adr;
          A[6*r+c] += d->efm_fluid[rowadr+k];
          if (c != r) {
            A[6*c+r] += d->efm_fluid[rowadr+k];
          }
        }
      }
    }
  }

  // implicit-family: A -= h * qDeriv block (actuator and passive derivatives)
  else {
    for (int r=0; r < 6; r++) {
      int rowadr = m->D_rowadr[adr+r];
      int rownnz = m->D_rownnz[adr+r];
      for (int k=0; k < rownnz; k++) {
        int c = m->D_colind[rowadr+k] - adr;
        A[6*r+c] -= h * d->qDeriv[rowadr+k];
      }
    }
  }

  // A -= h * d(qfrc_smooth)/d(qvel) for the bias term missing from qDeriv;
  // qfrc_smooth includes -qfrc_bias, so subtracting its derivative adds +h*B
  mjtNum B[36];
  mjd_freeBias_vel(m, d, jnt, B);
  mju_addToScl(A, B, h, 36);

  return 1;
}


// collect awake free rigid subtrees that can take the local gyroscopic treatment under discrete:
// their rows of the solve must be decoupled -- no constraint Jacobian support, no flex
// CSR row, no tendon or actuator metric terms on their 6 dofs. Structural: reads the
// constraint Jacobian, valid from mj_makeConstraint on. Writes joint indices into jnts
// (capacity m->ntree) and returns the count
int mjd_freeGyroJoints(const mjModel* m, mjData* d, int* jnts) {
  int ntree = m->ntree;
  if (!ntree) {
    return 0;
  }

  const int* dof_treeid = m->dof_treeid;
  const int* jnt_dofadr = m->jnt_dofadr;

  // collect awake standalone free rigid subtrees without flex CSR rows
  int ncand = 0;
  for (int j=0; j < m->njnt; j++) {
    if (m->jnt_type[j] != mjJNT_FREE || !mj_isFreeBody(m, m->jnt_bodyid[j])) {
      continue;
    }
    int adr = jnt_dofadr[j];
    if (!d->tree_awake[dof_treeid[adr]]) {
      continue;
    }
    if (d->nefmK) {
      int has_K = 0;
      for (int r=0; r < 6; r++) {
        if (d->efm_K_rownnz[adr+r]) {
          has_K = 1;
          break;
        }
      }
      if (has_K) {
        continue;
      }
    }
    jnts[ncand++] = j;
  }

  // no candidates: quick return without touching stack or Jacobians
  if (!ncand) {
    return 0;
  }

  // mark candidate trees (each free rigid subtree owns all 6 dofs of its tree exclusively)
  mj_markStack(d);
  mjtByte* cand = mjSTACKALLOC(d, ntree, mjtByte);
  memset(cand, 0, ntree);
  for (int k=0; k < ncand; k++) {
    cand[dof_treeid[jnt_dofadr[jnts[k]]]] = 1;
  }
  int nrem = ncand;

  // matrix-free flex attachments can couple a free body without any CSR or constraint row
  for (int f=0; f < m->nflex && nrem; f++) {
    if (!mj_effFlexPossible(m, f) && !mj_flexHasPressure(m, f)) {
      continue;
    }
    const int* bodies = m->flex_interp[f] ? m->flex_nodebodyid : m->flex_vertbodyid;
    int vertadr = m->flex_interp[f] ? m->flex_nodeadr[f] : m->flex_vertadr[f];
    int num = m->flex_interp[f] ? m->flex_nodenum[f] : m->flex_vertnum[f];
    for (int v=vertadr; v < vertadr+num; v++) {
      int tree = m->body_treeid[bodies[v]];
      if (tree >= 0 && cand[tree]) {
        cand[tree] = 0;
        if (--nrem == 0) {
          break;
        }
      }
    }
  }

  // constraint Jacobian support on any of the 6 dofs couples them to the solve
  int nefc = d->nefc;
  if (nrem && nefc) {
    if (mj_isSparse(m)) {
      const int* rownnz = d->efc_J_rownnz;
      const int* rowadr = d->efc_J_rowadr;
      const int* rowsuper = d->efc_J_rowsuper;
      const int* colind = d->efc_J_colind;
      for (int i=0; i < nefc && nrem; i++) {
        int end = rowadr[i] + rownnz[i];
        for (int j=rowadr[i]; j < end; j++) {
          int tree = dof_treeid[colind[j]];
          if (cand[tree]) {
            cand[tree] = 0;
            if (--nrem == 0) {
              break;
            }
          }
        }
        if (rowsuper) {
          i += rowsuper[i];
        }
      }
    } else {
      int nv = m->nv;

      // maintain compact list of remaining candidates so we only inspect their 6 columns per row
      int nrem_dense = 0;
      int* rem_adr = mjSTACKALLOC(d, nrem, int);
      int* rem_tree = mjSTACKALLOC(d, nrem, int);
      for (int k=0; k < ncand; k++) {
        int adr = jnt_dofadr[jnts[k]];
        int tree = dof_treeid[adr];
        if (cand[tree]) {
          rem_adr[nrem_dense] = adr;
          rem_tree[nrem_dense] = tree;
          nrem_dense++;
        }
      }
      for (int i=0; i < nefc && nrem_dense; i++) {
        const mjtNum* row = d->efc_J + (size_t)nv*i;
        for (int k=0; k < nrem_dense; ) {
          const mjtNum* blk = row + rem_adr[k];
          if (blk[0] || blk[1] || blk[2] || blk[3] || blk[4] || blk[5]) {
            cand[rem_tree[k]] = 0;
            nrem--;
            nrem_dense--;
            rem_adr[k] = rem_adr[nrem_dense];
            rem_tree[k] = rem_tree[nrem_dense];
          } else {
            k++;
          }
        }
      }
    }
  }

  // any tendon with metric terms touching these dofs couples them to other trees
  for (int t=0; t < d->nefmT && nrem; t++) {
    if (!d->efm_ts[t]) {
      continue;
    }
    int i = d->efm_tid[t];
    int end = m->ten_J_rowadr[i] + m->ten_J_rownnz[i];
    for (int j=m->ten_J_rowadr[i]; j < end; j++) {
      int tree = dof_treeid[m->ten_J_colind[j]];
      if (cand[tree]) {
        cand[tree] = 0;
        if (--nrem == 0) {
          break;
        }
      }
    }
  }

  // any actuator with metric terms touching these dofs couples them to other trees
  for (int t=0; t < d->nefmA && nrem; t++) {
    int i = d->efm_aid[t];
    int oadr = m->actuator_outadr[i];
    for (int k=0; k < m->actuator_outnum[i] && nrem; k++) {
      int r = oadr + k;
      int end = d->moment_rowadr[r] + d->moment_rownnz[r];
      for (int j=d->moment_rowadr[r]; j < end; j++) {
        int tree = dof_treeid[d->moment_colind[j]];
        if (cand[tree]) {
          cand[tree] = 0;
          if (--nrem == 0) {
            break;
          }
        }
      }
    }
  }

  // any active metric contact row (e.g. IPC friction) touching these dofs couples them to other trees
  if (nrem && d->nefmcon) {
    const int* ind = d->efm_con_ind;
    const mjtNum* val = d->efm_con_val;
    for (int adr=0; adr < d->nefmcon && nrem; ) {
      int nnz = ind[adr];
      mjtNum s = val[adr];
      const int* ci = ind + adr + 2;
      adr += 2 + nnz;
      if (!s) {
        continue;
      }
      for (int a=0; a < nnz; a++) {
        int tree = dof_treeid[ci[a]];
        if (cand[tree]) {
          cand[tree] = 0;
          if (--nrem == 0) {
            break;
          }
        }
      }
    }
  }

  // compact remaining candidates in joint order
  int nout = 0;
  if (nrem) {
    for (int k=0; k < ncand; k++) {
      int j = jnts[k];
      if (cand[dof_treeid[jnt_dofadr[j]]]) {
        jnts[nout++] = j;
      }
    }
  }

  mj_freeStack(d);
  return nout;
}


//--------------------- utility functions for (d force / d vel) Jacobians --------------------------

// add J'*B*J to res, in qDeriv's sparsity layout
static void addJTBJ(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* J,
                    const mjtNum* B, int n) {
  int nv = m->nv;

  // allocate dense row
  mj_markStack(d);
  mjtNum* row = mjSTACKALLOC(d, nv, mjtNum);

  // process non-zero elements of B
  for (int i=0; i < n; i++) {
    for (int j=0; j < n; j++) {
      if (!B[i*n+j]) {
        continue;
      }
      // process non-zero elements of J(i,:)
      for (int k=0; k < nv; k++) {
        if (J[i*nv+k]) {
          // row = J(i,k)*B(i,j)*J(j,:)
          mju_scl(row, J+j*nv, J[i*nv+k] * B[i*n+j], nv);

          // add row to res(k,:)
          int rownnz_k = m->D_rownnz[k];
          for (int s=0; s < rownnz_k; s++) {
            int adr = m->D_rowadr[k] + s;
            res[adr] += row[m->D_colind[adr]];
          }
        }
      }
    }
  }

  mj_freeStack(d);
}


// accumulate one row of J'*B*J into dst when D_colind[colik] exactly matches colind[0..nnz-1]
static inline void addJTBJRowExact(mjtNum* restrict dst, const mjtNum* restrict J,
                                   const mjtNum* B, const int* bj, const int* row_end,
                                   int n, int nnz, int k) {
  for (int i=0, t0=0; i < n; t0 = row_end[i++]) {
    if (t0 == row_end[i]) {
      continue;
    }
    mjtNum jik = J[i*nnz+k];
    if (!jik) {
      continue;
    }
    for (int t=t0; t < row_end[i]; t++) {
      int j = bj[t];
      mjtNum scl = jik * B[i*n+j];
      if (scl) {
        mji_addToScl(dst, J + j*nnz, scl, nnz);
      }
    }
  }
}


// add J'*B*J to res (in qDeriv's sparsity layout) when all n rows (n <= 6) share colind[0..nnz-1]
static void addJTBJSparseShared(const mjModel* m, mjtNum* restrict res, const mjtNum* restrict J,
                                const mjtNum* B, int n, int nnz, const int* colind, int* pos) {
  if (n <= 0 || nnz <= 0) {
    return;
  }
  if (n > 6) {
    mjERROR("n must be at most 6, got %d", n);
    return;
  }

  // collect nonzero B entries per row, preserving exact row-major (i, j) order
  int bj[36], row_end[6], nb = 0;
  for (int i=0; i < n; i++) {
    for (int j=0; j < n; j++) {
      if (B[i*n+j]) {
        bj[nb++] = j;
      }
    }
    row_end[i] = nb;
  }
  if (!nb) {
    return;
  }

  for (int k=0; k < nnz; k++) {
    int colik = colind[k];
    int dadr = m->D_rowadr[colik];
    int dnnz = m->D_rownnz[colik];
    const int* dc = m->D_colind + dadr;
    mjtNum* dres = res + dadr;

    // exact sparsity match: accumulate directly without sparse index merging
    if (dnnz == nnz && mju_compare(dc, colind, nnz)) {
      addJTBJRowExact(dres, J, B, bj, row_end, n, nnz, k);
      continue;
    }

    // general case: compute column match once per row k instead of once per nonzero (i, j)
    int nmatch = 0, adrs = 0, adrd = 0;
    while (adrs < nnz && adrd < dnnz) {
      int inds = colind[adrs];
      int indd = dc[adrd];
      if (inds == indd) {
        pos[adrs++] = adrd++;
        nmatch++;
      } else if (inds < indd) {
        pos[adrs++] = -1;
      } else {
        adrd++;
      }
    }
    while (adrs < nnz) {
      pos[adrs++] = -1;
    }
    if (!nmatch) {
      continue;
    }

    for (int i=0, t0=0; i < n; t0 = row_end[i++]) {
      if (t0 == row_end[i]) {
        continue;
      }
      mjtNum jik = J[i*nnz+k];
      if (!jik) {
        continue;
      }
      for (int t=t0; t < row_end[i]; t++) {
        int j = bj[t];
        mjtNum scl = jik * B[i*n+j];
        if (!scl) {
          continue;
        }
        const mjtNum* Jj = J + j*nnz;
        if (nmatch == nnz) {
          for (int p=0; p < nnz; p++) {
            dres[pos[p]] += scl * Jj[p];
          }
        } else {
          for (int p=0; p < nnz; p++) {
            if (pos[p] >= 0) {
              dres[pos[p]] += scl * Jj[p];
            }
          }
        }
      }
    }
  }
}


// add J'*B*J to res (in qDeriv's sparsity layout), sparse version
static void addJTBJSparse(
  const mjModel* m, mjtNum* res, const mjtNum* J,
  const mjtNum* B, int n, int offset,
  const int* J_rownnz, const int* J_rowadr, const int* J_colind) {

  // single-DOF rank-1 fast path (e.g. joint actuators)
  if (n == 1 && J_rownnz[offset] == 1) {
    if (!B[0]) {
      return;
    }
    int adr = J_rowadr[offset];
    int c = J_colind[adr];
    mjtNum j0 = J[adr];
    mjtNum scl = j0 * B[0];
    if (scl) {
      res[m->D_rowadr[c]+m->D_diag[c]] += scl * j0;
    }
    return;
  }

  // compute res(k,p) += sum_{i,j} ( J(i,k)*B(i,j)*J(j,p) )
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < n; j++) {
      if (!B[i*n+j]) {
        continue;
      }

      // loop over non-zero elements of J(i,:)
      int nnz_i = J_rownnz[offset+i];
      int adr_i = J_rowadr[offset+i];
      int nnz_j = J_rownnz[offset+j];
      int adr_j = J_rowadr[offset+j];
      for (int k = 0; k < nnz_i; k++) {
        int ik = adr_i + k;
        int colik = J_colind[ik];

        // res(k,:) += J(j,:) * J(i,k)*B(i,j)
        mju_addToSclSparseInc(res + m->D_rowadr[colik], J + adr_j,
                              m->D_rownnz[colik], m->D_colind + m->D_rowadr[colik],
                              nnz_j, J_colind + adr_j,
                              J[ik]*B[i*n+j]);
      }
    }
  }
}


//----------------------------- derivatives of actuator forces -------------------------------------

// derivative of mju_muscleGainLength w.r.t length
static mjtNum mjd_muscleGainLength(mjtNum length, mjtNum lmin, mjtNum lmax) {
  if (lmin <= length && length <= lmax) {
    // mid-ranges (maximum is at 1.0)
    mjtNum a = (lmin+1)/2;
    mjtNum b = (1+lmax)/2;

    if (length <= a) {
      // FL = 0.5*x*x
      mjtNum x = (length-lmin) / mju_max(mjMINVAL, a-lmin);
      return x / mju_max(mjMINVAL, a-lmin);
    } else if (length <= 1) {
      // FL = 1 - 0.5*x*x, x decreasing in length
      mjtNum x = (1-length) / mju_max(mjMINVAL, 1-a);
      return x / mju_max(mjMINVAL, 1-a);
    } else if (length <= b) {
      // FL = 1 - 0.5*x*x
      mjtNum x = (length-1) / mju_max(mjMINVAL, b-1);
      return -x / mju_max(mjMINVAL, b-1);
    } else {
      // FL = 0.5*x*x, x decreasing in length
      mjtNum x = (lmax-length) / mju_max(mjMINVAL, lmax-b);
      return -x / mju_max(mjMINVAL, lmax-b);
    }
  }

  return 0;
}


// derivative of mju_muscleGain w.r.t length
static mjtNum mjd_muscleGain_len(mjtNum len, mjtNum vel, const mjtNum lengthrange[2], mjtNum acc0,
                                 const mjtNum prm[9]) {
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
    force = scale / mju_max(mjMINVAL, acc0);
  }

  // optimum length
  mjtNum L0 = (lengthrange[1]-lengthrange[0]) / mju_max(mjMINVAL, range[1]-range[0]);

  // normalized length and velocity
  mjtNum L = range[0] + (len-lengthrange[0]) / mju_max(mjMINVAL, L0);
  mjtNum V = vel / mju_max(mjMINVAL, L0*vmax);

  // length curve derivative
  mjtNum dFL = mjd_muscleGainLength(L, lmin, lmax);

  // velocity curve
  mjtNum FV;
  mjtNum y = fvmax-1;
  if (V <= -1) {
    FV = 0;
  } else if (V <= 0) {
    FV = (V+1)*(V+1);
  } else if (V <= y) {
    FV = fvmax - (y-V)*(y-V) / mju_max(mjMINVAL, y);
  } else {
    FV = fvmax;
  }

  // compute dFL*FV and scale, make it negative
  return -force*dFL*FV/mju_max(mjMINVAL, L0);
}


// derivative of mju_muscleBias w.r.t length
static mjtNum mjd_muscleBias_len(mjtNum len, const mjtNum lengthrange[2], mjtNum acc0,
                                 const mjtNum prm[9]) {
  // unpack parameters
  mjtNum range[2] = {prm[0], prm[1]};
  mjtNum force    = prm[2];
  mjtNum scale    = prm[3];
  mjtNum lmax     = prm[5];
  mjtNum fpmax    = prm[7];

  // scale force if negative
  if (force < 0) {
    force = scale / mju_max(mjMINVAL, acc0);
  }

  // optimum length
  mjtNum L0 = (lengthrange[1]-lengthrange[0]) / mju_max(mjMINVAL, range[1]-range[0]);

  // normalized length
  mjtNum L = range[0] + (len-lengthrange[0]) / mju_max(mjMINVAL, L0);

  // derivative of the passive curve: half-quadratic to (L0+lmax)/2, linear beyond
  mjtNum b = (1+lmax)/2;
  mjtNum dFP;
  if (L <= 1) {
    dFP = 0;
  } else if (L <= b) {
    // FP = 0.5*x*x
    mjtNum x = (L-1) / mju_max(mjMINVAL, b-1);
    dFP = x / mju_max(mjMINVAL, b-1);
  } else {
    // FP = 0.5 + x
    dFP = 1 / mju_max(mjMINVAL, b-1);
  }

  // scale, make it negative
  return -force*fpmax*dFP/mju_max(mjMINVAL, L0);
}


// derivative of mju_muscleGain w.r.t velocity
static mjtNum mjd_muscleGain_vel(mjtNum len, mjtNum vel, const mjtNum lengthrange[2], mjtNum acc0,
                                 const mjtNum prm[9]) {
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
    force = scale / mju_max(mjMINVAL, acc0);
  }

  // optimum length
  mjtNum L0 = (lengthrange[1]-lengthrange[0]) / mju_max(mjMINVAL, range[1]-range[0]);

  // normalized length and velocity
  mjtNum L = range[0] + (len-lengthrange[0]) / mju_max(mjMINVAL, L0);
  mjtNum V = vel / mju_max(mjMINVAL, L0*vmax);

  // length curve
  mjtNum FL = mju_muscleGainLength(L, lmin, lmax);

  // velocity curve
  mjtNum dFV;
  mjtNum y = fvmax-1;
  if (V <= -1) {
    // FV = 0
    dFV = 0;
  } else if (V <= 0) {
    // FV = (V+1)*(V+1)
    dFV = 2*V + 2;
  } else if (V <= y) {
    // FV = fvmax - (y-V)*(y-V) / mju_max(mjMINVAL, y)
    dFV = (-2*V + 2*y) / mju_max(mjMINVAL, y);
  } else {
    // FV = fvmax
    dFV = 0;
  }

  // compute FVL and scale, make it negative
  return -force*FL*dFV/mju_max(mjMINVAL, L0*vmax);
}


//--------------------- utility functions for (d force / d pos) * vec Jacobians --------------------

#define FLEX_MAX_NPE 125

// add J'*B*J*vec to res, sparse version
static void addJTBJMulSparse(mjData* d, mjtNum* res, const mjtNum* vec,
                             const int* J_rownnz, const int* J_rowadr, const int* J_colind,
                             const mjtNum* J, const mjtNum* B, int n) {
  // allocate temp vectors
  mj_markStack(d);
  mjtNum* Jv = mjSTACKALLOC(d, n, mjtNum);
  mjtNum* BJv = mjSTACKALLOC(d, n, mjtNum);

  // Jv = J*vec (Sparse Matrix-Vector Multiplication)
  mju_zero(Jv, n);
  for (int i=0; i < n; i++) {
    int nnz = J_rownnz[i];
    int adr = J_rowadr[i];
    for (int k=0; k < nnz; k++) {
      Jv[i] += J[adr+k] * vec[J_colind[adr+k]];
    }
  }

  // BJv = B*Jv (Dense Matrix-Vector Multiplication)
  mju_mulMatVec(BJv, B, Jv, n, n);

  // res += J'*BJv (Sparse Transpose Matrix-Vector Multiplication)
  for (int i=0; i < n; i++) {
    int nnz = J_rownnz[i];
    int adr = J_rowadr[i];
    mjtNum val = BJv[i];
    for (int k=0; k < nnz; k++) {
      res[J_colind[adr+k]] += J[adr+k] * val;
    }
  }

  mj_freeStack(d);
}


// upper bounds across all interpolated flexes: nodes per flex, nodes per element (3D cell or
// 2D face); max_npe == 0: none
static void flexInterpBounds(const mjModel* m, int* max_nodenum, int* max_npe) {
  *max_nodenum = 0;
  *max_npe = 0;
  for (int f = 0; f < m->nflex; f++) {
    if (m->flex_interp[f] <= 0) continue;
    if (m->flex_rigid[f]) continue;
    int order = m->flex_interp[f];
    int npe = (order+1)*(order+1)*(order+1);
    if (npe > *max_npe) *max_npe = npe;
    if (m->flex_nodenum[f] > *max_nodenum) *max_nodenum = m->flex_nodenum[f];
  }
}


// stack bytes mjd_flexInterp_mul takes, at most: the kernel's frame below and the nested
// frame of addJTBJMulSparse on one element
size_t mjd_flexInterp_mulBytes(const mjModel* m) {
  int max_nodenum, max_npe;
  flexInterpBounds(m, &max_nodenum, &max_npe);
  if (max_npe == 0) {
    return 0;
  }
  size_t nv = m->nv, dim = 3*max_npe;
  size_t an = _Alignof(mjtNum), ai = _Alignof(int), sn = sizeof(mjtNum), si = sizeof(int);
  size_t frame = mj_stackFrameBytes();
  return frame +
         mj_stackBytes(sn*3*max_nodenum, an) + mj_stackBytes(sn*3*max_npe, an) +
         mj_stackBytes(sn*dim*dim, an) + 2*mj_stackBytes(si*dim, ai) +
         mj_stackBytes(sn*dim*nv, an) + mj_stackBytes(si*dim*nv, ai) +
         mj_stackBytes(si*nv, ai) + mj_stackBytes(sn*3*nv, an) + mj_stackBytes(sn*dim, an) +
         frame + 2*mj_stackBytes(sn*dim, an);
}


// rotate block-structured element stiffness matrix: dst = RT * src * R
// where R = quat2Mat(quat), RT = R^T, and dst/src are dim_e x dim_e (dim_e = 3*npe)
static void flexRotateElemK(mjtNum* restrict dst, const mjtNum* restrict src,
                            const mjtNum quat[4], int npe) {
  int dim_e = 3 * npe;
  if (quat[0] == 1 && quat[1] == 0 && quat[2] == 0 && quat[3] == 0) {
    mju_copy(dst, src, dim_e*dim_e);
    return;
  }

  mjtNum R[9];
  mju_quat2Mat(R, quat);
  mjtNum4 R0 = v4_load3(R + 0), R1 = v4_load3(R + 3), R2 = v4_load3(R + 6);
  mjtNum4 r00 = v4_splat(R[0]), r01 = v4_splat(R[1]), r02 = v4_splat(R[2]);
  mjtNum4 r10 = v4_splat(R[3]), r11 = v4_splat(R[4]), r12 = v4_splat(R[5]);
  mjtNum4 r20 = v4_splat(R[6]), r21 = v4_splat(R[7]), r22 = v4_splat(R[8]);

  for (int a=0; a < npe; a++) {
    const mjtNum* restrict k0 = src + (3*a+0)*dim_e;
    const mjtNum* restrict k1 = src + (3*a+1)*dim_e;
    const mjtNum* restrict k2 = src + (3*a+2)*dim_e;
    mjtNum* restrict d0 = dst + (3*a+0)*dim_e;
    mjtNum* restrict d1 = dst + (3*a+1)*dim_e;
    mjtNum* restrict d2 = dst + (3*a+2)*dim_e;
    // exploit symmetry of K_elem: compute upper blocks (b >= a) and transpose into (b, a)
    for (int b=a; b < npe; b++) {
      int c = 3*b;
      // tmp = K_ab * R
      mjtNum4 t0 = v4_add(v4_add(v4_mul(v4_splat(k0[c+0]), R0),
                                 v4_mul(v4_splat(k0[c+1]), R1)),
                          v4_mul(v4_splat(k0[c+2]), R2));
      mjtNum4 t1 = v4_add(v4_add(v4_mul(v4_splat(k1[c+0]), R0),
                                 v4_mul(v4_splat(k1[c+1]), R1)),
                          v4_mul(v4_splat(k1[c+2]), R2));
      mjtNum4 t2 = v4_add(v4_add(v4_mul(v4_splat(k2[c+0]), R0),
                                 v4_mul(v4_splat(k2[c+1]), R1)),
                          v4_mul(v4_splat(k2[c+2]), R2));
      // dst_ab = RT * tmp
      mjtNum4 o0 = v4_add(v4_add(v4_mul(r00, t0), v4_mul(r10, t1)), v4_mul(r20, t2));
      mjtNum4 o1 = v4_add(v4_add(v4_mul(r01, t0), v4_mul(r11, t1)), v4_mul(r21, t2));
      mjtNum4 o2 = v4_add(v4_add(v4_mul(r02, t0), v4_mul(r12, t1)), v4_mul(r22, t2));
      v4_store3(d0 + c, o0);
      v4_store3(d1 + c, o1);
      v4_store3(d2 + c, o2);
      if (b > a) {
        mjtNum b0[4], b1[4], b2[4];
        v4_store(b0, o0);
        v4_store(b1, o1);
        v4_store(b2, o2);
        int ca = 3*a;
        mjtNum* restrict tb0 = dst + (3*b+0)*dim_e + ca;
        mjtNum* restrict tb1 = dst + (3*b+1)*dim_e + ca;
        mjtNum* restrict tb2 = dst + (3*b+2)*dim_e + ca;
        tb0[0] = b0[0]; tb0[1] = b1[0]; tb0[2] = b2[0];
        tb1[0] = b0[1]; tb1[1] = b1[1]; tb1[2] = b2[1];
        tb2[0] = b0[2]; tb2[1] = b1[2]; tb2[2] = b2[2];
      }
    }
  }
}


// fill 3D cell node indices for cell fe in a (cx, cy, cz) grid of order `order`
static inline void flexCellNodeIndices(int* gindices, int order, int cy, int cz,
                                       int ny_g, int nz_g, int fe) {
  int ci = fe / (cy*cz);
  int cj = (fe / cz) % cy;
  int ck = fe % cz;
  int local = 0;
  for (int li=0; li <= order; li++) {
    int gi_off = (ci*order + li) * ny_g * nz_g;
    for (int lj=0; lj <= order; lj++) {
      int gj_off = gi_off + (cj*order + lj) * nz_g + ck*order;
      for (int lk=0; lk <= order; lk++) {
        gindices[local++] = gj_off + lk;
      }
    }
  }
}


// shared kernel for flex interpolation derivatives, scale = s1 + s2*damping
//  res: output vector (res += J'*K*J*vec), or NULL for cache-only mode
//  vec: input vector, or NULL for cache-only mode
//  K_rot_cache: if non-NULL, use pre-cached K_rot values instead of computing them
//  K_rot_out: if non-NULL and K_rot_cache is NULL, store computed K_rot values here
// Stack: mjd_flexInterp_mulBytes
static void mjd_flexInterp_kernel(const mjModel* m, mjData* d,
                                  mjtNum* res, const mjtNum* vec, mjtNum s1, mjtNum s2,
                                  const mjtNum* K_rot_cache, mjtNum* K_rot_out,
                                  int first, int last, int sleep_filter,
                                  const mjtByte* flex_awake) {
  int nv = m->nv;

  // advance past leading skipped flexes and return before stack setup if none remain
  if (sleep_filter) {
    while (first < last &&
           (!mjd_flexInterp_processed(m, first) ||
            (flex_awake ? !flex_awake[first]
                        : mj_sleepState(m, d, mjOBJ_FLEX, first) != mjS_AWAKE))) {
      first++;
    }
    if (first == last) {
      return;
    }
  }

  // compute upper bounds across all interpolated flexes
  int max_nodenum, max_npe;
  flexInterpBounds(m, &max_nodenum, &max_npe);

  // nothing to do
  if (max_npe == 0) {
    return;
  }

  int max_dim_c = 3 * max_npe;

  // single unconditional markStack
  mj_markStack(d);

  // allocate only the scratch buffers needed for this mode
  mjtNum* xpos = NULL;
  mjtNum* xpos_c = !K_rot_cache ? mjSTACKALLOC(d, 3*max_npe, mjtNum) : NULL;
  mjtNum* K_rot_cell = NULL;
  mjtNum* fast_tmp = res ? mjSTACKALLOC(d, max_dim_c, mjtNum) : NULL;
  int* J_rownnz = NULL;
  int* J_rowadr = NULL;
  mjtNum* J_val = NULL;
  int* J_colind = NULL;
  int* chain_colind = NULL;
  mjtNum* blk_jac = NULL;

  // loop over flexes
  for (int f=first; f < last; f++) {
    // only process stiff, non-rigid flex_interp without strain constraints
    if (!mjd_flexInterp_processed(m, f) ||
        (sleep_filter && f > first &&
         (flex_awake ? !flex_awake[f] : mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE))) {
      continue;
    }

    // get stiffness and damping
    int stiffnessadr = m->flex_stiffnessadr[f];
    const mjtNum* K = m->flex_stiffness + stiffnessadr;

    // compute scale
    mjtNum damping = mj_effFlexDamping(m, f);
    mjtNum scale = s1 + s2 * damping;

    // skip if scale is zero
    if (scale == 0) {
      continue;
    }

    int order = m->flex_interp[f];

    int cx = m->flex_cellnum[3*f+0];
    int cy = m->flex_cellnum[3*f+1];
    int cz = m->flex_cellnum[3*f+2];
    int ny_g = cy * order + 1;
    int nz_g = cz * order + 1;

    const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
    int npe = (order+1)*(order+1)*(order+1);
    int nelem_fe = cx * cy * cz;
    int dim_e = 3 * npe;

    // fast path: every node sits on a fixed body (0 dofs) or simple 3-DOF slider body
    // (body_simple == 2 => J_n is 3x3 cdof[3..5], independent of node offset)
    int use_fast_path = 0;
    int all_eye = 1;
    if (res) {
      use_fast_path = 1;
      int nodenum_f = m->flex_nodenum[f];
      for (int n=0; n < nodenum_f; n++) {
        int b = m->body_weldid[bodyid[n]];
        int dofnum = m->body_dofnum[b];
        if (dofnum == 0) {
          continue;
        }
        if (m->body_simple[b] != 2 || dofnum != 3) {
          use_fast_path = 0;
          break;
        }
        if (all_eye && !mju_cdofSlideIsEye(d->cdof, m->body_dofadr[b])) {
          all_eye = 0;
        }
      }
    }

    // gather raw node positions only when needed (rotation computation or general Jacobian path)
    if (!K_rot_cache || (res && !use_fast_path)) {
      if (!xpos) {
        xpos = mjSTACKALLOC(d, 3*max_nodenum, mjtNum);
      }
      mju_flexGatherState(m, d, f, xpos, NULL);
    }

    // lazily allocate K_rot_cell and general-path buffers only when needed
    if (res && ((!K_rot_cache && !K_rot_out) || !use_fast_path)) {
      if (!K_rot_cell) {
        K_rot_cell = mjSTACKALLOC(d, max_dim_c*max_dim_c, mjtNum);
      }
    }
    if (res && !use_fast_path && !J_val) {
      J_rownnz = mjSTACKALLOC(d, max_dim_c, int);
      J_rowadr = mjSTACKALLOC(d, max_dim_c, int);
      J_val = mjSTACKALLOC(d, max_dim_c*nv, mjtNum);
      J_colind = mjSTACKALLOC(d, max_dim_c*nv, int);
      chain_colind = mjSTACKALLOC(d, nv, int);
      blk_jac = mjSTACKALLOC(d, 3*nv, mjtNum);
    }

    // loop over finite elements
    for (int fe = 0; fe < nelem_fe; fe++) {
      // get element stiffness
      const mjtNum* k_elem = K + (size_t)fe * dim_e * dim_e;

      // skip empty elements: stiffness buffer is zero-initialized at compile time
      if (k_elem[0] == 0) {
        if (K_rot_out) {
          mju_zero(K_rot_out + (size_t)stiffnessadr + (size_t)fe * dim_e * dim_e, dim_e * dim_e);
        }
        continue;
      }

      // use cached K_rot or compute from scratch
      int gindices[FLEX_MAX_NPE];  // element node indices (max npe = 125 for quartic 3D)
      size_t krot_adr = (size_t)stiffnessadr + (size_t)fe * dim_e * dim_e;
      const mjtNum* kmat = NULL;
      if (K_rot_cache) {
        kmat = K_rot_cache + krot_adr;
        flexCellNodeIndices(gindices, order, cy, cz, ny_g, nz_g, fe);
      } else {
        // gather element-local node positions and rotation
        const mjtNum* xpos0 = m->flex_node0 + 3*m->flex_nodeadr[f];
        mjtNum quat[4];
        int* gidx_out = res ? gindices : NULL;
        int ci = fe / (cy*cz);
        int cj = (fe / cz) % cy;
        int ck = fe % cz;
        mju_flexGatherCellState(order, cy, cz, ci, cj, ck, xpos, NULL, xpos0,
                                xpos_c, NULL, NULL, gidx_out, quat);

        // compute unscaled K_rot = RT * K_elem * R directly into K_rot_out or K_rot_cell
        mjtNum* kdst = K_rot_out ? (K_rot_out + krot_adr) : K_rot_cell;
        flexRotateElemK(kdst, k_elem, quat, npe);
        kmat = kdst;
      }

      // skip Jacobian construction and op when only caching (res == NULL)
      if (!res) {
        continue;
      }

      // fast path: simple 3-DOF slider bodies (or fixed nodes with 0 dofs)
      if (use_fast_path) {
        for (int n=0; n < npe; n++) {
          int b = m->body_weldid[bodyid[gindices[n]]];
          if (!m->body_dofnum[b]) {
            mju_zero3(fast_tmp + 3*n);
          } else if (all_eye) {
            mju_copy3(fast_tmp + 3*n, vec + m->body_dofadr[b]);
          } else {
            int da = m->body_dofadr[b];
            const mjtNum* c0 = d->cdof + 6*(da+0) + 3;
            const mjtNum* c1 = d->cdof + 6*(da+1) + 3;
            const mjtNum* c2 = d->cdof + 6*(da+2) + 3;
            mjtNum v0 = vec[da+0], v1 = vec[da+1], v2 = vec[da+2];
            fast_tmp[3*n+0] = c0[0]*v0 + c1[0]*v1 + c2[0]*v2;
            fast_tmp[3*n+1] = c0[1]*v0 + c1[1]*v1 + c2[1]*v2;
            fast_tmp[3*n+2] = c0[2]*v0 + c1[2]*v1 + c2[2]*v2;
          }
        }
        for (int a=0; a < npe; a++) {
          int b = m->body_weldid[bodyid[gindices[a]]];
          if (!m->body_dofnum[b]) continue;
          int da = m->body_dofadr[b];
          const mjtNum* restrict r0 = kmat + (3*a+0)*dim_e;
          const mjtNum* restrict r1 = kmat + (3*a+1)*dim_e;
          const mjtNum* restrict r2 = kmat + (3*a+2)*dim_e;
          mjtNum row[3] = {0, 0, 0};
          for (int k=0; k < dim_e; k++) {
            mjtNum vk = fast_tmp[k];
            row[0] += (scale*r0[k]) * vk;
            row[1] += (scale*r1[k]) * vk;
            row[2] += (scale*r2[k]) * vk;
          }
          if (all_eye) {
            mju_addTo3(res + da, row);
          } else {
            res[da+0] += mju_dot3(d->cdof + 6*(da+0) + 3, row);
            res[da+1] += mju_dot3(d->cdof + 6*(da+1) + 3, row);
            res[da+2] += mju_dot3(d->cdof + 6*(da+2) + 3, row);
          }
        }
      } else {
        // general path: scale K_rot into K_rot_cell and construct sparse Jacobian
        const mjtNum* kgen = kmat;
        if (scale != 1) {
          mju_scl(K_rot_cell, kmat, scale, dim_e*dim_e);
          kgen = K_rot_cell;
        }
        int current_adr = 0;
        for (int n = 0; n < npe; n++) {
          int bid = bodyid[gindices[n]];
          int chain_nnz = mj_bodyChain(m, bid, chain_colind);
          mj_jacSparse(m, d, blk_jac, NULL, xpos+3*gindices[n], bid,
                       chain_nnz, chain_colind, /*flg_skipcommon=*/0);

          for (int r = 0; r < 3; r++) {
            int row_idx = 3*n + r;
            J_rownnz[row_idx] = chain_nnz;
            J_rowadr[row_idx] = current_adr;

            for (int idx = 0; idx < chain_nnz; idx++) {
              J_colind[current_adr] = chain_colind[idx];
              J_val[current_adr] = blk_jac[r*chain_nnz + idx];
              current_adr++;
            }
          }
        }

        // res += J'*K_rot*J*vec
        addJTBJMulSparse(d, res, vec, J_rownnz, J_rowadr, J_colind,
                         J_val, kgen, dim_e);
      }

    }
  }

  mj_freeStack(d);
}


// compute res += (s1 + s2*damping) * J'*K*J * vec for interpolated flexes in [first, last),
// skipping non-awake flexes when sleep_filter is set (using flex_awake if non-NULL)
void mjd_flexInterp_mulRange(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                             mjtNum s1, mjtNum s2, const mjtNum* K_rot_cache,
                             int first, int last, int sleep_filter, const mjtByte* flex_awake) {
  mjd_flexInterp_kernel(m, d, res, vec, s1, s2, K_rot_cache, NULL, first, last,
                        sleep_filter, flex_awake);
}


// compute res += (s1 + s2*damping) * J'*K*J * vec, for all interpolated flexes
//   K_rot_cache: if non-NULL, use pre-cached K_rot (same layout as m->flex_stiffness)
void mjd_flexInterp_mul(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                        mjtNum s1, mjtNum s2, const mjtNum* K_rot_cache) {
  mjd_flexInterp_kernel(m, d, res, vec, s1, s2, K_rot_cache, NULL, 0, m->nflex,
                        /*sleep_filter=*/0, NULL);
}


// precompute unscaled K_rot for all elements into cache (same layout as m->flex_stiffness)
void mjd_flexInterp_cacheKrot(const mjModel* m, mjData* d, mjtNum* K_rot_out) {
  // use s1=1, s2=0 so scale=1 and K_rot_out gets unscaled values
  mjd_flexInterp_kernel(m, d, NULL, NULL, 1, 0, NULL, K_rot_out, 0, m->nflex,
                        /*sleep_filter=*/0, NULL);
}


// precompute unscaled K_rot for processed interpolated flexes, optionally skipping non-awake ones
void mjd_flexInterp_cacheKrotSleep(const mjModel* m, mjData* d, mjtNum* K_rot_out,
                                   int sleep_filter) {
  mjd_flexInterp_kernel(m, d, NULL, NULL, 1, 0, NULL, K_rot_out, 0, m->nflex, sleep_filter, NULL);
}


// compute res += scale * K_bend * vec for standard (non-interp) 2D flex bending
//   scale = s1 + s2 * max(0, flex_damping[f])  per flex
//   for stiffness+damping: s1=h^2, s2=h  =>  scale = h^2 + h*damping
//   for stiffness only:    s1=h,   s2=0  =>  scale = h
void mjd_flexBend_mulRange(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                           mjtNum s1, mjtNum s2, int first, int last) {
  for (int f = first; f < last; f++) {
    int is_cage = m->flex_interp[f] < 0;
    // skip volume interp, rigid, or non-2D standard flex
    if (m->flex_interp[f] > 0 || m->flex_rigid[f] || (!is_cage && m->flex_dim[f] != 2)) {
      continue;
    }

    int bendingadr = m->flex_bendingadr[f];
    if (bendingadr < 0) {
      continue;
    }

    mjtNum scale = s1 + s2 * mj_effFlexDamping(m, f);
    if (!scale) {
      continue;
    }

    int vertnum = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
    int edgenum = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
    int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
    const mjtNum* M_base = m->flex_bending + bendingadr + edgenum;

    mj_markStack(d);
    const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
    const int* fflap = m->flex_edgeflap + 2*m->flex_edgeadr[f];
    const int* eedges = m->flex_elemedge + m->flex_elemedgeadr[f];
    if (is_cage) {
      int *ce = NULL, *cf = NULL, *cee = NULL;
      mj_flexCageTopoStack(m, d, f, NULL, &cee, &ce, &cf);
      fedge = ce;
      fflap = cf;
      eedges = cee;
    }
    mjtNum* xpos = is_cage ? mjSTACKALLOC(d, 3*vertnum, mjtNum)
                           : (d->flexvert_xpos + 3*m->flex_vertadr[f]);
    if (is_cage) {
      mju_flexGatherState(m, d, f, xpos, NULL);
    }
    mjtNum* wvec = mjSTACKALLOC(d, 3*vertnum, mjtNum);
    mjtNum* wres = mjSTACKALLOC(d, 3*vertnum, mjtNum);
    mjtNum* gdotv = mjSTACKALLOC(d, edgenum, mjtNum);
    mjtNum* tau = mjSTACKALLOC(d, edgenum, mjtNum);
    mju_zero(wres, 3*vertnum);
    mju_zero(gdotv, edgenum);
    mju_zero(tau, edgenum);

    if (is_cage) {
      mj_flexNodeGather(m, d, f, wvec, vec);
    } else {
      mj_flexGather(m, d, f, wvec, vec);
    }

    // pass 1: dihedral gradient dot product g_e . wvec per interior edge
    for (int e = 0; e < edgenum; e++) {
      const int* flap = fflap + 2*e;
      if (flap[1] == -1) {
        continue;
      }
      const int* edge = fedge + 2*e;
      int v[4] = {edge[0], edge[1], flap[0], flap[1]};
      mjtNum grad[4][3];
      if (!mj_dihedralAngleGrad(xpos + 3*v[0], xpos + 3*v[1],
                                xpos + 3*v[2], xpos + 3*v[3], NULL, grad)) {
        continue;
      }
      mjtNum gv = 0;
      for (int i = 0; i < 4; i++) {
        gv += mju_dot3(grad[i], wvec + 3*v[i]);
      }
      gdotv[e] = gv;
    }

    // pass 2: accumulate edge torques tau += M_T * gdotv_T per triangle
    for (int t = 0; t < elemnum; t++) {
      const mjtNum* Mt = M_base + mjSHELL_BEND_SIZE*t;
      int e0 = eedges[3*t+0];
      int e1 = eedges[3*t+1];
      int e2 = eedges[3*t+2];
      mjtNum q0 = gdotv[e0], q1 = gdotv[e1], q2 = gdotv[e2];
      tau[e0] += Mt[0]*q0 + Mt[1]*q1 + Mt[2]*q2;
      tau[e1] += Mt[1]*q0 + Mt[3]*q1 + Mt[4]*q2;
      tau[e2] += Mt[2]*q0 + Mt[4]*q1 + Mt[5]*q2;
    }

    // pass 3: scatter edge torques to the 4 flap vertices
    for (int e = 0; e < edgenum; e++) {
      mjtNum te = tau[e];
      if (te == 0) {
        continue;
      }
      const int* flap = fflap + 2*e;
      if (flap[1] == -1) {
        continue;
      }
      const int* edge = fedge + 2*e;
      int v[4] = {edge[0], edge[1], flap[0], flap[1]};
      mjtNum grad[4][3];
      if (!mj_dihedralAngleGrad(xpos + 3*v[0], xpos + 3*v[1],
                                xpos + 3*v[2], xpos + 3*v[3], NULL, grad)) {
        continue;
      }
      for (int i = 0; i < 4; i++) {
        mji_addToScl3(wres + 3*v[i], grad[i], te);
      }
    }

    if (is_cage) {
      mj_flexNodeScatter(m, d, f, res, wres, scale);
    } else {
      mj_flexScatter(m, d, f, res, wres, scale);
    }

    mj_freeStack(d);
  }
}


// precompute dihedral gradients for all interior edges of a 2D shell or cage on stack buffers
static void shellBendEdgeGrads(const mjtNum* xpos, int edgenum,
                               const int* fedge, const int* fflap,
                               mjtNum* grads, mjtByte* valid) {
  for (int e = 0; e < edgenum; e++) {
    valid[e] = 0;
    const int* flap = fflap + 2*e;
    if (flap[1] == -1) {
      continue;
    }
    const int* edge = fedge + 2*e;
    mjtNum grad[4][3];
    if (!mj_dihedralAngleGrad(xpos + 3*edge[0], xpos + 3*edge[1],
                              xpos + 3*flap[0], xpos + 3*flap[1], NULL, grad)) {
      continue;
    }
    valid[e] = 1;
    mju_copy(grads + 12*e, &grad[0][0], 12);
  }
}


// build local gradient G[3][np][3] and M_T*G[3][np][3] for triangle t's bending patch
static int shellBendTriPatch(const int elem[3], const int eedge[3],
                             const int* fedge, const int* fflap,
                             const mjtNum* grads, const mjtByte* valid,
                             const mjtNum Mt[6], int patch[6],
                             mjtNum G[3][6][3], mjtNum MG[3][6][3]) {
  if (mju_isZero(Mt, 6)) {
    return 0;
  }
  int np = mj_shellBendPatch(elem, eedge, fflap, patch);
  mju_zero(&G[0][0][0], 3*6*3);
  int any = 0;
  for (int k = 0; k < 3; k++) {
    int ei = eedge[k];
    if (!valid[ei]) {
      continue;
    }
    const int* flap = fflap + 2*ei;
    if (flap[0] != elem[k] && flap[1] != elem[k]) {
      continue;
    }
    const int* edge = fedge + 2*ei;
    int ev[4] = {edge[0], edge[1], flap[0], flap[1]};
    const mjtNum* g = grads + 12*ei;
    for (int a = 0; a < 4; a++) {
      for (int p = 0; p < np; p++) {
        if (patch[p] == ev[a]) {
          mju_addTo3(G[k][p], g + 3*a);
          break;
        }
      }
    }
    any = 1;
  }
  if (!any) {
    return 0;
  }
  for (int p = 0; p < np; p++) {
    for (int c = 0; c < 3; c++) {
      mjtNum g0 = G[0][p][c], g1 = G[1][p][c], g2 = G[2][p][c];
      MG[0][p][c] = Mt[0]*g0 + Mt[1]*g1 + Mt[2]*g2;
      MG[1][p][c] = Mt[1]*g0 + Mt[3]*g1 + Mt[4]*g2;
      MG[2][p][c] = Mt[2]*g0 + Mt[4]*g1 + Mt[5]*g2;
    }
  }
  return np;
}


// compute res += (s1 + s2*damping) * K_bend * vec for all standard 2D flexes
void mjd_flexBend_mul(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                      mjtNum s1, mjtNum s2) {
  mjd_flexBend_mulRange(m, d, res, vec, s1, s2, 0, m->nflex);
}


// weights Wk, Wd (9 x nhinge each, kb space) of all hinges of the 1D DER rod chain of flex f,
// evaluated once on the mjData stack (the caller marks and frees it); NULL if not handled by
// mj_rodChain
static mjtNum* rodChainWeights(const mjModel* m, mjData* d, int f, mjtNum s1, mjtNum s2) {
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  if (nhinge <= 0 || b[1+3] >= 0) {
    return NULL;
  }
  mjtNum* W = mjSTACKALLOC(d, 18*nhinge, mjtNum);
  mjtNum* Wk = s1 ? W : NULL;
  mjtNum* Wd = (s2 && mj_effFlexDamping(m, f)) ? (W + 9*nhinge) : NULL;
  if (!mj_rodChain(m, d, f, NULL, NULL, NULL, Wk, Wd, NULL, NULL)) {
    return NULL;
  }
  return W;
}


// Jacobian J (nvrt x 3*nvrt) and weight W = s1*Wk + s2*damping*Wd of 1D rod hinge h of flex f, a
// single hinge (nvrt = 3, kb space) or a hinge pair (nvrt = 4, om space), so that the stiffness is
// J'WJ; returns 0 if the hinge is degenerate
// chain: weights of the chain of flex f from rodChainWeights, or NULL
static int rodHingeWeight(const mjModel* m, const mjData* d, int f, int h, mjtNum s1, mjtNum s2,
                          const mjtNum* chain, int has_twist, int v[4], int* nvrt, mjtNum J[48],
                          mjtNum W[16]) {
  const mjtNum* hinge = m->flex_bending + m->flex_bendingadr[f] + 1 + mjROD_HINGE_SIZE*h;
  const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
  for (int i = 0; i < 4; i++) {
    v[i] = (int)hinge[i];
  }
  int n = mj_rodHingeVert(hinge);
  mjtNum sd = s2*mj_effFlexDamping(m, f);
  mjtNum Wk[16], Wd[16];
  if (n == 3) {
    mjtNum kb[3];
    if (!mj_rodHinge(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], kb, J)) {
      return 0;
    }
    if (chain) {
      int nhinge = (int)m->flex_bending[m->flex_bendingadr[f]];
      for (int i = 0; i < 9; i++) {
        W[i] = (s1 ? s1*chain[9*h+i] : 0) + (sd ? sd*chain[9*nhinge + 9*h + i] : 0);
      }
      *nvrt = n;
      return 1;
    }
    mj_rodHingeWeights(NULL, Wk, Wd, kb, hinge[4], mj_rodSingleKb0(m, d, f, hinge, has_twist));
  } else {
    mjtNum om[4], prm[4];
    if (!mj_rodPair(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], xpos + 3*v[3], om, J)) {
      return 0;
    }
    mj_rodPairPrm(m, d, f, h, hinge, has_twist, prm);
    mj_rodPairWeights(NULL, Wk, Wd, om, hinge[4], hinge[5], prm);
  }
  for (int i = 0; i < n*n; i++) {
    W[i] = s1*Wk[i] + sd*Wd[i];
  }
  *nvrt = n;
  return 1;
}


// vertex Bishop-twist row j_psi (1x9) and scaled weight (s1 + s2*damp)*2*kt for DER hinge h: the
// vertex-vertex block 2kt j_psi' j_psi of the torsion term; the metric omits its cross blocks with
// the twist dofs (see class 3 of mj_effRank1Next)
static mjtNum rodHingeTorsionRow(const mjModel* m, const mjData* d, int f, int h,
                                 mjtNum s1, mjtNum s2, const mjtNum* chain, mjtNum j_psi[9]) {
  if (!chain) {
    return 0;
  }
  const mjtNum* hinge = m->flex_bending + m->flex_bendingadr[f] + 1 + mjROD_HINGE_SIZE*h;
  mjtNum kt = hinge[8];
  mjtNum scale = (s1 + s2*mj_effFlexDamping(m, f)) * 2 * kt;
  if (scale <= 0) {
    return 0;
  }
  const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
  int v0 = (int)hinge[0], v1 = (int)hinge[1], v2 = (int)hinge[2];
  mjtNum kb[3], e0[3], e1[3];
  if (!mj_rodHinge(xpos + 3*v0, xpos + 3*v1, xpos + 3*v2, kb, NULL)) {
    return 0;
  }
  mju_sub3(e0, xpos + 3*v1, xpos + 3*v0);
  mju_sub3(e1, xpos + 3*v2, xpos + 3*v1);
  mjtNum l0 = mju_norm3(e0), l1 = mju_norm3(e1);
  if (l0 < mjMINVAL || l1 < mjMINVAL) {
    return 0;
  }
  mjtNum inv0 = 0.5f / l0, inv1 = 0.5f / l1;
  for (int c = 0; c < 3; c++) {
    j_psi[0+c] = -kb[c] * inv0;
    j_psi[3+c] =  kb[c] * (inv0 - inv1);
    j_psi[6+c] =  kb[c] * inv1;
  }
  return scale;
}


// world-space stiffness (3*nvrt x 3*nvrt) of 1D rod hinge h of flex f: J'(s1*Wk + s2*damping*Wd)J,
// with block (i, j) at rows 3i..3i+2 and columns 3j..3j+2; returns 0 if the hinge is degenerate
static int rodHingeStiffness(const mjModel* m, const mjData* d, int f, int h,
                             mjtNum s1, mjtNum s2, const mjtNum* chain, int has_twist, int v[4],
                             int* nvrt, mjtNum K[144]) {
  mjtNum J[48], W[16];
  if (!rodHingeWeight(m, d, f, h, s1, s2, chain, has_twist, v, nvrt, J, W)) {
    return 0;
  }

  // WJ = W * J (nvrt x 3*nvrt), K = J' * WJ (3*nvrt x 3*nvrt)
  int n = *nvrt;
  mjtNum WJ[48];
  mju_mulMatMat(WJ, W, J, n, n, 3*n);
  mju_mulMatTMat(K, J, WJ, n, 3*n, 3*n);

  mjtNum j_psi[9];
  mjtNum wt = rodHingeTorsionRow(m, d, f, h, s1, s2, chain, j_psi);
  if (wt > 0) {
    for (int r = 0; r < 9; r++) {
      for (int c = 0; c < 9; c++) {
        K[9*r + c] += wt * j_psi[r] * j_psi[c];
      }
    }
  }
  return 1;
}


// compute res += K_rod * vec for 1D rod bending of flex f, applying J'(W(J vec)) per hinge
// without forming the hinge stiffness, see rodHingeWeight
static void flexRodMul(const mjModel* m, mjData* d, int f, mjtNum* res, const mjtNum* vec,
                       mjtNum s1, mjtNum s2) {
  int nvert = m->flex_vertnum[f];
  int nhinge = (int)m->flex_bending[m->flex_bendingadr[f]];
  mj_markStack(d);
  mjtNum* wvec = mjSTACKALLOC(d, 3*nvert, mjtNum);
  mjtNum* wres = mjSTACKALLOC(d, 3*nvert, mjtNum);
  mj_flexGather(m, d, f, wvec, vec);
  mju_zero(wres, 3*nvert);
  const mjtNum* chain = rodChainWeights(m, d, f, s1, s2);
  int has_twist = chain ? 1 : mj_rodHasTwist(m, f);

  for (int h = 0; h < nhinge; h++) {
    int v[4], n;
    mjtNum J[48], W[16];
    if (!rodHingeWeight(m, d, f, h, s1, s2, chain, has_twist, v, &n, J, W)) {
      continue;
    }

    // u = J vec, w = W u
    mjtNum u[4] = {0}, w[4];
    for (int r = 0; r < n; r++) {
      for (int i = 0; i < n; i++) {
        u[r] += mju_dot3(J + 3*n*r + 3*i, wvec + 3*v[i]);
      }
    }
    mju_mulMatVec(w, W, u, n, n);

    // res += J' w
    for (int i = 0; i < n; i++) {
      for (int c = 0; c < 3; c++) {
        mjtNum sum = 0;
        for (int r = 0; r < n; r++) {
          sum += J[3*n*r + 3*i + c]*w[r];
        }
        wres[3*v[i]+c] += sum;
      }
    }

    mjtNum j_psi[9];
    mjtNum wt = rodHingeTorsionRow(m, d, f, h, s1, s2, chain, j_psi);
    if (wt > 0) {
      mjtNum dot = 0;
      for (int i = 0; i < 3; i++) {
        dot += mju_dot3(j_psi + 3*i, wvec + 3*v[i]);
      }
      dot *= wt;
      for (int i = 0; i < 3; i++) {
        mji_addToScl3(wres + 3*v[i], j_psi + 3*i, dot);
      }
    }
  }

  mj_flexScatter(m, d, f, res, wres, 1);
  mj_freeStack(d);
}


// does flex f carry 1D rod bending stiffness
static int flexRod_active(const mjModel* m, int f) {
  return m->flex_dim[f] == 1 && !m->flex_rigid[f] && m->flex_bendingadr[f] >= 0;
}


// compute res += (s1 + s2*flex_damping) * K_stretch * vec for standard flexes
// SNH uses its PSD-projected material Hessian; StVK keeps the material term
// and tensile geometric stiffness. For articulated attachments the pullback J'KJ
// omits derivatives of the attachment Jacobian.
// 1D flexes contribute their (state-dependent) rod bending stiffness here, see
// rodHingeStiffness, rather than with the constant bending stencils of 2D flexes.
void mjd_flexStretch_mulRange(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                              mjtNum s1, mjtNum s2, int first, int last) {
  for (int f = first; f < last; f++) {
    // 1D rod bending
    if (flexRod_active(m, f)) {
      flexRodMul(m, d, f, res, vec, s1, s2);
      continue;
    }

    int is_cage = m->flex_interp[f] < 0;
    // skip volume interp, rigid, or 1D
    if (m->flex_interp[f] > 0 || m->flex_rigid[f] || (!is_cage && m->flex_dim[f] < 2)) {
      continue;
    }

    if (!mj_flexHasStiffness(m, f)) {
      continue;
    }

    mjtNum scale = s1 + s2 * mj_effFlexDamping(m, f);
    if (!scale) {
      continue;
    }

    if (is_cage) {
      int nnode = m->flex_nodenum[f];
      int ncg = mj_flexCageEdgeNum(m, f);
      mj_markStack(d);
      int *cel = NULL, *cee = NULL, *ceg = NULL;
      mj_flexCageTopoStack(m, d, f, &cel, &cee, &ceg, NULL);
      mjtNum* rest = mjSTACKALLOC(d, ncg, mjtNum);
      mj_flexCageEdgeLen0(m, f, ceg, ncg, rest);
      mjtNum* xpos = mjSTACKALLOC(d, 3*nnode, mjtNum);
      mjtNum* diag = mjSTACKALLOC(d, 6*nnode, mjtNum);
      mjtNum* offdiag = mjSTACKALLOC(d, 9*ncg, mjtNum);
      mjtNum* wvec = mjSTACKALLOC(d, 3*nnode, mjtNum);
      mjtNum* wres = mjSTACKALLOC(d, 3*nnode, mjtNum);
      mju_flexGatherState(m, d, f, xpos, NULL);
      mj_flexNodeGather(m, d, f, wvec, vec);
      mju_zero(wres, 3*nnode);
      mj_flexCageHessian(m, d, f, xpos, cel, cee, ceg, rest, diag, offdiag);
      mj_flexCageHessianMul(m, f, ceg, ncg, diag, offdiag, wres, wvec, scale);
      mj_flexNodeScatter(m, d, f, res, wres, 1);
      mj_freeStack(d);
      continue;
    }

    int nvert = m->flex_vertnum[f];
    mj_markStack(d);
    mjtNum* wvec = mjSTACKALLOC(d, 3*nvert, mjtNum);
    mjtNum* wres = mjSTACKALLOC(d, 3*nvert, mjtNum);
    mj_flexGather(m, d, f, wvec, vec);
    mju_zero(wres, 3*nvert);

    mj_flexHessian(m, d, f);
    mj_flexHessianMul(m, d, f, wres, wvec, scale);
    mj_flexScatter(m, d, f, res, wres, 1);
    mj_freeStack(d);
  }
}


// compute res += (s1 + s2*damping) * K_stretch * vec for all standard flexes
void mjd_flexStretch_mul(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                         mjtNum s1, mjtNum s2) {
  mjd_flexStretch_mulRange(m, d, res, vec, s1, s2, 0, m->nflex);
}


// returns true if the volumetric interpolated flex is processed by mjd_flexInterp_mul
mjtBool mjd_flexInterp_processed(const mjModel* m, int f) {
  if (m->flex_interp[f] <= 0) {
    return 0;
  }
  // strain constraints present: stiffness handled by the constraint solver
  if (m->flex_edgeequality[f] == 3) {
    return 0;
  }
  // element 0 may be an empty cell with zero stiffness
  if (m->flex_rigid[f] || !mj_flexHasStiffness(m, f)) {
    return 0;
  }
  return 1;
}


// can ALL operator-processed interp flexes be assembled to dof-level CSR? Requires every node
// to sit on a simple slider body (body_simple == 2: sliders only, so the point Jacobian is I3
// regardless of the node offset -- flex_centered is NOT required) or to be fixed (0 dofs, row
// dropped like a pinned vertex). A node on a jointless child is classified by the body it is
// welded to. All-or-nothing: mjd_flexInterp_mul applies every interp flex, so the CSR can
// replace the operator only if it covers them all.
mjtBool mjd_flexInterpAssemblable(const mjModel* m) {
  for (int f = 0; f < m->nflex; f++) {
    if (!mjd_flexInterp_processed(m, f)) {
      continue;
    }
    const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
    for (int n = 0; n < m->flex_nodenum[f]; n++) {
      int b = m->body_weldid[bodyid[n]];
      int dofnum = m->body_dofnum[b];
      if (dofnum == 0) {
        continue;
      }
      if (m->body_simple[b] != 2 || dofnum != 3) {
        return 0;
      }
    }
  }
  return 1;
}


// element walk shared by the volumetric interp assembly passes
#define FLEXINTERP_WALK(f, body)                                             \
  {                                                                          \
    int order_ = m->flex_interp[f];                                          \
    int cx_ = m->flex_cellnum[3 * (f) + 0];                                  \
    int cy_ = m->flex_cellnum[3 * (f) + 1];                                  \
    int cz_ = m->flex_cellnum[3 * (f) + 2];                                  \
    int ny_g_ = cy_ * order_ + 1;                                            \
    int nz_g_ = cz_ * order_ + 1;                                            \
    int npe = (order_ + 1) * (order_ + 1) * (order_ + 1);                    \
    int nelem_fe_ = cx_ * cy_ * cz_;                                         \
    const mjtNum* K_ = m->flex_stiffness + m->flex_stiffnessadr[f];          \
    int gindices[FLEX_MAX_NPE];                                              \
    for (int fe = 0; fe < nelem_fe_; fe++) {                                 \
      if (K_[(size_t)fe * 3 * npe * 3 * npe] == 0) continue;                 \
      flexCellNodeIndices(gindices, order_, cy_, cz_, ny_g_, nz_g_, fe);     \
      body                                                                   \
    }                                                                        \
  }

// does ANY flex contribute assemblable implicit stiffness? (cheap existence check for the
// solver gate: bending or stretch stiffness on a standard flex, or -- when Krot will be
// supplied -- an operator-processed interp flex)
mjtBool mjd_flexStiff_any(const mjModel* m, int flg_interp) {
  for (int f = 0; f < m->nflex; f++) {
    if (flg_interp && mjd_flexInterp_processed(m, f)) {
      return 1;
    }
    if (mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, /*flg_general=*/0)) {
      return 1;
    }
  }
  return 0;
}


// does this standard flex contribute implicit stiffness under the given term flags?
// 1D rod bending is state-dependent and therefore follows flg_stretch, not the constant
// bending stencils of flg_bend
mjtBool mjd_flexStiff_activeGen(const mjModel* m, int f, int flg_bend, int flg_stretch,
                                int flg_general) {
  if (flexRod_active(m, f)) {
    return flg_stretch && (flg_general || mj_flexSimple(m, f));
  }
  if (m->flex_interp[f] > 0 || m->flex_rigid[f] || (m->flex_interp[f] == 0 && m->flex_dim[f] < 2) ||
      (!flg_general && !mj_flexSimple(m, f))) {
    return 0;
  }
  int bend = flg_bend && m->flex_bendingadr[f] >= 0;
  int stretch = flg_stretch && mj_flexHasStiffness(m, f);
  return bend || stretch;
}


// does this simple standard flex contribute implicit stiffness under the given term flags?
mjtBool mjd_flexStiff_active(const mjModel* m, int f, int flg_bend, int flg_stretch) {
  return mjd_flexStiff_activeGen(m, f, flg_bend, flg_stretch, 0);
}


// residual gap - s - lam/k of the flex-contact law (see engine_derivative.h)
mjtNum mjd_flexContactResidual(mjtNum k, mjtNum gap, mjtNum s, mjtNum lam) {
  return gap - s - (lam ? lam/k : 0);
}


// lagged friction coefficient of the flex-contact law (see engine_derivative.h); 0 for a pair
// without friction or without load
mjtNum mjd_flexContactFriction(mjtNum mu, mjtNum fn, mjtNum vt, mjtNum cmax) {
  if (mu <= 0 || fn <= 0) {
    return 0;
  }
  return mju_min(mu*fn / mju_max(vt, mjFLEXCONTACT_VSLIP), cmax);
}


// point mass of body if welded to a 3-dof body, 0 otherwise
static mjtNum flexBodyMass(const mjModel* m, const mjData* d, int body) {
  if (body < 0) {
    return 0;
  }
  int b = m->body_weldid[body];
  if (m->body_dofnum[b] != 3) {
    return 0;
  }
  int da = m->body_dofadr[b];
  return d->M[m->M_rowadr[da] + m->M_rownnz[da] - 1];   // diagonal: the point mass
}


// point mass of global flex vertex gv, 0 when pinned
mjtNum mjd_flexVertMass(const mjModel* m, const mjData* d, int gv) {
  return flexBodyMass(m, d, m->flex_vertbodyid[gv]);
}


// branchless binary search for neighbor slot sj in sorted neigh[nadr[si] .. nadr[si+1])
static inline int flexStiffFindBlock(const int* neigh, const int* nadr, int si, int sj) {
  const int* row = neigh + nadr[si];
  const int* base = row;
  int len = nadr[si+1] - nadr[si];
  while (len > 1) {
    int half = len >> 1;
    base += (base[half] <= sj) ? half : 0;
    len -= half;
  }
  return (int)(base - row);
}


// add scaled 3x3 block h (or h^T when trans != 0), optionally rotated by R_i^T * h * R_j,
// into three destination CSR rows r0..r2
static mjALWAYS_INLINE void flexAddRotBlock3x3(mjtNum* restrict r0, mjtNum* restrict r1,
                                               mjtNum* restrict r2, const mjtNum* restrict h,
                                               const mjtNum* R_i, const mjtNum* R_j, int eye,
                                               mjtNum scale, int trans) {
  if (eye) {
    if (!trans) {
      if (scale == 1) {
        r0[0] += h[0]; r0[1] += h[1]; r0[2] += h[2];
        r1[0] += h[3]; r1[1] += h[4]; r1[2] += h[5];
        r2[0] += h[6]; r2[1] += h[7]; r2[2] += h[8];
      } else {
        r0[0] += scale*h[0]; r0[1] += scale*h[1]; r0[2] += scale*h[2];
        r1[0] += scale*h[3]; r1[1] += scale*h[4]; r1[2] += scale*h[5];
        r2[0] += scale*h[6]; r2[1] += scale*h[7]; r2[2] += scale*h[8];
      }
    } else {
      if (scale == 1) {
        r0[0] += h[0]; r0[1] += h[3]; r0[2] += h[6];
        r1[0] += h[1]; r1[1] += h[4]; r1[2] += h[7];
        r2[0] += h[2]; r2[1] += h[5]; r2[2] += h[8];
      } else {
        r0[0] += scale*h[0]; r0[1] += scale*h[3]; r0[2] += scale*h[6];
        r1[0] += scale*h[1]; r1[1] += scale*h[4]; r1[2] += scale*h[7];
        r2[0] += scale*h[2]; r2[1] += scale*h[5]; r2[2] += scale*h[8];
      }
    }
    return;
  }
  mjtNum buf[9];
  const mjtNum* src = h;
  if (trans) {
    buf[0] = h[0]; buf[1] = h[3]; buf[2] = h[6];
    buf[3] = h[1]; buf[4] = h[4]; buf[5] = h[7];
    buf[6] = h[2]; buf[7] = h[5]; buf[8] = h[8];
    src = buf;
  }
  mjtNum tmp[9], blkd[9];
  mji_mulMatMat3(tmp, src, R_j);
  mji_mulMatTMat3(blkd, R_i, tmp);
  if (scale == 1) {
    // row-major updates stay visible pre-LTO for SLP vectorization
    r0[0] += blkd[0]; r0[1] += blkd[1]; r0[2] += blkd[2];
    r1[0] += blkd[3]; r1[1] += blkd[4]; r1[2] += blkd[5];
    r2[0] += blkd[6]; r2[1] += blkd[7]; r2[2] += blkd[8];
  } else {
    mji_addToScl3(r0, blkd, scale);
    mji_addToScl3(r1, blkd + 3, scale);
    mji_addToScl3(r2, blkd + 6, scale);
  }
}


// scatter one interpolated element's K_rot blocks into simple 3-DOF CSR:
//   val, rowadr, nadr, neigh, vdof: CSR values, row starts, neighbor ranges/ids, slot first dof
//   slot_eye: identity-slide-Jacobian flag per body slot (mju_cdofSlideIsEye)
//   nslot: global flex node -> active body slot (-1 if pinned)
//   kb, iscale: unscaled element K_rot (3*npe x 3*npe) and negated scale -(s1 + s2*damping)
//   npe, gindices, na: element node count, flex-local node indices, and m->flex_nodeadr[f]
static void flexScatterInterpElemSimple(const mjData* d, mjtNum* restrict val,
                                        const int* restrict rowadr, const int* restrict nadr,
                                        const int* restrict neigh, const int* restrict vdof,
                                        const mjtByte* slot_eye, const int* nslot,
                                        const mjtNum* kb, mjtNum iscale, int npe,
                                        const int* gindices, int na) {
  int dim_e = 3*npe;

  // map element-local nodes to active body slots (-1 for pinned nodes); check if sorted & all-eye
  int sidx[FLEX_MAX_NPE];
  int cell_eye = 1, sorted = 1, prev_s = -1;
  for (int n=0; n < npe; n++) {
    int s = nslot[na + gindices[n]];
    sidx[n] = s;
    if (s >= 0) {
      if (!slot_eye[s]) cell_eye = 0;
      if (s < prev_s) sorted = 0;
      prev_s = s;
    }
  }

  // fast path: identity-slide axes for all active nodes of this cell
  if (cell_eye) {
    for (int i=0; i < npe; i++) {
      int si = sidx[i];
      if (si < 0) continue;
      int dsi = vdof[si];
      mjtNum* restrict r0 = val + rowadr[dsi+0];
      mjtNum* restrict r1 = val + rowadr[dsi+1];
      mjtNum* restrict r2 = val + rowadr[dsi+2];
      const mjtNum* restrict k0 = kb + (3*i+0)*dim_e;
      const mjtNum* restrict k1 = kb + (3*i+1)*dim_e;
      const mjtNum* restrict k2 = kb + (3*i+2)*dim_e;
      if (sorted) {
        const int* restrict nb = neigh + nadr[si];
        int pos = 0;
        for (int j=0; j < npe; j++) {
          int sj = sidx[j];
          if (sj < 0) continue;
          while (nb[pos] < sj) pos++;
          int p3 = 3*pos, c = 3*j;
          r0[p3+0] += iscale*k0[c+0]; r0[p3+1] += iscale*k0[c+1]; r0[p3+2] += iscale*k0[c+2];
          r1[p3+0] += iscale*k1[c+0]; r1[p3+1] += iscale*k1[c+1]; r1[p3+2] += iscale*k1[c+2];
          r2[p3+0] += iscale*k2[c+0]; r2[p3+1] += iscale*k2[c+1]; r2[p3+2] += iscale*k2[c+2];
        }
      } else {
        for (int j=0; j < npe; j++) {
          int sj = sidx[j];
          if (sj < 0) continue;
          int p3 = 3*flexStiffFindBlock(neigh, nadr, si, sj), c = 3*j;
          r0[p3+0] += iscale*k0[c+0]; r0[p3+1] += iscale*k0[c+1]; r0[p3+2] += iscale*k0[c+2];
          r1[p3+0] += iscale*k1[c+0]; r1[p3+1] += iscale*k1[c+1]; r1[p3+2] += iscale*k1[c+2];
          r2[p3+0] += iscale*k2[c+0]; r2[p3+1] += iscale*k2[c+1]; r2[p3+2] += iscale*k2[c+2];
        }
      }
    }
    return;
  }

  // scatter each active (i, j) 3x3 block J_i^T * (iscale * K_ij) * J_j into slot i's CSR rows
  for (int i=0; i < npe; i++) {
    int si = sidx[i];
    if (si < 0) continue;
    int eye_i = slot_eye[si];
    int dsi = vdof[si];
    mjtNum* r0 = val + rowadr[dsi+0];
    mjtNum* r1 = val + rowadr[dsi+1];
    mjtNum* r2 = val + rowadr[dsi+2];
    const mjtNum* k0 = kb + (3*i+0)*dim_e;
    const mjtNum* k1 = kb + (3*i+1)*dim_e;
    const mjtNum* k2 = kb + (3*i+2)*dim_e;
    const mjtNum* ci0 = d->cdof + 6*(dsi+0) + 3;
    const mjtNum* ci1 = d->cdof + 6*(dsi+1) + 3;
    const mjtNum* ci2 = d->cdof + 6*(dsi+2) + 3;
    mjtNum4 ji00 = v4_splat(ci0[0]), ji10 = v4_splat(ci0[1]), ji20 = v4_splat(ci0[2]);
    mjtNum4 ji01 = v4_splat(ci1[0]), ji11 = v4_splat(ci1[1]), ji21 = v4_splat(ci1[2]);
    mjtNum4 ji02 = v4_splat(ci2[0]), ji12 = v4_splat(ci2[1]), ji22 = v4_splat(ci2[2]);
    const int* restrict nb = neigh + nadr[si];
    int pos = 0;
    for (int j=0; j < npe; j++) {
      int sj = sidx[j];
      if (sj < 0) continue;
      int p3;
      if (sorted) {
        while (nb[pos] < sj) pos++;
        p3 = 3*pos;
      } else {
        p3 = 3*flexStiffFindBlock(neigh, nadr, si, sj);
      }
      int c = 3*j;
      if (eye_i && slot_eye[sj]) {
        // identity-slide fast path: skip Jacobian projection
        mji_addToScl3(r0 + p3, k0 + c, iscale);
        mji_addToScl3(r1 + p3, k1 + c, iscale);
        mji_addToScl3(r2 + p3, k2 + c, iscale);
      } else {
        // general slide Jacobian projection: tmp = (iscale * K_ij) * J_j, out = J_i^T * tmp
        int dsj = vdof[sj];
        const mjtNum* cj0 = d->cdof + 6*(dsj+0) + 3;
        const mjtNum* cj1 = d->cdof + 6*(dsj+1) + 3;
        const mjtNum* cj2 = d->cdof + 6*(dsj+2) + 3;
        mjtNum Jj[9] = {cj0[0], cj1[0], cj2[0],
                        cj0[1], cj1[1], cj2[1],
                        cj0[2], cj1[2], cj2[2]};
        mjtNum4 Jj0 = v4_load3(Jj + 0), Jj1 = v4_load3(Jj + 3), Jj2 = v4_load3(Jj + 6);
        mjtNum4 t0 = v4_add(v4_add(v4_mul(v4_splat(iscale*k0[c+0]), Jj0),
                                   v4_mul(v4_splat(iscale*k0[c+1]), Jj1)),
                            v4_mul(v4_splat(iscale*k0[c+2]), Jj2));
        mjtNum4 t1 = v4_add(v4_add(v4_mul(v4_splat(iscale*k1[c+0]), Jj0),
                                   v4_mul(v4_splat(iscale*k1[c+1]), Jj1)),
                            v4_mul(v4_splat(iscale*k1[c+2]), Jj2));
        mjtNum4 t2 = v4_add(v4_add(v4_mul(v4_splat(iscale*k2[c+0]), Jj0),
                                   v4_mul(v4_splat(iscale*k2[c+1]), Jj1)),
                            v4_mul(v4_splat(iscale*k2[c+2]), Jj2));
        mjtNum4 o0 = v4_add(v4_add(v4_mul(ji00, t0), v4_mul(ji10, t1)), v4_mul(ji20, t2));
        mjtNum4 o1 = v4_add(v4_add(v4_mul(ji01, t0), v4_mul(ji11, t1)), v4_mul(ji21, t2));
        mjtNum4 o2 = v4_add(v4_add(v4_mul(ji02, t0), v4_mul(ji12, t1)), v4_mul(ji22, t2));
        v4_store3(r0 + p3, v4_add(v4_load3(r0 + p3), o0));
        v4_store3(r1 + p3, v4_add(v4_load3(r1 + p3), o1));
        v4_store3(r2 + p3, v4_add(v4_load3(r2 + p3), o2));
      }
    }
  }
}


// mark active standard/cage and (when interp_proc != NULL) interpolated flexes, skipping non-awake
// flexes when sleep_filter is set; return 1 if any flex is active, 0 otherwise
static int flexStiffMarkActive(const mjModel* m, const mjData* d, mjtByte* active,
                               mjtByte* interp_proc, int* any_std, int* any_cage,
                               int flg_bend, int flg_stretch, int flg_general, int sleep_filter) {
  int std_any = 0, cage_any = 0, interp_any = 0;
  for (int f=0; f < m->nflex; f++) {
    mjtByte act = mjd_flexStiff_activeGen(m, f, flg_bend, flg_stretch, flg_general);
    mjtByte inp = interp_proc ? mjd_flexInterp_processed(m, f) : 0;
    if ((act || inp) && sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      act = inp = 0;
    }
    active[f] = act;
    std_any |= act && (m->flex_interp[f] == 0);
    cage_any |= act && (m->flex_interp[f] < 0);
    if (interp_proc) {
      interp_proc[f] = inp;
      interp_any |= inp;
    }
  }
  *any_std = std_any;
  *any_cage = cage_any;
  return std_any || cage_any || interp_any;
}


// zero CSR row metadata and clear optional arena outputs for an empty flex stiffness assembly
static void flexStiffZeroEmpty(int nv, int* rownnz, int* rowadr, const int* colind,
                               int** colind_out, mjtNum** val_out) {
  mju_zeroInt(rownnz, nv);
  if (rowadr) {
    mju_zeroInt(rowadr, nv);
  }
  if (!colind && colind_out) {
    *colind_out = NULL;
    *val_out = NULL;
  }
}


// assemble the standard-flex implicit stiffness K = (s1 + s2*damping) * (K_bend + K_stretch)
// into dof-level CSR (same terms mjd_flexBend_mul / mjd_flexStretch_mul apply matrix-free; the
// matrix is constant during a solve, so assembling once and applying as a sparse matvec avoids
// re-walking stencils and re-unpacking metrics on every apply). Rows/columns exist only on the
// dofs of unpinned vertices of standard dim>=2 flexes with bending or stretch stiffness.
// Phase 1 (colind == NULL): fill rownnz/rowadr over nv, return total nnz.
// Phase 2: fill colind and, unless val is NULL (structure only), val (rownnz/rowadr must come from
// phase 1).
// Interp flexes are assembled iff Krot (the mjd_flexInterp_cacheKrot cache) is non-NULL and
// they qualify for the simple slider fast path (caller checks mjd_flexInterpAssemblable): rows on
// node body dofs, corotated 3x3 blocks, with the operator's NEGATED sign convention folded in
// so one CSR replaces all three matrix-free operators uniformly.
static int flexStiffAssembleSimple(const mjModel* m, mjData* d, int* rownnz, int* rowadr,
                                   int* colind, mjtNum* val, mjtNum s1, mjtNum s2,
                                   int flg_bend, int flg_stretch, const mjtNum* Krot,
                                   int** colind_out, mjtNum** val_out, int sleep_filter) {
  int nv = m->nv;
  mj_markStack(d);

  // cache active flex flags once (avoids repeated O(nflexvert) mj_flexSimple scans)
  mjtByte* active = mjSTACKALLOC(d, m->nflex > 0 ? m->nflex : 1, mjtByte);
  mjtByte* interp_proc = Krot ? mjSTACKALLOC(d, m->nflex > 0 ? m->nflex : 1, mjtByte) : NULL;
  int any_std, any_cage;

  // no active flexes: return empty CSR without scanning bodies
  if (!flexStiffMarkActive(m, d, active, interp_proc, &any_std, &any_cage,
                           flg_bend, flg_stretch, /*flg_general=*/0, sleep_filter)) {
    flexStiffZeroEmpty(nv, rownnz, rowadr, colind, colind_out, val_out);
    mj_freeStack(d);
    return 0;
  }

  // collect participating bodies: bodies with 3 dofs get one slot each
  int* bodyslot = mjSTACKALLOC(d, m->nbody, int);
  for (int b = 0; b < m->nbody; b++) {
    bodyslot[b] = -1;
  }
  for (int f = 0; f < m->nflex; f++) {
    // contact no longer forces vertex slots: a contact-only flex rides the rank-1 class
    if (!active[f]) {
      continue;
    }
    if (m->flex_interp[f] < 0) {
      const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
      for (int ln = 0; ln < m->flex_nodenum[f]; ln++) {
        int b = m->body_weldid[bodyid[ln]];
        if (m->body_dofnum[b] == 3) {
          bodyslot[b] = 1;
        }
      }
      continue;
    }
    for (int lv = 0; lv < m->flex_vertnum[f]; lv++) {
      int gv = m->flex_vertadr[f] + lv;
      int b = m->body_weldid[m->flex_vertbodyid[gv]];
      if (m->body_dofnum[b] == 3) {
        bodyslot[b] = 1;
      }
    }
  }

  // interp nodes participate when the caller supplies the K_rot cache (simple slider fast path)
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
      for (int ln = 0; ln < m->flex_nodenum[f]; ln++) {
        int b = m->body_weldid[bodyid[ln]];
        if (m->body_dofnum[b] == 3) {
          bodyslot[b] = 1;
        }
      }
    }
  }

  int nvert = 0;
  for (int b = 0; b < m->nbody; b++) {
    if (bodyslot[b] > 0) {
      bodyslot[b] = nvert++;
    }
  }

  if (!nvert) {
    mju_zeroInt(rownnz, nv);
    if (rowadr) mju_zeroInt(rowadr, nv);
    if (!colind && colind_out) {
      *colind_out = NULL;
      *val_out = NULL;
    }
    mj_freeStack(d);
    return 0;
  }

  int* vslot = NULL;
  if (any_std) {
    vslot = mjSTACKALLOC(d, m->nflexvert > 0 ? m->nflexvert : 1, int);
    for (int i=0; i < m->nflexvert; i++) {
      int b = m->flex_vertbodyid[i];
      vslot[i] = (b >= 0) ? bodyslot[m->body_weldid[b]] : -1;
    }
  }

  int* nslot = NULL;
  if (Krot || any_cage) {
    nslot = mjSTACKALLOC(d, m->nflexnode > 0 ? (int)m->nflexnode : 1, int);
    for (int i = 0; i < m->nflexnode; i++) {
      int b = m->flex_nodebodyid[i];
      nslot[i] = (b >= 0) ? bodyslot[m->body_weldid[b]] : -1;
    }
  }

  // slots are assigned in ascending body order, strictly ordering body_dofadr (mj_validateModel)
  int* vdof = mjSTACKALLOC(d, nvert, int);
  int* slotbody = mjSTACKALLOC(d, nvert, int);
  for (int b=0; b < m->nbody; b++) {
    int s = bodyslot[b];
    if (s >= 0) {
      slotbody[s] = b;
      vdof[s] = m->body_dofadr[b];
    }
  }

  // count stencil incidence per vertex slot (with duplicates); mark[] deduplicates stretch selfs
  int* ncand = mjSTACKALLOC(d, nvert, int);
  int* mark = mjSTACKALLOC(d, nvert, int);
  mju_zeroInt(ncand, nvert);
  mju_fillInt(mark, -1, nvert);
  for (int f = 0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    int dim = is_cage ? 2 : m->flex_dim[f], nvrt = dim + 1;
    const int* fslot = is_cage ? (nslot + m->flex_nodeadr[f]) : (vslot + m->flex_vertadr[f]);
    // rod hinges: 3- or 4-vertex cliques
    if (flexRod_active(m, f)) {
      const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
      for (int h = 0; h < (int)b[0]; h++) {
        const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
        int nr = mj_rodHingeVert(hinge);
        for (int i = 0; i < nr; i++) {
          int si = fslot[(int)hinge[i]];
          if (si >= 0) ncand[si] += nr;
        }
      }
      continue;
    }
    // bending stencils: up-to-6-vertex patches per 2D triangle
    int *cage_el = NULL, *cage_ee = NULL, *cage_ef = NULL;
    int need_bend = flg_bend && dim == 2 && m->flex_bendingadr[f] >= 0;
    int need_stretch = flg_stretch && mj_flexHasStiffness(m, f);
    if (is_cage && (need_bend || need_stretch)) {
      mj_markStack(d);
      mj_flexCageTopoStack(m, d, f, &cage_el,
                           need_bend ? &cage_ee : NULL,
                           NULL,
                           need_bend ? &cage_ef : NULL);
    }
    if (need_bend) {
      int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elems = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      const int* eedges = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const int* fflap = is_cage ? cage_ef : (m->flex_edgeflap + 2*m->flex_edgeadr[f]);
      for (int t = 0; t < nt; t++) {
        int patch[6];
        int np = mj_shellBendPatch(elems + 3*t, eedges + 3*t, fflap, patch);
        for (int i = 0; i < np; i++) {
          int si = fslot[patch[i]];
          if (si >= 0) ncand[si] += np;
        }
      }
    }
    // stretch elements: triangle cliques for shrink-wrapped cages; unique mesh edges + one
    // self-entry per active endpoint otherwise (avoids repeating every edge ~5x in 3D tet meshes)
    if (need_stretch) {
      if (is_cage) {
        int nelem = mj_flexCageElemNum(m, f);
        for (int t = 0; t < nelem; t++) {
          for (int i = 0; i < nvrt; i++) {
            int si = fslot[cage_el[3*t + i]];
            if (si >= 0) ncand[si] += nvrt;
          }
        }
      } else {
        int ne_f = m->flex_edgenum[f];
        const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
        for (int e = 0; e < ne_f; e++) {
          int sa = fslot[fedge[2*e]], sb = fslot[fedge[2*e+1]];
          if (sa >= 0 && mark[sa] != f) { mark[sa] = f; ncand[sa]++; }
          if (sb >= 0 && mark[sb] != f) { mark[sb] = f; ncand[sb]++; }
          if (sa >= 0 && sb >= 0 && sa != sb) {
            ncand[sa]++;
            ncand[sb]++;
          }
        }
      }
    }
    if (is_cage && (need_bend || need_stretch)) {
      mj_freeStack(d);
    }
  }

  // interp stencils: npe-node element cliques (counting)
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      FLEXINTERP_WALK(f, {
        for (int i = 0; i < npe; i++) {
          int si = nslot[m->flex_nodeadr[f] + gindices[i]];
          if (si >= 0) ncand[si] += npe;
        }
      })
    }
  }

  // gather candidate neighbor lists (vertex slots, with duplicates)
  int* cadr = mjSTACKALLOC(d, nvert + 1, int);
  cadr[0] = 0;
  for (int s = 0; s < nvert; s++) {
    cadr[s+1] = cadr[s] + ncand[s];
  }
  int* cand = mjSTACKALLOC(d, cadr[nvert] > 0 ? cadr[nvert] : 1, int);
  mju_zeroInt(ncand, nvert);
  for (int f = 0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    int dim = is_cage ? 2 : m->flex_dim[f], nvrt = dim + 1;
    const int* fslot = is_cage ? (nslot + m->flex_nodeadr[f]) : (vslot + m->flex_vertadr[f]);
    if (flexRod_active(m, f)) {
      const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
      for (int h = 0; h < (int)b[0]; h++) {
        const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
        int nr = mj_rodHingeVert(hinge);
        for (int i = 0; i < nr; i++) {
          int si = fslot[(int)hinge[i]];
          if (si < 0) continue;
          for (int j = 0; j < nr; j++) {
            int sj = fslot[(int)hinge[j]];
            if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
          }
        }
      }
      continue;
    }
    int *cage_el = NULL, *cage_ee = NULL, *cage_ef = NULL;
    int need_bend = flg_bend && dim == 2 && m->flex_bendingadr[f] >= 0;
    int need_stretch = flg_stretch && mj_flexHasStiffness(m, f);
    if (is_cage && (need_bend || need_stretch)) {
      mj_markStack(d);
      mj_flexCageTopoStack(m, d, f, &cage_el,
                           need_bend ? &cage_ee : NULL,
                           NULL,
                           need_bend ? &cage_ef : NULL);
    }
    if (need_bend) {
      int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elems = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      const int* eedges = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const int* fflap = is_cage ? cage_ef : (m->flex_edgeflap + 2*m->flex_edgeadr[f]);
      for (int t = 0; t < nt; t++) {
        int patch[6], ps[6], na = 0;
        int np = mj_shellBendPatch(elems + 3*t, eedges + 3*t, fflap, patch);
        for (int i = 0; i < np; i++) {
          int s = fslot[patch[i]];
          if (s >= 0) ps[na++] = s;
        }
        for (int i = 0; i < na; i++) {
          int si = ps[i];
          int* dst = cand + cadr[si] + ncand[si];
          for (int j = 0; j < na; j++) {
            dst[j] = ps[j];
          }
          ncand[si] += na;
        }
      }
    }
    if (need_stretch) {
      if (is_cage) {
        int nelem = mj_flexCageElemNum(m, f);
        for (int t = 0; t < nelem; t++) {
          const int* vert = cage_el + 3*t;
          for (int i = 0; i < nvrt; i++) {
            int si = fslot[vert[i]];
            if (si < 0) continue;
            for (int j = 0; j < nvrt; j++) {
              int sj = fslot[vert[j]];
              if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
            }
          }
        }
      } else {
        int ne_f = m->flex_edgenum[f], tag = f + m->nflex;
        const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
        for (int e = 0; e < ne_f; e++) {
          int sa = fslot[fedge[2*e]], sb = fslot[fedge[2*e+1]];
          if (sa >= 0 && mark[sa] != tag) {
            mark[sa] = tag;
            cand[cadr[sa] + ncand[sa]++] = sa;
          }
          if (sb >= 0 && mark[sb] != tag) {
            mark[sb] = tag;
            cand[cadr[sb] + ncand[sb]++] = sb;
          }
          if (sa >= 0 && sb >= 0 && sa != sb) {
            cand[cadr[sa] + ncand[sa]++] = sb;
            cand[cadr[sb] + ncand[sb]++] = sa;
          }
        }
      }
    }
    if (is_cage && (need_bend || need_stretch)) {
      mj_freeStack(d);
    }
  }

  // interp stencils: npe-node element cliques (filling)
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      FLEXINTERP_WALK(f, {
        for (int i = 0; i < npe; i++) {
          int si = nslot[m->flex_nodeadr[f] + gindices[i]];
          if (si < 0) continue;
          for (int j = 0; j < npe; j++) {
            int sj = nslot[m->flex_nodeadr[f] + gindices[j]];
            if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
          }
        }
      })
    }
  }

  // per vertex: O(n) deduplication via marker array, then insertion sort on unique neighbors
  int* nadr = mjSTACKALLOC(d, nvert + 1, int);
  int* neigh = mjSTACKALLOC(d, cadr[nvert] > 0 ? cadr[nvert] : 1, int);
  mju_fillInt(mark, -1, nvert);
  nadr[0] = 0;
  for (int s=0; s < nvert; s++) {
    const int* c = cand + cadr[s];
    int n = ncand[s];
    int* nb_row = neigh + nadr[s];
    int nn = 0;
    for (int i=0; i < n; i++) {
      int v = c[i];
      if (mark[v] != s) {
        mark[v] = s;
        nb_row[nn++] = v;
      }
    }
    for (int i=1; i < nn; i++) {
      int key = nb_row[i], j = i - 1;
      while (j >= 0 && nb_row[j] > key) {
        nb_row[j+1] = nb_row[j];
        j--;
      }
      nb_row[j+1] = key;
    }
    nadr[s+1] = nadr[s] + nn;
  }

  // dof-level CSR structure: each vertex contributes 3 rows of 3*nneigh entries
  mju_zeroInt(rownnz, nv);
  int nnz = 0;
  for (int s = 0; s < nvert; s++) {
    int nn = nadr[s+1] - nadr[s];
    for (int k = 0; k < 3; k++) {
      rownnz[vdof[s] + k] = 3*nn;
    }
    nnz += 9*nn;
  }
  if (rowadr) {
    rowadr[0] = 0;
    for (int i = 1; i < nv; i++) {
      rowadr[i] = rowadr[i-1] + rownnz[i-1];
    }
  }

  // single pass: allocate the CSR arrays from the arena now that the pattern is known
  if (!colind && colind_out) {
    *colind_out = NULL;
    *val_out = NULL;
    if (nnz) {
      colind = mj_arenaAllocByte(d, sizeof(int)*(size_t)nnz, _Alignof(int));
      val = mj_arenaAllocByte(d, sizeof(mjtNum)*(size_t)nnz, _Alignof(mjtNum));
      if (!colind || !val) {
        mjERROR("arena overflow in flex stiffness assembly");
      }
      *colind_out = colind;
      *val_out = val;
    }
  }

  // phase 1: structure only
  if (!colind) {
    mj_freeStack(d);
    return nnz;
  }

  // column indices (per vertex row: fill row 0 once, copy to rows 1 and 2)
  for (int s = 0; s < nvert; s++) {
    int nn = nadr[s+1] - nadr[s];
    if (!nn) {
      continue;
    }
    int d0 = vdof[s];
    int* c0 = colind + rowadr[d0];
    const int* nb_row = neigh + nadr[s];
    for (int j = 0; j < nn; j++) {
      int cd = vdof[nb_row[j]];
      c0[3*j + 0] = cd;
      c0[3*j + 1] = cd + 1;
      c0[3*j + 2] = cd + 2;
    }
    mju_copyInt(colind + rowadr[d0+1], c0, 3*nn);
    mju_copyInt(colind + rowadr[d0+2], c0, 3*nn);
  }

  // structure only
  if (!val) {
    mj_freeStack(d);
    return nnz;
  }
  mju_zero(val, nnz);

  // precompute identity-slide-Jacobian flag per participating body slot
  // (equals d->xmat == I_3 for ordered XYZ slides, and handles permuted/negated simple slides)
  mjtByte* slot_eye = mjSTACKALLOC(d, nvert, mjtByte);
  for (int s=0; s < nvert; s++) {
    slot_eye[s] = (mjtByte)mju_cdofSlideIsEye(d->cdof, vdof[s]);
  }

  // values: bending stencils and Cartesian stretch blocks, rotated into the body frames
  for (int f=0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    mjtNum scale = s1 + s2*mj_effFlexDamping(m, f);
    if (!scale) {
      continue;
    }

    // rod hinges: world 3x3 blocks rotated into the body frames
    if (flexRod_active(m, f)) {
      int va = m->flex_vertadr[f];
      mj_markStack((mjData*)d);
      const mjtNum* chain = rodChainWeights(m, (mjData*)d, f, s1, s2);
      int has_twist = chain ? 1 : mj_rodHasTwist(m, f);
      for (int h=0; h < (int)m->flex_bending[m->flex_bendingadr[f]]; h++) {
        int v[4], nr;
        mjtNum K[144];
        if (!rodHingeStiffness(m, d, f, h, s1, s2, chain, has_twist, v, &nr, K)) {
          continue;
        }
        int ndof = 3*nr;
        for (int i=0; i < nr; i++) {
          int si = vslot[va+v[i]];
          if (si < 0) continue;
          int dsi = vdof[si];
          int bi = slotbody[si];
          int eye_i = slot_eye[si];
          mjtNum* r0 = val + rowadr[dsi+0];
          mjtNum* r1 = val + rowadr[dsi+1];
          mjtNum* r2 = val + rowadr[dsi+2];
          for (int j=i; j < nr; j++) {
            int sj = vslot[va+v[j]];
            if (sj < 0) continue;
            mjtNum block[9];
            for (int r=0; r < 3; r++) {
              mju_copy3(block + 3*r, K + ndof*(3*i+r) + 3*j);
            }
            int eye = eye_i && slot_eye[sj];
            const mjtNum* Ri = d->xmat + 9*bi;
            const mjtNum* Rj = d->xmat + 9*slotbody[sj];
            const mjtNum* src = block;
            mjtNum blkd[9];
            if (!eye) {
              mjtNum tmp[9];
              mji_mulMatMat3(tmp, block, Rj);
              mji_mulMatTMat3(blkd, Ri, tmp);
              src = blkd;
            }
            int p3 = 3*flexStiffFindBlock(neigh, nadr, si, sj);
            flexAddRotBlock3x3(r0 + p3, r1 + p3, r2 + p3, src, NULL, NULL, 1, 1, /*trans=*/0);
            if (j > i) {
              int dsj = vdof[sj];
              int q3 = 3*flexStiffFindBlock(neigh, nadr, sj, si);
              flexAddRotBlock3x3(val + rowadr[dsj+0] + q3, val + rowadr[dsj+1] + q3,
                                 val + rowadr[dsj+2] + q3, src, NULL, NULL, 1, 1, /*trans=*/1);
            }
          }
        }
      }
      mj_freeStack((mjData*)d);
      continue;
    }

    int is_cage = m->flex_interp[f] < 0;
    const int* fslot = is_cage ? (nslot + m->flex_nodeadr[f]) : (vslot + m->flex_vertadr[f]);

    if (flg_bend && (is_cage || m->flex_dim[f] == 2) && m->flex_bendingadr[f] >= 0) {
      int ne = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
      int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const mjtNum* M_base = m->flex_bending + m->flex_bendingadr[f] + ne;

      mj_markStack(d);
      const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
      const int* fflap = m->flex_edgeflap + 2*m->flex_edgeadr[f];
      const int* elems = m->flex_elem + m->flex_elemdataadr[f];
      const int* eedges = m->flex_elemedge + m->flex_elemedgeadr[f];
      const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
      if (is_cage) {
        int *cel = NULL, *cee = NULL, *ceg = NULL, *cef = NULL;
        mj_flexCageTopoStack(m, d, f, &cel, &cee, &ceg, &cef);
        elems = cel;
        eedges = cee;
        fedge = ceg;
        fflap = cef;
        mjtNum* xc = mjSTACKALLOC(d, 3*m->flex_nodenum[f], mjtNum);
        mju_flexGatherState(m, d, f, xc, NULL);
        xpos = xc;
      }
      mjtNum* grads = mjSTACKALLOC(d, 12*ne, mjtNum);
      mjtByte* valid = mjSTACKALLOC(d, ne, mjtByte);
      shellBendEdgeGrads(xpos, ne, fedge, fflap, grads, valid);

      for (int t = 0; t < elemnum; t++) {
        int patch[6];
        mjtNum G[3][6][3], MG[3][6][3];
        int np = shellBendTriPatch(elems + 3*t, eedges + 3*t, fedge, fflap, grads, valid,
                                   M_base + mjSHELL_BEND_SIZE*t, patch, G, MG);
        if (!np) continue;

        // collect active patch vertices and sort by slot id for linear CSR lookup
        int act[6], aslot[6], na = 0;
        for (int i = 0; i < np; i++) {
          int si = fslot[patch[i]];
          if (si < 0) continue;
          int k = na++;
          while (k > 0 && aslot[k-1] > si) {
            aslot[k] = aslot[k-1];
            act[k] = act[k-1];
            k--;
          }
          aslot[k] = si;
          act[k] = i;
        }
        if (!na) continue;

        // single linear merge scan per active row replaces na*na binary searches
        int p3[6][6];
        for (int u = 0; u < na; u++) {
          const int* restrict nb = neigh + nadr[aslot[u]];
          int pos = 0;
          for (int v = 0; v < na; v++) {
            int sj = aslot[v];
            while (nb[pos] < sj) pos++;
            p3[u][v] = 3*pos;
          }
        }

        // exploit symmetry of G' M_T G: compute upper triangle (v >= u) and scatter transpose
        for (int u = 0; u < na; u++) {
          int i = act[u], si = aslot[u];
          int dsi = vdof[si];
          if (!rownnz[dsi]) continue;
          int bi = slotbody[si];
          int eye_i = slot_eye[si];
          mjtNum* r0 = val + rowadr[dsi+0];
          mjtNum* r1 = val + rowadr[dsi+1];
          mjtNum* r2 = val + rowadr[dsi+2];
          for (int v = u; v < na; v++) {
            int j = act[v], sj = aslot[v];
            mjtNum block[9];
            for (int r = 0; r < 3; r++) {
              mjtNum g0 = G[0][i][r], g1 = G[1][i][r], g2 = G[2][i][r];
              block[3*r + 0] = g0*MG[0][j][0] + g1*MG[1][j][0] + g2*MG[2][j][0];
              block[3*r + 1] = g0*MG[0][j][1] + g1*MG[1][j][1] + g2*MG[2][j][1];
              block[3*r + 2] = g0*MG[0][j][2] + g1*MG[1][j][2] + g2*MG[2][j][2];
            }
            const mjtNum* src = block;
            mjtNum blkd[9];
            if (!(eye_i && slot_eye[sj])) {
              mjtNum tmp[9];
              mji_mulMatMat3(tmp, block, d->xmat + 9*slotbody[sj]);
              mji_mulMatTMat3(blkd, d->xmat + 9*bi, tmp);
              src = blkd;
            }
            int puv = p3[u][v];
            flexAddRotBlock3x3(r0 + puv, r1 + puv, r2 + puv, src, NULL, NULL, 1, scale,
                               /*trans=*/0);
            if (v > u) {
              int dsj = vdof[sj], pvu = p3[v][u];
              flexAddRotBlock3x3(val + rowadr[dsj+0] + pvu, val + rowadr[dsj+1] + pvu,
                                 val + rowadr[dsj+2] + pvu, src, NULL, NULL, 1, scale, /*trans=*/1);
            }
          }
        }
      }
      mj_freeStack(d);
    }

    if (flg_stretch && mj_flexHasStiffness(m, f)) {
      int nv_f = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
      int ne_f = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
      mj_markStack(d);
      const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
      const mjtNum* diag_h = NULL;
      const mjtNum* off_h = NULL;
      if (is_cage) {
        int *cel = NULL, *cee = NULL, *ceg = NULL;
        mj_flexCageTopoStack(m, d, f, &cel, &cee, &ceg, NULL);
        fedge = ceg;
        mjtNum* rest = mjSTACKALLOC(d, ne_f, mjtNum);
        mj_flexCageEdgeLen0(m, f, ceg, ne_f, rest);
        mjtNum* xpos = mjSTACKALLOC(d, 3*nv_f, mjtNum);
        mjtNum* dh = mjSTACKALLOC(d, 6*nv_f, mjtNum);
        mjtNum* oh = mjSTACKALLOC(d, 9*ne_f, mjtNum);
        mju_flexGatherState(m, d, f, xpos, NULL);
        mj_flexCageHessian(m, d, f, xpos, cel, cee, ceg, rest, dh, oh);
        diag_h = dh;
        off_h = oh;
      } else {
        mj_flexHessian(m, d, f);
        diag_h = d->flexvert_hessian + 6*m->flex_vertadr[f];
        off_h = d->flexedge_hessian + 9*m->flex_edgeadr[f];
      }
      // transform each assembled vertex/edge block into the destination slide axes once
      for (int vi=0; vi < nv_f; vi++) {
        int si = fslot[vi];
        if (si < 0) continue;
        int dsi = vdof[si];
        if (!rownnz[dsi]) continue;
        const mjtNum* h = diag_h + 6*vi;
        int p3 = 3*flexStiffFindBlock(neigh, nadr, si, si);
        mjtNum block[9] = {h[0], h[1], h[2], h[1], h[3], h[4], h[2], h[4], h[5]};
        const mjtNum* R = d->xmat + 9*slotbody[si];
        flexAddRotBlock3x3(val + rowadr[dsi+0] + p3, val + rowadr[dsi+1] + p3,
                           val + rowadr[dsi+2] + p3, block, R, R, slot_eye[si],
                           scale, /*trans=*/0);
      }
      for (int e=0; e < ne_f; e++) {
        int v0 = fedge[2*e], v1 = fedge[2*e+1];
        int sa = fslot[v0], sb = fslot[v1];
        if (sa < 0 || sb < 0) continue;
        const mjtNum* h = off_h + 9*e;
        int eye = slot_eye[sa] && slot_eye[sb];
        const mjtNum* Ra = d->xmat + 9*slotbody[sa];
        const mjtNum* Rb = d->xmat + 9*slotbody[sb];
        int da = vdof[sa];
        if (rownnz[da]) {
          int p3 = 3*flexStiffFindBlock(neigh, nadr, sa, sb);
          flexAddRotBlock3x3(val + rowadr[da+0] + p3, val + rowadr[da+1] + p3,
                             val + rowadr[da+2] + p3, h, Ra, Rb, eye, scale, /*trans=*/0);
        }
        int db = vdof[sb];
        if (rownnz[db]) {
          int p3 = 3*flexStiffFindBlock(neigh, nadr, sb, sa);
          flexAddRotBlock3x3(val + rowadr[db+0] + p3, val + rowadr[db+1] + p3,
                             val + rowadr[db+2] + p3, h, Rb, Ra, eye, scale, /*trans=*/1);
        }
      }
      mj_freeStack(d);
    }
  }

  // values: interp (corotated K_rot 3x3 node blocks per element). The interp operator's sign
  // convention is opposite to bend/stretch -- FlexBmulAdd calls it with negated scales -- so
  // the negation is folded in here and one CSR replaces all three operators uniformly.
  if (Krot) {
    for (int f=0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      mjtNum iscale = -(s1 + s2*mj_effFlexDamping(m, f));
      if (!iscale) {
        continue;
      }
      FLEXINTERP_WALK(f, {
        const mjtNum* kb = Krot + m->flex_stiffnessadr[f] + (size_t)fe*3*npe*3*npe;
        flexScatterInterpElemSimple(d, val, rowadr, nadr, neigh, vdof, slot_eye,
                                    nslot, kb, iscale, npe, gindices,
                                    m->flex_nodeadr[f]);
      })
    }
  }

  mj_freeStack(d);
  return nnz;
}


// assemble simple-flex implicit stiffness into dof-level CSR (see engine_derivative.h)
int mjd_flexStiff_assemble(const mjModel* m, mjData* d, int* rownnz, int* rowadr,
                           int* colind, mjtNum* val, mjtNum s1, mjtNum s2,
                           int flg_bend, int flg_stretch, const mjtNum* Krot) {
  return flexStiffAssembleSimple(m, d, rownnz, rowadr, colind, val, s1, s2,
                                 flg_bend, flg_stretch, Krot, NULL, NULL, /*sleep_filter=*/0);
}


// scatter J_i^T * B * J_j (Li x Lj) into sorted CSR rows (rownnz, rowadr, colind, val)
static void flexScatterBlockGen(const int* rownnz, const int* rowadr, const int* colind,
                                mjtNum* val, const int* dof_bodyid, const int* Ci, int Li,
                                const mjtNum* Ji, const int* Cj, int Lj, const mjtNum* Jj,
                                const mjtNum B[9], mjtNum* tmp_bj, int* cpos) {
  if (Li <= 0 || Lj <= 0) {
    return;
  }
  const mjtNum *jj0 = Jj, *jj1 = Jj + Lj, *jj2 = Jj + 2*Lj;
  for (int r = 0; r < 3; r++) {
    mjtNum b0 = B[3*r+0], b1 = B[3*r+1], b2 = B[3*r+2];
    mjtNum* tr = tmp_bj + r*Lj;
    for (int b = 0; b < Lj; b++) {
      tr[b] = b0*jj0[b] + b1*jj1[b] + b2*jj2[b];
    }
  }
  const mjtNum *ji0 = Ji, *ji1 = Ji + Li, *ji2 = Ji + 2*Li;
  const mjtNum *t0 = tmp_bj, *t1 = tmp_bj + Lj, *t2 = tmp_bj + 2*Lj;
  int last_body = -1;
  for (int a = 0; a < Li; a++) {
    int row = Ci[a];
    int rn = rownnz[row];
    if (!rn) {
      continue;
    }
    const int* rc = colind + rowadr[row];
    mjtNum* rv = val + rowadr[row];
    mjtNum g0 = ji0[a], g1 = ji1[a], g2 = ji2[a];

    // contiguous row fast path: O(1) column offset without binary search
    if (rc[rn-1] - rc[0] == rn - 1) {
      int c0 = rc[0];
      for (int b=0; b < Lj; b++) {
        int off = Cj[b] - c0;
        if ((unsigned)off < (unsigned)rn) {
          rv[off] += g0*t0[b] + g1*t1[b] + g2*t2[b];
        }
      }
      continue;
    }

    // sibling DOFs of the same body share the exact same column pattern: cache cpos across them
    int body = dof_bodyid[row];
    if (body != last_body) {
      last_body = body;
      int pos = 0;
      for (int b=0; b < Lj; b++) {
        int col = Cj[b], hi = rn;
        while (pos < hi) {
          int mid = (pos + hi) >> 1;
          if (rc[mid] < col) {
            pos = mid + 1;
          } else {
            hi = mid;
          }
        }
        cpos[b] = (pos < rn && rc[pos] == col) ? pos : -1;
      }
    }
    for (int b=0; b < Lj; b++) {
      int pos = cpos[b];
      if (pos >= 0) {
        rv[pos] += g0*t0[b] + g1*t1[b] + g2*t2[b];
      }
    }
  }
}


// scatter one interpolated element's stiffness block (npe nodes) into CSR without binary searches:
//   rownnz, rowadr, colind, val: target dof-level CSR matrix
//   dof_bodyid: m->dof_bodyid (sibling DOFs of a body share identical CSR column patterns)
//   kb, iscale: unscaled element K_rot (3*npe x 3*npe) and negated scale -(s1 + s2*damping)
//   npe, gindices, na: element node count, flex-local node indices, and m->flex_nodeadr[f]
//   nslot: global flex node -> active body slot (-1 if fixed)
//   njadr: flex-local node -> offset into njac in chain-dof units (-1 if inactive)
//   badr, bchain: per-body-slot CSR ranges and ancestor dof chains
//   njac: precomputed 3 x L sparse point Jacobians for active nodes of this flex
//   tmp_all: scratch buffer holding (iscale * K_ij) * J_j (3 x Lj) across active column nodes j
//   colpos: nv-length scratch map col -> index within current CSR row (refreshed per body)
static void flexScatterInterpElemGen(const int* rownnz, const int* rowadr, const int* colind,
                                     mjtNum* val, const int* dof_bodyid, const mjtNum* kb,
                                     mjtNum iscale, int npe, const int* gindices, int na,
                                     const int* nslot, const int* njadr, const int* badr,
                                     const int* bchain, const mjtNum* njac, mjtNum* tmp_all,
                                     int* colpos) {
  int dim_e = 3*npe;

  // compact active (unfixed) element nodes and partition tmp_all scratch slices
  int act_idx[FLEX_MAX_NPE], act_L[FLEX_MAX_NPE], act_off[FLEX_MAX_NPE];
  const int* act_C[FLEX_MAX_NPE];
  const mjtNum* act_J[FLEX_MAX_NPE];
  int nact = 0, off = 0;
  for (int i=0; i < npe; i++) {
    int ln = gindices[i], s = nslot[na+ln];
    if (s < 0 || njadr[ln] < 0) continue;
    int L = badr[s+1] - badr[s];
    if (L <= 0) continue;
    act_idx[nact] = i;
    act_L[nact] = L;
    act_C[nact] = bchain + badr[s];
    act_J[nact] = njac + 3*njadr[ln];
    act_off[nact] = off;
    off += 3*L;
    nact++;
  }

  for (int u=0; u < nact; u++) {
    int i = act_idx[u], Li = act_L[u];
    const int* Ci = act_C[u];
    const mjtNum* Ji = act_J[u];

    // compute tmp_v = (iscale * K_ij) * J_j (3 x Lj) for every active column node j
    for (int v=0; v < nact; v++) {
      int j = act_idx[v], Lj = act_L[v];
      const mjtNum* Jj = act_J[v];
      const mjtNum *jj0 = Jj, *jj1 = Jj + Lj, *jj2 = Jj + 2*Lj;
      mjtNum* tb = tmp_all + act_off[v];
      for (int r=0; r < 3; r++) {
        const mjtNum* kr = kb + (3*i+r)*dim_e + 3*j;
        mjtNum b0 = iscale*kr[0], b1 = iscale*kr[1], b2 = iscale*kr[2];
        mjtNum* tr = tb + r*Lj;
        for (int b=0; b < Lj; b++) {
          tr[b] = b0*jj0[b] + b1*jj1[b] + b2*jj2[b];
        }
      }
    }

    // scatter J_i^T * tmp_v into each CSR row of i's kinematic chain:
    // FLEXINTERP_WALK inserted every active (si, sj) pair of this element into neigh during CSR
    // construction, so every Cj[b] is guaranteed to appear in rc[0..rn-1]; thus Cj[b]-c0 is in
    // [0, rn) on contiguous rows, and colpos[Cj[b]] is always overwritten for the current body's
    // rc before being read (stale entries from earlier rows are never indexed, so no reset needed)
    const mjtNum *ji0 = Ji, *ji1 = Ji + Li, *ji2 = Ji + 2*Li;
    int last_body = -1;
    for (int a=0; a < Li; a++) {
      int row = Ci[a], rn = rownnz[row];
      if (!rn) continue;
      const int* rc = colind + rowadr[row];
      mjtNum* rv = val + rowadr[row];
      mjtNum g0 = ji0[a], g1 = ji1[a], g2 = ji2[a];
      if (rc[rn-1] - rc[0] == rn - 1) {
        int c0 = rc[0];
        for (int v=0; v < nact; v++) {
          int Lj = act_L[v];
          const int* Cj = act_C[v];
          const mjtNum* tb = tmp_all + act_off[v];
          const mjtNum *t0 = tb, *t1 = tb + Lj, *t2 = tb + 2*Lj;
          for (int b=0; b < Lj; b++) {
            rv[Cj[b]-c0] += g0*t0[b] + g1*t1[b] + g2*t2[b];
          }
        }
      } else {
        int body = dof_bodyid[row];
        if (body != last_body) {
          last_body = body;
          for (int p=0; p < rn; p++) {
            colpos[rc[p]] = p;
          }
        }
        for (int v=0; v < nact; v++) {
          int Lj = act_L[v];
          const int* Cj = act_C[v];
          const mjtNum* tb = tmp_all + act_off[v];
          const mjtNum *t0 = tb, *t1 = tb + Lj, *t2 = tb + 2*Lj;
          for (int b=0; b < Lj; b++) {
            rv[colpos[Cj[b]]] += g0*t0[b] + g1*t1[b] + g2*t2[b];
          }
        }
      }
    }
  }
}


// accumulate general articulated flex stiffness values into prebuilt CSR (rownnz, rowadr, colind)
static void flexStiff_valuesGeneral(const mjModel* m, mjData* d, const int* rownnz,
                                    const int* rowadr, const int* colind, mjtNum* val,
                                    mjtNum s1, mjtNum s2, int flg_bend, int flg_stretch,
                                    const mjtNum* Krot, const mjtByte* active,
                                    const mjtByte* interp_proc, const int* vslot,
                                    const int* nslot, const int* nadr, const int* badr,
                                    const int* bchain, int max_chain) {
  mj_markStack(d);
  mjtNum* tmp_bj = mjSTACKALLOC(d, 3*max_chain, mjtNum);
  int* cpos = mjSTACKALLOC(d, max_chain, int);
  const int* dof_bodyid = m->dof_bodyid;

  // precompute sparse point Jacobians per active standard flex vertex
  int* vjadr = NULL;
  mjtNum* vjac = NULL;
  if (vslot) {
    vjadr = mjSTACKALLOC(d, m->nflexvert > 0 ? m->nflexvert : 1, int);
    mju_fillInt(vjadr, -1, m->nflexvert);
    int total_vchain = 0;
    for (int f=0; f < m->nflex; f++) {
      if (!active[f] || m->flex_interp[f] < 0 || !(s1 + s2*mj_effFlexDamping(m, f))) {
        continue;
      }
      int va = m->flex_vertadr[f];
      for (int lv=0; lv < m->flex_vertnum[f]; lv++) {
        int gv = va + lv, si = vslot[gv];
        if (si >= 0) {
          vjadr[gv] = total_vchain;
          total_vchain += badr[si+1] - badr[si];
        }
      }
    }
    vjac = mjSTACKALLOC(d, total_vchain > 0 ? 3*total_vchain : 1, mjtNum);
    for (int gv=0; gv < m->nflexvert; gv++) {
      if (vjadr[gv] < 0) {
        continue;
      }
      int si = vslot[gv], Li = badr[si+1] - badr[si];
      mj_jacSparse(m, d, vjac + 3*vjadr[gv], NULL, d->flexvert_xpos + 3*gv,
                   m->flex_vertbodyid[gv], Li, bchain + badr[si], 0);
    }
  }

  // accumulate standard flexes (and shrink-wrapped shell cages): 1D rods, 2D bending, 2D/3D stretch
  for (int f=0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    mjtNum scale = s1 + s2*mj_effFlexDamping(m, f);
    if (!scale) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    if (is_cage ? !nslot : !vslot) {
      continue;
    }
    int va = is_cage ? m->flex_nodeadr[f] : m->flex_vertadr[f];

    if (flexRod_active(m, f)) {
      mj_markStack(d);
      const mjtNum* chain = rodChainWeights(m, d, f, s1, s2);
      int has_twist = chain ? 1 : mj_rodHasTwist(m, f);
      for (int h = 0; h < (int)m->flex_bending[m->flex_bendingadr[f]]; h++) {
        int v[4], nr;
        mjtNum K[144];
        if (!rodHingeStiffness(m, d, f, h, s1, s2, chain, has_twist, v, &nr, K)) {
          continue;
        }
        int ndof = 3*nr;
        for (int i = 0; i < nr; i++) {
          int gvi = va + v[i], si = vslot[gvi];
          if (si < 0 || vjadr[gvi] < 0) continue;
          int Li = badr[si+1] - badr[si];
          const int* Ci = bchain + badr[si];
          const mjtNum* Ji = vjac + 3*vjadr[gvi];
          for (int j = 0; j < nr; j++) {
            int gvj = va + v[j], sj = vslot[gvj];
            if (sj < 0 || vjadr[gvj] < 0) continue;
            int Lj = badr[sj+1] - badr[sj];
            const int* Cj = bchain + badr[sj];
            const mjtNum* Jj = vjac + 3*vjadr[gvj];
            mjtNum block[9];
            for (int r = 0; r < 3; r++) {
              mju_copy3(block + 3*r, K + ndof*(3*i + r) + 3*j);
            }
            flexScatterBlockGen(rownnz, rowadr, colind, val, dof_bodyid, Ci, Li, Ji, Cj, Lj, Jj,
                                block, tmp_bj, cpos);
          }
        }
      }
      mj_freeStack(d);
      continue;
    }

    mj_markStack(d);
    const int* fslot = is_cage ? (nslot + va) : (vslot + va);
    const int* fjadr = is_cage ? NULL : (vjadr + va);
    const mjtNum* fjac = is_cage ? NULL : vjac;
    mjtNum* xpos_cage = NULL;
    int *cage_el = NULL, *cage_ee = NULL, *cage_eg = NULL, *cage_ef = NULL;
    if (is_cage) {
      int nodenum = m->flex_nodenum[f];
      int need_bend = flg_bend && m->flex_bendingadr[f] >= 0;
      int need_stretch = flg_stretch && mj_flexHasStiffness(m, f);
      if (need_bend || need_stretch) {
        mj_flexCageTopoStack(m, d, f, &cage_el, &cage_ee, &cage_eg, need_bend ? &cage_ef : NULL);
      }
      xpos_cage = mjSTACKALLOC(d, nodenum > 0 ? 3*nodenum : 1, mjtNum);
      mju_flexGatherState(m, d, f, xpos_cage, NULL);
      int* njadr_c = mjSTACKALLOC(d, nodenum > 0 ? nodenum : 1, int);
      int total_nchain = 0;
      for (int ln = 0; ln < nodenum; ln++) {
        int si = fslot[ln];
        if (si >= 0 && nadr[si] < nadr[si+1]) {
          njadr_c[ln] = total_nchain;
          total_nchain += badr[si+1] - badr[si];
        } else {
          njadr_c[ln] = -1;
        }
      }
      mjtNum* njac_c = mjSTACKALLOC(d, total_nchain > 0 ? 3*total_nchain : 1, mjtNum);
      for (int ln = 0; ln < nodenum; ln++) {
        if (njadr_c[ln] < 0) continue;
        int si = fslot[ln], Li = badr[si+1] - badr[si];
        mj_jacSparse(m, d, njac_c + 3*njadr_c[ln], NULL, xpos_cage + 3*ln,
                     m->flex_nodebodyid[va+ln], Li, bchain + badr[si], 0);
      }
      fjadr = njadr_c;
      fjac = njac_c;
    }

    if (flg_bend && (is_cage || m->flex_dim[f] == 2) && m->flex_bendingadr[f] >= 0) {
      int ne = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
      int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const mjtNum* M_base = m->flex_bending + m->flex_bendingadr[f] + ne;
      const int* fedge = is_cage ? cage_eg : (m->flex_edge + 2*m->flex_edgeadr[f]);
      const int* fflap = is_cage ? cage_ef : (m->flex_edgeflap + 2*m->flex_edgeadr[f]);
      const int* elems = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      const int* eedges = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const mjtNum* xpos = is_cage ? xpos_cage : (d->flexvert_xpos + 3*va);

      mj_markStack(d);
      mjtNum* grads = mjSTACKALLOC(d, 12*ne, mjtNum);
      mjtByte* valid = mjSTACKALLOC(d, ne, mjtByte);
      shellBendEdgeGrads(xpos, ne, fedge, fflap, grads, valid);

      for (int t = 0; t < elemnum; t++) {
        int patch[6];
        mjtNum G[3][6][3], MG[3][6][3];
        int np = shellBendTriPatch(elems + 3*t, eedges + 3*t, fedge, fflap, grads, valid,
                                   M_base + mjSHELL_BEND_SIZE*t, patch, G, MG);
        if (!np) continue;
        for (int i = 0; i < np; i++) {
          int si = fslot[patch[i]];
          if (si < 0 || fjadr[patch[i]] < 0) continue;
          int Li = badr[si+1] - badr[si];
          const int* Ci = bchain + badr[si];
          const mjtNum* Ji = fjac + 3*fjadr[patch[i]];
          for (int j = 0; j < np; j++) {
            int sj = fslot[patch[j]];
            if (sj < 0 || fjadr[patch[j]] < 0) continue;
            mjtNum block[9];
            for (int r = 0; r < 3; r++) {
              for (int c = 0; c < 3; c++) {
                block[3*r+c] = scale * (G[0][i][r]*MG[0][j][c] +
                                          G[1][i][r]*MG[1][j][c] +
                                          G[2][i][r]*MG[2][j][c]);
              }
            }
            int Lj = badr[sj+1] - badr[sj];
            const int* Cj = bchain + badr[sj];
            const mjtNum* Jj = fjac + 3*fjadr[patch[j]];
            flexScatterBlockGen(rownnz, rowadr, colind, val, dof_bodyid, Ci, Li, Ji, Cj, Lj, Jj,
                                block, tmp_bj, cpos);
          }
        }
      }
      mj_freeStack(d);
    }

    if (flg_stretch && (is_cage || m->flex_dim[f] >= 2) && mj_flexHasStiffness(m, f)) {
      int nv_f = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
      int ne_f = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
      const int* eb = is_cage ? cage_eg : (m->flex_edge + 2*m->flex_edgeadr[f]);
      const mjtNum* diag_h = NULL;
      const mjtNum* off_h = NULL;
      if (is_cage) {
        mjtNum* rest = mjSTACKALLOC(d, ne_f, mjtNum);
        mj_flexCageEdgeLen0(m, f, cage_eg, ne_f, rest);
        mjtNum* dh = mjSTACKALLOC(d, 6*nv_f, mjtNum);
        mjtNum* oh = mjSTACKALLOC(d, 9*ne_f, mjtNum);
        mj_flexCageHessian(m, d, f, xpos_cage, cage_el, cage_ee, cage_eg, rest, dh, oh);
        diag_h = dh;
        off_h = oh;
      } else {
        mj_flexHessian(m, d, f);
        diag_h = d->flexvert_hessian + 6*m->flex_vertadr[f];
        off_h = d->flexedge_hessian + 9*m->flex_edgeadr[f];
      }
      int count = nv_f + 2*ne_f;
      for (int b = 0; b < count; b++) {
        int vi, vj;
        mjtNum block[9];
        if (b < nv_f) {
          vi = vj = b;
          const mjtNum* h = diag_h + 6*b;
          block[0] = scale*h[0];
          block[1] = block[3] = scale*h[1];
          block[2] = block[6] = scale*h[2];
          block[4] = scale*h[3];
          block[5] = block[7] = scale*h[4];
          block[8] = scale*h[5];
        } else {
          int id = b - nv_f, e = id/2, transpose = id%2;
          vi = eb[2*e + transpose];
          vj = eb[2*e + 1 - transpose];
          const mjtNum* h = off_h + 9*e;
          for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
              block[3*r+c] = scale*(transpose ? h[3*c+r] : h[3*r+c]);
            }
          }
        }
        int si = fslot[vi], sj = fslot[vj];
        if (si < 0 || sj < 0 || fjadr[vi] < 0 || fjadr[vj] < 0) {
          continue;
        }
        if (nadr[si] == nadr[si+1] || nadr[sj] == nadr[sj+1]) {
          continue;
        }
        int Li = badr[si+1] - badr[si], Lj = badr[sj+1] - badr[sj];
        flexScatterBlockGen(rownnz, rowadr, colind, val, dof_bodyid,
                            bchain + badr[si], Li, fjac + 3*fjadr[vi],
                            bchain + badr[sj], Lj, fjac + 3*fjadr[vj],
                            block, tmp_bj, cpos);
      }
    }
    mj_freeStack(d);
  }

  // accumulate interpolated flexes (negated sign convention matches mjd_flexStiff_assemble)
  if (Krot) {
    int* colpos = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, int);
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      mjtNum iscale = -(s1 + s2*mj_effFlexDamping(m, f));
      if (!iscale) {
        continue;
      }
      mj_markStack(d);
      int nodenum = m->flex_nodenum[f], na = m->flex_nodeadr[f];
      mjtNum* xpos_node = mjSTACKALLOC(d, nodenum > 0 ? 3*nodenum : 1, mjtNum);
      mju_flexGatherState(m, d, f, xpos_node, NULL);
      int* njadr = mjSTACKALLOC(d, nodenum > 0 ? nodenum : 1, int);
      int total_nchain = 0;
      for (int ln = 0; ln < nodenum; ln++) {
        int si = nslot[na+ln];
        if (si >= 0 && nadr[si] < nadr[si+1]) {
          njadr[ln] = total_nchain;
          total_nchain += badr[si+1] - badr[si];
        } else {
          njadr[ln] = -1;
        }
      }
      mjtNum* njac = mjSTACKALLOC(d, total_nchain > 0 ? 3*total_nchain : 1, mjtNum);
      for (int ln = 0; ln < nodenum; ln++) {
        if (njadr[ln] < 0) {
          continue;
        }
        int si = nslot[na+ln], Li = badr[si+1] - badr[si];
        mj_jacSparse(m, d, njac + 3*njadr[ln], NULL, xpos_node + 3*ln,
                     m->flex_nodebodyid[na+ln], Li, bchain + badr[si], 0);
      }

      int ord = m->flex_interp[f];
      int max_npe = (ord+1)*(ord+1)*(ord+1);
      mjtNum* tmp_all = mjSTACKALLOC(d, 3*max_npe*max_chain, mjtNum);

      FLEXINTERP_WALK(f, {
        int dim_e = 3*npe;
        const mjtNum* kb = Krot + m->flex_stiffnessadr[f] + (size_t)fe*dim_e*dim_e;
        flexScatterInterpElemGen(rownnz, rowadr, colind, val, dof_bodyid, kb, iscale, npe,
                                 gindices, na, nslot, njadr, badr, bchain, njac, tmp_all, colpos);
      })

      mj_freeStack(d);
    }
  }

  mj_freeStack(d);
}


// sort n ints in place, ascending (shell sort: short lists, no allocation)
static void flexSortInts(int* a, int n) {
  for (int gap = n >> 1; gap > 0; gap >>= 1) {
    for (int i = gap; i < n; i++) {
      int key = a[i], j = i;
      while (j >= gap && a[j-gap] > key) {
        a[j] = a[j-gap];
        j -= gap;
      }
      a[j] = key;
    }
  }
}


// number of dofs in the kinematic chain of body b (b and its ancestors), as mj_bodyChain
static int flexChainLength(const mjModel* m, int b) {
  int len = 0;
  for (int j=m->body_dofadr[b]+m->body_dofnum[b]-1; j >= 0; j=m->dof_parentid[j]) {
    len++;
  }
  return len;
}


// general articulated flex stiffness assembly: pulls back world 3x3 blocks via sparse point
// Jacobians J_u^T * B_uw * J_w for arbitrary kinematic chains (standard and interpolated flexes).
// With colind == NULL and colind_out != NULL, the CSR arrays are allocated from the arena once
// the pattern is known and filled in the same pass (*colind_out, *val_out), so the pattern is
// built once instead of once for the counts and again for the fill.
static int flexStiffAssembleGeneral(const mjModel* m, mjData* d, int* rownnz, int* rowadr,
                                    int* colind, mjtNum* val, mjtNum s1, mjtNum s2,
                                    int flg_bend, int flg_stretch, const mjtNum* Krot,
                                    int** colind_out, mjtNum** val_out, int sleep_filter) {
  int nv = m->nv;
  mj_markStack(d);

  // cache active flex flags once
  mjtByte* active = mjSTACKALLOC(d, m->nflex > 0 ? m->nflex : 1, mjtByte);
  mjtByte* interp_proc = Krot ? mjSTACKALLOC(d, m->nflex > 0 ? m->nflex : 1, mjtByte) : NULL;
  int any_std, any_cage;

  // no active flexes: return empty CSR without scanning bodies
  if (!flexStiffMarkActive(m, d, active, interp_proc, &any_std, &any_cage,
                           flg_bend, flg_stretch, /*flg_general=*/1, sleep_filter)) {
    flexStiffZeroEmpty(nv, rownnz, rowadr, colind, colind_out, val_out);
    mj_freeStack(d);
    return 0;
  }

  // collect participating welded bodies with at least 1 dof
  int* bodyslot = mjSTACKALLOC(d, m->nbody, int);
  for (int b = 0; b < m->nbody; b++) {
    bodyslot[b] = -1;
  }
  for (int f = 0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    if (m->flex_interp[f] < 0) {
      const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
      for (int ln = 0; ln < m->flex_nodenum[f]; ln++) {
        int raw_b = bodyid[ln];
        if (raw_b >= 0) {
          int b = m->body_weldid[raw_b];
          if (m->body_dofnum[b] > 0) {
            bodyslot[b] = 1;
          }
        }
      }
      continue;
    }
    for (int lv = 0; lv < m->flex_vertnum[f]; lv++) {
      int raw_b = m->flex_vertbodyid[m->flex_vertadr[f] + lv];
      if (raw_b >= 0) {
        int b = m->body_weldid[raw_b];
        if (m->body_dofnum[b] > 0) {
          bodyslot[b] = 1;
        }
      }
    }
  }
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      const int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
      for (int ln = 0; ln < m->flex_nodenum[f]; ln++) {
        int raw_b = bodyid[ln];
        if (raw_b >= 0) {
          int b = m->body_weldid[raw_b];
          if (m->body_dofnum[b] > 0) {
            bodyslot[b] = 1;
          }
        }
      }
    }
  }

  int nbod = 0;
  for (int b = 0; b < m->nbody; b++) {
    if (bodyslot[b] > 0) {
      bodyslot[b] = nbod++;
    }
  }
  if (!nbod) {
    mju_zeroInt(rownnz, nv);
    if (rowadr) {
      mju_zeroInt(rowadr, nv);
    }
    if (!colind && colind_out) {
      *colind_out = NULL;
      *val_out = NULL;
    }
    mj_freeStack(d);
    return 0;
  }

  int* slotbody = mjSTACKALLOC(d, nbod, int);
  for (int b = 0; b < m->nbody; b++) {
    if (bodyslot[b] >= 0) {
      slotbody[bodyslot[b]] = b;
    }
  }

  int* vslot = NULL;
  if (any_std) {
    vslot = mjSTACKALLOC(d, m->nflexvert > 0 ? m->nflexvert : 1, int);
    for (int i=0; i < m->nflexvert; i++) {
      int raw_b = m->flex_vertbodyid[i];
      vslot[i] = (raw_b >= 0) ? bodyslot[m->body_weldid[raw_b]] : -1;
    }
  }

  int* nslot = NULL;
  if (Krot || any_cage) {
    nslot = mjSTACKALLOC(d, m->nflexnode > 0 ? (int)m->nflexnode : 1, int);
    for (int i = 0; i < m->nflexnode; i++) {
      int raw_b = m->flex_nodebodyid[i];
      nslot[i] = (raw_b >= 0) ? bodyslot[m->body_weldid[raw_b]] : -1;
    }
  }

  // count stencil incidence per body slot (with duplicates)
  int* ncand = mjSTACKALLOC(d, nbod, int);
  mju_zeroInt(ncand, nbod);
  for (int f = 0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    int dim = is_cage ? 2 : m->flex_dim[f], nvrt = dim + 1;
    const int* fslot = is_cage ? (nslot + m->flex_nodeadr[f]) : (vslot + m->flex_vertadr[f]);
    if (flexRod_active(m, f)) {
      const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
      for (int h = 0; h < (int)b[0]; h++) {
        const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
        int nr = mj_rodHingeVert(hinge);
        for (int i = 0; i < nr; i++) {
          int si = fslot[(int)hinge[i]];
          if (si >= 0) ncand[si] += nr;
        }
      }
      continue;
    }
    int *cage_el = NULL, *cage_ee = NULL, *cage_ef = NULL;
    int need_bend = flg_bend && (is_cage || dim == 2) && m->flex_bendingadr[f] >= 0;
    int need_stretch = flg_stretch && (is_cage || dim >= 2) && mj_flexHasStiffness(m, f);
    if (is_cage && (need_bend || need_stretch)) {
      mj_markStack(d);
      mj_flexCageTopoStack(m, d, f, &cage_el,
                           need_bend ? &cage_ee : NULL,
                           NULL,
                           need_bend ? &cage_ef : NULL);
    }
    if (need_bend) {
      int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elems = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      const int* eedges = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const int* fflap = is_cage ? cage_ef : (m->flex_edgeflap + 2*m->flex_edgeadr[f]);
      for (int t = 0; t < nt; t++) {
        int patch[6];
        int np = mj_shellBendPatch(elems + 3*t, eedges + 3*t, fflap, patch);
        for (int i = 0; i < np; i++) {
          int si = fslot[patch[i]];
          if (si >= 0) ncand[si] += np;
        }
      }
    }
    if (need_stretch) {
      int nelem = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elem = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      for (int t = 0; t < nelem; t++) {
        for (int i = 0; i < nvrt; i++) {
          int si = fslot[elem[(dim+1)*t + i]];
          if (si >= 0) ncand[si] += nvrt;
        }
      }
    }
    if (is_cage && (need_bend || need_stretch)) {
      mj_freeStack(d);
    }
  }
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      FLEXINTERP_WALK(f, {
        for (int i = 0; i < npe; i++) {
          int si = nslot[m->flex_nodeadr[f] + gindices[i]];
          if (si >= 0) ncand[si] += npe;
        }
      })
    }
  }

  // gather candidate neighbor body slots
  int* cadr = mjSTACKALLOC(d, nbod + 1, int);
  cadr[0] = 0;
  for (int s = 0; s < nbod; s++) {
    cadr[s+1] = cadr[s] + ncand[s];
  }
  int* cand = mjSTACKALLOC(d, cadr[nbod] > 0 ? cadr[nbod] : 1, int);
  mju_zeroInt(ncand, nbod);
  for (int f = 0; f < m->nflex; f++) {
    if (!active[f]) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    int dim = is_cage ? 2 : m->flex_dim[f], nvrt = dim + 1;
    const int* fslot = is_cage ? (nslot + m->flex_nodeadr[f]) : (vslot + m->flex_vertadr[f]);
    if (flexRod_active(m, f)) {
      const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
      for (int h = 0; h < (int)b[0]; h++) {
        const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
        int nr = mj_rodHingeVert(hinge);
        for (int i = 0; i < nr; i++) {
          int si = fslot[(int)hinge[i]];
          if (si < 0) continue;
          for (int j = 0; j < nr; j++) {
            int sj = fslot[(int)hinge[j]];
            if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
          }
        }
      }
      continue;
    }
    int *cage_el = NULL, *cage_ee = NULL, *cage_ef = NULL;
    int need_bend = flg_bend && (is_cage || dim == 2) && m->flex_bendingadr[f] >= 0;
    int need_stretch = flg_stretch && (is_cage || dim >= 2) && mj_flexHasStiffness(m, f);
    if (is_cage && (need_bend || need_stretch)) {
      mj_markStack(d);
      mj_flexCageTopoStack(m, d, f, &cage_el,
                           need_bend ? &cage_ee : NULL,
                           NULL,
                           need_bend ? &cage_ef : NULL);
    }
    if (need_bend) {
      int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elems = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      const int* eedges = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const int* fflap = is_cage ? cage_ef : (m->flex_edgeflap + 2*m->flex_edgeadr[f]);
      for (int t = 0; t < nt; t++) {
        int patch[6], ps[6], na = 0;
        int np = mj_shellBendPatch(elems + 3*t, eedges + 3*t, fflap, patch);
        for (int i = 0; i < np; i++) {
          int s = fslot[patch[i]];
          if (s >= 0) ps[na++] = s;
        }
        for (int i = 0; i < na; i++) {
          int si = ps[i];
          int* dst = cand + cadr[si] + ncand[si];
          for (int j = 0; j < na; j++) {
            dst[j] = ps[j];
          }
          ncand[si] += na;
        }
      }
    }
    if (need_stretch) {
      int nelem = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* elem = is_cage ? cage_el : (m->flex_elem + m->flex_elemdataadr[f]);
      for (int t = 0; t < nelem; t++) {
        const int* vert = elem + (dim+1)*t;
        for (int i = 0; i < nvrt; i++) {
          int si = fslot[vert[i]];
          if (si < 0) continue;
          for (int j = 0; j < nvrt; j++) {
            int sj = fslot[vert[j]];
            if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
          }
        }
      }
    }
    if (is_cage && (need_bend || need_stretch)) {
      mj_freeStack(d);
    }
  }
  if (Krot) {
    for (int f = 0; f < m->nflex; f++) {
      if (!interp_proc[f]) {
        continue;
      }
      FLEXINTERP_WALK(f, {
        for (int i = 0; i < npe; i++) {
          int si = nslot[m->flex_nodeadr[f] + gindices[i]];
          if (si < 0) continue;
          for (int j = 0; j < npe; j++) {
            int sj = nslot[m->flex_nodeadr[f] + gindices[j]];
            if (sj >= 0) cand[cadr[si] + ncand[si]++] = sj;
          }
        }
      })
    }
  }

  // O(n) deduplication via smark, then sort unique neighbor body slots per slot
  int* nadr = mjSTACKALLOC(d, nbod + 1, int);
  int* neigh = mjSTACKALLOC(d, cadr[nbod] > 0 ? cadr[nbod] : 1, int);
  int* smark = mjSTACKALLOC(d, nbod, int);
  mju_fillInt(smark, -1, nbod);
  nadr[0] = 0;
  for (int s=0; s < nbod; s++) {
    const int* c = cand + cadr[s];
    int n = ncand[s];
    int* nb_row = neigh + nadr[s];
    int nn = 0;
    for (int i=0; i < n; i++) {
      int v = c[i];
      if (smark[v] != s) {
        smark[v] = s;
        nb_row[nn++] = v;
      }
    }
    flexSortInts(nb_row, nn);
    nadr[s+1] = nadr[s] + nn;
  }

  // ancestor dof chain per body slot, plus transpose map from dof r -> slots containing r
  int* badr = mjSTACKALLOC(d, nbod + 1, int);
  badr[0] = 0;
  int max_chain = 1;
  for (int s = 0; s < nbod; s++) {
    int len = flexChainLength(m, slotbody[s]);
    badr[s+1] = badr[s] + len;
    if (len > max_chain) {
      max_chain = len;
    }
  }
  int* bchain = mjSTACKALLOC(d, badr[nbod] > 0 ? badr[nbod] : 1, int);
  int* rbadr = mjSTACKALLOC(d, nv + 1, int);
  mju_zeroInt(rbadr, nv + 1);
  for (int s = 0; s < nbod; s++) {
    mj_bodyChain(m, slotbody[s], bchain + badr[s]);
    if (nadr[s] == nadr[s+1]) {
      continue;
    }
    for (int k = badr[s]; k < badr[s+1]; k++) {
      rbadr[bchain[k] + 1]++;
    }
  }
  for (int r = 0; r < nv; r++) {
    rbadr[r+1] += rbadr[r];
  }
  int* rbcur = mjSTACKALLOC(d, nv > 0 ? nv : 1, int);
  for (int r = 0; r < nv; r++) {
    rbcur[r] = rbadr[r];
  }
  int* rbody = mjSTACKALLOC(d, rbadr[nv] > 0 ? rbadr[nv] : 1, int);
  for (int s = 0; s < nbod; s++) {
    if (nadr[s] == nadr[s+1]) {
      continue;
    }
    for (int k = badr[s]; k < badr[s+1]; k++) {
      rbody[rbcur[bchain[k]]++] = s;
    }
  }

  // count unique columns per dof row (dofs of the same body share the exact same pattern)
  int* cmark = mjSTACKALLOC(d, nv > 0 ? nv : 1, int);
  mju_fillInt(smark, -1, nbod);
  mju_fillInt(cmark, -1, nv);

  int nnz = 0;
  for (int r=0; r < nv; r++) {
    if (r > 0 && m->dof_bodyid[r] == m->dof_bodyid[r-1]) {
      rownnz[r] = rownnz[r-1];
      nnz += rownnz[r];
      continue;
    }
    int cnt = 0;
    for (int p = rbadr[r]; p < rbadr[r+1]; p++) {
      int si = rbody[p];
      for (int q = nadr[si]; q < nadr[si+1]; q++) {
        int sj = neigh[q];
        if (smark[sj] == r) continue;
        smark[sj] = r;
        for (int k = badr[sj]; k < badr[sj+1]; k++) {
          int col = bchain[k];
          if (cmark[col] == r) continue;
          cmark[col] = r;
          cnt++;
        }
      }
    }
    rownnz[r] = cnt;
    nnz += cnt;
  }
  if (rowadr) {
    if (nv > 0) {
      rowadr[0] = 0;
    }
    for (int r = 1; r < nv; r++) {
      rowadr[r] = rowadr[r-1] + rownnz[r-1];
    }
  }

  // single pass: allocate the CSR arrays now that the pattern is known
  if (!colind && colind_out) {
    *colind_out = NULL;
    *val_out = NULL;
    if (nnz) {
      colind = mj_arenaAllocByte(d, sizeof(int)*(size_t)nnz, _Alignof(int));
      val = mj_arenaAllocByte(d, sizeof(mjtNum)*(size_t)nnz, _Alignof(mjtNum));
      if (!colind || !val) {
        mjERROR("arena overflow in general flex stiffness assembly");
      }
      *colind_out = colind;
      *val_out = val;
    }
  }

  // phase 1: structure counts only
  if (!colind) {
    mj_freeStack(d);
    return nnz;
  }

  // fill and sort column indices per row (copy across sibling dofs of the same body)
  mju_fillInt(smark, -1, nbod);
  mju_fillInt(cmark, -1, nv);
  for (int r=0; r < nv; r++) {
    int rn = rownnz[r];
    if (!rn) {
      continue;
    }
    if (r > 0 && m->dof_bodyid[r] == m->dof_bodyid[r-1]) {
      mju_copyInt(colind + rowadr[r], colind + rowadr[r-1], rn);
      continue;
    }
    int* rc = colind + rowadr[r];
    int cnt = 0;
    for (int p = rbadr[r]; p < rbadr[r+1]; p++) {
      int si = rbody[p];
      for (int q = nadr[si]; q < nadr[si+1]; q++) {
        int sj = neigh[q];
        if (smark[sj] == r) continue;
        smark[sj] = r;
        for (int k = badr[sj]; k < badr[sj+1]; k++) {
          int col = bchain[k];
          if (cmark[col] == r) continue;
          cmark[col] = r;
          rc[cnt++] = col;
        }
      }
    }
    flexSortInts(rc, cnt);
  }

  // structure only
  if (!val) {
    mj_freeStack(d);
    return nnz;
  }
  mju_zero(val, nnz);
  flexStiff_valuesGeneral(m, d, rownnz, rowadr, colind, val, s1, s2, flg_bend, flg_stretch,
                          Krot, active, interp_proc, vslot, nslot, nadr, badr, bchain, max_chain);

  mj_freeStack(d);
  return nnz;
}


// assemble flex implicit stiffness (simple or general) into dof-level CSR
int mjd_flexStiff_assembleGen(const mjModel* m, mjData* d, int* rownnz, int* rowadr,
                              int* colind, mjtNum* val, mjtNum s1, mjtNum s2,
                              int flg_bend, int flg_stretch, const mjtNum* Krot,
                              int flg_general) {
  if (!flg_general) {
    return flexStiffAssembleSimple(m, d, rownnz, rowadr, colind, val, s1, s2,
                                   flg_bend, flg_stretch, Krot, NULL, NULL, /*sleep_filter=*/0);
  }
  return flexStiffAssembleGeneral(m, d, rownnz, rowadr, colind, val, s1, s2,
                                  flg_bend, flg_stretch, Krot, NULL, NULL, /*sleep_filter=*/0);
}


// single-pass flex implicit stiffness assembly allocating CSR arrays from the arena; skips
// non-awake flexes when sleep_filter is set; returns nnz
int mjd_flexStiff_assembleGenArena(const mjModel* m, mjData* d, int* rownnz, int* rowadr,
                                   int** colind, mjtNum** val, mjtNum s1, mjtNum s2,
                                   int flg_bend, int flg_stretch, const mjtNum* Krot,
                                   int flg_general, int sleep_filter) {
  if (!flg_general) {
    return flexStiffAssembleSimple(m, d, rownnz, rowadr, NULL, NULL, s1, s2,
                                   flg_bend, flg_stretch, Krot, colind, val, sleep_filter);
  }
  return flexStiffAssembleGeneral(m, d, rownnz, rowadr, NULL, NULL, s1, s2,
                                  flg_bend, flg_stretch, Krot, colind, val, sleep_filter);
}
#undef FLEXINTERP_WALK


// upper bound on stack bytes for the general flex stiffness pattern passes
size_t mjd_flexStiff_assembleGenStack(const mjModel* m, int flg_bend, int flg_stretch,
                                      int flg_interp) {
  // stencil incidences, counted with duplicates as the candidate lists store them
  size_t ncand = 0;
  int any_cage = 0;
  for (int f = 0; f < m->nflex; f++) {
    if (!mjd_flexStiff_activeGen(m, f, flg_bend, flg_stretch, 1)) {
      continue;
    }
    if (flexRod_active(m, f)) {
      const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
      for (int h = 0; h < (int)b[0]; h++) {
        size_t nr = mj_rodHingeVert(b + 1 + mjROD_HINGE_SIZE*h);
        ncand += nr*nr;
      }
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    any_cage |= is_cage;
    size_t nvrt = (is_cage ? 2 : m->flex_dim[f]) + 1;
    if (flg_bend && (is_cage || m->flex_dim[f] == 2) && m->flex_bendingadr[f] >= 0) {
      ncand += 36*(size_t)(is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f]);
    }
    if (flg_stretch && (is_cage || m->flex_dim[f] >= 2) && mj_flexHasStiffness(m, f)) {
      ncand += nvrt*nvrt*(size_t)(is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f]);
    }
  }
  if (flg_interp) {
    for (int f = 0; f < m->nflex; f++) {
      if (!mjd_flexInterp_processed(m, f)) {
        continue;
      }
      int order = m->flex_interp[f];
      const int* cn = m->flex_cellnum + 3*f;
      size_t npe = (order + 1)*(order + 1)*(order + 1);
      size_t nelem = (size_t)cn[0]*cn[1]*cn[2];
      ncand += npe*npe*nelem;
    }
  }

  // chain lengths of the welded bodies that can hold a slot
  size_t nchain = 0;
  for (int b = 1; b < m->nbody; b++) {
    if (m->body_weldid[b] == b && m->body_dofnum[b] > 0) {
      nchain += flexChainLength(m, b);
    }
  }

  // the byte and int arrays of the pattern passes, in allocation order
  size_t nf = m->nflex > 0 ? (size_t)m->nflex : 1;
  size_t nb = m->nbody, nv = m->nv;
  size_t sizes[] = {nb, nb, m->nflexvert, (flg_interp || any_cage) ? m->nflexnode : 0, nb, nb + 1,
                    ncand, nb + 1, ncand, nb, nb + 1, nchain, nv + 1, nv, nchain, nv};
  size_t bytes = mj_stackFrameBytes() +
                 mj_stackBytes(sizeof(mjtByte)*nf, _Alignof(mjtByte)) +
                 (flg_interp ? mj_stackBytes(sizeof(mjtByte)*nf, _Alignof(mjtByte)) : 0);
  for (int i = 0; i < (int)(sizeof(sizes)/sizeof(sizes[0])); i++) {
    bytes += mj_stackBytes(sizeof(int)*(sizes[i] > 0 ? sizes[i] : 1), _Alignof(int));
  }
  size_t max_cage_bytes = 0;
  for (int f = 0; f < m->nflex; f++) {
    if (m->flex_interp[f] < 0) {
      size_t nce = mj_flexCageElemNum(m, f);
      size_t ncg = mj_flexCageEdgeNum(m, f);
      size_t nn = m->flex_nodenum[f];
      size_t cb = 2*mj_stackFrameBytes() +
                  2*mj_stackBytes(sizeof(int)*3*nce, _Alignof(int)) +
                  mj_stackBytes(sizeof(int)*2*ncg, _Alignof(int)) +
                  mj_stackBytes(sizeof(int)*17*nn, _Alignof(int));
      max_cage_bytes = mjMAX(max_cage_bytes, cb);
    }
  }
  return bytes + max_cage_bytes;
}


//----------------------------- DC motor actuator derivatives --------------------------------------

// unpack effective DC motor control inputs [pos, vel, ff, voltage] after delay, clamp, and slew
static void dcmotorInputs(const mjModel* m, const mjData* d, int i, mjtNum u4[4]) {
  int ctrlnum = m->actuator_ctrlnum[i];
  mjtNum u[4] = {0};
  if (ctrlnum > 0) {
    int uadr = m->actuator_ctrladr[i];
    if (m->actuator_delay[i]) {
      const mjtNum* ptr = mj_readCtrl(m, d, i, d->time, u, -1);
      if (ptr) {
        mju_copy(u, ptr, ctrlnum);
      }
    } else {
      mju_copy(u, d->ctrl + uadr, ctrlnum);
    }
    if (!mjDISABLED(mjDSBL_CLAMPCTRL)) {
      for (int k=0; k < ctrlnum; k++) {
        if (m->actuator_ctrllimited[uadr+k]) {
          u[k] = mju_clip(u[k], m->actuator_ctrlrange[2*(uadr+k)],
                          m->actuator_ctrlrange[2*(uadr+k)+1]);
        }
      }
    }
    mjtNum slew_s = m->actuator_dynprm[mjNDYN*i+7];
    if (slew_s > 0 && m->actuator_actadr[i] >= 0) {
      mjtNum u_prev = d->act[m->actuator_actadr[i]];
      mjtNum slew = slew_s * m->opt.timestep;
      u[0] = mju_clip(u[0], u_prev - slew, u_prev + slew);
    }
  }
  int spec = m->actuator_ctrlspec[i];
  int adr = 0;
  u4[0] = (spec & mjINPUT_POS)     ? u[adr++] : 0;
  u4[1] = (spec & mjINPUT_VEL)     ? u[adr++] : 0;
  u4[2] = (spec & mjINPUT_FF)      ? u[adr++] : 0;
  u4[3] = (spec & mjINPUT_VOLTAGE) ? u[adr]   : 0;
}


// compute DC motor terminal voltage, optionally reporting Vmax controller saturation
static mjtNum dcmotorVoltage(const mjModel* m, const mjData* d, int i, int* v_clamped) {
  mjtNum u4[4];
  dcmotorInputs(m, d, i, u4);
  if (v_clamped) {
    *v_clamped = 0;
  }
  int spec = m->actuator_ctrlspec[i];
  mjtNum tau_gc = (m->actuator_gaintype[i] == mjGAIN_DCMOTOR && m->actuator_plugin[i] < 0)
                  ? mj_actuatorGravcomp(m, d, i) : 0;
  mjtNum voltage = 0;
  if (m->actuator_ctrlnum[i] > 0 && (spec & (mjINPUT_POS | mjINPUT_VEL | mjINPUT_FF))) {
    const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, gainprm);
    int oadr = m->actuator_outadr[i];
    mjtNum x_I = (slots.integral >= 0) ? d->act[m->actuator_actadr[i] + slots.integral] : 0;
    mjtNum torque = gainprm[4]*(u4[0] - d->actuator_length[oadr]) +
                    gainprm[6]*(u4[1] - d->actuator_velocity[oadr]) +
                    gainprm[5]*x_I + u4[2];
    if (tau_gc != 0) torque += tau_gc;
    voltage = gainprm[0]/gainprm[1] * torque + gainprm[1]*d->actuator_velocity[oadr];
    mjtNum Vmax = gainprm[7];
    if (Vmax > 0 && mju_abs(voltage) >= Vmax) {
      if (v_clamped) {
        *v_clamped = 1;
      }
      voltage = mju_clip(voltage, -Vmax, Vmax);
    }
  } else if (m->actuator_ctrlnum[i] > 0 && tau_gc != 0) {
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    voltage = gainprm[0]/gainprm[1] * tau_gc;
  }
  return voltage + u4[3];
}


// post-scaling pre-mechanical force of DC motor i (for tendon actfrcrange sum)
static mjtNum dcmotorPreMechForce(const mjModel* m, const mjData* d, int i) {
  int oadr = m->actuator_outadr[i];
  const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
  const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
  mjtNum f = d->actuator_force[oadr];

  // mechanical forces are not added to disabled, plugin, or sleeping actuators (mj_fwdActuation)
  if (mj_actuatorDisabled(m, i) || m->actuator_plugin[i] >= 0 ||
      (mjENABLED(mjENBL_SLEEP) && mj_sleepState(m, d, mjOBJ_ACTUATOR, i) == mjS_ASLEEP)) {
    return f;
  }
  if (biasprm[0] != 0) {
    f -= biasprm[0] * mju_sin(biasprm[1]*d->actuator_length[oadr] + biasprm[2]);
  }
  if (dynprm[5] > 0) {
    mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, m->actuator_gainprm + mjNGAIN*i);
    int adr = m->actuator_actadr[i] + slots.bristle;
    f += dynprm[5]*d->act[adr] + dynprm[6]*d->act_dot[adr];
  }
  return f;
}


// return 1 if tendon total actuator force is clamped by actfrcrange
static int tendonActFrcClamped(const mjModel* m, const mjData* d, int tendon_id) {
  if (!m->tendon_actfrclimited[tendon_id]) {
    return 0;
  }
  const mjtNum* range = m->tendon_actfrcrange + 2*tendon_id;
  mjtNum tendon_force = 0;
  for (int j=0; j < m->nactuator; j++) {
    if (m->actuator_trntype[j] == mjTRN_TENDON && m->actuator_trnid[2*j] == tendon_id) {
      tendon_force += (m->actuator_biastype[j] == mjBIAS_DCMOTOR)
                      ? dcmotorPreMechForce(m, d, j)
                      : d->actuator_force[m->actuator_outadr[j]];
    }
  }

  // relative tolerance for rounding in proportional force scaling (mj_fwdActuation)
#ifdef mjUSESINGLE
  const mjtNum tol = 1e-5f;
#else
  const mjtNum tol = 1e-10;
#endif
  return tendon_force <= range[0] + tol*mju_abs(range[0]) ||
         tendon_force >= range[1] - tol*mju_abs(range[1]);
}


// DC motor saturation flags
#define DCMOTOR_SAT_FORCE 1  // electrical force clamped
#define DCMOTOR_SAT_VOLT  2  // Vmax saturated
#define DCMOTOR_SAT_DIMAX 4  // dimax clamped


// compute DC motor saturation bitmask (DCMOTOR_SAT_*) and optional magnetic-saturation slope
static int dcmotorSaturation(const mjModel* m, const mjData* d, int i, mjtNum* sech2) {
  int flags = 0;
  int v_clamped = 0;
  mjtNum V = dcmotorVoltage(m, d, i, &v_clamped);
  if (v_clamped) {
    flags |= DCMOTOR_SAT_VOLT;
  }

  // pre-clamp electrical force (before tendon/actuator force clamping and mechanics)
  const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
  const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
  mjtNum K = gainprm[1];
  mjtNum f_elec;
  if (dynprm[0] > 0) {
    int act_adr = m->actuator_actadr[i] + m->actuator_actnum[i] - 1;
    mjtNum act = m->actuator_actearly[i]
                 ? mj_nextActivation(m, d, i, act_adr, d->act_dot[act_adr])
                 : d->act[act_adr];
    f_elec = K * act;
  } else {
    int oadr = m->actuator_outadr[i];
    mjtNum R = mj_dcmotorResistance(m, d, i);
    f_elec = (K / R) * (V - K * d->actuator_velocity[oadr]);
  }

  // apply magnetic saturation before checking force limits
  mjtNum scale = 1;
  if (m->actuator_gaintype[i] == mjGAIN_DCMOTOR && gainprm[8] > 0) {
    mjtNum tau_sat = gainprm[8];
    mjtNum t = mju_tanh(f_elec / tau_sat);
    f_elec = tau_sat * t;
    scale = 1 - t * t;
  }
  if (sech2) {
    *sech2 = scale;
  }

  if (m->actuator_forcelimited[i]) {
    const mjtNum* range = m->actuator_forcerange + 2*i;
    if (f_elec <= range[0] || f_elec >= range[1]) {
      flags |= DCMOTOR_SAT_FORCE;
    }
  }
  if ((flags & DCMOTOR_SAT_FORCE) == 0 && m->actuator_trntype[i] == mjTRN_TENDON &&
      tendonActFrcClamped(m, d, m->actuator_trnid[2*i])) {
    flags |= DCMOTOR_SAT_FORCE;
  }

  if (dynprm[0] > 0 && dynprm[1] > 0) {
    int act_last = m->actuator_actadr[i] + m->actuator_actnum[i] - 1;
    if (mju_abs(d->act_dot[act_last]) >= dynprm[1]) {
      flags |= DCMOTOR_SAT_DIMAX;
    }
  }

  return flags;
}


// return 1 if DC motor i's electrical force is clamped by forcerange or tendon actfrcrange
static int dcmotorElecClamped(const mjModel* m, const mjData* d, int i) {
  return (dcmotorSaturation(m, d, i, NULL) & DCMOTOR_SAT_FORCE) != 0;
}


// per-actuator skip conditions shared by the qDeriv and discrete-metric assemblers:
// disabled, sleeping, or force-clamped actuators contribute no derivative
int mjd_actuatorDerivSkip(const mjModel* m, const mjData* d, int i, int sleep_filter) {
  // skip if disabled
  if (mj_actuatorDisabled(m, i)) {
    return 1;
  }

  // skip if sleeping
  if (sleep_filter && mj_sleepState(m, d, mjOBJ_ACTUATOR, i) == mjS_ASLEEP) {
    return 1;
  }

  // DC motor: mechanical forces (cogging, LuGre) bypass electrical force clamping
  if (m->actuator_biastype[i] == mjBIAS_DCMOTOR) {
    int has_mech = (m->actuator_biasprm[mjNBIAS*i] != 0 ||
                    m->actuator_dynprm[mjNDYN*i+6] > 0);
    if (!has_mech && dcmotorElecClamped(m, d, i)) {
      return 1;
    }
  } else {
    // skip if force is clamped by forcerange
    if (m->actuator_forcelimited[i]) {
      int oadr = m->actuator_outadr[i];
      const mjtNum* range = m->actuator_forcerange + 2*i;

      // SO3: force is norm-clamped (approximation: saturated force still varies tangentially)
      if (m->actuator_gaintype[i] == mjGAIN_SO3) {
        if (mju_norm3(d->actuator_force + oadr) >= range[1]) {
          return 1;
        }
      } else {
        mjtNum force = d->actuator_force[oadr];
        if (force <= range[0] || force >= range[1]) {
          return 1;
        }
      }
    }

    // skip if tendon total actuator force is clamped by actfrcrange
    if (m->actuator_trntype[i] == mjTRN_TENDON &&
        tendonActFrcClamped(m, d, m->actuator_trnid[2*i])) {
      return 1;
    }
  }

  // skip if joint total actuator force is clamped by actfrcrange
  // (keeping tendon/site actuator contributions on this dof is an approximation)
  if (m->actuator_trntype[i] == mjTRN_JOINT || m->actuator_trntype[i] == mjTRN_JOINTINPARENT) {
    int jnt_id = m->actuator_trnid[2*i];
    if (m->jnt_actfrclimited[jnt_id]) {
      const mjtNum* range = m->jnt_actfrcrange + 2*jnt_id;
      mjtNum jnt_force = d->qfrc_actuator[m->jnt_dofadr[jnt_id]];
      if (jnt_force <= range[0] || jnt_force >= range[1]) {
        return 1;
      }
    }
  }

  return 0;
}


// input of actuator i: ctrl, or (next-)activation
static mjtNum actuatorInput(const mjModel* m, const mjData* d, int i) {
  if (m->actuator_dyntype[i] == mjDYN_NONE) {
    int adr = m->actuator_ctrladr[i];
    mjtNum ctrl;
    if (m->actuator_delay[i]) {
      mjtNum ctrl_buf[4] = {0};
      const mjtNum* ptr = mj_readCtrl(m, d, i, d->time, ctrl_buf, -1);
      ctrl = ptr ? ptr[0] : ctrl_buf[0];
    } else {
      ctrl = d->ctrl[adr];
    }
    if (!mjDISABLED(mjDSBL_CLAMPCTRL) && m->actuator_ctrllimited[adr]) {
      ctrl = mju_clip(ctrl, m->actuator_ctrlrange[2*adr], m->actuator_ctrlrange[2*adr+1]);
    }
    return ctrl;
  }
  int act_adr = m->actuator_actadr[i] + m->actuator_actnum[i] - 1;
  mjtNum act = d->act[act_adr];

  // use next activation if actearly is set (matching forward pass)
  if (m->actuator_actearly[i]) {
    act = mj_nextActivation(m, d, i, act_adr, d->act_dot[act_adr]);
  }
  return act;
}


// d(force)/d(length) of actuator i: all gain and bias types
mjtNum mjd_actuatorLenDeriv(const mjModel* m, const mjData* d, int i) {
  int oadr = m->actuator_outadr[i];
  mjtNum bias_len = 0, gain_len = 0;

  // affine and SO3 servo bias
  if (m->actuator_biastype[i] == mjBIAS_AFFINE || m->actuator_biastype[i] == mjBIAS_SO3) {
    bias_len = (m->actuator_biasprm + mjNBIAS*i)[1];
  }

  // muscle bias: passive force-length curve
  else if (m->actuator_biastype[i] == mjBIAS_MUSCLE) {
    bias_len = mjd_muscleBias_len(d->actuator_length[oadr],
                                  m->actuator_lengthrange+2*oadr,
                                  m->actuator_acc0[oadr],
                                  m->actuator_biasprm + mjNBIAS*i);
  }

  // DC motor cogging torque (mechanical, added after force clamping)
  else if (m->actuator_biastype[i] == mjBIAS_DCMOTOR) {
    const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
    mjtNum A = biasprm[0];
    if (A != 0) {
      mjtNum Np = biasprm[1];
      mjtNum phi = biasprm[2];
      bias_len = A * Np * mju_cos(Np * d->actuator_length[oadr] + phi);
    }
  }

  // affine gain
  if (m->actuator_gaintype[i] == mjGAIN_AFFINE) {
    gain_len = (m->actuator_gainprm + mjNGAIN*i)[1];
  }

  // muscle gain: active force-length curve
  else if (m->actuator_gaintype[i] == mjGAIN_MUSCLE) {
    gain_len = mjd_muscleGain_len(d->actuator_length[oadr],
                                  d->actuator_velocity[oadr],
                                  m->actuator_lengthrange+2*oadr,
                                  m->actuator_acc0[oadr],
                                  m->actuator_gainprm + mjNGAIN*i);
  }

  // DC motor controller position loop
  else if (m->actuator_gaintype[i] == mjGAIN_DCMOTOR) {
    mjtNum sech2 = 1;
    int sat = dcmotorSaturation(m, d, i, &sech2);
    if ((sat & DCMOTOR_SAT_FORCE) == 0) {
      const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
      const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
      mjtNum te = dynprm[0];

      int v_clamped = (sat & DCMOTOR_SAT_VOLT) != 0;

      // controller length derivative dV/dl: torque-space kp through the tau->V map using
      // nameplate resistance; zeroed under Vmax saturation, O(h*ki) integral chain ignored
      mjtNum dVdl = 0;
      if (!v_clamped && (m->actuator_ctrlspec[i] & (mjINPUT_POS | mjINPUT_VEL | mjINPUT_FF))) {
        mjtNum R0 = mju_max(mjMINVAL, gainprm[0]);
        mjtNum K = gainprm[1];  // K > 0 on this path, enforced by the compiler
        dVdl = -gainprm[4]*R0/K;
      }

      if (te > 0) {
        if (m->actuator_actearly[i] && dVdl != 0 && (sat & DCMOTOR_SAT_DIMAX) == 0) {
          // stateful current with actearly: d(K*next_act)/d(length) through act_dot
          mjtNum R = mj_dcmotorResistance(m, d, i);
          mjtNum K = gainprm[1];
          mjtNum s = 1 - mju_exp(-m->opt.timestep / te);
          bias_len += (K * dVdl * s / R) * sech2;
        }
      } else if (dVdl != 0) {
        // stateless: K/R * dVdl = -kp * R0 / R
        mjtNum R = mj_dcmotorResistance(m, d, i);
        mjtNum K = gainprm[1];
        bias_len += (K * dVdl / R) * sech2;
      }
    }
  }

  // force = gain .* [ctrl/act]
  if (gain_len != 0) {
    bias_len += gain_len * actuatorInput(m, d, i);
  }

  return bias_len;
}


// d(force)/d(velocity) of actuator i: all gain and bias types
mjtNum mjd_actuatorVelDeriv(const mjModel* m, const mjData* d, int i) {
  int oadr = m->actuator_outadr[i];
  mjtNum bias_vel = 0, gain_vel = 0;
  int sat_dc = 0;
  mjtNum sech2 = 1;
  if (m->actuator_biastype[i] == mjBIAS_DCMOTOR ||
      m->actuator_gaintype[i] == mjGAIN_DCMOTOR) {
    sat_dc = dcmotorSaturation(m, d, i, &sech2);
  }

  // affine bias
  if (m->actuator_biastype[i] == mjBIAS_AFFINE) {
    // extract bias info: prm = [const, kp, kv]
    bias_vel = (m->actuator_biasprm + mjNBIAS*i)[2];
  }

  // SO3 geodesic servo: kv term, applied to each output row below
  else if (m->actuator_biastype[i] == mjBIAS_SO3) {
    bias_vel = (m->actuator_biasprm + mjNBIAS*i)[2];
  }

  // DC motor bias (back-EMF)
  else if (m->actuator_biastype[i] == mjBIAS_DCMOTOR) {
    const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    if (dynprm[0] <= 0 && (sat_dc & DCMOTOR_SAT_FORCE) == 0) {
      mjtNum R = mj_dcmotorResistance(m, d, i);
      mjtNum K = gainprm[1];
      bias_vel -= (K * K / R) * sech2;
    }
  }

  // affine gain
  if (m->actuator_gaintype[i] == mjGAIN_AFFINE) {
    // extract gain info: prm = [const, kp, kv]
    gain_vel = (m->actuator_gainprm + mjNGAIN*i)[2];
  }

  // muscle gain
  else if (m->actuator_gaintype[i] == mjGAIN_MUSCLE) {
    gain_vel = mjd_muscleGain_vel(d->actuator_length[oadr],
                                  d->actuator_velocity[oadr],
                                  m->actuator_lengthrange+2*oadr,
                                  m->actuator_acc0[oadr],
                                  m->actuator_gainprm + mjNGAIN*i);
  }

  // DC motor controller damping and LuGre micro-damping
  else if (m->actuator_gaintype[i] == mjGAIN_DCMOTOR) {
    const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    mjtNum te = dynprm[0];

    if ((sat_dc & DCMOTOR_SAT_FORCE) == 0) {
      int v_clamped = (sat_dc & DCMOTOR_SAT_VOLT) != 0;

      // controller velocity derivative dV/dw: torque-space kd through the tau->V map using
      // nameplate resistance, plus back-EMF compensation K, which cancels the physical -K^2/R
      // back-EMF bias term so net damping is -kd*R0/R; zeroed under Vmax saturation
      mjtNum dVdw = 0;
      if (!v_clamped && (m->actuator_ctrlspec[i] & (mjINPUT_POS | mjINPUT_VEL | mjINPUT_FF))) {
        mjtNum R0 = mju_max(mjMINVAL, gainprm[0]);
        mjtNum K = gainprm[1];  // K > 0 on this path, enforced by the compiler
        dVdw = -gainprm[6]*R0/K + K;
      }

      if (te > 0) {
        if (m->actuator_actearly[i] && (sat_dc & DCMOTOR_SAT_DIMAX) == 0) {
          // stateful current with actearly: d(K*next_act)/dw
          // includes both back-EMF (-K) and controller (dVdw) through act_dot
          mjtNum R = mj_dcmotorResistance(m, d, i);
          mjtNum K = gainprm[1];
          mjtNum s = 1 - mju_exp(-m->opt.timestep / te);
          bias_vel += (K * (dVdw - K) * s / R) * sech2;
        }
      } else if (dVdw != 0) {
        // stateless: controller terms only (back-EMF handled in bias block)
        mjtNum R = mj_dcmotorResistance(m, d, i);
        mjtNum K = gainprm[1];
        bias_vel += (K * dVdw / R) * sech2;
      }
    }

    // LuGre: force includes -sigma1*z_dot, z_dot = a*z + v
    // d(sigma1*z_dot)/dv = sigma1*(da/dv*z + 1), ignoring higher-order da/dv*z
    mjtNum sigma1 = dynprm[6];
    if (sigma1 > 0) {
      bias_vel -= sigma1;
    }
  }

  // force = gain .* [ctrl/act]
  if (gain_vel != 0) {
    bias_vel += gain_vel * actuatorInput(m, d, i);
  }

  return bias_vel;
}


// return 1 if sorted dof indices colind[0..nnz-1] all lie on one ancestor chain
static int isSingleChain(const int* dof_parentid, const int* colind, int nnz) {
  if (nnz <= 1) {
    return 1;
  }
  int dof = colind[nnz - 1];
  for (int k = nnz - 2; k >= 0; k--) {
    int ck = colind[k];
    while (dof > ck) {
      dof = dof_parentid[dof];
    }
    if (dof < ck) {
      return 0;
    }
  }
  return 1;
}


// return 1 if two welded bodies share a single kinematic chain (one is ancestor of the other)
static int isSameBodyChain(const mjModel* m, int b0, int b1) {
  b0 = m->body_weldid[b0];
  b1 = m->body_weldid[b1];
  int d0 = m->body_dofnum[b0] ? m->body_dofadr[b0] + m->body_dofnum[b0] - 1 : -1;
  int d1 = m->body_dofnum[b1] ? m->body_dofadr[b1] + m->body_dofnum[b1] - 1 : -1;
  if (d0 < 0 || d1 < 0) {
    return 1;
  }
  if (d0 < d1) {
    int tmp = d0;
    d0 = d1;
    d1 = tmp;
  }
  while (d0 > d1) {
    d0 = m->dof_parentid[d0];
  }
  return d0 == d1;
}


// return 1 if actuator i acts solely along one ancestor chain (fitted by qDeriv's D sparsity)
static int actuatorIsSingleChain(const mjModel* m, const mjData* d, int i) {
  int id = m->actuator_trnid[2*i];
  switch ((mjtTrn) m->actuator_trntype[i]) {
  case mjTRN_JOINT:
  case mjTRN_JOINTINPARENT:
    return 1;

  case mjTRN_TENDON:
    return isSingleChain(m->dof_parentid, m->ten_J_colind + m->ten_J_rowadr[id],
                         m->ten_J_rownnz[id]);

  case mjTRN_SLIDERCRANK:
    return isSameBodyChain(m, m->site_bodyid[id], m->site_bodyid[m->actuator_trnid[2*i+1]]);

  case mjTRN_SITE:
  case mjTRN_SO3:
    {
      int refid = m->actuator_trnid[2*i+1];
      return refid < 0 || isSameBodyChain(m, m->site_bodyid[id], m->site_bodyid[refid]);
    }

  case mjTRN_BODY:
    {
      int oadr = m->actuator_outadr[i];
      return isSingleChain(m->dof_parentid, d->moment_colind + d->moment_rowadr[oadr],
                           d->moment_rownnz[oadr]);
    }

  default:
    return 0;
  }
}


// add (d qfrc_actuator / d qvel) to qDeriv
void mjd_actuator_vel(const mjModel* m, mjData* d) {
  int nactuator = m->nactuator;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  // disabled: nothing to add
  if (mjDISABLED(mjDSBL_ACTUATION)) {
    return;
  }

  // process actuators
  for (int i=0; i < nactuator; i++) {
    if (mjd_actuatorDerivSkip(m, d, i, sleep_filter)) {
      continue;
    }

    // skip actuators whose transmission spans multiple kinematic branches
    if (!actuatorIsSingleChain(m, d, i)) {
      continue;
    }

    // combined scalar derivative
    mjtNum bias_vel = mjd_actuatorVelDeriv(m, d, i);

    // add, once per output row
    if (bias_vel != 0) {
      int oadr = m->actuator_outadr[i];
      for (int k=0; k < m->actuator_outnum[i]; k++) {
        addJTBJSparse(m, d->qDeriv, d->actuator_moment, &bias_vel, 1, oadr+k,
                      d->moment_rownnz, d->moment_rowadr, d->moment_colind);
      }
    }
  }
}


// add asymmetric actuator-efficiency midpoint damping (-mu_dif * d qfrc_actuator / d qvel)
// to d->qDeriv for implicit integration (kept out of mjd_smooth_vel)
void mjd_actuatorEfficiency_vel(const mjModel* m, mjData* d) {
  if (!m->flg_efficiency || mjDISABLED(mjDSBL_ACTUATION) ||
      mjDISABLED(mjDSBL_FRICTIONLOSS) || mjDISABLED(mjDSBL_CONSTRAINT)) {
    return;
  }

  int nactuator = m->nactuator;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  for (int i=0; i < nactuator; i++) {
    const mjtNum* eta = m->actuator_efficiency + 2*i;
    if (eta[0] >= 1 && eta[1] >= 1) {
      continue;
    }
    mjtNum mu_dif;
    mj_actuatorEfficiencyMu(eta, NULL, &mu_dif);
    if (mu_dif == 0) {
      continue;
    }
    if (mjd_actuatorDerivSkip(m, d, i, sleep_filter) || !actuatorIsSingleChain(m, d, i)) {
      continue;
    }

    mjtNum bias_vel = -mu_dif * mjd_actuatorVelDeriv(m, d, i);
    if (bias_vel != 0) {
      int oadr = m->actuator_outadr[i];
      addJTBJSparse(m, d->qDeriv, d->actuator_moment, &bias_vel, 1, oadr,
                    d->moment_rownnz, d->moment_rowadr, d->moment_colind);
    }
  }
}


//----------------- utilities for ellipsoid-based fluid force derivatives --------------------------

// square of scalar value
static inline mjtNum pow2(const mjtNum val) {
  return val*val;
}


static inline mjtNum ellipsoid_max_moment(const mjtNum size[3], const int dir) {
  const mjtNum d0 = size[dir];
  const mjtNum d1 = size[(dir+1) % 3];
  const mjtNum d2 = size[(dir+2) % 3];
  return ((mjtNum)8/15) * (mjtNum)mjPI * d0 * pow2(pow2(mju_max(d1, d2)));
}


// add 3x3 matrix D to one of the four quadrants of the 6x6 matrix B
//   row_quad and col_quad should be either 0 or 1 (not checked)
static void addToQuadrant(mjtNum* restrict B, const mjtNum D[9], int row_quad, int col_quad) {
  int r = 3*row_quad, c = 3*col_quad;
  B[6*(r+0) + c+0] += D[0];
  B[6*(r+0) + c+1] += D[1];
  B[6*(r+0) + c+2] += D[2];
  B[6*(r+1) + c+0] += D[3];
  B[6*(r+1) + c+1] += D[4];
  B[6*(r+1) + c+2] += D[5];
  B[6*(r+2) + c+0] += D[6];
  B[6*(r+2) + c+1] += D[7];
  B[6*(r+2) + c+2] += D[8];
}


//----------------- components of ellipsoid-based fluid force derivatives --------------------------

// forces due to fluid mass moving with the body, B is 6x6
static void mjd_addedMassForces(
  mjtNum* restrict B, const mjtNum local_vels[6], const mjtNum fluid_density,
  const mjtNum virtual_mass[3], const mjtNum virtual_inertia[3]) {
  const mjtNum lin_vel[3] = {local_vels[3], local_vels[4], local_vels[5]};
  const mjtNum ang_vel[3] = {local_vels[0], local_vels[1], local_vels[2]};
  const mjtNum virtual_lin_mom[3] = {
    fluid_density * virtual_mass[0] * lin_vel[0],
    fluid_density * virtual_mass[1] * lin_vel[1],
    fluid_density * virtual_mass[2] * lin_vel[2]
  };
  const mjtNum virtual_ang_mom[3] = {
    fluid_density * virtual_inertia[0] * ang_vel[0],
    fluid_density * virtual_inertia[1] * ang_vel[1],
    fluid_density * virtual_inertia[2] * ang_vel[2]
  };
  mjtNum Da[9];
  mjtNum Db[9];

  // force[:3] += cross(virtual_ang_mom, ang_vel)
  mjd_cross(virtual_ang_mom, ang_vel, Da, Db);
  addToQuadrant(B, Db, 0, 0);
  for (int i=0; i < 9; ++i) {
    Da[i] *= fluid_density * virtual_inertia[i % 3];
  }
  addToQuadrant(B, Da, 0, 0);

  // force[:3] += cross(virtual_lin_mom, lin_vel)
  mjd_cross(virtual_lin_mom, lin_vel, Da, Db);
  addToQuadrant(B, Db, 0, 1);
  for (int i=0; i < 9; ++i) {
    Da[i] *= fluid_density * virtual_mass[i % 3];
  }
  addToQuadrant(B, Da, 0, 1);

  // force[3:] += cross(virtual_lin_mom, ang_vel)
  mjd_cross(virtual_lin_mom, ang_vel, Da, Db);
  addToQuadrant(B, Db, 1, 0);
  for (int i=0; i < 9; ++i) {
    Da[i] *= fluid_density * virtual_mass[i % 3];
  }
  addToQuadrant(B, Da, 1, 1);
}


// torque due to motion in the fluid, D is 3x3
static inline void mjd_viscous_torque(
  mjtNum* restrict D, const mjtNum lvel[6], const mjtNum fluid_density,
  const mjtNum fluid_viscosity, const mjtNum size[3],
  const mjtNum slender_drag_coef, const mjtNum ang_drag_coef) {
  const mjtNum d_max = mju_max(mju_max(size[0], size[1]), size[2]);
  const mjtNum d_min = mju_min(mju_min(size[0], size[1]), size[2]);
  const mjtNum d_mid = size[0] + size[1] + size[2] - d_max - d_min;
  // viscous force and torque in Stokes flow, analytical for spherical bodies
  const mjtNum pi = mjPI;
  const mjtNum eq_sphere_D = ((mjtNum)2/3) * (size[0] + size[1] + size[2]);
  const mjtNum lin_visc_torq_coef = pi * eq_sphere_D*eq_sphere_D*eq_sphere_D;

  // moments of inertia used to compute angular quadratic drag
  const mjtNum I_max = ((mjtNum)8/15) * pi * d_mid * (d_max*d_max)*(d_max*d_max);
  const mjtNum II[3] = {
    ellipsoid_max_moment(size, 0),
    ellipsoid_max_moment(size, 1),
    ellipsoid_max_moment(size, 2)
  };
  const mjtNum x = lvel[0], y = lvel[1], z = lvel[2];
  const mjtNum mom_coef[3] = {
    ang_drag_coef*II[0] + slender_drag_coef*(I_max - II[0]),
    ang_drag_coef*II[1] + slender_drag_coef*(I_max - II[1]),
    ang_drag_coef*II[2] + slender_drag_coef*(I_max - II[2])
  };
  const mjtNum mom_visc[3] = {
    x * mom_coef[0],
    y * mom_coef[1],
    z * mom_coef[2]
  };
  const mjtNum density = fluid_density / mju_max(mjMINVAL, mju_norm3(mom_visc));

  // -density * [x, y, z] * mom_coef^2
  const mjtNum mom_sq[3] = {
    -density * x * mom_coef[0] * mom_coef[0],
    -density * y * mom_coef[1] * mom_coef[1],
    -density * z * mom_coef[2] * mom_coef[2]
  };
  const mjtNum lin_coef = fluid_viscosity * lin_visc_torq_coef;

  // initialize
  mju_zero(D, 9);

  // set diagonal
  D[0] = D[4] = D[8] = x*mom_sq[0] + y*mom_sq[1] + z*mom_sq[2] - lin_coef;

  // add outer product
  mju_addToScl3(D, mom_sq, x);
  mju_addToScl3(D+3, mom_sq, y);
  mju_addToScl3(D+6, mom_sq, z);
}


// drag due to motion in the fluid, D is 3x3
static inline void mjd_viscous_drag(
  mjtNum* restrict D, const mjtNum lvel[6], const mjtNum fluid_density,
  const mjtNum fluid_viscosity, const mjtNum size[3],
  const mjtNum blunt_drag_coef, const mjtNum slender_drag_coef) {
  const mjtNum d_max = mju_max(mju_max(size[0], size[1]), size[2]);
  const mjtNum d_min = mju_min(mju_min(size[0], size[1]), size[2]);
  const mjtNum d_mid = size[0] + size[1] + size[2] - d_max - d_min;
  // viscous force and torque in Stokes flow, analytical for spherical bodies
  const mjtNum pi = mjPI;
  const mjtNum eq_sphere_D = ((mjtNum)2/3) * (size[0] + size[1] + size[2]);
  const mjtNum A_max = pi * d_max * d_mid;

  const mjtNum inv_dmax = d_max > mjMINVAL ? 1 / d_max : 0;
  const mjtNum s0 = size[0] * inv_dmax;
  const mjtNum s1 = size[1] * inv_dmax;
  const mjtNum s2 = size[2] * inv_dmax;

  const mjtNum norm = mju_norm3(lvel+3);
  const mjtNum inv_norm = norm > mjMINVAL ? 1 / norm : 0;
  const mjtNum x = lvel[3] * inv_norm;
  const mjtNum y = lvel[4] * inv_norm;
  const mjtNum z = lvel[5] * inv_norm;
  const mjtNum xx = x*x, yy = y*y, zz = z*z, xy=x*y, yz=y*z, xz=x*z;

  const mjtNum a_raw = pow2(s1 * s2);
  const mjtNum b_raw = pow2(s2 * s0);
  const mjtNum c_raw = pow2(s0 * s1);
  const mjtNum proj_num = a_raw * xx + b_raw * yy + c_raw * zz;
  const mjtNum inv_proj_num = proj_num > mjMINVAL ? 1 / proj_num : 0;
  const mjtNum a = a_raw * inv_proj_num;
  const mjtNum b = b_raw * inv_proj_num;
  const mjtNum c = c_raw * inv_proj_num;
  const mjtNum aa = a*a, bb = b*b, cc = c*c;

  const mjtNum proj_denom = aa*xx + bb*yy + cc*zz;
  const mjtNum area_scale = d_max * d_max * mju_sqrt(proj_num);
  const mjtNum dA_coef = proj_denom > mjMINVAL ?
                         pi * area_scale / mju_sqrt(proj_denom) : 0;

  const mjtNum A_proj = pi * area_scale * mju_sqrt(proj_denom);

  const mjtNum lin_coef = fluid_viscosity * 3 * pi * eq_sphere_D;
  const mjtNum quad_coef = fluid_density * (
    A_proj*blunt_drag_coef + slender_drag_coef*(A_max - A_proj));
  const mjtNum Aproj_coef = fluid_density * norm * (blunt_drag_coef - slender_drag_coef);

  const mjtNum dAproj_dv[3] = {
    Aproj_coef * dA_coef * a * x * (b * yy * (a - b) + c * zz * (a - c)),
    Aproj_coef * dA_coef * b * y * (a * xx * (b - a) + c * zz * (b - c)),
    Aproj_coef * dA_coef * c * z * (a * xx * (c - a) + b * yy * (c - b))
  };

  // outer product
  D[0] = xx;  D[1] = xy;  D[2] = xz;
  D[3] = xy;  D[4] = yy;  D[5] = yz;
  D[6] = xz;  D[7] = yz;  D[8] = zz;

  // diag(D) += dot([x y z], [x y z])
  mjtNum inner = xx + yy + zz;
  D[0] += inner;
  D[4] += inner;
  D[8] += inner;

  // scale by -quad_coef*norm
  mju_scl(D, D, -quad_coef*norm, 9);

  // D += outer_product(-[x y z], dAproj_dv)
  mju_addToScl3(D+0, dAproj_dv, -x);
  mju_addToScl3(D+3, dAproj_dv, -y);
  mju_addToScl3(D+6, dAproj_dv, -z);

  // diag(D) -= lin_coef
  D[0] -= lin_coef;
  D[4] -= lin_coef;
  D[8] -= lin_coef;
}


// Kutta lift due to motion in the fluid, D is 3x3
static inline void mjd_kutta_lift(
  mjtNum* restrict D, const mjtNum lvel[6], const mjtNum fluid_density,
  const mjtNum size[3], const mjtNum kutta_lift_coef) {
  const mjtNum d_max = mju_max(mju_max(size[0], size[1]), size[2]);
  const mjtNum inv_dmax = d_max > mjMINVAL ? 1 / d_max : 0;
  const mjtNum s0 = size[0] * inv_dmax;
  const mjtNum s1 = size[1] * inv_dmax;
  const mjtNum s2 = size[2] * inv_dmax;

  const mjtNum norm = mju_norm3(lvel+3);
  const mjtNum inv_norm = norm > mjMINVAL ? 1 / norm : 0;
  const mjtNum x = lvel[3] * inv_norm;
  const mjtNum y = lvel[4] * inv_norm;
  const mjtNum z = lvel[5] * inv_norm;
  const mjtNum xx = x*x, yy = y*y, zz = z*z, xy=x*y, yz=y*z, xz=x*z;

  const mjtNum a_raw = pow2(s1 * s2);
  const mjtNum b_raw = pow2(s2 * s0);
  const mjtNum c_raw = pow2(s0 * s1);
  const mjtNum proj_num = a_raw * xx + b_raw * yy + c_raw * zz;
  const mjtNum inv_proj_num = proj_num > mjMINVAL ? 1 / proj_num : 0;
  const mjtNum a = a_raw * inv_proj_num;
  const mjtNum b = b_raw * inv_proj_num;
  const mjtNum c = c_raw * inv_proj_num;
  const mjtNum aa = a*a, bb = b*b, cc = c*c;

  const mjtNum proj_denom = aa * xx + bb * yy + cc * zz;
  const mjtNum area_scale = d_max * d_max * mju_sqrt(proj_num);
  const mjtNum df_denom = proj_denom > mjMINVAL ?
    (mjtNum)mjPI * kutta_lift_coef * fluid_density * area_scale * norm /
        mju_sqrt(proj_denom) : 0;

  const mjtNum dfx_coef = yy * (a - b) + zz * (a - c);
  const mjtNum dfy_coef = xx * (b - a) + zz * (b - c);
  const mjtNum dfz_coef = xx * (c - a) + yy * (c - b);
  const mjtNum proj_term = proj_denom > mjMINVAL ? 1 / proj_denom : 0;
  const mjtNum cos_term = 1.0;

  // cosA = proj_num/(norm*proj_denom), A_proj = pi*sqrt(proj_denom/proj_num)
  // F = cosA * A_proj * (([a,b,c] * vel) \times vel) \times vel
  // derivative obtained with SymPy

  D[0] = a-a;  D[1] = b-a;  D[2] = c-a;
  D[3] = a-b;  D[4] = b-b;  D[5] = c-b;
  D[6] = a-c;  D[7] = b-c;  D[8] = c-c;
  mju_scl(D, D, 2.0, 9);

  const mjtNum inner_term[3] = {
    aa * proj_term - a + cos_term,
    bb * proj_term - b + cos_term,
    cc * proj_term - c + cos_term
  };
  mju_addToScl3(D + 0, inner_term, dfx_coef);
  mju_addToScl3(D + 3, inner_term, dfy_coef);
  mju_addToScl3(D + 6, inner_term, dfz_coef);

  D[0] *= xx;  D[1] *= xy;  D[2] *= xz;
  D[3] *= xy;  D[4] *= yy;  D[5] *= yz;
  D[6] *= xz;  D[7] *= yz;  D[8] *= zz;

  D[0] -= dfx_coef;
  D[4] -= dfy_coef;
  D[8] -= dfz_coef;

  mju_scl(D, D, df_denom, 9);
}


// Magnus force due to motion in the fluid, B is 6x6
static inline void mjd_magnus_force(
  mjtNum* restrict B, const mjtNum lvel[6], const mjtNum fluid_density,
  const mjtNum size[3], const mjtNum magnus_lift_coef) {
  const mjtNum volume = ((mjtNum)4/3) * (mjtNum)mjPI * size[0] * size[1] * size[2];

  // magnus_coef = magnus_lift_coef * fluid_density * volume
  const mjtNum magnus_coef = magnus_lift_coef * fluid_density * volume;

  mjtNum D_lin[9], D_ang[9];

  // premultiply by magnus_coef
  const mjtNum lin_vel[3] = {
    magnus_coef * lvel[3], magnus_coef * lvel[4], magnus_coef * lvel[5]
  };
  const mjtNum ang_vel[3] = {
    magnus_coef * lvel[0], magnus_coef * lvel[1], magnus_coef * lvel[2]
  };

  // force[3:] += magnus_coef * cross(ang_vel, lin_vel)
  mjd_cross(ang_vel, lin_vel, D_ang, D_lin);

  addToQuadrant(B, D_ang, 1, 0);
  addToQuadrant(B, D_lin, 1, 1);
}


//----------------- fluid force derivatives, ellipsoid and inertia-box models ----------------------

// project the 3x3 drag derivative D to the nearest symmetric negative semidefinite matrix: its
// symmetric part, with positive eigenvalues clamped to 0. The symmetric part is indefinite
// where the drag coefficient varies quickly with the direction of motion (slender shapes)
static void dragDissipative(mjtNum D[9]) {
  mju_symmetrize(D, D, 3);

  // fast path: LDL^T on (-D - tol*I); strict positivity guarantees mju_eig3 sees eigval[0] < 0
  mjtNum a00 = -D[0], a01 = -D[1], a02 = -D[2];
  mjtNum a11 = -D[4], a12 = -D[5], a22 = -D[8];
  mjtNum trace = a00 + a11 + a22;
  if (trace > 0) {
    // safety margin for Jacobi and FP rounding so mju_eig3 cannot find eigval[0] > 0
#ifdef mjUSESINGLE
    mjtNum tol = trace * 1e-4f;
#else
    mjtNum tol = trace * 1e-12;
#endif

    // Sylvester criterion via 3x3 LDL^T Schur pivots b00, p1, p2 on (-D - tol*I)
    mjtNum b00 = a00 - tol;
    if (b00 > 0) {
      mjtNum l10 = a01 / b00;
      mjtNum p1 = (a11 - tol) - l10*a01;
      if (p1 > 0) {
        mjtNum l20 = a02 / b00;
        mjtNum s21 = a12 - l20*a01;
        mjtNum p2 = (a22 - tol) - l20*a02 - (s21 / p1)*s21;
        if (p2 > 0) {
          return;
        }
      }
    }
  }

  mjtNum eigval[3], eigvec[9], quat[4];
  mju_eig3(eigval, eigvec, quat, D);

  // eigenvalues are in decreasing order: nothing to clamp
  if (eigval[0] <= 0) {
    return;
  }

  // D = eigvec * min(0, eigval) * eigvec'
  mju_zero(D, 9);
  for (int e=0; e < 3; e++) {
    mjtNum value = mju_min(0, eigval[e]);
    for (int i=0; i < 3; i++) {
      for (int j=0; j < 3; j++) {
        D[3*i+j] += value*eigvec[3*i+e]*eigvec[3*j+e];
      }
    }
  }
}


// fluid forces based on ellipsoid approximation
void mjd_ellipsoidFluid(const mjModel* m, mjData* d, mjtNum* res, int bodyid,
                        int flg_dragonly) {
  mj_markStack(d);

  int nv = m->nv;
  int nnz = nv;
  int is_sparse = mj_isSparse(m);
  int* colind = NULL;
  int* pos = NULL;
  if (is_sparse) {
    // get sparse body Jacobian structure (shared by all 6 rows)
    colind = mjSTACKALLOC(d, nv, int);
    nnz = mj_bodyChain(m, bodyid, colind);
    if (!nnz) {
      mj_freeStack(d);
      return;
    }
    pos = mjSTACKALLOC(d, nnz, int);
  }
  mjtNum* J = mjSTACKALLOC(d, 6*nnz, mjtNum);
  mjtNum* tmp = mjSTACKALLOC(d, 3*nnz, mjtNum);

  mjtNum lvel[6], wind[6], lwind[6];
  mjtNum geom_interaction_coef, magnus_lift_coef, kutta_lift_coef;
  mjtNum semiaxes[3], virtual_mass[3], virtual_inertia[3];
  mjtNum blunt_drag_coef, slender_drag_coef, ang_drag_coef;

  for (int j=0; j < m->body_geomnum[bodyid]; j++) {
    const int geomid = m->body_geomadr[bodyid] + j;

    mju_geomSemiAxes(semiaxes, m->geom_size + 3*geomid, m->geom_type[geomid]);

    mj_readFluidGeomInteraction(
      m->geom_fluid + mjNFLUID*geomid, &geom_interaction_coef,
      &blunt_drag_coef, &slender_drag_coef, &ang_drag_coef,
      &kutta_lift_coef, &magnus_lift_coef,
      virtual_mass, virtual_inertia);

    // scales all forces, read from MJCF as boolean (0.0 or 1.0);
    // under flg_dragonly, also skip negative values so B stays negative semidefinite
    if (geom_interaction_coef == 0 || (flg_dragonly && geom_interaction_coef < 0)) {
      continue;
    }

    // map from CoM-centered to local body-centered 6D velocity
    mj_objectVelocity(m, d, mjOBJ_GEOM, geomid, lvel, 1);
    // compute wind in local coordinates
    mju_zero(wind, 6);
    mju_copy3(wind+3, m->opt.wind);
    mju_transformSpatial(lwind, wind, 0,
                         d->geom_xpos + 3*geomid,  // Frame of ref's origin.
                         d->subtree_com + 3*m->body_rootid[bodyid],
                         d->geom_xmat + 9*geomid);  // Frame of ref's orientation.
    // subtract translational component from geom velocity
    mju_subFrom3(lvel+3, lwind+3);

    // get geom global Jacobian: rotation then translation
    if (is_sparse) {
      mj_jacSparse(m, d, J+3*nnz, J, d->geom_xpos+3*geomid, m->geom_bodyid[geomid], nnz, colind,
                   /*flg_skipcommon=*/0);
    } else {
      mj_jacGeom(m, d, J+3*nv, J, geomid);
    }

    // rotate (compressed) Jacobian to local frame
    mju_mulMatTMat(tmp, d->geom_xmat+9*geomid, J, 3, 3, nnz);
    mju_copy(J, tmp, 3*nnz);
    mju_mulMatTMat(tmp, d->geom_xmat+9*geomid, J+3*nnz, 3, 3, nnz);
    mju_copy(J+3*nnz, tmp, 3*nnz);

    mjtNum B[36], D[9];
    mju_zero(B, 36);

    // lift and added-mass terms: asymmetric, excluded from the drag-only (metric) variant
    if (!flg_dragonly) {
      mjd_magnus_force(B, lvel, m->opt.density, semiaxes, magnus_lift_coef);

      mjd_kutta_lift(D, lvel, m->opt.density, semiaxes, kutta_lift_coef);
      addToQuadrant(B, D, 1, 1);
    }

    // drag force and torque; the drag-only (metric) variant keeps their dissipative parts,
    // so that B is symmetric negative semidefinite
    mjd_viscous_drag(D, lvel, m->opt.density, m->opt.viscosity, semiaxes,
                     blunt_drag_coef, slender_drag_coef);
    if (flg_dragonly) {
      dragDissipative(D);
    }
    addToQuadrant(B, D, 1, 1);

    mjd_viscous_torque(D, lvel, m->opt.density, m->opt.viscosity, semiaxes,
                       slender_drag_coef, ang_drag_coef);
    if (flg_dragonly) {
      dragDissipative(D);
    }
    addToQuadrant(B, D, 0, 0);

    if (!flg_dragonly) {
      mjd_addedMassForces(B, lvel, m->opt.density, virtual_mass, virtual_inertia);
    }

    // make B symmetric if integrator is IMPLICITFAST, except for free rigid subtrees,
    // including fluid geoms on fixed descendants (the drag-only B is already symmetric)
    if (!flg_dragonly &&
        m->opt.integrator == mjINT_IMPLICITFAST && !mj_isFreeBody(m, m->body_rootid[bodyid])) {
      mju_symmetrize(B, B, 6);
    }

    // scale by geom_interaction_coef (1.0 by default)
    if (geom_interaction_coef != 1) {
      mju_scl(B, B, geom_interaction_coef, 36);
    }

    if (is_sparse) {
      addJTBJSparseShared(m, res, J, B, 6, nnz, colind, pos);
    } else {
      addJTBJ(m, d, res, J, B, 6);
    }
  }

  mj_freeStack(d);
}


// fluid forces based on inertia-box approximation
void mjd_inertiaBoxFluid(const mjModel* m, mjData* d, mjtNum* res, int i) {
  mj_markStack(d);

  int nv = m->nv;
  int rownnz[6], rowadr[6];
  mjtNum* J = mjSTACKALLOC(d, 6*nv, mjtNum);
  mjtNum* tmp = mjSTACKALLOC(d, 3*nv, mjtNum);
  int* colind = mjSTACKALLOC(d, 6*nv, int);

  mjtNum lvel[6], wind[6], lwind[6], box[3], B;
  const mjtNum* inertia = m->body_inertia + 3*i;

  // equivalent inertia box
  box[0] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[1] + inertia[2] - inertia[0])) / m->body_mass[i] * 6);
  box[1] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[0] + inertia[2] - inertia[1])) / m->body_mass[i] * 6);
  box[2] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[0] + inertia[1] - inertia[2])) / m->body_mass[i] * 6);

  // map from CoM-centered to local body-centered 6D velocity
  mj_objectVelocity(m, d, mjOBJ_BODY, i, lvel, 1);

  // compute wind in local coordinates
  mju_zero(wind, 6);
  mju_copy3(wind+3, m->opt.wind);
  mju_transformSpatial(lwind, wind, 0, d->xipos+3*i,
                       d->subtree_com+3*m->body_rootid[i], d->ximat+9*i);

  // subtract translational component from body velocity
  mju_subFrom3(lvel+3, lwind+3);

  // init with dense
  int nnz = nv;

  // sparse Jacobian
  if (mj_isSparse(m)) {
    // get sparse body Jacobian structure
    nnz = mj_bodyChain(m, i, colind);

    // get sparse jacBodyCom
    mj_jacSparse(m, d, J+3*nnz, J, d->xipos+3*i, i, nnz, colind, /*flg_skipcommon=*/0);

    // prepare rownnz, rowadr, colind for all 6 rows
    rownnz[0] = nnz;
    rowadr[0] = 0;
    for (int j=1; j < 6; j++) {
      rownnz[j] = nnz;
      rowadr[j] = rowadr[j-1] + nnz;
      for (int k=0; k < nnz; k++) {
        colind[j*nnz+k] = colind[k];
      }
    }
  }

  // dense Jacobian
  else {
    mj_jacBodyCom(m, d, J+3*nv, J, i);
  }

  // rotate (compressed) Jacobian to local frame
  mju_mulMatTMat(tmp, d->ximat+9*i, J, 3, 3, nnz);
  mju_copy(J, tmp, 3*nnz);
  mju_mulMatTMat(tmp, d->ximat+9*i, J+3*nnz, 3, 3, nnz);
  mju_copy(J+3*nnz, tmp, 3*nnz);

  // add viscous force and torque
  if (m->opt.viscosity > 0) {
    // diameter of sphere approximation
    mjtNum diam = (box[0] + box[1] + box[2])/3;

    // mju_scl3(lfrc, lvel, -mjPI*diam*diam*diam*m->opt.viscosity)
    B = -(mjtNum)mjPI*diam*diam*diam*m->opt.viscosity;
    for (int j=0; j < 3; j++) {
      if (mj_isSparse(m)) {
        addJTBJSparse(m, res, J, &B, 1, j, rownnz, rowadr, colind);
      } else {
        addJTBJ(m, d, res, J+j*nv, &B, 1);
      }
    }

    // mju_scl3(lfrc+3, lvel+3, -3.0*mjPI*diam*m->opt.viscosity);
    B = -3*(mjtNum)mjPI*diam*m->opt.viscosity;
    for (int j=0; j < 3; j++) {
      if (mj_isSparse(m)) {
        addJTBJSparse(m, res, J, &B, 1, 3+j, rownnz, rowadr, colind);
      } else {
        addJTBJ(m, d, res, J+3*nv+j*nv, &B, 1);
      }
    }
  }

  // add lift and drag force and torque
  if (m->opt.density > 0) {
    // lfrc[0] -= m->opt.density*box[0]*(box[1]*box[1]*box[1]*box[1]+box[2]*box[2]*box[2]*box[2])*
    //            mju_abs(lvel[0])*lvel[0]/64.0;
    B = -m->opt.density*box[0]*(box[1]*box[1]*box[1]*box[1]+box[2]*box[2]*box[2]*box[2])*
        2*mju_abs(lvel[0])/64;
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 0, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J, &B, 1);
    }

    // lfrc[1] -= m->opt.density*box[1]*(box[0]*box[0]*box[0]*box[0]+box[2]*box[2]*box[2]*box[2])*
    //            mju_abs(lvel[1])*lvel[1]/64.0;
    B = -m->opt.density*box[1]*(box[0]*box[0]*box[0]*box[0]+box[2]*box[2]*box[2]*box[2])*
        2*mju_abs(lvel[1])/64;
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 1, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J+nv, &B, 1);
    }

    // lfrc[2] -= m->opt.density*box[2]*(box[0]*box[0]*box[0]*box[0]+box[1]*box[1]*box[1]*box[1])*
    //            mju_abs(lvel[2])*lvel[2]/64.0;
    B = -m->opt.density*box[2]*(box[0]*box[0]*box[0]*box[0]+box[1]*box[1]*box[1]*box[1])*
        2*mju_abs(lvel[2])/64;
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 2, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J+2*nv, &B, 1);
    }

    // lfrc[3] -= 0.5*m->opt.density*box[1]*box[2]*mju_abs(lvel[3])*lvel[3];
    B = -m->opt.density*box[1]*box[2]*mju_abs(lvel[3]);
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 3, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J+3*nv, &B, 1);
    }

    // lfrc[4] -= 0.5*m->opt.density*box[0]*box[2]*mju_abs(lvel[4])*lvel[4];
    B = -m->opt.density*box[0]*box[2]*mju_abs(lvel[4]);
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 4, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J+4*nv, &B, 1);
    }

    // lfrc[5] -= 0.5*m->opt.density*box[0]*box[1]*mju_abs(lvel[5])*lvel[5];
    B = -m->opt.density*box[0]*box[1]*mju_abs(lvel[5]);
    if (mj_isSparse(m)) {
      addJTBJSparse(m, res, J, &B, 1, 5, rownnz, rowadr, colind);
    } else {
      addJTBJ(m, d, res, J+5*nv, &B, 1);
    }
  }

  mj_freeStack(d);
}


//------------------------- derivatives of passive forces ------------------------------------------

// add (d qfrc_passive / d qvel) to qDeriv
void mjd_passive_vel(const mjModel* m, mjData* d) {
  // all disabled: nothing to add
  if (mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER)) {
    return;
  }

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  // fluid drag model, either body-level (inertia box) or geom-level (ellipsoid)
  if (m->opt.viscosity > 0 || m->opt.density > 0) {
    for (int b=0; b < nbody; b++) {
      int i = sleep_filter ? d->body_awake_ind[b] : b;

      if (m->body_mass[i] < mjMINVAL) {
        continue;
      }

      int use_ellipsoid_model = 0;
      // if any child geom uses the ellipsoid model, inertia-box model is disabled for parent body
      for (int j=0; j < m->body_geomnum[i] && use_ellipsoid_model == 0; j++) {
        const int geomid = m->body_geomadr[i] + j;
        use_ellipsoid_model += (m->geom_fluid[mjNFLUID*geomid] > 0);
      }
      if (use_ellipsoid_model) {
        mjd_ellipsoidFluid(m, d, d->qDeriv, i, /*flg_dragonly=*/0);
      } else {
        mjd_inertiaBoxFluid(m, d, d->qDeriv, i);
      }
    }
  }

  // disabled: nothing to add
  if (mjDISABLED(mjDSBL_DAMPER)) {
    return;
  }

  // dof damping
  int nv = m->nv;
  int nv_awake = sleep_filter ? d->nv_awake : nv;
  for (int j = 0; j < nv_awake; j++) {
    int i = sleep_filter ? d->dof_awake_ind[j] : j;
    mjtNum v = d->qvel[i];
    mjtNum poly[mjNPOLY];
    mju_copy(poly, m->dof_dampingpoly + mjNPOLY*i, mjNPOLY);
    mjtNum damping = m->dof_damping[i] + mj_actuatorDamping(m, mjOBJ_JOINT, m->dof_jntid[i], poly);
    int adr = m->D_rowadr[i] + m->D_diag[i];
    d->qDeriv[adr] -= mjd_xPolyForce(damping, poly, v, mjNPOLY, 1);
  }

  // flex_edgedamping and flex_viscosity are intentionally omitted: qDeriv uses tree-only D
  // sparsity, which drops off-diagonal blocks between flexcomp vertex trees and would break
  // translational invariance (and angular momentum conservation for central SPH viscosity)

  // tendon damping
  int ntendon = m->ntendon;
  for (int i=0; i < ntendon; i++) {
    // skip tendon in one or two sleeping trees
    if (sleep_filter) {
      int treenum = m->tendon_treenum[i];
      int id1 = m->tendon_treeid[2*i];
      if (treenum == 1 && !d->tree_awake[id1]) continue;
      int id2 = m->tendon_treeid[2*i+1];
      if (treenum == 2 && !d->tree_awake[id1] && !d->tree_awake[id2]) continue;
    }

    // exclude tendons spanning multiple kinematic branches (outside D sparsity)
    if (!isSingleChain(m->dof_parentid, m->ten_J_colind + m->ten_J_rowadr[i],
                       m->ten_J_rownnz[i])) {
      continue;
    }

    mjtNum B, dTdv;
    if (mj_tendonCable(m, d, i, NULL, NULL, NULL, NULL, &dTdv)) {
      B = -dTdv;
    } else {
      mjtNum v = d->ten_velocity[i];
      mjtNum poly[mjNPOLY];
      mju_copy(poly, m->tendon_dampingpoly+mjNPOLY*i, mjNPOLY);
      mjtNum damping = m->tendon_damping[i] + mj_actuatorDamping(m, mjOBJ_TENDON, i, poly);
      B = -mjd_xPolyForce(damping, poly, v, mjNPOLY, 1);
    }

    if (!B) {
      continue;
    }

    // add sparse
    addJTBJSparse(m, d->qDeriv, d->ten_J, &B, 1, i,
                  m->ten_J_rownnz, m->ten_J_rowadr, m->ten_J_colind);
  }
}


//------------------------- main entry points ------------------------------------------------------

// analytical derivative of smooth forces w.r.t velocities:
//   d->qDeriv = d (qfrc_actuator + qfrc_passive - [qfrc_bias]) / d qvel
//   requires valid d->crb (computed by mj_crb) when flg_bias is nonzero
void mjd_smooth_vel(const mjModel* m, mjData* d, int flg_bias) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;

  // clear qDeriv
  if (!sleep_filter) {
    mju_zero(d->qDeriv, m->nD);
  } else {
    mju_zeroSparse(d->qDeriv, m->D_rownnz, m->D_rowadr, d->dof_awake_ind, d->nv_awake);
  }

  // qDeriv += d qfrc_actuator / d qvel
  mjd_actuator_vel(m, d);

  // qDeriv += d qfrc_passive / d qvel
  mjd_passive_vel(m, d);

  // qDeriv -= d qfrc_bias / d qvel; optional
  if (flg_bias) {
    mjd_rne_vel(m, d);
  }
}
