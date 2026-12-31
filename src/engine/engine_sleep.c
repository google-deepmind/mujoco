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

#include "engine/engine_sleep.h"

#include <stddef.h>
#include <stdio.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_memory.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"


//-------------------------------- update ----------------------------------------------------------

// compute sleeping arrays from tree_asleep, if flg_staticawake is set treat static bodies as awake
void mj_updateSleepInit(const mjModel* m, mjData* d, int flg_staticawake) {
  int ntree = m->ntree, nbody = m->nbody, nv = m->nv;

  // input arrays
  const int* tree_asleep   = d->tree_asleep;  // sleep state source of truth
  const int* body_treeid   = m->body_treeid;
  const int* body_parentid = m->body_parentid;
  const int* body_rootid   = m->body_rootid;
  const int* body_mocapid  = m->body_mocapid;
  const int* dof_bodyid    = m->dof_bodyid;

  // output arrays
  int* tree_awake        = d->tree_awake;
  int* body_awake        = d->body_awake;
  int* dof_awake_ind     = d->dof_awake_ind;
  int* body_awake_ind    = d->body_awake_ind;
  int* parent_awake_ind  = d->parent_awake_ind;

  // tree_awake
  int ntree_awake = 0;
  for (int i=0; i < ntree; i++) {
    tree_awake[i] = tree_asleep[i] < 0;
    ntree_awake += tree_awake[i];
  }
  d->ntree_awake = ntree_awake;

  // {body,parent}_awake_ind
  int nbody_awake = 0;
  int nparent_awake = 0;
  for (int i=0; i < nbody; i++) {
    // static body
    if (body_treeid[i] < 0) {
      if (body_mocapid[body_rootid[i]] >= 0) {
        // mocap bodies are always awake
        body_awake[i] = mjS_AWAKE;
      } else {
        // mark static body unless flg_staticawake is set
        body_awake[i] = flg_staticawake ? mjS_AWAKE : mjS_STATIC;
      }
    }

    // dynamic body
    else {
      body_awake[i] = tree_awake[body_treeid[i]] ? mjS_AWAKE : mjS_ASLEEP;
    }

    // body_awake_ind: list of awake and static bodies
    if (body_awake[i] != mjS_ASLEEP) {
      body_awake_ind[nbody_awake++] = i;
    }

    // parent_awake_ind: list of bodies with awake or static parents
    if (i && body_awake[body_parentid[i]] != mjS_ASLEEP) {
      parent_awake_ind[nparent_awake++] = i;
    }
  }
  d->nbody_awake = nbody_awake;
  d->nparent_awake = nparent_awake;

  // dof_awake_ind: list of awake degrees of freedom
  int nv_awake = 0;
  for (int i=0; i < nv; i++) {
    int bodyid = dof_bodyid[i];
    if (body_treeid[bodyid] >= 0 && body_awake[bodyid] == mjS_AWAKE) {
      dof_awake_ind[nv_awake++] = i;
    }
  }
  d->nv_awake = nv_awake;
}


// compute sleep arrays from tree_asleep
void mj_updateSleep(const mjModel* m, mjData* d) {
  mj_updateSleepInit(m, d, /*flg_staticawake=*/0);
}


//-------------------------------- utilities -------------------------------------------------------

// return 1 if the weighted infinity norm of vec is smaller than tol, 0 otherwise
static int isSmaller(const mjtNum* vec, const mjtNum* weight, int n, mjtNum tol) {
  mjtNum max = 0;
  for (int i=0; i < n; i++) {
    max = mju_max(max, weight[i] * mju_abs(vec[i]));
    if (max >= tol) {
      return 0;
    }
  }
  return 1;
}


// return 1 if n mjtNum elements are all-zero bytes (preserves mju_isZeroByte -0.0 semantics)
static inline int isZeroNum(const mjtNum* ptr, int n) {
  const unsigned char* bytes = (const unsigned char*) ptr;
  return mju_isZeroByte(bytes, (size_t)n * sizeof(mjtNum));
}


// return total body slots for flex f (vertices/nodes plus twist-rod edges)
//   writes vertex/node slice to *bodyid and its length to *num
static int flexBodySlice(const mjModel* m, int f, const int** bodyid, int* num) {
  if (m->flex_interp[f]) {
    *bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
    *num = m->flex_nodenum[f];
  } else {
    *bodyid = m->flex_vertbodyid + m->flex_vertadr[f];
    *num = m->flex_vertnum[f];
  }
  int nedge = mj_rodHasTwist(m, f) ? (int)m->flex_bending[m->flex_bendingadr[f]] + 1 : 0;
  return *num + nedge;
}


// return idx-th body id of flex f across vertices/nodes [0, num) and twist joints [num, total)
static inline int flexBodyAt(const mjModel* m, int f, const int* bodyid, int num, int idx) {
  if (idx < num) {
    return bodyid[idx];
  }
  int jnt = mj_rodChainTwistJnt(m, f, idx - num);
  return jnt >= 0 ? m->jnt_bodyid[jnt] : -1;
}


// return 1 if tree i can sleep, 0 otherwise
static int treeCanSleep(const mjModel* m, const mjData* d, int i, mjtNum tol) {
  // check sleep policy
  if (m->tree_sleep_policy[i] == mjSLEEP_NEVER ||
      m->tree_sleep_policy[i] == mjSLEEP_AUTO_NEVER) {
    return 0;
  }

  // check xfrc_applied
  int adr = m->tree_bodyadr[i];
  int num = m->tree_bodynum[i];
  if (!isZeroNum(d->xfrc_applied+6*adr, 6*num)) {
    return 0;
  }

  // check qfrc_applied
  adr = m->tree_dofadr[i];
  num = m->tree_dofnum[i];
  if (!isZeroNum(d->qfrc_applied+adr, num)) {
    return 0;
  }

  // check qvel
  if (tol) {
    return isSmaller(d->qvel+adr, m->dof_length+adr, num, tol);
  } else {
    return isZeroNum(d->qvel+adr, num);
  }
}


// return the first tree in the sleep cycle that starts at i, -1 if error
int mj_sleepCycle(const int* tree_asleep, int ntree, int i) {
  if (i < 0 || i >= ntree) {
    return -1;  // index i out of bounds
  }

  int smallest = i;
  int current = i;
  int count = 0;

  do {
    if (count > ntree) {
      return -1;  // cycle detection failed (too many steps)
    }

    int next = tree_asleep[current];

    if (next < 0 || next >= ntree) {
      return -1;  // next index out of bounds
    }

    if (next < smallest) {
      smallest = next;
    }

    current = next;
    count++;
  } while (current != i);

  return smallest;
}


//-------------------------------- wake ------------------------------------------------------------

// helper for pluralizing in log messages
static inline const char* plural(int n) {
  return n > 1 ? "s" : "";
}

#ifndef MJ_DISABLE_DEBUG_TRACING
// append formatted text to buf[pos..sizeof(buf)-1], clamping pos on truncation
#define MJ_APPEND_BUF(buf, pos, ...)                                        \
  do {                                                                      \
    if ((pos) < (int)sizeof(buf) - 1) {                                     \
      int n_ = snprintf((buf) + (pos), sizeof(buf) - (pos), __VA_ARGS__);   \
      if (n_ > 0) {                                                         \
        (pos) = mjMIN((int)sizeof(buf) - 1, (pos) + n_);                    \
      }                                                                     \
    }                                                                       \
  } while (0)


// emit debug trace message listing woke (reason != NULL) or slept tree indices
static void logSleepTrees(const int* trees, int n, mjtNum time,
                          const char* reason, const char* func) {
  char buf[1024] = "";
  int pos = 0;
  if (reason) {
    MJ_APPEND_BUF(buf, pos, "t=%6.3g, woke due to %s tree%s ", time, reason, plural(n));
  } else {
    MJ_APPEND_BUF(buf, pos, "t=%6.2g, slept tree%s ", time, plural(n));
  }
  for (int j=0; j < n; j++) {
    MJ_APPEND_BUF(buf, pos, "%d%s", trees[j], (j == n - 1) ? "" : " ");
  }
  mjLogMessage msg = {.level = mjLOG_DEBUG, .topic = mjTOPIC_SLEEP, .func = func};
  mju_strncpy(msg.subject, buf, sizeof(msg.subject));
  mju_message(&msg);
}
#endif


// wake tree i and its associated cycle, return number of woke trees
int mj_wakeIsland(int* tree_asleep, int ntree, int i, int wakeval,
                  const char* reason, mjtNum time) {
  int nwoke = 0;

  // i is invalid; SHOULD NOT OCCUR
  if (i < 0 || i >= ntree) {
    mjERROR("invalid tree %d", i);
    return nwoke;
  }

  // tree i already awake: keep the more negative countdown (longer awake time)
  int asleep_val = tree_asleep[i];
  if (asleep_val < 0) {
    tree_asleep[i] = mjMIN(wakeval, asleep_val);
    return nwoke;
  }

  // tree i asleep: wake up tree and its island cycle
  else {
    int current = i;
    int woke_trees[1024];  // buffer for woke tree indices
    do {
      // get the index of the next tree in the cycle
      int next = tree_asleep[current];

      // next is invalid; SHOULD NOT OCCUR
      if (next < 0 || next >= ntree) {
        mjERROR("invalid sleep state index %d when waking tree %d", next, i);
        return 0;
      }

      // wake the current tree, record index, increment and advance to next
      tree_asleep[current] = wakeval;
      if (nwoke < 1024) woke_trees[nwoke] = current;
      nwoke++;
      current = next;
    } while (current != i && nwoke < ntree);

    // did not come back to tree i, not a cycle; SHOULD NOT OCCUR
    if (current != i) {
      mjERROR("tree %d is not in a cycle", i);
      return 0;
    }

#ifndef MJ_DISABLE_DEBUG_TRACING
    if (reason && mju_isTopicEnabled(mjTOPIC_SLEEP)) {
      logSleepTrees(woke_trees, mjMIN(nwoke, 1024), time, reason, __func__);
    }
#endif
  }

  return nwoke;
}


static const int kAwake = -(1+mjMINAWAKE);  // tree_asleep value for fully awake tree


// return 1 if an active equality constraint couples the trees of flex f
static int flexHasActiveEquality(const mjModel* m, const mjData* d, int f) {
  if (!m->flex_edgeequality[f] || mjDISABLED(mjDSBL_EQUALITY)) {
    return 0;
  }
  for (int i=0; i < m->neq; i++) {
    if (d->eq_active[i] && m->eq_obj1id[i] == f &&
        (m->eq_type[i] == mjEQ_FLEX || m->eq_type[i] == mjEQ_FLEXSTRAIN)) {
      return 1;
    }
  }
  return 0;
}


// return 1 if flex f has vertices or nodes in more than one tree
static int flexSpansTrees(const mjModel* m, int f) {
  const int* bodyid;
  int num, first = -1;
  int total = flexBodySlice(m, f, &bodyid, &num);
  for (int j=0; j < total; j++) {
    int b = flexBodyAt(m, f, bodyid, num, j);
    int t = b >= 0 ? m->body_treeid[b] : -1;
    if (t >= 0 && first >= 0 && t != first) {
      return 1;
    }
    first = t >= 0 ? t : first;
  }
  return 0;
}


// flexes not coupled by an active equality or by the metric cannot sleep, since their trees would
// fall asleep one by one: wake sleeping trees and reset awake countdowns
static int wakeUncoupledFlex(const mjModel* m, mjData* d, int flg_wake) {
  int nwoke = 0, is_metric = mj_isMetric(m);
  for (int f = 0; f < m->nflex; f++) {
    int is_elastic = mj_effFlexPossible(m, f) || mj_flexHasPressure(m, f);
    if ((is_metric && is_elastic) || flexHasActiveEquality(m, d, f)) {
      continue;
    }

    // a constraint-free flex in a single tree cannot be partly asleep: respect the sleep policy
    if (!is_elastic && !flexSpansTrees(m, f)) {
      continue;
    }
    const int* bodyid;
    int num;
    int total = flexBodySlice(m, f, &bodyid, &num);
    for (int j = 0; j < total; j++) {
      int b = flexBodyAt(m, f, bodyid, num, j);
      int t = b >= 0 ? m->body_treeid[b] : -1;
      if (t < 0) {
        continue;
      }
      if (d->tree_asleep[t] >= 0) {
        if (flg_wake) {
          nwoke += mj_wakeIsland(d->tree_asleep, m->ntree, t, kAwake, "perturbation", d->time);
        }
      } else {
        d->tree_asleep[t] = kAwake;
      }
    }
  }
  return nwoke;
}


// wake all sleeping trees of flex f if any dynamic tree is awake, return number of woke trees;
// if use_asleep is set, read live tree_asleep (< 0) instead of the pre-call tree_awake snapshot;
// if has_asleep is non-NULL, set *has_asleep = 1 when flex f remains completely asleep
static int wakeFlexTrees(const mjModel* m, mjData* d, int f, const char* reason,
                         int use_asleep, int* has_asleep) {
  const int* bodyid;
  int num;
  int total = flexBodySlice(m, f, &bodyid, &num);

  // check if any dynamic tree is awake and track most-awake countdown and first sleeping index
  int any_awake = 0, wakeval = 0, first_asleep = -1;
  for (int j=0; j < total; j++) {
    int b = flexBodyAt(m, f, bodyid, num, j);
    int treeid = b >= 0 ? m->body_treeid[b] : -1;
    if (treeid < 0) {
      continue;
    }
    int asleep = d->tree_asleep[treeid];
    int awake = use_asleep ? (asleep < 0) : d->tree_awake[treeid];
    if (awake) {
      any_awake = 1;
      wakeval = mjMIN(wakeval, asleep);
    } else if (first_asleep < 0) {
      first_asleep = j;
    }
  }

  // flex remains completely asleep
  if (!any_awake) {
    if (has_asleep && first_asleep >= 0) {
      *has_asleep = 1;
    }
    return 0;
  }

  // all dynamic trees are already awake
  if (first_asleep < 0) {
    return 0;
  }

  // wake all sleeping islands spanned by the flex
  int nwoke = 0;
  for (int j=first_asleep; j < total; j++) {
    int b = flexBodyAt(m, f, bodyid, num, j);
    int treeid = b >= 0 ? m->body_treeid[b] : -1;
    if (treeid >= 0 && d->tree_asleep[treeid] >= 0) {
      nwoke += mj_wakeIsland(d->tree_asleep, m->ntree, treeid, wakeval, reason, d->time);
    }
  }
  return nwoke;
}


// under metric integrators, wake all sleeping trees of any partially-awake metric-coupled flex
// (and, when flg_eq is set, active flex equalities), return number of woke trees
// (mirrors mj_island's flex tree union so metric rows never couple awake and sleeping DOFs)
static int wakeMetricFlex(const mjModel* m, mjData* d, int flg_eq) {
  if (!mj_isMetric(m)) {
    return 0;
  }
  int nwoke = 0, pass, any_asleep;
  do {
    pass = 0;
    any_asleep = 0;
    for (int f=0; f < m->nflex; f++) {
      if (mj_effFlexPossible(m, f) || mj_flexHasPressure(m, f)) {
        pass += wakeFlexTrees(m, d, f, "flex metric", /*use_asleep=*/1, &any_asleep);
      }
    }
    if (flg_eq) {
      for (int i=0; i < m->neq; i++) {
        if (d->eq_active[i] &&
            (m->eq_type[i] == mjEQ_FLEX || m->eq_type[i] == mjEQ_FLEXSTRAIN)) {
          pass += wakeFlexTrees(m, d, m->eq_obj1id[i], "flex equality",
                                /*use_asleep=*/1, &any_asleep);
        }
      }
    }
    nwoke += pass;
  } while (pass && any_asleep);
  return nwoke;
}


// wake sleeping trees due to changes by user, return number of woke trees
int mj_wakePerturbed(const mjModel* m, mjData* d) {
  int ntree = m->ntree, nwoke = 0;

  // sleep disabled
  if (!mjENABLED(mjENBL_SLEEP)) {
    // sleep disabled but some trees still asleep: wake all
    if (d->ntree_awake < ntree) {
      mju_fillInt(d->tree_asleep, kAwake, ntree);
    }
    return ntree - d->ntree_awake;
  }

  // wake sleeping flexes which are not coupled by an equality or by the metric
  if (d->ntree_awake < ntree) {
    nwoke += wakeUncoupledFlex(m, d, /*flg_wake=*/1);
  }

  // sweep over trees, wake if required
  int any_awake = 0, any_asleep = 0;
  for (int i=0; i < ntree; i++) {
    int asleep = d->tree_asleep[i] >= 0;

    // awake: nothing to do
    if (!asleep) {
      any_awake = 1;
      continue;
    }

    // if awake flag disagrees with tree_asleep or tree cannot sleep: wake up
    if (d->tree_awake[i] || !treeCanSleep(m, d, i, 0)) {
      nwoke += mj_wakeIsland(d->tree_asleep, ntree, i, kAwake, "perturbation", d->time);
      any_awake = 1;
    } else {
      any_asleep = 1;
    }
  }

  // wake metric-coupled flexes as a unit after user perturbations
  if (m->nflex && any_awake && any_asleep) {
    nwoke += wakeMetricFlex(m, d, /*flg_eq=*/0);
  }

  return nwoke;
}


// wake sleeping trees with collision contact, return number of woke trees
int mj_wakeCollision(const mjModel* m, mjData* d) {
  int ntree = m->ntree, ncon = d->ncon, nwoke = 0;

  if (!mjENABLED(mjENBL_SLEEP)) {
    return nwoke;
  }

  // sweep over contacts, wake trees if required
  for (int i=0; i < ncon; i++) {
    const mjContact* con = d->contact + i;

    // resolve body on each side
    int b1 = con->geom[0] >= 0 ? m->geom_bodyid[con->geom[0]] : mj_flexBody(m, con, 0);
    int b2 = con->geom[1] >= 0 ? m->geom_bodyid[con->geom[1]] : mj_flexBody(m, con, 1);

    int tree1 = m->body_treeid[b1];
    int tree2 = m->body_treeid[b2];

    // contact with a dof-less body: wake if it is marked awake (mocap), otherwise nothing to do
    if (tree1 < 0 || tree2 < 0) {
      int tree = tree1 < 0 ? tree2 : tree1;
      int b = tree1 < 0 ? b1 : b2;
      if (tree >= 0 && !d->tree_awake[tree] && d->body_awake[b] == mjS_AWAKE) {
        nwoke += mj_wakeIsland(d->tree_asleep, ntree, tree, kAwake, "mocap contact with", d->time);
      }
      continue;
    }

    int awake1 = d->tree_awake[tree1];
    int awake2 = d->tree_awake[tree2];

    // both trees awake, nothing to do
    if (awake1 && awake2) {
      continue;
    }

    // both trees asleep; SHOULD NOT OCCUR
    if (!awake1 && !awake2) {
      mjERROR("contact between sleeping bodies %d and %d", b1, b2);
    }

    // wake sleeping tree
    int sleeping_tree = awake1 ? tree2 : tree1;
    int wakeval = awake1 ? d->tree_asleep[tree1] : d->tree_asleep[tree2];
    nwoke += mj_wakeIsland(d->tree_asleep, ntree, sleeping_tree, wakeval, "contact", d->time);
  }

  // wake metric-coupled flexes as a unit after collision wakes
  if (nwoke && m->nflex && d->ntree_awake + nwoke < ntree) {
    nwoke += wakeMetricFlex(m, d, /*flg_eq=*/0);
  }

  return nwoke;
}


// return 1 if two-tree tendon i has an active capstan bend bridging awake and sleeping trees
static mjNOINLINE int tendonHasActiveCapstan(const mjModel* m, const mjData* d, int i) {
  int capnum = m->tendon_capnum[i];
  if (capnum <= 0 ||
      d->tree_awake[m->tendon_treeid[2*i]] == d->tree_awake[m->tendon_treeid[2*i+1]]) {
    return 0;
  }
  int capadr = m->tendon_capadr[i];
  int slipadr = m->tendon_slipadr[i], nnz = m->ten_J_rownnz[i];
  for (int b=0; b < capnum; b++) {
    if (d->cap_beta[capadr+b] > 0 && nnz > 0 &&
        !mju_isZero(d->ten_Jslip + slipadr + b*nnz, nnz)) {
      return 1;
    }
  }
  return 0;
}


// wake sleeping trees with a constrained or metric tendon to a waking tree
// return number of woke trees
int mj_wakeTendon(const mjModel* m, mjData* d) {
  int ntendon = m->ntendon, nwoke = 0;

  if (!mjENABLED(mjENBL_SLEEP)) {
    return nwoke;
  }

  // sweep over tendons, wake trees if required
  for (int i=0; i < ntendon; i++) {
    // skip tendons with less than two trees
    int treenum = m->tendon_treenum[i];
    if (treenum < 2) {
      continue;
    }

    // skip tendons that are not constrained or do not affect the discrete metric
    int has_limit = !mjDISABLED(mjDSBL_CONSTRAINT) && !mjDISABLED(mjDSBL_LIMIT) &&
                    (treenum == 2) && mj_tendonLimit(m, d->ten_length, i);
    int has_capstan = 0;
    if (m->ncap > 0 && !mjDISABLED(mjDSBL_CONSTRAINT) && !mjDISABLED(mjDSBL_FRICTIONLOSS) &&
        treenum == 2) {
      has_capstan = tendonHasActiveCapstan(m, d, i);
    }
    int has_eff = m->flg_efficiency && mj_actuatorHasEfficiency(m, mjOBJ_TENDON, i);
    int has_friction = !mjDISABLED(mjDSBL_CONSTRAINT) && !mjDISABLED(mjDSBL_FRICTIONLOSS) &&
                       (treenum == 2) &&
                       (m->tendon_frictionloss[i] > 0 || has_capstan || has_eff);
    int is_constraint = has_limit || has_friction;
    int is_metric = mj_isMetric(m) && mj_effTendonPossible(m, i);
    if (!is_constraint && !is_metric) {
      continue;
    }

    // two-tree tendon
    if (treenum == 2) {
      int tree1 = m->tendon_treeid[2*i];
      int tree2 = m->tendon_treeid[2*i+1];
      int awake1 = d->tree_awake[tree1];
      int awake2 = d->tree_awake[tree2];
      if (awake1 != awake2) {
        int sleeping_tree = awake1 ? tree2 : tree1;
        int wakeval = awake1 ? d->tree_asleep[tree1] : d->tree_asleep[tree2];
        const char* reason = is_constraint ? "tendon constraint" : "tendon metric";
        nwoke += mj_wakeIsland(d->tree_asleep, m->ntree, sleeping_tree, wakeval, reason, d->time);
      }
    }

    // multi-tree tendon (> 2 trees): wake all sleeping trees if any tree is awake
    else {
      int any_awake = 0, wakeval = 0;
      int start = m->ten_J_rowadr[i];
      int end = start + m->ten_J_rownnz[i];
      for (int j=start; j < end; j++) {
        int tree = m->dof_treeid[m->ten_J_colind[j]];
        if (d->tree_awake[tree]) {
          any_awake = 1;
          wakeval = mjMIN(wakeval, d->tree_asleep[tree]);
        }
      }
      if (any_awake) {
        for (int j=start; j < end; j++) {
          int tree = m->dof_treeid[m->ten_J_colind[j]];
          if (d->tree_asleep[tree] >= 0) {
            nwoke += mj_wakeIsland(d->tree_asleep, m->ntree, tree, wakeval, "tendon metric",
                                   d->time);
          }
        }
      }
    }
  }

  // wake metric-coupled flexes as a unit after tendon wakes
  if (nwoke && m->nflex && d->ntree_awake + nwoke < m->ntree) {
    nwoke += wakeMetricFlex(m, d, /*flg_eq=*/0);
  }

  return nwoke;
}


// wake sleeping trees with an equality or metric-coupled flex to a waking tree,
// return number of woke trees
int mj_wakeEquality(const mjModel* m, mjData* d) {
  int neq = m->neq, nwoke = 0;

  if (!mjENABLED(mjENBL_SLEEP)) {
    return nwoke;
  }

  // sweep over equalities, wake trees if required
  for (int i=0; i < neq; i++) {
    // skip inactive
    if (!d->eq_active[i]) continue;

    mjtEq eqtype = m->eq_type[i];
    int id1 = m->eq_obj1id[i];
    int id2 = m->eq_obj2id[i];
    int tree1, tree2;
    int body1 = -1, body2 = -1;

    switch (eqtype) {
    case mjEQ_CONNECT:
    case mjEQ_WELD:
      if (m->eq_objtype[i] == mjOBJ_BODY) {
        body1 = id1;
        body2 = id2;
      } else {
        body1 = m->site_bodyid[id1];
        body2 = m->site_bodyid[id2];
      }
      tree1 = m->body_treeid[body1];
      tree2 = m->body_treeid[body2];
      break;

    case mjEQ_JOINT:
      body1 = id1 >= 0 ? m->jnt_bodyid[id1] : -1;
      body2 = id2 >= 0 ? m->jnt_bodyid[id2] : -1;
      tree1 = body1 >= 0 ? m->body_treeid[body1] : -1;
      tree2 = body2 >= 0 ? m->body_treeid[body2] : -1;
      break;

    case mjEQ_TENDON:
      mjERROR("tendon equality does not yet support sleeping");
      continue;

    case mjEQ_FLEX:
    case mjEQ_FLEXSTRAIN:
      nwoke += wakeFlexTrees(m, d, id1, "flex equality", /*use_asleep=*/0, NULL);
      continue;

    default:
      continue;
    }

    // get sleep state; dof-less bodies marked awake (mocap) count as awake
    mjtSleepState s1 = tree1 >= 0 ? (mjtSleepState)d->tree_awake[tree1]
                                  : (body1 >= 0 ? (mjtSleepState)d->body_awake[body1] : mjS_STATIC);
    mjtSleepState s2 = tree2 >= 0 ? (mjtSleepState)d->tree_awake[tree2]
                                  : (body2 >= 0 ? (mjtSleepState)d->body_awake[body2] : mjS_STATIC);

    // neither is asleep, nothing to do
    if (s1 != mjS_ASLEEP && s2 != mjS_ASLEEP) {
      continue;
    }

    // one is static, nothing to do
    if (s1 == mjS_STATIC || s2 == mjS_STATIC) {
      continue;
    }

    // equality within the same tree, nothing to do
    if (tree1 == tree2) {
      continue;
    }

    // both are asleep, wake if in different islands
    if (s1 == mjS_ASLEEP && s2 == mjS_ASLEEP) {
      int cycle1 = mj_sleepCycle(d->tree_asleep, m->ntree, tree1);
      int cycle2 = mj_sleepCycle(d->tree_asleep, m->ntree, tree2);
      if (cycle1 != cycle2) {
        int nwoke1 = mj_wakeIsland(d->tree_asleep, m->ntree, tree1, kAwake, "equality", d->time);
        int nwoke2 = mj_wakeIsland(d->tree_asleep, m->ntree, tree2, kAwake, "equality", d->time);

        nwoke += nwoke1 + nwoke2;
      }
      continue;
    }

    // one is asleep and one is awake, wake the sleeping tree
    int sleeping_tree = s1 == mjS_ASLEEP ? tree1 : tree2;
    nwoke += mj_wakeIsland(d->tree_asleep, m->ntree, sleeping_tree, kAwake, "equality", d->time);
  }

  // wake metric-coupled flexes as a unit after equality wakes
  if (m->nflex && d->ntree_awake + nwoke < m->ntree) {
    nwoke += wakeMetricFlex(m, d, /*flg_eq=*/1);
  }

  return nwoke;
}


//-------------------------------- sleep -----------------------------------------------------------

// put n trees to sleep (create cycle), set their velocity and acceleration to zero
static inline void mj_sleepTrees(const mjModel* m, mjData* d, const int* tree, int n) {
  for (int i=0; i < n; i++) {
    // create cycle
    int current = tree[i];
    int next = (i == n - 1) ? tree[0] : tree[i+1];
    if (d->tree_asleep[current] == -1) {
      d->tree_asleep[current] = next;
    }

    // SHOULD NOT OCCUR
    else if (d->tree_asleep[current] >= 0) {
      mjERROR("trying to sleep tree %d which is already asleep", current);
    } else {
      mjERROR("trying to sleep tree %d which is not ready to sleep", current);
    }

    // set tree velocity and acceleration to zero
    int adr = m->tree_dofadr[current];
    int num = m->tree_dofnum[current];
    mju_zero(d->qvel+adr, num);
    mju_zero(d->qacc+adr, num);
    mju_zero(d->cdof_dot+6*adr, 6*num);

    int badr = m->tree_bodyadr[current];
    int bnum = m->tree_bodynum[current];
    mju_zero(d->cvel+6*badr, 6*bnum);
  }

#ifndef MJ_DISABLE_DEBUG_TRACING
  if (mju_isTopicEnabled(mjTOPIC_SLEEP)) {
    logSleepTrees(tree, n, d->time, /*reason=*/NULL, __func__);
  }
#endif
}


// put trees to sleep according to tolerance, return number of slept trees
int mj_sleep(const mjModel* m, mjData* d) {
  int ntree = m->ntree, nisland = d->nisland, nslept = 0;

  // sleep disabled: nothing to do
  if (!mjENABLED(mjENBL_SLEEP)) {
    return nslept;
  }

  // have constraints but no island structure: can't sleep
  if (d->nefc && !nisland) {
    return nslept;
  }

  // sweep over awake trees, increment tree_asleep if under tolerance
  for (int i=0; i < ntree; i++) {
    // skip sleeping tree
    if (d->tree_asleep[i] >= 0) {
      continue;
    }

    // increment tree_asleep if tree can sleep, otherwise wake up
    if (treeCanSleep(m, d, i, m->opt.sleep_tolerance)) {
      d->tree_asleep[i] += (d->tree_asleep[i] < -1);
    } else {
      d->tree_asleep[i] = kAwake;
    }
  }

  // prevent trees of flexes not coupled by an equality or by the metric from sleeping
  wakeUncoupledFlex(m, d, /*flg_wake=*/0);

  // sweep over islands, put to sleep if all trees are under tolerance
  for (int i=0; i < nisland; i++) {
    // check if all trees in the island can sleep
    int can_sleep = 1;
    int start = d->island_itreeadr[i];
    int end = start + d->island_ntree[i];
    for (int j=start; j < end; j++) {
      int tree_asleep = d->tree_asleep[d->map_itree2tree[j]];
      if (tree_asleep < -1) {
        can_sleep = 0;
        break;
      }

      // sleeping tree in an island; SHOULD NOT OCCUR
      else if (tree_asleep >= 0) {
        mjERROR("found sleeping tree %d in island %d", d->map_itree2tree[j], i);
      }
    }

    // put island to sleep
    if (can_sleep) {
      const int* tree = d->map_itree2tree + start;
      int n = d->island_ntree[i];
      mj_sleepTrees(m, d, tree, n);
      nslept += n;
    }
  }

  // sleep unconstrained trees (with or without island structure)
  int start = nisland ? d->island_itreeadr[nisland-1] + d->island_ntree[nisland-1] : 0;
  for (int j=start; j < ntree; j++) {
    int i = nisland ? d->map_itree2tree[j] : j;
    if (d->tree_asleep[i] == -1) {
      mj_sleepTrees(m, d, &i, 1);
      nslept++;
    }
  }

  return nslept;
}


//-------------------------------- sleep state -----------------------------------------------------

// populate up to two body ids targeted by non-tendon actuator i (unused slots set to -1)
static void actuatorBodies(const mjModel* m, int i, int body[2]) {
  int trnid = m->actuator_trnid[2*i];
  int trnid2 = m->actuator_trnid[2*i+1];
  body[0] = -1;
  body[1] = -1;

  switch ((mjtTrn) m->actuator_trntype[i]) {
  case mjTRN_JOINT:
  case mjTRN_JOINTINPARENT:
    body[0] = m->jnt_bodyid[trnid];
    break;

  case mjTRN_SLIDERCRANK:
  case mjTRN_SITE:
    body[0] = m->site_bodyid[trnid];
    if (trnid2 >= 0) {
      body[1] = m->site_bodyid[trnid2];
    }
    break;

  case mjTRN_SO3:
    if (trnid2 < 0) {
      body[0] = m->jnt_bodyid[trnid];
    } else {
      body[0] = m->site_bodyid[trnid];
      body[1] = m->site_bodyid[trnid2];
    }
    break;

  case mjTRN_BODY:
    body[0] = trnid;
    break;

  case mjTRN_UNDEFINED:
  default:
    break;
  }
}


// return sleep state of non-joint/non-tendon actuator i (outlined to keep mj_sleepState compact)
static mjNOINLINE mjtSleepState actuatorSleepStateOther(const mjModel* m, const mjData* d, int i) {
  int body[2];
  actuatorBodies(m, i, body);
  if (body[0] < 0) {
    return mjS_AWAKE;
  }
  mjtSleepState s = (mjtSleepState) d->body_awake[body[0]];
  if (body[1] >= 0) {
    mjtSleepState s2 = (mjtSleepState) d->body_awake[body[1]];
    s = mjMAX(s, s2);
    // slidercrank and two-site SO3 treat all-static targets as asleep
    if (s == mjS_STATIC &&
        (m->actuator_trntype[i] == mjTRN_SLIDERCRANK || m->actuator_trntype[i] == mjTRN_SO3)) {
      return mjS_ASLEEP;
    }
  }
  return s;
}


// return mjtObj referenced by equality i, or mjOBJ_UNKNOWN if unsupported for sleep
static mjtObj equalityObjType(const mjModel* m, int i) {
  switch ((mjtEq) m->eq_type[i]) {
  case mjEQ_CONNECT:
  case mjEQ_WELD:
    return (mjtObj) m->eq_objtype[i];
  case mjEQ_JOINT:
    return mjOBJ_JOINT;
  case mjEQ_TENDON:
    return mjOBJ_TENDON;
  case mjEQ_FLEX:
  case mjEQ_FLEXSTRAIN:
    return mjOBJ_FLEX;
  default:
    return mjOBJ_UNKNOWN;
  }
}


// return sleep state of equality i (outlined to keep mj_sleepState compact on simple-object paths)
static mjNOINLINE mjtSleepState equalitySleepState(const mjModel* m, const mjData* d, int i) {
  mjtObj objtype = equalityObjType(m, i);
  if (objtype == mjOBJ_UNKNOWN) {
    return mjS_AWAKE;
  }

  int id1 = m->eq_obj1id[i];
  int id2 = m->eq_obj2id[i];
  mjtSleepState s1 = (id1 >= 0) ? mj_sleepState(m, d, objtype, id1) : mjS_STATIC;
  mjtSleepState s2 = (id2 >= 0) ? mj_sleepState(m, d, objtype, id2) : mjS_STATIC;

  // return ASLEEP if both objects are asleep or static, AWAKE otherwise
  int neither_awake = (s1 != mjS_AWAKE && s2 != mjS_AWAKE);
  return neither_awake ? mjS_ASLEEP : mjS_AWAKE;
}


// return sleep state of kinematic subtree rooted at body i
static mjtSleepState subtreeSleepState(const mjModel* m, const mjData* d, int i) {
  // dynamic or mocap root shares sleep state with its entire subtree
  if (d->body_awake[i] != mjS_STATIC) {
    return (mjtSleepState) d->body_awake[i];
  }

  // bodies are in depth-first order: the subtree is contiguous after i
  int has_asleep = 0;
  for (int b = i + 1; b < m->nbody; b++) {
    int p = b;
    while (p > i) {
      p = m->body_parentid[p];
    }
    if (p != i) {
      break;
    }
    if (d->body_awake[b] == mjS_AWAKE) {
      return mjS_AWAKE;
    }
    if (d->body_awake[b] == mjS_ASLEEP) {
      has_asleep = 1;
    }
  }
  return has_asleep ? mjS_ASLEEP : mjS_STATIC;
}


// return sleep state of a camera or light (outlined to keep mj_sleepState compact)
static mjNOINLINE mjtSleepState camLightSleepState(const mjModel* m, const mjData* d,
                                                   int bodyid, int targetid, int mode) {
  mjtSleepState body = (mjtSleepState) d->body_awake[bodyid];
  if (body == mjS_AWAKE) {
    return mjS_AWAKE;
  }

  // combine body and target using mjS_STATIC < mjS_ASLEEP < mjS_AWAKE
  mjtSleepState target = mjS_STATIC;
  switch ((mjtCamLight) mode) {
  case mjCAMLIGHT_FIXED:
  case mjCAMLIGHT_TRACK:
    return body;
  case mjCAMLIGHT_TRACKCOM:
    return subtreeSleepState(m, d, bodyid);
  case mjCAMLIGHT_TARGETBODY:
    if (targetid >= 0) target = (mjtSleepState) d->body_awake[targetid];
    return mjMAX(body, target);
  case mjCAMLIGHT_TARGETBODYCOM:
    if (targetid >= 0) target = subtreeSleepState(m, d, targetid);
    return mjMAX(body, target);
  }
  return mjS_AWAKE;
}


// return sleep state of sensor i (AWAKE or ASLEEP, never STATIC; outlined from mj_sleepState)
static mjNOINLINE mjtSleepState sensorSleepState(const mjModel* m, const mjData* d, int i) {
  mjtSensor type = m->sensor_type[i];
  mjtObj objtype = m->sensor_objtype[i];
  mjtObj reftype = m->sensor_reftype[i];
  int objid = m->sensor_objid[i];
  int refid = m->sensor_refid[i];

  // special handling for specific sensor types
  switch (type) {

  // USER and PLUGIN sensors: always awake
  case mjSENS_USER:
  case mjSENS_PLUGIN:
    return mjS_AWAKE;

  // contact sensors with site specifiers: always awake
  case mjSENS_CONTACT:
    // site used to define a volume: always awake
    if (objtype == mjOBJ_SITE || reftype == mjOBJ_SITE) {
      return mjS_AWAKE;
    }
    break;

  // rangefinder output does not depend on sleep state: always awake
  case mjSENS_RANGEFINDER:
    return mjS_AWAKE;

  // tactile sensor: sleep iff parent geom is asleep (static geom stays awake)
  case mjSENS_TACTILE:
    return mj_sleepState(m, d, reftype, refid) == mjS_ASLEEP ? mjS_ASLEEP : mjS_AWAKE;

  default:
    break;
  }

  // get sleep state of the primary and reference objects
  mjtSleepState s_obj;
  if ((type == mjSENS_CONTACT && objtype == mjOBJ_XBODY) ||
      (type == mjSENS_INSIDESITE && objtype == mjOBJ_XBODY) ||
      (type == mjSENS_INSIDESITE && objtype == mjOBJ_BODY && objid > 0 &&
       m->body_mass[objid] < mjMINVAL && m->body_subtreemass[objid] >= mjMINVAL)) {
    s_obj = subtreeSleepState(m, d, objid);
  } else {
    s_obj = mj_sleepState(m, d, objtype, objid);
  }

  mjtSleepState s_ref;
  if (type == mjSENS_CONTACT && reftype == mjOBJ_XBODY) {
    s_ref = subtreeSleepState(m, d, refid);
  } else {
    s_ref = mj_sleepState(m, d, reftype, refid);
  }

  // special handling for UNKNOWN objects

  // if both are UNKNOWN, return AWAKE
  if (objtype == mjOBJ_UNKNOWN && reftype == mjOBJ_UNKNOWN) {
    return mjS_AWAKE;
  }

  // if one is UNKNOWN, return the other's sleep state (if STATIC, return AWAKE)
  if (objtype == mjOBJ_UNKNOWN) {
    return s_ref == mjS_ASLEEP ? mjS_ASLEEP : mjS_AWAKE;
  } else if (reftype == mjOBJ_UNKNOWN) {
    return s_obj == mjS_ASLEEP ? mjS_ASLEEP : mjS_AWAKE;
  }

  // if either object is awake, return AWAKE
  if (s_obj == mjS_AWAKE || s_ref == mjS_AWAKE) {
    return mjS_AWAKE;
  }

  // otherwise return ASLEEP
  return mjS_ASLEEP;
}


// return sleep state of flex i (outlined to keep mj_sleepState compact on simple-object paths)
static mjNOINLINE mjtSleepState flexSleepState(const mjModel* m, const mjData* d, int i) {
  // scan all dynamic bodies: awake if any is awake, asleep if all are asleep, else static
  const int* bodyid;
  int num;
  int total = flexBodySlice(m, i, &bodyid, &num);
  int has_asleep = 0;
  for (int j = 0; j < total; j++) {
    int b = flexBodyAt(m, i, bodyid, num, j);
    if (b >= 0 && m->body_treeid[b] >= 0) {
      if (d->body_awake[b] == mjS_AWAKE) {
        return mjS_AWAKE;
      }
      has_asleep = 1;
    }
  }
  return has_asleep ? mjS_ASLEEP : mjS_STATIC;
}


// outline error buffer so mj_sleepState stays stackless on hot paths
static mjNOINLINE mjtSleepState sleepStateError(mjtObj type) {
  const char* typename = mju_type2Str(type);
  if (typename) {
    mjERROR("unsupported object type '%s'", typename);
  } else {
    mjERROR("unsupported object type %d", type);
  }
  return mjS_AWAKE;
}


// return sleep state of object i
mjtSleepState mj_sleepState(const mjModel* m, const mjData* d, mjtObj type, int i) {
  switch (type) {

  // simple types
  case mjOBJ_BODY:
  case mjOBJ_XBODY:
    return (mjtSleepState) d->body_awake[i];
  case mjOBJ_JOINT:
    return mj_jointSleepState(m, d, i);
  case mjOBJ_SITE:
    return (mjtSleepState) d->body_awake[m->site_bodyid[i]];
  case mjOBJ_DOF:
    return mj_dofSleepState(m, d, i);
  case mjOBJ_GEOM:
    return (mjtSleepState) d->body_awake[m->geom_bodyid[i]];
  case mjOBJ_MESH:
    return mjS_STATIC;

  // complex types
  case mjOBJ_CAMERA:
    return camLightSleepState(m, d, m->cam_bodyid[i], m->cam_targetbodyid[i], m->cam_mode[i]);
  case mjOBJ_LIGHT:
    return camLightSleepState(m, d, m->light_bodyid[i], m->light_targetbodyid[i], m->light_mode[i]);
  case mjOBJ_EQUALITY:
    return equalitySleepState(m, d, i);
  case mjOBJ_TENDON:
    return mj_tendonSleepState(m, d, i);
  case mjOBJ_ACTUATOR: {
    // handle joint/tendon directly rather than calling mj_actuatorSleepState (which falls back
    // here for other transmission types, avoiding recursion and extra MJAPI exports)
    mjtTrn trntype = (mjtTrn) m->actuator_trntype[i];
    if (trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT) {
      return mj_jointSleepState(m, d, m->actuator_trnid[2*i]);
    }
    if (trntype == mjTRN_TENDON) {
      return mj_tendonSleepState(m, d, m->actuator_trnid[2*i]);
    }
    return actuatorSleepStateOther(m, d, i);
  }
  case mjOBJ_SENSOR:
    return sensorSleepState(m, d, i);
  case mjOBJ_FLEX:
    return flexSleepState(m, d, i);

  // undefined sleep state, return AWAKE
  case mjOBJ_UNKNOWN:
    return mjS_AWAKE;

  // unsupported
  default:
    return sleepStateError(type);
  }
}


// schedule sleeping tree (and its island cycle) to wake on the next position stage, or reset its
// sleep countdown if already awake; if visited is non-NULL, skip and mark trees already inspected;
// return newly scheduled tree count, or -1 on a corrupt cycle
static int wakeTree(const mjModel* m, mjData* d, int tree, int* visited) {
  int ntree = m->ntree;
  if (tree < 0 || tree >= ntree || (visited && visited[tree])) {
    return 0;
  }

  // already awake: reset sleep countdown
  if (d->tree_asleep[tree] < 0) {
    if (visited) {
      visited[tree] = 1;
    }
    if (d->tree_asleep[tree] > kAwake) {
      d->tree_asleep[tree] = kAwake;
    }
    return 0;
  }

  // traverse sleeping cycle to count trees and detect an already-pending wake
  int current = tree;
  int count = 0;
  int already_waking = 0;
  do {
    int next = d->tree_asleep[current];
    if (next < 0 || next >= ntree) {
      return -1;
    }
    if (visited) {
      visited[current] = 1;
    }
    if (!already_waking && (d->tree_awake[current] || !treeCanSleep(m, d, current, 0))) {
      already_waking = 1;
    }
    current = next;
    count++;
  } while (current != tree && count < ntree);

  if (current != tree) {
    return -1;
  }

  // mark via -0.0 in qvel (documented wake sentinel); treeCanSleep already verified zero qvel
  if (!already_waking && m->tree_dofnum[tree] > 0) {
    d->qvel[m->tree_dofadr[tree]] = -(mjtNum) 0.0;
    return count;
  }
  return 0;
}


// return number of elements for a wakeable object type, or -1 if unsupported
static int wakeObjectCount(const mjModel* m, mjtObj type) {
  switch (type) {
  case mjOBJ_BODY:
  case mjOBJ_XBODY:    return m->nbody;
  case mjOBJ_JOINT:    return m->njnt;
  case mjOBJ_DOF:      return m->nv;
  case mjOBJ_GEOM:     return m->ngeom;
  case mjOBJ_SITE:     return m->nsite;
  case mjOBJ_FLEX:     return m->nflex;
  case mjOBJ_EQUALITY: return m->neq;
  case mjOBJ_TENDON:   return m->ntendon;
  case mjOBJ_ACTUATOR: return m->nactuator;
  default:             return -1;
  }
}


// schedule tree(s) associated with validated object (type, id); return newly scheduled count or -1
static int wakeObject(const mjModel* m, mjData* d, mjtObj type, int id) {
  int nwoke = 0;

  switch (type) {
  case mjOBJ_BODY:  // same as XBODY
  case mjOBJ_XBODY:
    return wakeTree(m, d, m->body_treeid[id], NULL);

  case mjOBJ_JOINT:
    return wakeTree(m, d, m->body_treeid[m->jnt_bodyid[id]], NULL);

  case mjOBJ_DOF:
    return wakeTree(m, d, m->dof_treeid[id], NULL);

  case mjOBJ_GEOM:
    return wakeTree(m, d, m->body_treeid[m->geom_bodyid[id]], NULL);

  case mjOBJ_SITE:
    return wakeTree(m, d, m->body_treeid[m->site_bodyid[id]], NULL);

  case mjOBJ_TENDON: {
    // 0-tree tendons are static; >2-tree tendons are forbidden from sleeping
    int treenum = m->tendon_treenum[id];
    if (treenum == 1 || treenum == 2) {
      for (int k=0; k < treenum; k++) {
        int w = wakeTree(m, d, m->tendon_treeid[2*id+k], NULL);
        if (w < 0) {
          return -1;
        }
        nwoke += w;
      }
    }
    return nwoke;
  }

  case mjOBJ_ACTUATOR: {
    if ((mjtTrn) m->actuator_trntype[id] == mjTRN_TENDON) {
      return wakeObject(m, d, mjOBJ_TENDON, m->actuator_trnid[2*id]);
    }
    int body[2];
    actuatorBodies(m, id, body);
    for (int k=0; k < 2; k++) {
      if (body[k] >= 0) {
        int w = wakeTree(m, d, m->body_treeid[body[k]], NULL);
        if (w < 0) {
          return -1;
        }
        nwoke += w;
      }
    }
    return nwoke;
  }

  case mjOBJ_EQUALITY: {
    mjtObj objtype = equalityObjType(m, id);
    if (objtype == mjOBJ_UNKNOWN) {
      return 0;
    }
    int ids[2] = {m->eq_obj1id[id], m->eq_obj2id[id]};
    for (int k=0; k < 2; k++) {
      if (ids[k] >= 0) {
        int w = wakeObject(m, d, objtype, ids[k]);
        if (w < 0) {
          return -1;
        }
        nwoke += w;
      }
    }
    return nwoke;
  }

  case mjOBJ_FLEX: {
    if (m->ntree <= 0) {
      return 0;
    }
    const int* bodyid;
    int num;
    int total = flexBodySlice(m, id, &bodyid, &num);
    if (total <= 0) {
      return 0;
    }
    mj_markStack(d);
    int* visited = mjSTACKALLOC(d, m->ntree, int);
    mju_zeroInt(visited, m->ntree);
    for (int j=0; j < total; j++) {
      int b = flexBodyAt(m, id, bodyid, num, j);
      int w = wakeTree(m, d, b >= 0 ? m->body_treeid[b] : -1, visited);
      if (w < 0) {
        mj_freeStack(d);
        return -1;
      }
      nwoke += w;
    }
    mj_freeStack(d);
    return nwoke;
  }

  case mjOBJ_MODEL: {
    if (m->ntree <= 0) {
      return 0;
    }
    mj_markStack(d);
    int* visited = mjSTACKALLOC(d, m->ntree, int);
    mju_zeroInt(visited, m->ntree);
    for (int t=0; t < m->ntree; t++) {
      int w = wakeTree(m, d, t, visited);
      if (w < 0) {
        mj_freeStack(d);
        return -1;
      }
      nwoke += w;
    }
    mj_freeStack(d);
    return nwoke;
  }

  default:
    return 0;
  }
}


// wake sleeping trees of object (mjtObj) on next position stage, or reset awake countdown;
// return number of sleeping trees newly scheduled to wake
int mj_wake(const mjModel* m, mjData* d, int type, int id) {
  mjtObj objtype = (mjtObj) type;
  if (objtype != mjOBJ_MODEL) {
    int count = wakeObjectCount(m, objtype);
    if (count < 0) {
      const char* name = mju_type2Str(type);
      if (name) {
        mjERROR("unsupported object type '%s'", name);
      } else {
        mjERROR("unsupported object type %d", type);
      }
      return 0;
    }
    if (id < 0 || id >= count) {
      mjERROR("invalid %s id %d", mju_type2Str(type), id);
      return 0;
    }
  }

  if (!mjENABLED(mjENBL_SLEEP)) {
    return 0;
  }

  int nwoke = wakeObject(m, d, objtype, id);
  if (nwoke < 0) {
    mjERROR("invalid sleep state cycle");
    return 0;
  }
  return nwoke;
}
