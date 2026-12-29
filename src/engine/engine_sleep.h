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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_SLEEP_H_
#define MUJOCO_SRC_ENGINE_ENGINE_SLEEP_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// compute sleeping arrays from tree_asleep, if flg_staticawake is set, treat static bodies as awake
void mj_updateSleepInit(const mjModel* m, mjData* d, int flg_staticawake);

// compute {ntree,nbody,nv}_awake, {tree,body}_awake, {body,dof}_awake_ind from tree_asleep
MJAPI void mj_updateSleep(const mjModel* m, mjData* d);

// return the first tree in the sleep cycle that starts at i, -1 if error
MJAPI int mj_sleepCycle(const int* tree_asleep, int ntree, int i);

// wake tree i and its related island cycle, return number of woke trees
MJAPI int mj_wakeIsland(int* tree_asleep, int ntree, int i, int wakeval,
                        const char* reason, mjtNum time);

// wake trees with nonzero velocity or external forces, return number of woke trees
int mj_wakePerturbed(const mjModel* m, mjData* d);

// wake sleeping trees that touch awake trees, return number of woke trees
int mj_wakeCollision(const mjModel* m, mjData* d);

// wake sleeping trees with a constrained tendon to a waking tree, return number of woke trees
int mj_wakeTendon(const mjModel* m, mjData* d);

// wake sleeping trees with an equality or metric-coupled flex to a waking tree,
// return number of woke trees
int mj_wakeEquality(const mjModel* m, mjData* d);

// wake sleeping trees of object (mjtObj) on next position stage, or reset awake countdown;
// return number of sleeping trees newly scheduled to wake
MJAPI int mj_wake(const mjModel* m, mjData* d, int type, int id);

// put trees to sleep according to tolerance, return number of slept trees
int mj_sleep(const mjModel* m, mjData* d);

// return sleep state of object i
MJAPI mjtSleepState mj_sleepState(const mjModel* m, const mjData* d, mjtObj type, int i);


// return sleep state of joint i
static inline mjtSleepState mj_jointSleepState(const mjModel* m, const mjData* d, int i) {
  return (mjtSleepState) d->body_awake[m->jnt_bodyid[i]];
}


// return sleep state of dof i
static inline mjtSleepState mj_dofSleepState(const mjModel* m, const mjData* d, int i) {
  return (mjtSleepState) d->body_awake[m->dof_bodyid[i]];
}


// return sleep state of tendon i
static inline mjtSleepState mj_tendonSleepState(const mjModel* m, const mjData* d, int i) {
  int treenum = m->tendon_treenum[i];

  // single tree: awake if tree is awake, asleep otherwise
  if (treenum == 1) {
    return d->tree_awake[m->tendon_treeid[2*i]] ? mjS_AWAKE : mjS_ASLEEP;
  }

  // two trees: asleep only if both are asleep
  if (treenum == 2) {
    int id1 = m->tendon_treeid[2*i];
    int id2 = m->tendon_treeid[2*i+1];
    return (d->tree_awake[id1] || d->tree_awake[id2]) ? mjS_AWAKE : mjS_ASLEEP;
  }

  // no trees: static; >2 trees: always awake
  return treenum == 0 ? mjS_STATIC : mjS_AWAKE;
}


// return sleep state of actuator i
static inline mjtSleepState mj_actuatorSleepState(const mjModel* m, const mjData* d, int i) {
  mjtTrn trntype = (mjtTrn) m->actuator_trntype[i];
  if (trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT) {
    return mj_jointSleepState(m, d, m->actuator_trnid[2*i]);
  }
  if (trntype == mjTRN_TENDON) {
    return mj_tendonSleepState(m, d, m->actuator_trnid[2*i]);
  }
  return mj_sleepState(m, d, mjOBJ_ACTUATOR, i);
}

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_SLEEP_H_
