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

#include "engine/engine_name.h"

#include <stdint.h>
#include <string.h>

#include <mujoco/mjmodel.h>
#include "engine/engine_crossplatform.h"
#include "engine/engine_io.h"



//-------------------------- name functions --------------------------------------------------------
// get number of objects and name addresses for given object type
static int getNumAdr(const mjModel* m, mjtObj type, const int** padr, int* mapadr) {
  int num = -1;
  // map address starts at the end, subtract with explicit switch fallthrough below
  *mapadr = m->nnames_map;

#define OBJ_CASE(ENUM, count, adr)         \
  case ENUM:                               \
    *mapadr -= mjLOAD_MULTIPLE*(count);    \
    if (num < 0) {                         \
      *padr = (adr);                       \
      num = (count);                       \
    }                                      \
    mjFALLTHROUGH

  // get address list and size for object type
  switch (type) {
  case mjOBJ_BODY:  // same as XBODY
  OBJ_CASE(mjOBJ_XBODY,    m->nbody,     m->name_bodyadr);
  OBJ_CASE(mjOBJ_JOINT,    m->njnt,      m->name_jntadr);
  OBJ_CASE(mjOBJ_GEOM,     m->ngeom,     m->name_geomadr);
  OBJ_CASE(mjOBJ_SITE,     m->nsite,     m->name_siteadr);
  OBJ_CASE(mjOBJ_CAMERA,   m->ncam,      m->name_camadr);
  OBJ_CASE(mjOBJ_LIGHT,    m->nlight,    m->name_lightadr);
  OBJ_CASE(mjOBJ_FLEX,     m->nflex,     m->name_flexadr);
  OBJ_CASE(mjOBJ_MESH,     m->nmesh,     m->name_meshadr);
  OBJ_CASE(mjOBJ_SKIN,     m->nskin,     m->name_skinadr);
  OBJ_CASE(mjOBJ_HFIELD,   m->nhfield,   m->name_hfieldadr);
  OBJ_CASE(mjOBJ_TEXTURE,  m->ntex,      m->name_texadr);
  OBJ_CASE(mjOBJ_MATERIAL, m->nmat,      m->name_matadr);
  OBJ_CASE(mjOBJ_PAIR,     m->npair,     m->name_pairadr);
  OBJ_CASE(mjOBJ_EXCLUDE,  m->nexclude,  m->name_excludeadr);
  OBJ_CASE(mjOBJ_EQUALITY, m->neq,       m->name_eqadr);
  OBJ_CASE(mjOBJ_TENDON,   m->ntendon,   m->name_tendonadr);
  OBJ_CASE(mjOBJ_ACTUATOR, m->nactuator, m->name_actuatoradr);
  OBJ_CASE(mjOBJ_SENSOR,   m->nsensor,   m->name_sensoradr);
  OBJ_CASE(mjOBJ_NUMERIC,  m->nnumeric,  m->name_numericadr);
  OBJ_CASE(mjOBJ_TEXT,     m->ntext,     m->name_textadr);
  OBJ_CASE(mjOBJ_TUPLE,    m->ntuple,    m->name_tupleadr);
  OBJ_CASE(mjOBJ_KEY,      m->nkey,      m->name_keyadr);
  OBJ_CASE(mjOBJ_PLUGIN,   m->nplugin,   m->name_pluginadr);

  default:
    if (num < 0) {
      *padr = 0;
      num = 0;
    }
  }

#undef OBJ_CASE
  return num;
}


// get string hash, see http://www.cse.yorku.ca/~oz/hash.html
uint64_t mj_hashString(const char* s, uint64_t n) {
  uint64_t h = 5381;
  int c;
  while ((c = *s++)) {
    h = ((h << 5) + h) ^ c;
  }
  return h % n;
}


// get id of object with the specified mjtObj type and name,
// returns -1 if id not found
int mj_name2id(const mjModel* m, int type, const char* name) {
  int mapadr;
  const int* adr = 0;

  // get number of objects and name addresses
  int num = mjLOAD_MULTIPLE*getNumAdr(m, type, &adr, &mapadr);

  // search
  if (num) {    // look up at hash address
    uint64_t hash = mj_hashString(name, num);
    uint64_t i = hash;

    do {
      int j = m->names_map[mapadr+i];
      if (j < 0) {
        return -1;
      }

      if (!strncmp(name, m->names+adr[j], m->nnames-adr[j])) {
        return j;
      }
      if ((++i) == num) i = 0;
    } while (i != hash);
  }
  return -1;
}


// get name of object with the specified mjtObj type and id,
// returns NULL if name not found
const char* mj_id2name(const mjModel* m, int type, int id) {
  int mapadr;
  const int* adr = 0;

  // get number of objects and name addresses
  int num = getNumAdr(m, type, &adr, &mapadr);

  // id is in [0, num) and the found name is not the empty string "\0"
  if (id >= 0 && id < num && m->names[adr[id]]) {
    return m->names+adr[id];
  }

  return NULL;
}


// get name of actuator input, determined by the actuator type and input signature,
// returns NULL if the actuator type defines no input names
const char* mj_actuatorInputName(const mjModel* m, int id, int input) {
  if (id < 0 || id >= m->nactuator || input < 0 || input >= m->actuator_ctrlnum[id]) {
    return NULL;
  }

  // so3 orientation actuator: input names are chart components
  if (m->actuator_gaintype[id] == mjGAIN_SO3) {
    static const char* expmap[3] = {"rx", "ry", "rz"};
    static const char* quat[4] = {"qw", "qx", "qy", "qz"};
    return m->actuator_ctrlspec[id] == mjCHART_QUAT ? quat[input] : expmap[input];
  }

  // servo family: input names are the present members of [pos, vel, ff, voltage]
  if (m->actuator_gaintype[id] == mjGAIN_PID || m->actuator_gaintype[id] == mjGAIN_DCMOTOR) {
    static const char* servo[4] = {"pos", "vel", "ff", "voltage"};
    static const int bits[4] = {mjINPUT_POS, mjINPUT_VEL, mjINPUT_FF, mjINPUT_VOLTAGE};
    int spec = m->actuator_ctrlspec[id];
    for (int k=0; k < 4; k++) {
      if (spec & bits[k]) {
        if (input == 0) {
          return servo[k];
        }
        input--;
      }
    }
  }

  // fixed and affine gains: the declared input, if any
  if (m->actuator_gaintype[id] == mjGAIN_FIXED || m->actuator_gaintype[id] == mjGAIN_AFFINE) {
    switch (m->actuator_ctrlspec[id]) {
    case mjINPUT_POS:      return "pos";
    case mjINPUT_VEL:      return "vel";
    case mjINPUT_PRESSURE: return "pressure";
    }
  }

  return NULL;
}
