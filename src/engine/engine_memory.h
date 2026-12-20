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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_MEMORY_H_
#define MUJOCO_SRC_ENGINE_ENGINE_MEMORY_H_

#include <stdint.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include <mujoco/mjxmacro.h>

#ifdef __cplusplus
#include <cstddef>
extern "C" {
#else
#include <stddef.h>
#endif

// stack of one thread in a pooled dispatch, carved from the mjData stack in chunks
typedef struct {
  mjData* d;             // mjData whose stack the chunks come from
  uintptr_t first;       // first chunk, 0 if none
  uintptr_t chunk;       // current chunk, 0 if none
  uintptr_t top;         // current top in the current chunk (stack grows down)
  uintptr_t stack_base;  // current stack frame for mark and free stack
  size_t reserved;       // total bytes of the chunks
} mjThreadStack;

// make ts the calling thread's stack for allocations on ts->d while d->threadlock is set;
// pass NULL to unbind, returns the previously bound stack
mjThreadStack* mj_bindThreadStack(mjThreadStack* ts);

// mjData arena allocate
MJAPI void* mj_arenaAllocByte(mjData* d, size_t bytes, size_t alignment);

#ifndef mjUSEASAN

// mjData mark stack frame
MJAPI void mj_markStack(mjData* d);

// mjData free stack frame
MJAPI void mj_freeStack(mjData* d);

#else

MJAPI void mj__markStack(mjData* d) __attribute__((noinline));
MJAPI void mj__freeStack(mjData* d) __attribute__((noinline));

#endif  // mjUSEASAN

// allocate bytes on the stack
MJAPI void* mj_stackAllocByte(mjData* d, size_t bytes, size_t alignment);

// allocate bytes on the stack, with added caller information
MJAPI void* mj_stackAllocInfo(mjData* d, size_t bytes, size_t alignment,
                              const char* caller, int line);

// macro to allocate a stack array of given type, adds caller information
#define mjSTACKALLOC(d, num, type) \
(type*) mj_stackAllocInfo(d, (num) * sizeof(type), _Alignof(type), __func__, __LINE__)

// mjData stack allocate for array of mjtNums
MJAPI mjtNum* mj_stackAllocNum(mjData* d, size_t size);

// mjData stack allocate for array of ints
MJAPI int* mj_stackAllocInt(mjData* d, size_t size);

// free bytes between the arena and the stack
MJAPI size_t mj_stackBytesAvailable(const mjData* d);

// stack bytes one allocation of the given size and alignment takes, at most
MJAPI size_t mj_stackBytes(size_t bytes, size_t alignment);

// stack bytes one mj_markStack frame takes, at most
size_t mj_stackFrameBytes(void);

// clear arena pointers in mjData
static inline void mj_clearEfc(mjData* d) {
#define X(type, name, nr, nc) d->name = NULL;
  MJDATA_ARENA_POINTERS
#undef X

  // sizes of the cleared arrays, including the per-type row counts consumers loop over
  d->ne = d->nf = d->nl = d->nefc = 0;
  d->nisland = d->nidof = 0;
  d->nJ = d->nY = d->nA = 0;

  // deactivate the effective metric: its arena pointers were cleared above, so the
  // activity flag and counts consumers gate on must clear with them
  d->efm_active = 0;
  d->nefmT = d->nefmA = d->nefmK = d->nefmL = d->nefmdof = d->nefmcon = d->nefmconK = d->nefmvisc = 0;
  d->contact = (mjContact*) d->arena;

  // if any contacts are allocated, clear their efc_address
  for (int i=0; i < d->ncon; i++) {
    d->contact[i].efc_address = -1;
  }

  // reset arena pointer to end of contact array
  d->parena = d->ncon * sizeof(mjContact);
#ifdef mjUSEASAN
  if (d->arena) {
    ASAN_POISON_MEMORY_REGION(
      (char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
  }
#endif
}

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_MEMORY_H_
