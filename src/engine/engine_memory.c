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

#include "engine/engine_memory.h"

#include <inttypes.h>  // IWYU pragma: keep
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include <mujoco/mjmacro.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_crossplatform.h"
#include "engine/engine_util_errmem.h"


#ifdef mjUSEASAN
  #include <sanitizer/asan_interface.h>
  #include <sanitizer/common_interface_defs.h>
#endif

#ifdef MEMORY_SANITIZER
  #include <sanitizer/msan_interface.h>
#endif

// add red zone padding when built with asan, to detect out-of-bound accesses
#ifdef mjUSEASAN
  #define mjREDZONE 32
#else
  #define mjREDZONE 0
#endif

// compute a % b with a fast code path if the second argument is a power of 2
static inline size_t fastmod(size_t a, size_t b) {
  // (b & (b - 1)) == 0 implies that b is a power of 2
  if (mjLIKELY((b & (b - 1)) == 0)) {
    return a & (b - 1);
  }
  return a % b;
}


typedef struct {
  uintptr_t bottom;      // first memory address available to the stack
  uintptr_t top;         // current memory address used by the stack
  uintptr_t limit;       // top limit of the stack (stack grows down)
  uintptr_t stack_base;  // current stack base for mark and free stack
} mjStackInfo;


typedef struct {
  size_t pbase;   // value of d->pbase immediately before mj_markStack
  size_t pstack;  // value of d->pstack immediately before mj_markStack
  void* pc;       // program counter of the call site of mj_markStack (only set when under asan)
} mjStackFrame;

// snapshot mjData arena and stack bounds into mjStackInfo
static inline mjStackInfo getStackInfo(const mjData* d) {
  mjStackInfo stack_info;
  stack_info.bottom = (uintptr_t)d->arena + (uintptr_t)d->narena;
  stack_info.top = stack_info.bottom - d->pstack;
  stack_info.limit = (uintptr_t)d->arena + (uintptr_t)d->parena;
  stack_info.stack_base = d->pbase;

  return stack_info;
}


#ifdef mjUSEASAN
// get stack usage from red-zone (under ASAN)
static size_t stackUsageRedzone(const mjStackInfo* stack_info) {
  size_t usage = 0;

  // actual stack usage (without red zone bytes) is stored in the red zone
  if (stack_info->top != stack_info->bottom) {
    char* prev_pstack_ptr = (char*)(stack_info->top);
    size_t prev_misalign = (uintptr_t)prev_pstack_ptr % _Alignof(size_t);
    size_t* prev_usage_ptr =
      (size_t*)(prev_pstack_ptr +
                (prev_misalign ? _Alignof(size_t) - prev_misalign : 0));
    ASAN_UNPOISON_MEMORY_REGION(prev_usage_ptr, sizeof(size_t));
    usage = *prev_usage_ptr;
    ASAN_POISON_MEMORY_REGION(prev_usage_ptr, sizeof(size_t));
  }

  return usage;
}
#endif

// allocate memory from the mjData arena
void* mj_arenaAllocByte(mjData* d, size_t bytes, size_t alignment) {
  uintptr_t addr = (uintptr_t)d->arena + d->parena;
  size_t misalignment = fastmod(addr, alignment);
  size_t padding = misalignment ? alignment - misalignment : 0;

  // check size
  size_t bytes_available = d->narena - d->pstack;
  if (mjUNLIKELY(d->parena + padding + bytes > bytes_available)) {
    return NULL;
  }

  size_t stack_usage = d->pstack;

  // under ASAN, get stack usage from red zone
#ifdef mjUSEASAN
  mjStackInfo stack_info = getStackInfo(d);
  stack_usage = stackUsageRedzone(&stack_info);
#endif

  // allocate, update max, return pointer to buffer
  void* result = (char*)d->arena + d->parena + padding;
  d->parena += padding + bytes;
  d->maxuse_arena = mjMAX(d->maxuse_arena, stack_usage + d->parena);

#ifdef mjUSEASAN
  ASAN_UNPOISON_MEMORY_REGION(result, bytes);
#endif

#ifdef MEMORY_SANITIZER
  __msan_allocated_memory(result, bytes);
#endif

  return result;
}


// report stack overflow with optional caller location and message suffix
static mjNOINLINE void stackOverflowError(const mjData* d, const char* caller, int line,
                                          const char* suffix, uintptr_t max_bytes,
                                          uintptr_t available, uintptr_t requested) {
  char info[1024];
  if (caller) {
    snprintf(info, sizeof(info), " at %s, line %d", caller, line);
  } else {
    info[0] = '\0';
  }
  mju_error(
      "mj_stackAlloc: out of memory, stack overflow%s%s\n"
      "  max = %" PRIuPTR ", available = %" PRIuPTR ", requested = %" PRIuPTR
      ", narena = %" PRIuPTR " (increase <size memory=\"...\"/>)\n"
      "  nefc = %d, ncon = %d",
      info, suffix, max_bytes, available, requested, (uintptr_t)d->narena, d->nefc, d->ncon);
}


// internal: allocate size bytes on the provided stack shard
// declared inline so that modular arithmetic with specific alignments can be optimized out
static inline void* stackallocinternal(mjData* d, mjStackInfo* stack_info, size_t size,
    size_t alignment, const char* caller, int line) {
  // return NULL if empty
  if (mjUNLIKELY(!size)) {
    return NULL;
  }

  // start of the memory to be allocated to the buffer
  uintptr_t start_ptr = stack_info->top - (size + mjREDZONE);

  // align the pointer
  start_ptr -= fastmod(start_ptr, alignment);

  // new top of the stack
  uintptr_t new_top_ptr = start_ptr - mjREDZONE;

  // exclude red zone from stack usage statistics
  size_t current_alloc_usage = stack_info->top - new_top_ptr - 2 * mjREDZONE;
  size_t usage = current_alloc_usage + (stack_info->bottom - stack_info->top);

  // check size
  size_t stack_available_bytes = stack_info->top - stack_info->limit;
  size_t stack_required_bytes = stack_info->top - new_top_ptr;
  if (mjUNLIKELY(stack_required_bytes > stack_available_bytes)) {
    stackOverflowError(d, caller, line, "", stack_info->bottom - stack_info->limit,
                       stack_available_bytes, stack_required_bytes);
  }

#ifdef mjUSEASAN
  usage = current_alloc_usage + stackUsageRedzone(stack_info);

  // store new stack usage in the red zone
  size_t misalign = new_top_ptr % _Alignof(size_t);
  size_t* usage_ptr =
    (size_t*)(new_top_ptr + (misalign ? _Alignof(size_t) - misalign : 0));
  ASAN_UNPOISON_MEMORY_REGION(usage_ptr, sizeof(size_t));
  *usage_ptr = usage;
  ASAN_POISON_MEMORY_REGION(usage_ptr, sizeof(size_t));

  // unpoison the actual usable allocation
  ASAN_UNPOISON_MEMORY_REGION((void*)start_ptr, size);
#endif

  // update max usage statistics
  stack_info->top = new_top_ptr;
  d->maxuse_stack = mjMAX(d->maxuse_stack, usage);
  d->maxuse_arena = mjMAX(d->maxuse_arena, usage + d->parena);

  return (void*)start_ptr;
}


// stack bound to the calling thread for allocations during a pooled dispatch
static mjTHREADLOCAL mjThreadStack* thread_stack = NULL;


// bind the calling thread's stack, return the previously bound one
mjThreadStack* mj_bindThreadStack(mjThreadStack* ts) {
  mjThreadStack* prev = thread_stack;
  thread_stack = ts;
  return prev;
}


// return the stack bound to the calling thread for d, NULL if none
static inline mjThreadStack* getThreadStack(const mjData* d) {
  mjThreadStack* ts = thread_stack;
  return (ts && ts->d == d) ? ts : NULL;
}


// header at the top of a thread stack chunk, the chunk memory is [lo, header)
typedef struct {
  uintptr_t next;  // next chunk of the same thread, 0 if none
  uintptr_t lo;    // lowest address of the chunk
} mjStackChunk;


typedef struct {
  uintptr_t chunk;       // value of ts->chunk immediately before mj_markStack
  uintptr_t top;         // value of ts->top immediately before mj_markStack
  uintptr_t stack_base;  // value of ts->stack_base immediately before mj_markStack
  void* pc;              // program counter of the call site of mj_markStack (only set when under asan)
} mjThreadStackFrame;


// minimum size of a thread stack chunk
#define mjMINCHUNK 4096


// bytes a chunk takes in addition to its allocations
#define mjCHUNKOVERHEAD (sizeof(mjStackChunk) + _Alignof(mjStackChunk) - 1)


// atomically reserve a chunk on the mjData stack that fits one allocation, return its header;
// chunks at least double the thread stack, if the stack has room, so that it needs few of them
static uintptr_t reserveChunk(mjData* d, mjThreadStack* ts, size_t size, size_t alignment,
                              const char* caller, int line) {
  size_t chunk_size = mj_stackBytes(size, alignment) + mjCHUNKOVERHEAD;
  size_t stack_available_bytes = (size_t)d->narena - d->parena;
  size_t pstack = mj_atomic_load_size_t(&d->pstack);
  size_t avail = (pstack < stack_available_bytes) ? (stack_available_bytes - pstack) : 0;
  chunk_size = mjMAX(chunk_size, mjMIN(mjMAX(mjMINCHUNK, ts->reserved), avail));
  ts->reserved += chunk_size;
  size_t old_pstack = mj_atomic_add_size_t(&d->pstack, chunk_size);

  // check for stack overflow
  if (mjUNLIKELY(old_pstack + chunk_size > stack_available_bytes)) {
    stackOverflowError(d, caller, line, " (threadlock)", (uintptr_t)stack_available_bytes,
                       (uintptr_t)(stack_available_bytes - old_pstack), (uintptr_t)chunk_size);
  }

  uintptr_t hi = (uintptr_t)d->arena + (uintptr_t)d->narena - old_pstack;
  uintptr_t header = hi - sizeof(mjStackChunk);
  header -= fastmod(header, _Alignof(mjStackChunk));
  ASAN_UNPOISON_MEMORY_REGION((void*)header, sizeof(mjStackChunk));
  mjStackChunk* chunk = (mjStackChunk*)header;
  chunk->next = 0;
  chunk->lo = hi - chunk_size;
  return header;
}


// allocate size bytes on a thread stack, reusing its chunks before reserving a new one
static void* threadstackalloc(mjData* d, mjThreadStack* ts, size_t size, size_t alignment,
                              const char* caller, int line) {
  // resume at the first chunk if the top was restored to before any chunk existed
  if (!ts->chunk && ts->first) {
    ts->chunk = ts->top = ts->first;
  }

  while (1) {
    mjStackChunk* chunk = (mjStackChunk*)ts->chunk;
    if (chunk && ts->top - chunk->lo >= mj_stackBytes(size, alignment)) {
      uintptr_t start_ptr = ts->top - (size + mjREDZONE);
      start_ptr -= fastmod(start_ptr, alignment);
      ts->top = start_ptr - mjREDZONE;
      ASAN_UNPOISON_MEMORY_REGION((void*)start_ptr, size);
      return (void*)start_ptr;
    }

    // move to the next chunk, or append a new one
    uintptr_t next = chunk ? chunk->next : 0;
    if (!next) {
      next = reserveChunk(d, ts, size, alignment, caller, line);
      if (chunk) {
        chunk->next = next;
      } else {
        ts->first = next;
      }
    }
    ts->chunk = ts->top = next;
  }
}


// internal: allocate size bytes in mjData
// declared inline so that modular arithmetic with specific alignments can be optimized out
static inline void* stackalloc(mjData* d, size_t size, size_t alignment,
                               const char* caller, int line) {
  // size zero: no-op
  if (!size) {
    return NULL;
  }

  // call in mju_dispatch: atomically reserve space on the stack
  if (d->threadlock) {
    mjThreadStack* ts = getThreadStack(d);
    if (ts) {
      return threadstackalloc(d, ts, size, alignment, caller, line);
    }

    size_t alloc_size = mj_stackBytes(size, alignment);
    size_t old_pstack = mj_atomic_add_size_t(&d->pstack, alloc_size);

    // check for stack overflow
    size_t stack_available_bytes = (size_t)d->narena - d->parena;
    if (mjUNLIKELY(old_pstack + alloc_size > stack_available_bytes)) {
      stackOverflowError(d, caller, line, " (threadlock)", (uintptr_t)stack_available_bytes,
                         (uintptr_t)(stack_available_bytes - old_pstack), (uintptr_t)alloc_size);
    }

    uintptr_t bottom = (uintptr_t)d->arena + (uintptr_t)d->narena;
    uintptr_t start_ptr = bottom - old_pstack - size - mjREDZONE;
    start_ptr -= fastmod(start_ptr, alignment);
    ASAN_UNPOISON_MEMORY_REGION((void*)start_ptr, size);
    return (void*)start_ptr;
  }

  mjStackInfo stack_info = getStackInfo(d);
  void* result = stackallocinternal(d, &stack_info, size, alignment, caller, line);
  d->pstack = stack_info.bottom - stack_info.top;
  return result;
}


// mjStackInfo mark stack frame, inline so ASAN errors point to correct code unit
#ifdef mjUSEASAN
static mjALWAYS_INLINE
#else
static inline
#endif
void markstackinternal(mjData* d, mjStackInfo* stack_info) {
  size_t top_old = stack_info->top;
  mjStackFrame* s = (mjStackFrame*) stackallocinternal(
    d, stack_info, sizeof(mjStackFrame), _Alignof(mjStackFrame), NULL, 0);
  s->pbase = stack_info->stack_base;
  s->pstack = top_old;
#ifdef mjUSEASAN
  // store the program counter to the caller so that we can compare against mj_freeStack later
  s->pc = __sanitizer_return_address();
#endif
  stack_info->stack_base = (uintptr_t) s;
}


// thread stack mark stack frame, inline so ASAN errors point to correct code unit
#ifdef mjUSEASAN
static mjALWAYS_INLINE
#else
static inline
#endif
void markthreadstack(mjData* d, mjThreadStack* ts) {
  uintptr_t chunk = ts->chunk, top = ts->top;
  mjThreadStackFrame* s = (mjThreadStackFrame*) threadstackalloc(
    d, ts, sizeof(mjThreadStackFrame), _Alignof(mjThreadStackFrame), NULL, 0);
  s->chunk = chunk;
  s->top = top;
  s->stack_base = ts->stack_base;
#ifdef mjUSEASAN
  s->pc = __sanitizer_return_address();
#endif
  ts->stack_base = (uintptr_t) s;
}


// mjData mark stack frame
#ifndef mjUSEASAN
void mj_markStack(mjData* d)
#else
void mj__markStack(mjData* d)
#endif
{
  // called from mju_dispatch: mark the thread stack if bound, else no-op
  if (d->threadlock) {
    mjThreadStack* ts = getThreadStack(d);
    if (ts) {
      markthreadstack(d, ts);
    }
    return;
  }

  mjStackInfo stack_info = getStackInfo(d);
  markstackinternal(d, &stack_info);
  d->pstack = stack_info.bottom - stack_info.top;
  d->pbase = stack_info.stack_base;
}


// pop the top stack frame from stack_info (poisoning freed bytes under ASan)
#ifdef mjUSEASAN
static mjALWAYS_INLINE
#else
static inline
#endif
void freestackinternal(mjStackInfo* stack_info) {
  if (mjUNLIKELY(!stack_info->stack_base)) {
    return;
  }

  mjStackFrame* s = (mjStackFrame*) stack_info->stack_base;
#ifdef mjUSEASAN
  // raise an error if caller function name doesn't match the most recent caller of mj_markStack
  if (!mj__comparePcFuncName(s->pc, __sanitizer_return_address())) {
    mjERROR("mj_markStack %s has no corresponding mj_freeStack (detected %s)",
            mj__getPcDebugInfo(s->pc),
            mj__getPcDebugInfo(__sanitizer_return_address()));
  }
  uintptr_t old_top = stack_info->top;
#endif

  // restore pbase and pstack
  stack_info->stack_base = s->pbase;
  stack_info->top = s->pstack;

  // if running under asan, poison the newly freed memory region
#ifdef mjUSEASAN
  ASAN_POISON_MEMORY_REGION((char*)old_top, stack_info->top - old_top);
#endif
}


// pop the top stack frame from a thread stack (poisoning freed chunks under ASan)
#ifdef mjUSEASAN
static mjALWAYS_INLINE
#else
static inline
#endif
void freethreadstack(mjThreadStack* ts) {
  if (mjUNLIKELY(!ts->stack_base)) {
    return;
  }

  mjThreadStackFrame* s = (mjThreadStackFrame*) ts->stack_base;
#ifdef mjUSEASAN
  // raise an error if caller function name doesn't match the most recent caller of mj_markStack
  if (!mj__comparePcFuncName(s->pc, __sanitizer_return_address())) {
    mjERROR("mj_markStack %s has no corresponding mj_freeStack (detected %s)",
            mj__getPcDebugInfo(s->pc),
            mj__getPcDebugInfo(__sanitizer_return_address()));
  }
#endif

  // restore chunk, top and stack base
  ts->chunk = s->chunk;
  ts->top = s->top;
  ts->stack_base = s->stack_base;

  // if running under asan, poison the restored chunk below its top and all later chunks
#ifdef mjUSEASAN
  uintptr_t next = ts->first;
  if (ts->chunk) {
    mjStackChunk* chunk = (mjStackChunk*) ts->chunk;
    ASAN_POISON_MEMORY_REGION((char*)chunk->lo, ts->top - chunk->lo);
    next = chunk->next;
  }
  while (next) {
    mjStackChunk* chunk = (mjStackChunk*) next;
    ASAN_POISON_MEMORY_REGION((char*)chunk->lo, next - chunk->lo);
    next = chunk->next;
  }
#endif
}


// mjData free stack frame
#ifndef mjUSEASAN
void mj_freeStack(mjData* d)
#else
void mj__freeStack(mjData* d)
#endif
{
  // called from mju_dispatch: free the thread stack if bound, else no-op
  if (d->threadlock) {
    mjThreadStack* ts = getThreadStack(d);
    if (ts) {
      freethreadstack(ts);
    }
    return;
  }

  mjStackInfo stack_info = getStackInfo(d);
  freestackinternal(&stack_info);
  d->pstack = stack_info.bottom - stack_info.top;
  d->pbase = stack_info.stack_base;
}


// allocate bytes on the stack
void* mj_stackAllocByte(mjData* d, size_t bytes, size_t alignment) {
  return stackalloc(d, bytes, alignment, NULL, 0);
}


// allocate bytes on the stack, with caller information
void* mj_stackAllocInfo(mjData* d, size_t bytes, size_t alignment,
                        const char* caller, int line) {
  return stackalloc(d, bytes, alignment, caller, line);
}


// allocate mjtNums on the stack
mjtNum* mj_stackAllocNum(mjData* d, size_t size) {
  if (mjUNLIKELY(size >= SIZE_MAX / sizeof(mjtNum))) {
    mjERROR("requested size is too large (more than 2^64 bytes).");
  }
  return (mjtNum*) stackalloc(d, size * sizeof(mjtNum), _Alignof(mjtNum), NULL, 0);
}


// allocate ints on the stack
int* mj_stackAllocInt(mjData* d, size_t size) {
  if (mjUNLIKELY(size >= SIZE_MAX / sizeof(int))) {
    mjERROR("requested size is too large (more than 2^64 bytes).");
  }
  return (int*) stackalloc(d, size * sizeof(int), _Alignof(int), NULL, 0);
}


// free bytes between the arena and the stack
size_t mj_stackBytesAvailable(const mjData* d) {
  size_t pstack = d->threadlock ? mj_atomic_load_size_t(&d->pstack) : d->pstack;
  size_t avail = (d->parena < d->narena) ? (d->narena - d->parena) : 0;
  avail = (pstack < avail) ? (avail - pstack) : 0;

  // thread stack: the larger of the rest of its current chunk and a new chunk,
  // so that one allocation of the returned size fits
  mjThreadStack* ts = d->threadlock ? getThreadStack(d) : NULL;
  if (ts) {
    avail = (avail > mjCHUNKOVERHEAD) ? (avail - mjCHUNKOVERHEAD) : 0;
    if (ts->chunk) {
      avail = mjMAX(avail, ts->top - ((mjStackChunk*)ts->chunk)->lo);
    }
  }
  return avail;
}


// stack bytes one allocation of the given size and alignment takes, at most: the alignment
// padding and the red zones on both sides, as stackalloc reserves them
size_t mj_stackBytes(size_t bytes, size_t alignment) {
  if (!bytes) {
    return 0;
  }
  return bytes + alignment - 1 + 2 * mjREDZONE;
}


// stack bytes one mj_markStack frame takes, at most
size_t mj_stackFrameBytes(void) {
  return mj_stackBytes(sizeof(mjStackFrame), _Alignof(mjStackFrame));
}
