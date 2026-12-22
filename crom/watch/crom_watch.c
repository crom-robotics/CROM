// Copyright 2026 Intelligent Robotics Lab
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

// libcrom_watch (Aud-4, D-139): the allocations of C, C++ and Ada, seen by CROM. Each
// allocating function of the C library tells the core (crom_alloc_note, which counts it only
// inside a real-time step) and goes on to the one of glibc. Nothing else: no state, no lock,
// no allocation. Linked with crom_watch_allocations(<target>) in CMake, or LD_PRELOAD.
//
// crom_alloc_note is a weak reference: in a process where libcrom_c is not in the global
// scope (not loaded, or opened locally as Python does) it is null, and nothing is counted.

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

extern void crom_alloc_note(void) __attribute__((weak));

extern void * __libc_malloc(size_t size);
extern void * __libc_calloc(size_t count, size_t size);
extern void * __libc_realloc(void * pointer, size_t size);
extern void * __libc_memalign(size_t alignment, size_t size);

static inline void note(void)
{
  if (crom_alloc_note) {
    crom_alloc_note();
  }
}

void * malloc(size_t size)
{
  note();
  return __libc_malloc(size);
}

void * calloc(size_t count, size_t size)
{
  note();
  return __libc_calloc(count, size);
}

void * realloc(void * pointer, size_t size)
{
  note();
  return __libc_realloc(pointer, size);
}

void * memalign(size_t alignment, size_t size)
{
  note();
  return __libc_memalign(alignment, size);
}

void * aligned_alloc(size_t alignment, size_t size)
{
  note();
  return __libc_memalign(alignment, size);
}

int posix_memalign(void ** out, size_t alignment, size_t size)
{
  // As glibc: a power of two, a multiple of the size of a pointer.
  if (alignment % sizeof(void *) != 0 || (alignment & (alignment - 1)) != 0 || alignment == 0) {
    return EINVAL;
  }
  note();
  void * made = __libc_memalign(alignment, size);
  if (made == NULL && size != 0) {
    return ENOMEM;
  }
  *out = made;
  return 0;
}
