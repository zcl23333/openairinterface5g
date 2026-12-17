/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include "core_mem.h"
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "common/utils/LOG/log.h"

static __thread void *core_mem_ptr;
static __thread size_t core_mem_size;

#if defined(__riscv) && defined(__linux__)
#include <fcntl.h>
#include <glob.h>
#include <sys/mman.h>
#include <sys/sysinfo.h>
#include <unistd.h>

// SpacemiT K3: /dev/tcm maps 8 blocks of 384 KB back to back, two clusters of four (device tree soc/tcm@0, compatible
// spacemit,k1-tcm). Block k is near A100 core 8 + k (about 10 ns, 45 GB/s); every other core, X100 ones included, sees
// it at about 66 ns and 0.4 GB/s, so only core 8 + k gets block k.
//
// [k3-shared-tcm] The LDPC decoder (openair1/PHY/CODING/nrLDPC_decoder/nrLDPC_tcm.h) allocates from the *same*
// core-local memory, and its flooding working set (527 KB at Z=384) takes most of one core pair's two banks. There is
// no shared bookkeeping between the two: both sides follow the same fixed layout of a core pair's 768 KB, so neither
// can touch the other's memory.
//
//   [0, K3_TCM_MAIN_MAX)                    nrLDPC_tcm.h: the decoder's slab, one per core pair, A100 only
//   [K3_TCM_MAIN_MAX, 2 * K3_TCM_BLOCK)     here: two 112 KB slots, one per core of the pair
//
// This file only ever hands out one of those tail slots, and only to a thread pinned to the core that owns it.
// K3_TCM_MAIN_MAX must equal NR_LDPC_TCM_MAIN_MAX in nrLDPC_tcm.h.
#define K3_TCM_TOTAL 0x300000
#define K3_TCM_BLOCK 0x60000
#define K3_TCM_FIRST_CORE 8
#define K3_TCM_BLOCKS 8
#define K3_TCM_MAIN_MAX (544u * 1024u)
#define K3_TCM_SLOT_SIZE ((2 * K3_TCM_BLOCK - K3_TCM_MAIN_MAX) / 2)

static pthread_mutex_t k3_tcm_mtx = PTHREAD_MUTEX_INITIALIZER;
static int8_t *k3_tcm_arena;              // the whole /dev/tcm arena, NULL while unavailable
static int k3_tcm_state;                  // 0 = untried, 1 = mapped, -1 = unavailable
static bool k3_tcm_slot_taken[K3_TCM_BLOCKS]; // one tail slot per A100 core

static int k3_tcm_probe(void)
{
  glob_t g;
  if (get_nprocs_conf() != K3_TCM_FIRST_CORE + K3_TCM_BLOCKS
      || glob("/sys/firmware/devicetree/base/soc/tcm@*/compatible", 0, NULL, &g) != 0)
    return 0;
  FILE *f = fopen(g.gl_pathv[0], "r");
  char compat[64] = {0};
  int present = 0;
  if (f) {
    present = fread(compat, 1, sizeof(compat) - 1, f) > 0 && strcmp(compat, "spacemit,k1-tcm") == 0
              && access("/dev/tcm", R_OK | W_OK) == 0;
    fclose(f);
  }
  globfree(&g);
  return present;
}

static int8_t *k3_tcm_map(void)
{
  if (k3_tcm_state > 0)
    return k3_tcm_arena;
  if (k3_tcm_state < 0 || !k3_tcm_probe()) {
    k3_tcm_state = -1;
    return NULL;
  }
  const int fd = open("/dev/tcm", O_RDWR);
  void *m = fd < 0 ? MAP_FAILED : mmap(NULL, K3_TCM_TOTAL, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (fd >= 0)
    close(fd);
  if (m == MAP_FAILED || m == NULL) {
    k3_tcm_state = -1;
    return NULL;
  }
  k3_tcm_arena = m;
  k3_tcm_state = 1;
  return k3_tcm_arena;
}

// The tail slot of the A100 core the calling thread is pinned to: it belongs to the core pair of that core, sits
// after the LDPC decoder's main region of that pair, and goes to at most one thread. NULL for any other core.
static int8_t *k3_tcm_claim_slot(int core, size_t *size)
{
  if (core < K3_TCM_FIRST_CORE || core >= K3_TCM_FIRST_CORE + K3_TCM_BLOCKS)
    return NULL;
  int8_t *arena = k3_tcm_map();
  if (!arena)
    return NULL;
  const int slot = core - K3_TCM_FIRST_CORE;
  int8_t *p = NULL;
  pthread_mutex_lock(&k3_tcm_mtx);
  if (!k3_tcm_slot_taken[slot]) {
    k3_tcm_slot_taken[slot] = true;
    p = arena + (size_t)(slot / 2) * 2 * K3_TCM_BLOCK + K3_TCM_MAIN_MAX + (size_t)(slot % 2) * K3_TCM_SLOT_SIZE;
  }
  pthread_mutex_unlock(&k3_tcm_mtx);
  if (p)
    *size = K3_TCM_SLOT_SIZE;
  return p;
}
#endif

size_t core_mem_claim(void)
{
  if (core_mem_ptr)
    return core_mem_size;
  cpu_set_t set;
  if (pthread_getaffinity_np(pthread_self(), sizeof(set), &set) != 0 || CPU_COUNT(&set) != 1)
    return 0;
  int core = 0;
  while (!CPU_ISSET(core, &set))
    core++;
#if defined(__riscv) && defined(__linux__)
  core_mem_ptr = k3_tcm_claim_slot(core, &core_mem_size);
#endif
  if (core_mem_ptr)
    LOG_I(UTIL, "core %d: %zu KB of core-local memory (TCM) for this thread\n", core, core_mem_size >> 10);
  return core_mem_ptr ? core_mem_size : 0;
}

void *core_mem_get(size_t *size)
{
  if (size)
    *size = core_mem_size;
  return core_mem_ptr;
}
