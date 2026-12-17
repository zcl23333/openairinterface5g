/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \file nrLDPC_tcm.h
 * \brief Banked-TCM arena for the NR LDPC decoder working set (SpacemiT K3 A100).
 *
 * The K3 exposes its 3 MiB of on-chip tightly-coupled memory as a single
 * mmap-able character device (see the driver banner
 *
 *   tcm 0.tcm: direct mmap phys 0x0 size 0x300000 block_size 0x60000 \
 *              block_num 8 via /dev/tcm
 *
 * i.e. 8 blocks ("banks") of 384 KiB).  Each A100 core pair has two banks at
 * near-bank latency: (cpu8,cpu9)->banks{0,1}, (cpu10,cpu11)->{2,3}, ... so a
 * decoder instance pinned to cpu 8+i should place its working set in bank i.
 *
 * This header hands out one 128-byte aligned slab per thread, sized to the
 * caller's need and confined to a core pair's two banks.  The allocation is
 * sticky per thread, so the LDPC decode loop pays nothing after the first call.
 *
 * [k3-shared-tcm] The same core-local memory is also handed out to other
 * offloads (common/utils/threadPool/core_mem.c: the inner-RX module's workers),
 * so a core pair's 768 KiB is split by a fixed layout that both sides know:
 *
 *   [0, NR_LDPC_TCM_MAIN_MAX)                  this header: the decoder slab
 *   [NR_LDPC_TCM_MAIN_MAX, 2 * BLOCK_SIZE)     core_mem.c: two 112 KiB slots
 *
 * The decoder never writes past NR_LDPC_TCM_MAIN_MAX (a larger request falls
 * back to the heap) and core_mem.c only ever touches the tail, so the two need
 * no shared bookkeeping.  NR_LDPC_TCM_MAIN_MAX must equal K3_TCM_MAIN_MAX in
 * core_mem.c.
 *
 * Fallback: an aligned heap slab is returned instead, and the reason is printed
 * once, when the thread does not run on an A100 core (cpu < 8), when its core
 * pair's banks are already taken, or when /dev/tcm is missing.  There is no env
 * switch for any of this.  Callers must not care.
 */

#ifndef __NR_LDPC_TCM__H__
#define __NR_LDPC_TCM__H__

#ifndef _GNU_SOURCE
#define _GNU_SOURCE /* sched_getcpu() */
#endif

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#if defined(__linux__)
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#if defined(__riscv)
#include <sched.h>
#define NR_LDPC_TCM_HAVE_DEV 1
#endif
#endif

#define NR_LDPC_TCM_TOTAL_SIZE (3u * 1024u * 1024u)
#define NR_LDPC_TCM_BLOCK_SIZE (384u * 1024u)
#define NR_LDPC_TCM_NUM_BLOCKS 8
#define NR_LDPC_TCM_ALIGN 128u
/* Highest address of the decoder's working set inside its core pair's two banks
 * (the flooding working set is 4 x 316 x 384 B + 2 x 27008 B = 526.75 KiB at
 * Z=384, the largest NR LDPC lifting size).  The remaining 224 KiB of the pair
 * belong to core_mem.c (inner-RX workers); see the layout note above. */
#define NR_LDPC_TCM_MAIN_MAX (544u * 1024u)

/* one bit per block: which banks are already owned by a decoder instance */
static unsigned long nrLDPC_tcm_used_mask = 0;
static int8_t *nrLDPC_tcm_dev_base = NULL;
static int nrLDPC_tcm_state = 0; /* 0 = untried, 1 = ok, -1 = unavailable */

static inline int nrLDPC_tcm_cpu_id(void)
{
#if defined(__linux__) && defined(__riscv)
  /* We need the CPU *this thread* is running on, to pick the near TCM bank.
   * sched_getcpu()/CPU_* macros need _GNU_SOURCE, which the including TU may
   * already have frozen, so read field 39 ("processor") of the stat file.
   * MUST be /proc/thread-self: /proc/self resolves to the thread-group leader
   * in a multi-threaded process, so the DU's pool workers used to read the
   * main thread's CPU (X100) and silently fell back to the heap.
   * Called once per thread, so the fopen is irrelevant. */
  FILE *f = fopen("/proc/thread-self/stat", "r");
  if (f) {
    char buf[1024];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = 0;
    char *p = strrchr(buf, ')');
    if (p) {
      int field = 3; /* after ')' the next field is #3 (state) */
      char *q = p + 1;
      while (*q) {
        while (*q == ' ')
          q++;
        if (!*q)
          break;
        if (field == 39) {
          int c = atoi(q);
          return c < 0 ? 0 : c;
        }
        while (*q && *q != ' ')
          q++;
        field++;
      }
    }
  }
  return 0;
#else
  return 0;
#endif
}

/*! \brief mmap /dev/tcm once per process.  Returns NULL when unavailable. */
static inline int8_t *nrLDPC_tcm_base(void)
{
  if (nrLDPC_tcm_state == 1)
    return nrLDPC_tcm_dev_base;
  if (nrLDPC_tcm_state == -1)
    return NULL;
  nrLDPC_tcm_state = -1;
  /* [k3-simplify] Banked TCM is available to every decoder thread; there is no
   * switch.  nrLDPC_tcm_slab() below refuses it on the X100 cores (cpu < 8) and falls
   * back to the 128-byte aligned heap otherwise, or when the thread's bank pair is
   * already taken, so a thread only ever lands in TCM when it runs on an A100 core.
   * It must NOT depend on OAI_FEC_A100 any more: the decode pool is configured by
   * k3_tuning.fec_a100 in the configuration file, so that environment variable is
   * normally empty. */
#if defined(NR_LDPC_TCM_HAVE_DEV)
  {
    int fd = open("/dev/tcm", O_RDWR);
    if (fd < 0)
      return NULL;
    void *p = mmap(NULL, NR_LDPC_TCM_TOTAL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED || p == NULL)
      return NULL;
    nrLDPC_tcm_dev_base = (int8_t *)p;
    nrLDPC_tcm_state = 1;
    return nrLDPC_tcm_dev_base;
  }
#else
  return NULL;
#endif
}

/*!
 * \brief Return a per-thread 128-byte aligned slab of at least \p need bytes.
 * \param need Required size in bytes (up to 2 banks, i.e. 768 KiB).
 * \param tag  Short label used in the one-shot diagnostic print.
 *
 * One A100 core pair owns two adjacent banks, so a 525 KiB flooding working set
 * (4 x 316 x 384 B + 2 x 68 x 384 B) still fits, and lands in the *pair's* two
 * banks because the run is pinned to cpu 8+i.
 */
/* Per-thread state of the arena above.  One reservation per thread; the decoder
 * path takes the front of it (nrLDPC_tcm_slab) and nrLDPC_tcm_extra() bumps the
 * tail, so a thread can keep more than one buffer in its core-local memory. */
static __thread int8_t *nrLDPC_tcm_tl_slab = NULL; /* this thread's slab */
static __thread size_t nrLDPC_tcm_tl_size = 0;     /* its size (2 banks, or the heap size) */
static __thread size_t nrLDPC_tcm_tl_extra = 0;    /* bytes of it handed out as extras */
static __thread int nrLDPC_tcm_tl_is_tcm = 0;      /* 1 when the slab is core-local memory */

static inline int8_t *nrLDPC_tcm_slab(size_t need, const char *tag)
{
  need = (need + NR_LDPC_TCM_ALIGN - 1) & ~(size_t)(NR_LDPC_TCM_ALIGN - 1);

  if (nrLDPC_tcm_tl_slab && nrLDPC_tcm_tl_size >= need)
    return nrLDPC_tcm_tl_slab;

  /* [tcm-oneshot] Reserve the core pair's two banks on the FIRST call and never
   * grow again.  The layered arena size follows Z (361 KB at Z=208/224, 422 KB
   * at Z=288, 482 KB at Z=384), so a `slab_size >= need` test alone re-allocated a
   * bigger slab every time the scheduler raised Z - the old slab was never
   * returned and nrLDPC_tcm_used_mask only grows, which exhausted the 8 banks
   * inside one run (11 allocations + 6 heap fallbacks in 15 s) and pushed later
   * threads onto far banks (52x slower).  A 2-bank reservation always leaves 2
   * banks per core pair for that pair's single worker. */
  const size_t reserve = need < 2 * NR_LDPC_TCM_BLOCK_SIZE ? 2 * NR_LDPC_TCM_BLOCK_SIZE : need;
  const int nblk = (int)((reserve + NR_LDPC_TCM_BLOCK_SIZE - 1) / NR_LDPC_TCM_BLOCK_SIZE);

  int8_t *base = nrLDPC_tcm_base();
  const int cpu_now = nrLDPC_tcm_cpu_id();
  /* TCM is only usable from the A100 cluster (cpu >= 8).  Measured on this
   * board: an X100 core pays ~112 us for the same 384-byte vector copy that
   * costs 24 ns on A100 (far-bank A100 access is "only" 52x slower).  Refuse
   * TCM elsewhere so the caller silently gets the aligned heap.
   * [k3-shared-tcm] `need <= NR_LDPC_TCM_MAIN_MAX` keeps the slab out of the
   * tail that core_mem.c hands to the inner-RX workers of the same core pair. */
  if (base && cpu_now >= 8 && nblk >= 1 && nblk <= 2 && need <= NR_LDPC_TCM_MAIN_MAX) {
    int pref = (cpu_now - 8) % NR_LDPC_TCM_NUM_BLOCKS;
    if (nblk == 2)
      pref &= ~1;
    for (int k = 0; k < NR_LDPC_TCM_NUM_BLOCKS; k++) {
      const int b = (pref + k) % NR_LDPC_TCM_NUM_BLOCKS;
      unsigned long bits = 0;
      for (int q = 0; q < nblk; q++)
        bits |= 1ul << ((b + q) % NR_LDPC_TCM_NUM_BLOCKS);
      if ((b % 2) && nblk == 2)
        continue; /* a 2-bank slab must start on an even bank */
      if (nrLDPC_tcm_used_mask & bits)
        continue;
      nrLDPC_tcm_used_mask |= bits;
      nrLDPC_tcm_tl_slab = base + (size_t)b * NR_LDPC_TCM_BLOCK_SIZE;
      nrLDPC_tcm_tl_size = reserve;
      nrLDPC_tcm_tl_is_tcm = 1;
      nrLDPC_tcm_tl_extra = 0;
      fprintf(stderr,
              "[ldpc-tcm] cpu%d %s: bank%d..%d @%p (%zu B requested, main region ends at +%u KiB)\n",
              cpu_now,
              tag,
              b,
              b + nblk - 1,
              (void *)nrLDPC_tcm_tl_slab,
              need,
              NR_LDPC_TCM_MAIN_MAX >> 10);
      return nrLDPC_tcm_tl_slab;
    }
  }

  /* heap fallback, still 128-byte aligned (A100 pays 2x-6x on unaligned
   * 128-byte vector loads, so alignment matters even off TCM) */
  nrLDPC_tcm_tl_slab = (int8_t *)aligned_alloc(NR_LDPC_TCM_ALIGN, need);
  nrLDPC_tcm_tl_size = need;
  nrLDPC_tcm_tl_is_tcm = 0;
  nrLDPC_tcm_tl_extra = 0;
  fprintf(stderr,
          "[ldpc-tcm] heap fallback cpu%d %s: %zu B @%p (%s)\n",
          cpu_now,
          tag,
          need,
          (void *)nrLDPC_tcm_tl_slab,
          !base                 ? "no /dev/tcm"
          : cpu_now < 8         ? "TCM is A100-only (cpu >= 8)"
          : need > NR_LDPC_TCM_MAIN_MAX ? "working set larger than the main region"
                                : "no free bank pair");
  return nrLDPC_tcm_tl_slab;
}

/*!
 * \brief Sub-allocate \p need bytes from the tail of this thread's TCM slab.
 * \return 128-byte aligned pointer inside [MAIN_MAX, slab size), NULL when the
 *         thread owns no core-local slab or the tail is exhausted.
 *
 * The decoder slab (nrLDPC_tcm_slab) keeps the front of the pair's two banks;
 * this hands out what is left of them to other buffers of the *same* thread, so
 * no second reservation is needed.  It never crosses NR_LDPC_TCM_MAIN_MAX and
 * can never collide with the front.  Callers fall back to the heap on NULL.
 */
static inline int8_t *nrLDPC_tcm_extra(size_t need, const char *tag)
{
  if (!need || !nrLDPC_tcm_tl_is_tcm)
    return NULL;
  need = (need + NR_LDPC_TCM_ALIGN - 1) & ~(size_t)(NR_LDPC_TCM_ALIGN - 1);
  const size_t tail = nrLDPC_tcm_tl_size > NR_LDPC_TCM_MAIN_MAX ? nrLDPC_tcm_tl_size - NR_LDPC_TCM_MAIN_MAX : 0;
  if (nrLDPC_tcm_tl_extra + need > tail) {
    fprintf(stderr,
            "[ldpc-tcm] tail exhausted for %s: %zu B wanted, %zu of %zu B left\n",
            tag,
            need,
            tail - nrLDPC_tcm_tl_extra,
            tail);
    return NULL;
  }
  int8_t *p = nrLDPC_tcm_tl_slab + NR_LDPC_TCM_MAIN_MAX + nrLDPC_tcm_tl_extra;
  nrLDPC_tcm_tl_extra += need;
  fprintf(stderr, "[ldpc-tcm] %s: +%zu B @%p (TCM tail %zu/%zu B used)\n", tag, need, (void *)p, nrLDPC_tcm_tl_extra, tail);
  return p;
}

#endif /* __NR_LDPC_TCM__H__ */
