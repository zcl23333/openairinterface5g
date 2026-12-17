/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \file nr_fec_a100.h
 * \brief Offload the LDPC decode of the UL chain to the K3 A100 cluster.
 *
 * Why: on the K3 the A100 cluster (cpu8-15) has a 1024-bit vector unit and, per
 * core pair, two near TCM banks -- the aligned layered TCM decoder runs ~1.4x
 * faster there than the same code on X100, and it does not compete with the DL
 * for the X100 cores.  The X100 chain keeps everything else (FEP, channel
 * estimation, demodulation); only nrLDPC_coding_decoder() moves.
 *
 * Design rules that this file enforces:
 *   * the handoff is issued from the *dedicated* L1 RX thread and it waits
 *     there.  It is never issued from a thread-pool task: holding a pool worker
 *     while waiting for A100 would be worse than decoding in place.
 *   * each worker writes its own TID to /proc/set_ai_thread *before* touching
 *     any vector code (the VLEN switch is per thread and must precede the first
 *     vsetvl in that thread's stack frame), then pins itself to its core.
 *   * the segment tasks of the decoder run INLINE on the worker (an empty pool
 *     has len_thr == 0, and pushTpool() then executes the task synchronously),
 *     so the whole decode stays inside the A100 cluster and the TCM slab that
 *     the layered kernel allocates is the worker's own bank.
 *
 * RISC-V only, and off by default:  OAI_FEC_A100=<nworkers>  (1..8), plus
 * OAI_FEC_A100_CORE0=<first cpu> (default 8).
 */

#ifndef __NR_FEC_A100_H__
#define __NR_FEC_A100_H__

#if defined(__riscv) && !defined(NO_TPOOL_TX_RX_SPLIT)

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sched.h>
#include <time.h>
#include <sys/types.h>
#include <sys/syscall.h>
#include "PHY/CODING/nrLDPC_coding/nrLDPC_coding_interface.h"

/*! [fec-a100-pool] A real thread pool whose workers live in the A100 cluster.
 *
 * This replaces the hand-off design above.  `initNamedTpool()` creates its workers
 * through `threadCreate(..., affinity >= 8)`, which routes them to `tc_ai_wrapper`
 * (see common/utils/system.c): each writes its own TID to /proc/set_ai_thread and then
 * pins itself, so the whole pool runs in the A100 cluster.  Pointing
 * `slot_parameters.threadPool` at it makes nrLDPC_coding_decoder() push the C code
 * blocks of one slot onto N A100 cores and join -- no hand-off thread, no cond var,
 * and nothing shared between workers except the pool's own queues.
 *
 * OAI_FEC_A100=<n>      number of workers (1..4, clamped to stay inside cpu8..15)
 * OAI_FEC_A100_CORE0=<c> first core (default 8)
 * returns NULL when the offload is disabled, so the caller keeps the normal path.
 *
 * The A100 core list is built consecutively from the first core; a stride of 2
 * (8,10,12,14) is only *recommended*, because in nrLDPC_tcm.h each pair shares a
 * bank pair.  Originally the
 * 3 MiB TCM is 8 banks of 384 KiB and the decoder's ~482 KiB working set makes
 * every slab reserve TWO banks ("a 2-bank slab must start on an even bank"), so
 * the 8 banks only yield FOUR slabs: {0,1},{2,3},{4,5},{6,7}.  The core pairs are
 * (cpu8,cpu9)->{0,1}, (cpu10,cpu11)->{2,3}, (cpu12,cpu13)->{4,5},
 * (cpu14,cpu15)->{6,7}.  Pinning two decoders to cpus 8+9 therefore makes the
 * second one take the *next* pair's banks, i.e. a FAR bank: measured on this
 * board, far-bank is 52x slower (1253 ns vs 24 ns per 384 B).  One core per pair
 * -- 8,10,12,14 -- gives every worker its own near pair. */
/* [k3] Set from gNBs.[0].k3_tuning.fec_a100 by the gNB application;
 * -1 = not configured (fall back to OAI_FEC_A100 / disabled). */
extern int k3_fec_a100_conf;
extern int k3_fec_a100_core0_conf;

static inline tpool_t *fec_a100_pool(void)
{
  static tpool_t pool;
  static int state = -1; /* -1 unknown, 0 off, 1 on */
  if (state >= 0)
    return state ? &pool : NULL;

  int n = k3_fec_a100_conf;
  const char *e = getenv("OAI_FEC_A100");   /* command line / env overrides the conf */
  if (e && *e)
    n = atoi(e);
  if (n <= 0) {
    state = 0;
    return NULL;
  }
  /* [k3] OAI_FEC_A100_CORE0 overrides k3_tuning.fec_a100_core0 (default 8) */
  const char *c = getenv("OAI_FEC_A100_CORE0");
  int c0 = (c && *c) ? atoi(c) : k3_fec_a100_core0_conf;
  if (c0 < 8 || c0 > 15)
    c0 = 8;
  /* One core per TCM bank pair: the decoder's ~482 KiB working set reserves TWO
   * banks per slab and a 2-bank slab must start on an EVEN bank.  Consecutive cores
   * would put a worker on the far bank of its pair, which is ~52x slower (1253 ns vs
   * 24 ns per 384 B) -> UL decode collapses -> only small UL grants (measured: UL
   * 32.5 Mbps with stride 2 vs 9.7 Mbps with consecutive cores). */
  if (c0 & 1)
    c0--;
  if (n > 4)
    n = 4;
  if (c0 + 2 * (n - 1) > 15)
    n = (15 - c0) / 2 + 1;

  char params[64];
  const char *lst = NULL;
  if (lst && lst[0]) {
    /* [dec-cores] explicit core list, e.g. "0,5,6,8,10": the X100 cores that used to
     * decode inside the RX pool PLUS A100 cores (which get a near TCM bank pair;
     * X100 threads fall back to the aligned heap because TCM is refused below cpu8).
     * One pool, one pushTpool per slot, so the C code blocks spread over all of them. */
    snprintf(params, sizeof params, "%s", lst);
  } else {
    int off = 0;
    for (int i = 0; i < n; i++)
      off += snprintf(params + off, sizeof params - off, i ? ",%d" : "%d", c0 + 2 * i);
  }
  initTpool(params, &pool, false);
  fprintf(stderr,
          "[fec-a100-pool] %d decode worker(s) on cpu%s via tpool "
          "(stride 2 = one core per TCM bank pair; consecutive cores are ~52x slower)\n",
          n,
          params);
  state = 1;
  return &pool;
}

#endif /* __riscv */
#endif /* __NR_FEC_A100_H__ */
