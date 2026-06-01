#ifndef DISPATCHER_H
#define DISPATCHER_H

#include "m68k_types.h"
#include "m68k_cpu.h"
#include "codecache.h"
#include "codegen.h"

/* JIT dispatcher: owns the codecache arena and the block hash table, and
 * drives the find-or-compile / enter-block loop.
 *
 * On the ESP32-S3 a compiled block executes natively; on the host build
 * (where the CPU is x86) it runs through jit/xtensa_sim.c. Both paths go
 * through enter_block(), selected by #ifdef ESP_PLATFORM. */

#ifndef M68K_JIT_ARENA_KB
#define M68K_JIT_ARENA_KB 1024u
#endif

/* Estimated LX7-instruction cost of one CALLX0→m68k_step helper fallback
 * (the reference interpreter's average per-opcode cost). Used only to
 * weight helper calls in the host JIT-cost benchmark metric. */
#ifndef M68K_JIT_HELPER_LX7_COST
#define M68K_JIT_HELPER_LX7_COST 64u
#endif

typedef struct m68k_dispatcher {
    m68k_cpu  *cpu;
    codecache  cc;
    void      *arena;
    u32        arena_cap;

    m68k_block *buckets[M68K_JIT_BLOCK_BUCKETS];
    m68k_block *lru_head;   /* MRU end (most recently dispatched)       */
    m68k_block *lru_tail;   /* LRU end (coldest — the O(1) evict victim) */

    /* Stats. */
    u64 blocks_compiled;
    u64 blocks_executed;
    u64 helper_ops_total;
    u64 inline_ops_total;
    u64 chain_hits;
    u64 chain_misses;
    u64 chain_cache_matches;  /* of chain_hits, how many had prev->cache_sig == next->cache_sig */
    u64 prefetch_compiles;    /* M6.71 — blocks compiled via the static-successor prefetch path */
    u64 prefetch_hits;        /* of chain_misses, how many resolved to a block prefetch had already compiled */
    u64 interp_fallbacks;   /* ops run via m68k_step when compile failed */
    u64 fb_cold;            /* fallbacks via the hotness gate (cold block)   */
    u64 fb_budget;          /* fallbacks via the compile-token budget throttle */
    u64 fb_fail;            /* fallbacks where get_block returned NULL (compile failed) */
    u64 arena_resets;
    u64 smc_invalidations;
    u64 lru_evictions;        /* subset of smc_invalidations bumped by LRU/FIFO
                               * eviction (vs true guest-write SMC drops) — lets
                               * the heartbeat separate eviction thrash from
                               * self-modifying-code invalidation. */
    u64 hot_bypass;           /* get_block dispatches where hotness was already
                               * >= threshold (gate did NOT interpret-first) */
    u64 hot_gated;            /* get_block dispatches that reached threshold the
                               * legit way (interpreted then promoted) */
    /* Host-CPU-cycle (CCOUNT) accounting of where wall-time goes in the run
     * loop, to localize the relocation-phase slowdown. prof_compile INCLUDES
     * prof_evict (eviction happens inside the compile's codecache_alloc). */
    u64 prof_tick;            /* mac_mem_tick (VIA/timers/VBL/sound)   */
    u64 prof_compile;         /* get_block (compile or L2-rehydrate)   */
    u64 prof_exec;            /* enter_block (native JIT execution)    */
    u64 prof_interp;          /* m68k_step (hotspot-gate interpretation) */
    u64 prof_evict;           /* lru_evict_cb (subset of prof_compile) */

    /* Host-only JIT-cost accounting (xtensa_sim). xt_instrs is the number
     * of native Xtensa instructions the generated code ran (≈ LX7 cycles
     * on the real target); helper_calls is the CALLX0→m68k_step count.
     * The estimated LX7 cost of the workload is
     *   xt_instrs + helper_calls * M68K_JIT_HELPER_LX7_COST.
     * This is the benchmark metric the optimisation loop minimises. */
    u64 xt_instrs;
    u64 helper_calls;

    bool no_cache;          /* bench toggle: recompile every dispatch */

    /* M6.71 / M6.72 — prefetch policy:
     *  PREFETCH_NONE   — no speculative compilation (default).
     *  PREFETCH_STATIC — after compile, also compile every statically-
     *                    known successor (Bcc-both-branches included),
     *                    depth 1. M6.71.
     *  PREFETCH_CHAIN  — only follow *unambiguous* successors (BRA /
     *                    BSR / JMP / fall-through, NOT Bcc / DBcc),
     *                    but follow them to depth `prefetch_depth`.
     *                    Reduces compile waste from cold conditional
     *                    branches and amortises more cold-start cost
     *                    on linear-chain code. M6.72. */
    u8   prefetch_mode;
    u8   prefetch_depth;    /* CHAIN-mode follow depth (default 2). */

    /* Eviction policy knobs (runtime-tunable for the board `t`/`h`/`p` cmds).
     *  reset_hotness_on_evict — when an LRU-evicted block is dropped, zero its
     *    hotness so it must re-earn `compile_threshold` interp passes before it
     *    recompiles. ON (default) throttles L1<->L2 rehydrate churn during huge
     *    code bursts (boot). OFF lets a hot block whose working set exceeds L1
     *    rehydrate straight back (no re-interp) — better when the hot core is
     *    stable but slightly larger than the arena (e.g. a game's main loop).
     *  evict_protect_hot — when picking an LRU victim, skip blocks whose
     *    hotness is still at/above threshold (the proven-hot core), so the cold
     *    tail can't evict the hot inner loop. 0 disables (pure LRU). */
    bool reset_hotness_on_evict;
    u8   evict_protect_hot;

    /* Self-modifying-code tracking. The guest OS loads code segments into
     * RAM and reuses that RAM, so a cached block can outlive the code it
     * was compiled from. `code_pages` marks 256-byte pages that hold
     * compiled code — a cheap write fast-reject. A write to such a page
     * queues its EXACT address in `dirty_addrs`; the run loop then drops
     * only the blocks whose instruction range actually contains a queued
     * address (never while one is running). Address-precise — not page-
     * precise — invalidation is essential: the guest interleaves code and
     * data within 256-byte pages, so page granularity would invalidate hot
     * loop blocks on every adjacent data write and thrash recompilation. */
    u8   code_pages[8192];          /* bitmap: 65536 x 256-byte pages */
    u32  dirty_addrs[256];          /* exact guest addrs written to code pages */
    int  n_dirty;
    bool smc_overflow;              /* dirty queue full -> full flush */
    /* Diagnostic: last SMC drop (write addr + dropped block's guest range). */
    u32  dbg_smc_w, dbg_smc_pcs, dbg_smc_pce;

    /* Hotspot gate. Only JIT-compile a block once its entry pc has been
     * interpreted >= compile_threshold times; below that, interpret it.
     * 0 = compile on first sight (legacy behavior; host default). On a
     * small IRAM-bounded code cache this avoids compiling the flood of
     * run-once code an OS streams through at boot (which would otherwise
     * thrash compile+evict at ~100% miss). `hotness` is a per-guest-
     * instruction counter array indexed by (pc>>1) & hotness_mask; it must
     * be large enough to avoid aliasing across the guest address space, or
     * it saturates and the gate disables itself. NULL when the gate is off.
     * A collision only ever causes an early compile, never miscompilation. */
    u32  compile_threshold;
    u8  *hotness;
    u32  hotness_mask;

    /* Compile/rehydrate throttle — a GUEST-CYCLE token bucket. Each compile or
     * rehydrate spends one token; tokens refill at 1 per `token_div` guest
     * cycles (capped at `token_max`). It self-regulates: in steady state guest
     * cycles advance fast (~13 MHz) so tokens replenish and compiles flow
     * freely; during a code burst or eviction thrash guest progress stalls, so
     * tokens drain and the dispatcher falls back to BATCHED interpretation —
     * which is faster than rehydrating low-reuse blocks and keeps the
     * worst-case effective clock at/above interpreter speed. token_div 0 = off. */
    i32  compile_tokens;       /* available now (can go to 0) */
    u32  token_acc;            /* guest cycles accumulated toward next token */
    u32  token_div;            /* guest cycles per token (0 = throttle off) */
    i32  token_max;            /* token cap (burst allowance) */
    u64  token_last_cyc;       /* cpu->cycles at last refill */

    /* L2 code-byte cache (see dispatcher.c). A block is compiled ONCE; its
     * relocatable machine-code bytes live in PSRAM (l2_entry). On eviction the
     * IRAM copy is dropped but the bytes survive, so a re-dispatch RE-COPIES
     * (cheap) instead of RE-COMPILING (expensive). NULL buckets = L2 off. */
    struct l2_entry *l2_buckets[M68K_JIT_BLOCK_BUCKETS];
    codecache l2cc;        /* PSRAM byte arena for L2 (LRU, own evict cb)      */
    struct l2_entry *l2_lru_head, *l2_lru_tail;  /* L2 recency list            */
    bool  l2_on;
    u64   l2_rehydrates;   /* blocks re-instantiated from L2 (compile avoided) */
    u64   l2_publishes;    /* distinct blocks stored into L2                   */
    u64   l2_evicts;       /* L2 entries evicted to make room (LRU)            */
    u64   l2_stale;        /* L2 hits rejected by content-hash (guest SMC)     */
    u64   l2_full;         /* publishes skipped because even eviction couldn't fit */
} m68k_dispatcher;

/* Enable the hotspot gate with compile threshold `n` (0 = compile
 * immediately, the default). Lazily allocates the `hotness` counter map
 * (~2 MB; from PSRAM on the ESP32-S3). If the allocation fails the gate
 * stays off. Call after m68k_dispatcher_init*. */
void m68k_dispatcher_set_compile_threshold(m68k_dispatcher *d, u32 n);

bool m68k_dispatcher_init(m68k_dispatcher *d, m68k_cpu *cpu);
/* Extended init: pick an arena size (KB) and an eviction policy
   (CC_MODE_BUMP / CC_MODE_LRU / CC_MODE_FIFO). The plain init uses
   M68K_JIT_ARENA_KB and CC_MODE_BUMP. */
bool m68k_dispatcher_init_ex(m68k_dispatcher *d, m68k_cpu *cpu,
                             u32 arena_kb, u8 evict_mode);
/* Prefetch policy values for m68k_dispatcher_set_prefetch. */
enum {
    PREFETCH_NONE   = 0,
    PREFETCH_STATIC = 1,
    PREFETCH_CHAIN  = 2,
};
/* Set the prefetch policy + chain-follow depth (used by CHAIN only).
 * Cheap to flip at runtime — only affects what get_block does
 * post-compile. Passing `depth = 0` is treated as the default (2). */
void m68k_dispatcher_set_prefetch(m68k_dispatcher *d, u8 mode, u8 depth);

/* Cap compiles+rehydrates per run_until chunk (0 = unlimited). Bounds JIT
 * overhead during code bursts so the worst-case throughput stays >= interp. */
void m68k_dispatcher_set_compile_budget(m68k_dispatcher *d, u32 per_chunk);
void m68k_dispatcher_shutdown(m68k_dispatcher *d);

/* Eviction-policy knobs (see the struct fields). reset_hotness: 0/1 (re-earn
 * the compile gate after an LRU eviction). protect_hot_window: 0 = pure LRU,
 * else scan that many of the coldest blocks and evict the least-executed. */
void m68k_dispatcher_set_evict_policy(m68k_dispatcher *d, int reset_hotness,
                                      u8 protect_hot_window);

/* Run compiled blocks until cpu->cycles >= until or the CPU halts. */
void m68k_dispatcher_run_until(m68k_dispatcher *d, u64 until);

#endif
