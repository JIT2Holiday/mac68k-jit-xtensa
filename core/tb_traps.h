/* tb_traps — high-level emulation (HLE) of the hottest Macintosh Toolbox/OS
 * A-line traps.
 *
 * Profiling Missile Command on the PaperS3 showed ~25% of execution is the
 * ROM trap path: the A-line dispatcher (vector 10, 0x401F52) plus a handful of
 * very-high-frequency Toolbox routines. The game's working set is far too large
 * to keep JIT-compiled, so that path runs interpreted. Re-implementing the
 * hottest traps in native C and intercepting them BEFORE the A-line exception
 * skips the ROM dispatcher and the ROM routine entirely.
 *
 * Interception point: m68k_step's 1010 case and m68k_jit_aline_trap, where
 * cpu->pc already points PAST the trap word (op_pc + 2). A handler reads its
 * arguments (Toolbox = Pascal stack convention; OS = registers), does the work,
 * writes results, fixes the stack, and returns true. Returning false falls
 * through to the real ROM dispatcher (correctness fallback for anything not
 * implemented or any case the C path isn't sure about).
 */
#ifndef TB_TRAPS_H
#define TB_TRAPS_H

#include "m68k_types.h"

struct m68k_cpu;

/* Compile-time master enable for the entire Toolbox-HLE feature. Build with
 * -DM68K_TB_HLE=0 to remove it completely: tb_dispatch() becomes an inlined
 * `return false`, so the 1010 trap path is exactly the original ROM-only path
 * with zero overhead and tb_traps.c compiles to nothing. Default ON. */
#ifndef M68K_TB_HLE
#define M68K_TB_HLE 1
#endif

#if !M68K_TB_HLE
static inline bool tb_dispatch(struct m68k_cpu *cpu, u16 trap) {
    (void)cpu; (void)trap; return false;
}
#else

/* Master switch (default ON). Lets the board A/B the HLE against the ROM path
 * at runtime to verify correctness and measure the speed-up. */
extern bool g_tb_enable;

/* Per-trap hit counters (diagnostic): g_tb_hits[k] is how many times the kth
 * implemented trap was served natively. Indexed by TB_* below. */
enum { TB_EmptyRgn, TB_PtInRgn, TB_HLock, TB_HUnlock, TB_Dispatch, TB_NTRAPS };
extern u32 g_tb_hits[TB_NTRAPS];

/* Try to serve trap `trap` (the full 0xAxxx word) natively. Returns true if
 * handled (cpu->pc already advanced); false to fall through to the ROM. */
bool tb_dispatch(struct m68k_cpu *cpu, u16 trap);

#endif /* M68K_TB_HLE */
#endif /* TB_TRAPS_H */
