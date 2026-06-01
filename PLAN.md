# mac68k-jit-xtensa — Design

## 1. Goal

Run a Motorola 68000 Macintosh on an ESP32-S3 (dual-core Xtensa LX7 @
240 MHz). The 68000 is roughly two orders of magnitude slower per-clock
than the LX7, but a plain interpreter still loses too much to fetch/
decode/dispatch overhead. So the CPU is **JIT-compiled**: 68000 basic
blocks are translated, once, into native Xtensa machine code that the
LX7 then executes directly.

`gbjit-xtensa` (a Game Boy JIT for the same target) is the reference for
the infrastructure — its Xtensa LX7 encoder, code cache, host Xtensa
simulator and CALL0⇄windowed bridge are reused here essentially verbatim.
mini vMac is the reference for the Macintosh peripherals.

## 2. The Xtensa target — the things that bite

- ESP32-S3 uses the **CALL0 ABI** internally for the JIT (no register
  windows); IDF's C code is **windowed**. Crossing that boundary needs a
  hand-written trampoline that never touches `a1`.
- The code cache must be **executable IRAM**, allocated `MALLOC_CAP_EXEC`.
  IRAM rejects 8-bit stores (`LoadStoreError`) — all code emission and
  buffer clearing is done with 32-bit word stores.
- 24-bit instructions; a 16-bit "density" subset exists but is unused.
- `L32R` loads a 32-bit literal from a pool placed *before* the code.

## 3. The 68000 — what makes it harder than the GB CPU

- 16 × 32-bit registers (D0-D7, A0-A7), a 16-bit SR, big-endian memory.
- **Variable-length instructions**: a 16-bit opcode word plus 0-N
  extension words. The JIT's block walker must size every instruction.
- 12 effective-addressing modes, several with their own extension words
  and pre-decrement / post-increment side effects.
- Five condition codes (X N Z V C) with per-instruction-class rules.

## 4. JIT design

### 4.1 Translation unit
A basic block starts at a PC and runs forward until a control-flow
instruction (branch / jump / return / trap / stop), capped at 64
instructions. `m68k_decode_at` sizes each instruction without executing
it; this MUST agree with the interpreter's actual decode or the runtime
PC desyncs from the discovered block (a real bug found and fixed during
bring-up — see STATUS.md).

### 4.2 Block memory layout
```
+------------------+ <- block->code
|  literal pool    |   cpu_state base + helper address
+------------------+ <- entry_off
|  prologue        |   a3 = cpu_state base; stash CALL0 return PC
|  body            |   per-instruction: inline native, or CALLX0 helper
|  epilogue        |   restore return PC; JX back to the dispatcher
+------------------+
```

### 4.3 Register convention (CALL0)
`a0` return address (stashed in `cpu->jit_ret_pc`, clobbered by CALLX0),
`a1` stack pointer (never touched), `a2` call argument, **`a3` the
cpu_state base — it survives helper calls** (the trampoline preserves
the windowed-callee-safe `a0..a7` range), `a8..a15` inline scratch.

### 4.4 Inline vs fallback
The JIT emits native Xtensa for ~150 opcode classes — every MOVE /
MOVEQ / MOVEA / MOVEM / LEA / PEA / LINK / UNLK variant the boot + bench
hit, the full immediate / register / `(d16,An)` / `(d8,An,Xn)` /
`(xxx).W` ADD / ADDQ / ADDA / SUB / SUBQ / SUBA / CMP / CMPI / CMPM /
CMPA forms, NEG / TST / CLR, ADDX / SUBX / NEGX / NOT (Dn forms; .L
done), EXT, BCD, MUL.W, the full static-imm bit ops to Dn / `(An)` /
`(d16,An)` / `(xxx).W` plus dynamic-Dm bit ops to `(An)`, every
`#imm,Dn` ASR / ASL / LSR / LSL / ROR / ROL / ROXR / ROXL across .B /
.W / .L sizes, Scc, JSR / JMP / RTS / RTE / DBcc (with in-RAM fast
paths that read 4 BE bytes inline instead of bridging), Bcc.S /
Bcc.W / BRA.W, fused-TST+Bcc / MOVE+Bcc / CMP+Bcc / CMPI+Bcc / EXT+Bcc
terminators, MOVE.L push / pop patterns, MOVEM predec / postinc inlined
under a size threshold, plus ~30 custom `m68k_jit_*` fast helpers for
the MMIO and exception slow paths (RTS / BSR.S / BSR.W / JSR
(An)+(d16,PC) / MOVE-L address-form family / MOVE-W address-form
family / MOVE-B address-form family / mem-to-mem .B+.W+.L /
MOVEA-L+W (d16,An),Am / CMP.W (addr),Dn / CLR.W (An)+ / line-A +
line-F traps / RTE / ORI.B / BTST / MOVEM / …). Full X / N / Z / V /
C computation derived from the standard carry / overflow bit
identities; lazy-CC liveness skips materialising flags that no
downstream op reads. Every other instruction becomes a `CALLX0` into
the reference interpreter's `m68k_step`.

See [`INSTRUCTIONS.md`](INSTRUCTIONS.md) for the per-instruction map.

### 4.5 Dispatch & chaining
The dispatcher hashes blocks by start PC and keeps a per-block
"predicted next" cache so a hot block re-enters its successor without
a hash probe. **On the ESP32 build**, the block epilogue ends with a
`jx` directly to the predicted successor's entry — the dispatcher is
bypassed entirely when prediction hits, bounded by a `chain_budget`
counter that forces an occasional dispatcher return so VIA / IRQs get
serviced (~16 chained blocks max; sub-ms IRQ latency).

When the predecessor's register-cache configuration matches the
successor's, the chain JX skips the next block's prologue too — going
straight to the body, R_SR + cache slots already valid in registers
(M6.62; 99.7 % of boot's chain hits qualify). On the host build the
chain epilogue is `#ifdef ESP_PLATFORM`-gated — the in-tree Xtensa
simulator runs one block per invocation and can't follow a JX out of
the current block's code memory.

### 4.6 Codecache + eviction
A single-arena codecache holds compiled blocks. Three eviction policies
are selectable at runtime via `--evict`: bump (default, hard cliff on
arena overflow), per-block LRU (free-list with O(N) coldest-block
scan), and circular FIFO (ring write cursor evicts overlapping blocks).
A sweep at multiple arena sizes (`scripts/evict_sweep.sh`) shows bump
suffers a 35 % cliff under 512 KB on boot while LRU and FIFO hold flat
across 16 KB → 4 MB. Practical ESP32 implication: the JIT-arena IRAM
allocation can shrink to 256 KB with FIFO eviction without regression.

### 4.7 Host vs target
The same `jit/` code serves both. On the host (x86 / arm64) generated
blocks cannot run natively, so they execute on `jit/xtensa_sim.c` —
a small, independently-written Xtensa interpreter. This lets `ctest`
actually *run* JIT output on every host build. On the ESP32-S3 the
code runs directly on the LX7.

### 4.8 Correctness workflow
`ctest` runs four checks: the interpreter / encoder unit tests, a
JIT/interp differential on hand-crafted snippets, and a lockstep
block-by-block diff (`--diff-jit-trace`) on a frozen Speedometer
snapshot. The lockstep test is what catches "the JIT inline arm for
op X drifted from the interpreter" — see M6.68 in `STATUS.md` for a
walk-through of a real SR-flush bug it found that the snippet suite
had missed.

## 5. Macintosh model

Memory map (24-bit bus): RAM at 0 (ROM overlaid until cleared), ROM at
0x400000, a 6522 VIA in the 0xE8xxxx region, and harness debug ports at
0xF00000 (serial out + a clean guest-exit port). The VIA models the T1
timer and the ~60 Hz vertical-blank interrupt (autovectored to IPL 1).
A 512×342 1bpp framebuffer is carved from the top of RAM.

## 6. Milestones

1. **M1 — interpreter + memory** ✅ reference 68000 core, Mac memory /
   VIA, the demo ROM. Self-tested.
2. **M2 — Xtensa encoder + sim** ✅ reused from gbjit; round-trip tested.
3. **M3 — basic JIT (host)** ✅ block discovery, inline fast set +
   interp fallback, dispatcher, predicted-next chaining.
   Differential-tested against the interpreter.
4. **M4 — JIT on ESP32-S3 under QEMU** ✅ executable IRAM arena, the
   CALL0 ⇄ windowed bridge, native block execution. `RESULT: PASS`.
5. **M5 — first optimisation pass** ✅ reverted after a `--diff-jit`-
   gated correctness check (added afterwards) found bugs the demo-only
   ctest had missed. Tooling kept: `--load-snapshot`, `--profile`,
   `--diff-jit`, the xtensa_sim instruction counter, the M5 ALU
   snippets, the test_jit branch. Subsequent passes do each
   optimisation behind that gate one at a time.
6. **M6 — real Mac ROM** ✅ boots a real Macintosh Plus ROM with
   System 6.0.5 to the Finder desktop. Needed: the Mac Plus
   peripheral model (VIA / RTC / SCC / SCSI), CPU bug fixes
   (line-A traps, MOVEP, ABCD / SBCD / NBCD), mini vMac's `.Sony`
   driver patch for floppy I/O, and JIT self-modifying-code
   invalidation.

   The post-M6 work (M6.10 → M6.70 in `STATUS.md`) is the bulk of the
   JIT's perf and correctness state today:

   - **M6.10–M6.30** — within-block register caching, comprehensive
     lazy CC liveness, fused CMP+Bcc terminators, ADDX2-based cycle
     fuse, sext memoization. Bench moved from ~6 lx7/cyc to 1.279
     (5.05 × interp, exceeding the original 5 × goal).
   - **M6.30–M6.50** — inlined RTS, JMP (xxx).L, MOVE.L push / pop
     extended to An sources, MOVEM small-N inlines, fast-path MMIO
     helpers (ORI.B, BTST, MOVEM.L (An)+, MOVE.W (An)+,Dn). Cycle-
     accounting bugs fixed (M6.52: ADD.W cycle, M6.53: ADDA.W cycle).
   - **M6.54** — native block chaining on ESP32 with `chain_budget`
     and `current_block` cpu-state fields. Host metrics unchanged
     (chain epilogue is `#ifdef ESP_PLATFORM`-gated); estimated
     ~12 % boot win on hardware.
   - **M6.55–M6.58** — chain-correctness audit: a0 / jit_ret_pc
     restored before chain JX (M6.55), `chain_budget = 0` on SMC
     writes (M6.56), `chain_budget = 0` on STOP / RESET / halt
     (M6.57), pre-computed `entry_addr` per block (M6.58, −2 LX7
     ops per chain hit).
   - **M6.61–M6.62** — cross-block register caching. Measurement
     showed 99.7 % of boot's chain transitions share cache layout;
     the chain JX target is precomputed at predict time to either
     `entry_addr` (full prologue) or `body_addr` (skip prologue
     entirely, registers already valid). ~3 % additional boot win
     on hardware.
   - **M6.63** — runtime-selectable code-cache eviction (bump / LRU /
     FIFO) plus a per-arena-size sweep (`scripts/evict_sweep.sh` →
     `scripts/evict_sweep.png`). Confirmed FIFO is the pragmatic
     ESP32 pick — same `lx7_per_cyc` as LRU at fraction of
     allocator overhead.
   - **M6.64–M6.67** — scripted-run keyboard support, MacBench /
     THINK C bench-target notes, full boot-script coordinate
     mapping (Infinite HD opens at correct icon centre).
   - **M6.68–M6.70** — SR-flush latent bug class found via
     `--diff-jit` (lurking since at least M6.61, missed by ctest's
     curated snippets): `emit_helper_step_after_flush_undo` and
     `emit_jit_fast_helper` cleared `g_sr_dirty` at compile time
     even though their `emit_sr_flush` was inside a runtime
     slow-path branch. Fix: snapshot + restore. New ctest
     (`diff_jit_bench_lockstep`) locks the fix in.
   - **M6.71–M6.85** — chain prefetch (static + chain modes), CMP /
     CMPA inline expansion, fusion classes (MOVEA+ADDA absorption,
     LEA(d8,An,Xn)+ADDA, MOVE.L Dm,Dn+Bcc), unified RAM-or-ROM byte
     bounds for MOVE.B inlines.
   - **M6.91–M6.144** — the MMIO fast-helper round: 18 custom
     `m68k_jit_*` helpers replace `m68k_step` for the bench's 21K-hit
     RTS / BSR / MOVE.L (An)+,Dn / MOVE.B-address / MOVE.W (An)+,Dn
     MMIO patterns. Bench 100M real_lx7 dropped 1.253 → 1.197 (-4.5 %).
     `g_helper_touched_mask` narrowed per-helper to skip irrelevant
     cache reloads.
   - **M6.136–M6.152** — bridge-trajectory-safety rule established:
     M6.66's post-divergence chaotic region means a brand-new
     inline arm with bridge structure can swing boot 100M ±3 % even
     if its op pattern is rare or absent in boot's helper histo
     (M6.145 OR.W +2.2 %, M6.148 TST.B +32 %, both reverted). Safe
     categories — pure-register-op arms, slow-path-conversion of
     existing arms, compile-time-only fusion — landed cleanly
     (M6.141 Scc, M6.142 ADDX, M6.143 ROXR, M6.144 MOVE.L bridge swap,
     M6.146 LSL, M6.149 ROXL, M6.150 ROR/ROL, M6.151 ASL, M6.152
     ADDA.L).
   - **M6.153 / M6.197 / M6.203** — extra-bench snapshots: `boot-rom-init`
     (cycle 4 M, ROM memory test), `boot-system-load` (cycle 60 M, post-
     System-load), `boot-cycle100m` (mid INIT/extension load), and
     `boot-cycle30m` (Toolbox init) added to ctest. 11 tests total.
   - **M6.169–M6.193** — thinkc8 hotspot inline series: 25 inline arms
     targeting THINK C 8 folder-open helpers (TST.B / CMPA.L / CMP.L /
     MOVE.W / CMPI.W (d16,An) family, LINK / UNLK, PEA (d16,An), line-A
     trap fast helper, ORI.W #imm,SR, MOVE-from/to-SR mem forms).
     thinkc8 reached **helpers = 0** — every opcode in the snapshot is
     inline (M6.193).
   - **M6.225–M6.229** — boot-system-load slow-path conversion: 5 arms
     converted to two-register-arg helper bridges (MOVE.L (xxx).W,(An),
     ADD.L #imm32,Dn, JMP (d8,An,Xn), MOVE-mem-to-mem .B and .L
     indexed). boot-system-load reached **helpers = 0** (M6.229).
   - **M6.230–M6.243** — bit-op coverage extension (BTST/BCHG/BCLR/BSET
     static-imm to (An) and (d16,An)) plus the M6.236–M6.243 thinkc-
     bullseye MMIO sweep: 12 slow-path conversions of MOVE-W/L address-
     form arms to custom MMIO fast helpers, dropping bullseye real
     helpers 2.10 M → 0.98 M (−53 %).
   - **M6.232** — ROXR.L / ROXL.L .L silent 16-bit truncation fix
     (`xt_extui maskimm=31` wrapped to 15 in release). The
     long-standing M6.66 divergence trigger; diff_jit_trace now reaches
     step 360 (was 350).

   Current state: **speedo 100 M `lx7/cyc` = 1.179, boot 100 M = 1.656,
   thinkc-bullseye = 2.155**. Two snapshots (thinkc8-folder-open,
   boot-system-load) at **helpers = 0**. See `STATUS.md` for the full
   progression and `INSTRUCTIONS.md` for the per-instruction map.
   Triple-differential (JIT vs interp vs mini vMac) is SOP after any
   JIT-affecting change — see `memory/triple-differential.md`.

7. **M7 — real ESP32-S3 hardware (M5Stack PaperS3)** ✅ the JIT and the
   interpreter both boot System 6.0.5 to the Finder on silicon. This took the
   design from "host-simulated + qemu-reviewed" to "running on a real LX7":

   - **Silicon-only JIT correctness.** The `#if ESP_PLATFORM` path had never
     executed natively. Two bug classes the in-tree simulator structurally
     can't catch: instruction-memory coherence (a missing `ISYNC` after codegen,
     surfacing only under code-cache eviction pressure) and the windowed/CALL0
     register-window ABI (CALL8 helper bridges clobbering `R_SR` / a8–a15). Both
     fixed under `ESP_PLATFORM` guards; host behaviour unchanged.

   - **Memory-budget JIT.** ESP32-S3 can't execute from PSRAM and caps IRAM-exec
     at ~180 KB, far below the System/Finder working set. The cache grew a second
     tier: an L1 IRAM arena of compiled blocks plus a PSRAM-resident **L2
     byte-cache** of finished, position-independent machine-code bytes. An L1
     miss *rehydrates* (memcpy + isync) from L2 instead of recompiling, and a
     hotspot gate keeps run-once code interpreted. Blocks were made
     position-independent and ~2× smaller (a shared literal table loaded via
     `R_CPU` instead of a per-block `l32r` pool), so rehydrate is cheap and L1
     holds more. Net: relocation boot ~55× faster; steady-state ~16.9 MHz.

   - **Toolbox-trap HLE** (`core/tb_traps.c`). Orthogonal to the JIT: intercept
     hot Macintosh A-line traps before the 68000 exception and run them in native
     C, skipping the ROM dispatcher (and, for reimplemented traps, the ROM
     handler). Compile-time optional, hooked in both engines.

   - **Board I/O + interpreter.** e-ink panel + GT911 touch on core 1, SD-streamed
     disks (guest images never live in RAM). The interpreter was also sped ~2.5×
     — all in portable `core/`, so the JIT's interp fallback benefits too.

   See `boards/papers3/README.md` and `MEM.md` for the board port and the
   on-device memory map.

## 7. What's left

Real-hardware deployment **has happened** (M7, above): the JIT and interpreter
both boot System 6.0.5 to the Finder on the PaperS3, and native chaining /
cross-block reg cache / eviction policy are now measured on silicon, not just
host-reviewed. The remaining on-device levers:

- A guest **working set larger than the 128 KB L1 arena** still thrashes L1↔L2
  during load/relocation phases (Missile Command, the System-6 INIT burst). The
  lever is reducing L1↔L2 churn (smaller blocks, better admission), not a bigger
  arena — IRAM-exec is capacity-bounded. The relocation phase also stays
  interpreter-bound on one un-emittable CMP+Bcc.W fusion pattern (a size-predictor
  abort that correctly disables the fusion rather than risk a wrong skip-distance).
- **More Toolbox-trap HLE** has diminishing returns past the generic dispatcher
  (the trap profile is already flat); the next-biggest traps need either the
  Memory/Resource managers or a per-app `thePort`.

Host-cost-model micro-optimisations still in the backlog (see the "High-gain
backlog" section of STATUS.md for the full discussion):

1. **Per-helper CCR-read/write masks** — the most tractable next item.
   Today every helper bridge forces an `emit_sr_flush` before and an
   `emit_sr_reload` after; many helpers don't touch CCR at all
   (RTS / BSR / MOVEA / JMP / fast-helper SP pushes / pops). A table
   keyed by helper id, with read-mask and write-mask CCR bits, would
   let the JIT skip the flush before CCR-read=0 helpers and skip the
   reload after CCR-write=0 helpers. Estimated 2–5 LX7 saved per
   affected helper bridge.

2. **Trampoline-preserves-a4..a7** — a hand-written asm trampoline
   around the existing fast helpers, spilling and restoring the
   cache slots `a4..a7` so the JIT can skip cache flush/reload of
   slots a helper doesn't touch. Combined with the existing
   `g_helper_touched_mask` infrastructure, this saves
   `2 × |unaffected dirty/cached slots|` `l32i`/`s32i` per bridge.

3. **Native chain on ESP32** — infrastructure already in place
   (`predicted_next_entry`, `chain_entry_addr`, `cache_sig`); the
   measurement gap is real-hardware-only. Estimated ~5-15 LX7 saved
   per chained block on hardware.

Smaller plate items:
- Trace-based / superblock JIT (combine multiple blocks).
- More inlined hot opcodes — see `INSTRUCTIONS.md`'s "Remaining
  opportunities" list. Trajectory-safety rules from
  `memory/bridge-only-arms-trajectory-shift.md` apply: pure-register-
  op extensions and slow-path bridge conversions land cleanly; new
  arms with bounds-check + bridge structure are risky.
- Dynamic-Dm shift count (`LSR.L Dm,Dn` etc.) — the largest single
  remaining bench hotspot the JIT doesn't recognise (`0xEAA8` LSR.L
  D5,D0 at 190 fires/bench, 210K fires/thinkc-bullseye).
- Inline simple helper bodies (avoid CALLX0 overhead).
- Address-error trap on odd PC (could short-circuit a ~6 % boot
  excursion through unmapped memory, with behavioural risk).
- Per-instruction `mac_mem_tick` in JIT to align VIA timing with
  the interpreter (would extend `--diff-jit` reach past ~12 K
  cycles but at significant perf cost). The M6.66 chaotic-trajectory
  problem reduces to "fix this".
- MacBench 4.0 is **infeasible** on Mac Plus (requires 68030+ /
  System 7.5+ / 12 MB RAM; concrete blocker confirmed empirically
  in STATUS.md). The `thinkc-bullseye` bench target (THINK C 5.0 IDE
  running the built-in Bullseye demo, 2.155 lx7/cyc, 985K
  real_helpers/100M) covers the same "rich opcode mix" goal.
