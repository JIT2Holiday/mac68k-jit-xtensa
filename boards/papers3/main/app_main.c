/* mac68k-jit-xtensa — M5Stack PaperS3 firmware.
 *
 * Boots a Macintosh Plus on the ESP32-S3: the 68000 guest runs under the
 * Xtensa JIT, the ROM is loaded from the SD card, and the hard disks are
 * served on-demand straight off the FAT32 card (no in-RAM image copy) via
 * the .Sony streaming backend. A second core (see eink.c) drives the e-ink
 * panel: a gray-scale boot splash, then a fast local refresh that scans out
 * the guest framebuffer with the frame rate and effective 68k clock on top.
 *
 * SD card layout (FAT32):
 *   /MacPlus.ROM
 *   /msnap.jpg               -> gray-scale boot splash
 *   /disks/System6.0.5.dsk   -> drive 1 (boot volume)
 *   /disks/InfiniteHD6.dsk   -> drive 2 (inserted after boot)
 */

#include "m68k_cpu.h"
#include "m68k_interp.h"
#include "mac_mem.h"
#include "tb_traps.h"   /* M68K_TB_HLE compile-time switch; tb HLE counters */
#include "sony.h"
#include "dispatcher.h"
#include "codecache.h"
#include "demo_rom.h"

#include "board_papers3.h"
#include "sd_disk.h"
#include "uart_ctl.h"
#include "msg.h"
#include "eink_fastepd.h"
#include "touch.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <inttypes.h>
#include <stdio.h>

static const char *TAG = "mac68k";

/* The Mac Plus ROM, embedded in flash (see main/CMakeLists.txt EMBED_FILES).
 * mac_load_rom() copies it into RAM and patches the .Sony driver there, so
 * the read-only flash copy is never modified. */
extern const u8 macplus_rom_start[] asm("_binary_MacPlus_ROM_start");
extern const u8 macplus_rom_end[]   asm("_binary_MacPlus_ROM_end");


/* --- tunables ---------------------------------------------------------- */

/* Run the JIT (1) or the reference interpreter (0). Currently defaulting to
 * the interpreter; flip to 1 (or build -DBOARD_USE_JIT=1) for the JIT. */
#ifndef BOARD_USE_JIT
#define BOARD_USE_JIT 0
#endif

/* Debug features (verbose heartbeat logging, etc.). Set 0 (or build with
 * -DBOARD_DEBUG=0) for a quiet release build. */
#ifndef BOARD_DEBUG
#define BOARD_DEBUG 1
#endif

/* Build the SD-less interp-vs-JIT parity self-test instead of the real
 * boot. Used to validate the Xtensa JIT under qemu (see scripts/). */
#ifndef BOARD_QEMU_SELFTEST
#define BOARD_QEMU_SELFTEST 0
#endif

/* Lock-step debug mode: boot two machines (interpreter + JIT) in parallel
 * from reset and report the first block where their CPU state diverges —
 * to locate the native-Xtensa JIT bug that the host can't see (the host
 * runs the JIT through the software sim). Uses 1 MB RAM per machine. */
#ifndef BOARD_LOCKSTEP
#define BOARD_LOCKSTEP 0
#endif
/* Cycle from which lock-step also does the (expensive) full-RAM compare to
 * catch a mis-stored value before it shows up in registers. */
#ifndef BOARD_LS_RAMCMP_FROM
#define BOARD_LS_RAMCMP_FROM 0xFFFFFFFFFFull   /* off by default (set low to enable) */
#endif

/* Guest RAM. The Mac Plus tops out at 4 MB; it comes from PSRAM (see
 * sdkconfig.defaults — SPIRAM_USE_MALLOC with a low internal threshold). */
#ifndef BOARD_RAM_MB
#define BOARD_RAM_MB 4u
#endif

/* JIT code-cache arena (IRAM, executable). Far smaller than the host's
 * 1 MB default — IRAM is scarce — so we run with LRU eviction and let cold
 * blocks recompile (cheap L2 rehydrate from PSRAM). 60 KB is the most that
 * coexists with the e-ink driver's ~129 KB of internal-SRAM display state
 * (they share the unified SRAM that backs IRAM); larger fails JIT init.
 * Override with -DBOARD_JIT_ARENA_KB=<n>. */
#ifndef BOARD_JIT_ARENA_KB
#define BOARD_JIT_ARENA_KB 60u
#endif

/* Code-cache eviction policy: CC_MODE_BUMP=0, CC_MODE_LRU=1, CC_MODE_FIFO=2,
 * CC_MODE_RANDOM=3. The System working set exceeds the IRAM arena, so the
 * policy (and its per-eviction cost) drives boot throughput. */
#ifndef BOARD_JIT_EVICT
#define BOARD_JIT_EVICT CC_MODE_LRU
#endif

/* Hotspot gate: interpret a block until its entry pc has been seen this
 * many times, then JIT it. Avoids compiling the flood of run-once code an
 * OS streams through at boot (which thrashes the IRAM-bounded code cache).
 * 0 = compile on first sight. */
#ifndef BOARD_JIT_HOT_THRESHOLD
#define BOARD_JIT_HOT_THRESHOLD 8u
#endif

/* When to insert drive 2 (the Infinite HD), in guest cycles after reset.
 * A disk present at reset mounts at the .Sony level, but the Finder isn't
 * running yet to show its icon; inserting it ~13 s in (at 7.83 MHz) lands
 * a real disk-inserted event once the desktop is up. */
#ifndef BOARD_HD_INSERT_CYCLE
#define BOARD_HD_INSERT_CYCLE (100ull * 1000 * 1000)
#endif

/* --- emulator state ---------------------------------------------------- */

static mac_mem        s_mem;
static m68k_cpu       s_cpu;
static m68k_dispatcher s_disp;

#if BOARD_USE_JIT
/* Live JIT-tuning hooks for the uart_ctl `t`/`g` benchmark commands — set the
 * hotness gate threshold / compile-budget token-div at runtime so a sweep can
 * run in one boot (vs a reflash per value). Called from the run-loop thread
 * (uart_ctl_poll), same core as the dispatcher, so no cross-core race. */
void board_jit_set_threshold(unsigned n) {
    m68k_dispatcher_set_compile_threshold(&s_disp, n);
}
void board_jit_set_budget(unsigned n) {
    m68k_dispatcher_set_compile_budget(&s_disp, n);
}
#endif
#if !BOARD_QEMU_SELFTEST
static sd_disk        s_boot;     /* drive 1 */
static sd_disk        s_hd;       /* drive 2 */
static bool           s_hd_open;
#endif

/* The guest's debug serial port goes to the UART console. */
static void serial_sink(void *ctx, u8 b) { (void)ctx; putchar((int)b); }

/* --- accurate worst-case throughput sampler ---------------------------
 * The 3 s heartbeat AVERAGES its window, so brief sub-second throughput dips
 * (a burst of compile/evict/rehydrate) are hidden — yet those are the true
 * worst case (and what the e-ink MHz readout, sampled every 0.5 s, shows).
 * A periodic esp_timer fires from its own high-priority task context, so it
 * preempts the run loop and samples cpu->cycles mid-chunk, capturing the real
 * instantaneous effective clock. This is the metric the perf goal targets. */
#define WORST_SAMPLE_US 200000ll          /* 200 ms — finer than the e-ink's 0.5 s */
static volatile double   g_inst_min_mhz = 1e30;   /* CPU-bound worst (SD-I/O excluded) */
static volatile uint64_t g_inst_min_at_cyc;
static volatile uint32_t g_inst_min_pc;
/* CPU-bound AVERAGE: total compute-bound guest cycles / compute-bound wall us,
 * over all SD-excluded windows. This is the ">10 MHz compute-bound average"
 * metric, summed rather than per-window-averaged so it weights by time. */
static volatile uint64_t g_cb_cyc;     /* guest cycles in compute-bound windows */
static volatile int64_t  g_cb_us;      /* compute-bound wall us                 */
/* What the dispatcher was doing during the worst CPU-bound window (deltas). */
static volatile u32 g_w_blk, g_w_smc, g_w_rehy, g_w_fb, g_w_evict;
static volatile u64 g_w_tick, g_w_exec, g_w_interp;  /* host-cyc deltas in worst window */
static esp_timer_handle_t s_worst_timer;
static void worst_sampler_cb(void *arg) {
    (void)arg;
    static int64_t  last_us, last_sd_us;
    static uint64_t last_cyc;
    static u64 p_blk, p_smc, p_rehy, p_fb, p_evict;
    static u64 p_ptk, p_pex, p_pin;
    int64_t  now = esp_timer_get_time();
    uint64_t cyc = s_cpu.cycles;          /* cross-core read; benign tear */
    uint64_t sc, st, sb; int64_t sd_us;
    sd_disk_stats(&sc, &st, &sb, &sd_us); /* cumulative SD-read wall time (us) */
    if (last_us && cyc > 30000000ull) {
        /* Per the goal, SD-I/O stalls don't count (both engines wait on the SPI
         * bus equally). sd_disk_stats only credits SD time on read COMPLETION,
         * so a window with an in-progress read looks compute-slow but isn't.
         * So SKIP any window with non-trivial SD activity (>5% of wall) — only
         * cleanly compute-bound windows count toward the CPU/JIT worst case. */
        int64_t dt = now - last_us;
        int64_t dsd = sd_us - last_sd_us;
        if (dsd * 20 < dt) {                  /* < 5% SD → compute-bound window */
            double mhz = (double)(cyc - last_cyc) / (double)(dt - dsd);
            g_cb_cyc += (cyc - last_cyc);     /* accumulate for the avg metric */
            g_cb_us  += (dt - dsd);
            if (mhz < g_inst_min_mhz) {
                g_inst_min_mhz = mhz; g_inst_min_at_cyc = cyc; g_inst_min_pc = s_cpu.pc;
#if BOARD_USE_JIT
                g_w_blk  = (u32)(s_disp.blocks_compiled  - p_blk);
                g_w_smc  = (u32)((s_disp.smc_invalidations - s_disp.lru_evictions) - p_smc);
                g_w_rehy = (u32)(s_disp.l2_rehydrates    - p_rehy);
                g_w_fb   = (u32)(s_disp.interp_fallbacks - p_fb);
                g_w_evict= (u32)(s_disp.lru_evictions    - p_evict);
                g_w_tick  = s_disp.prof_tick   - p_ptk;
                g_w_exec  = s_disp.prof_exec   - p_pex;
                g_w_interp= s_disp.prof_interp - p_pin;
#endif
            }
        }
    }
#if BOARD_USE_JIT
    p_blk = s_disp.blocks_compiled;
    p_smc = s_disp.smc_invalidations - s_disp.lru_evictions;
    p_rehy = s_disp.l2_rehydrates; p_fb = s_disp.interp_fallbacks;
    p_evict = s_disp.lru_evictions;
    p_ptk = s_disp.prof_tick; p_pex = s_disp.prof_exec; p_pin = s_disp.prof_interp;
#endif
    last_us = now; last_cyc = cyc; last_sd_us = sd_us;
}
static void worst_sampler_start(void) {
    const esp_timer_create_args_t a = { .callback = worst_sampler_cb,
                                        .name = "worstmhz" };
    if (esp_timer_create(&a, &s_worst_timer) == ESP_OK)
        esp_timer_start_periodic(s_worst_timer, WORST_SAMPLE_US);
}

/* --- statistical PC profiler (on-demand, uart_ctl `P` command) ----------
 * A 2 kHz esp_timer samples the guest PC into an open-addressed histogram.
 * Since Missile Command runs ~77% interpreted (s_cpu.pc advances per guest
 * instruction in the interp), the samples concentrate on the hot interpreted
 * loop — revealing the load-bearing code so it can be disassembled (via the
 * `r` RAM-read command) and pattern-matched/patched. */
/* Histograms live in PSRAM (allocated on first use) — at 2 kHz the PSRAM
 * latency is irrelevant, and keeping them out of internal .bss preserves the
 * scarce EXEC-capable SRAM for the JIT L1 arena. */
#define PCHIST_N 4096u
typedef struct { uint32_t pc, cnt; } pchist_ent;
static pchist_ent *s_pchist;              /* PSRAM: PCHIST_N entries */
static volatile uint32_t s_prof_samples;
static esp_timer_handle_t s_prof_timer;

/* Trap-word histogram: which Toolbox/OS A-line traps fire most. Counted via
 * m68k_trap_hook (the interp's 1010 path) so we know which traps to HLE in the
 * tb_ subsystem. Indexed by (trap & 0x0FFF); reported as 0xA000 | index. */
static uint32_t *s_traphist;              /* PSRAM: 4096 entries */
static volatile uint32_t s_trap_total;
void board_trap_hist_hook(m68k_cpu *cpu, u16 trap) {
    (void)cpu;
    if (!s_traphist) return;
    s_traphist[trap & 0x0FFFu]++;
    s_trap_total++;
}
static void prof_sample_cb(void *arg) {
    (void)arg;
    if (!s_pchist) return;
    uint32_t pc = s_cpu.pc;            /* cross-core read; benign tear */
    uint32_t h = ((pc >> 1) * 2654435761u) >> 20;
    for (uint32_t i = 0; i < PCHIST_N; i++) {
        uint32_t j = (h + i) & (PCHIST_N - 1u);
        if (s_pchist[j].cnt == 0) { s_pchist[j].pc = pc; s_pchist[j].cnt = 1; break; }
        if (s_pchist[j].pc == pc)  { s_pchist[j].cnt++; break; }
    }
    s_prof_samples++;
}
void board_prof_start(void) {
    if (!s_pchist)   s_pchist   = heap_caps_calloc(PCHIST_N, sizeof(pchist_ent), MALLOC_CAP_SPIRAM);
    if (!s_traphist) s_traphist = heap_caps_calloc(4096, sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    if (!s_pchist || !s_traphist) { printf("prof: PSRAM alloc failed\n"); return; }
    memset(s_pchist, 0, PCHIST_N * sizeof(pchist_ent));
    memset(s_traphist, 0, 4096 * sizeof(uint32_t));
    s_prof_samples = 0; s_trap_total = 0;
    extern void board_trap_hist_hook(m68k_cpu *, u16);
    m68k_trap_hook = board_trap_hist_hook;   /* count traps via the 1010 path */
    if (!s_prof_timer) {
        const esp_timer_create_args_t a = { .callback = prof_sample_cb, .name = "pcprof" };
        if (esp_timer_create(&a, &s_prof_timer) != ESP_OK) return;
    }
    esp_timer_start_periodic(s_prof_timer, 500);   /* 2 kHz */
}
void board_prof_dump(void) {
    if (s_prof_timer) esp_timer_stop(s_prof_timer);
    m68k_trap_hook = NULL;
    if (!s_pchist || !s_traphist) { printf("prof: not started\n:PCEND\n"); return; }
    /* Top 40 hot PCs. */
    printf("PCPROF samples=%u\n", (unsigned)s_prof_samples);
    for (int rank = 0; rank < 40; rank++) {
        uint32_t best = 0, bi = PCHIST_N;
        for (uint32_t i = 0; i < PCHIST_N; i++)
            if (s_pchist[i].cnt > best) { best = s_pchist[i].cnt; bi = i; }
        if (bi == PCHIST_N || best == 0) break;
        double pct = s_prof_samples ? 100.0 * best / s_prof_samples : 0.0;
        printf("  pc=0x%06" PRIX32 " cnt=%-6u %.1f%%\n", s_pchist[bi].pc, (unsigned)best, pct);
        s_pchist[bi].cnt = 0;
    }
    /* Top 25 hot traps (by full 0xAxxx word). */
    printf("TRAPS total=%u\n", (unsigned)s_trap_total);
    for (int rank = 0; rank < 25; rank++) {
        uint32_t best = 0, bi = 4096;
        for (uint32_t i = 0; i < 4096; i++)
            if (s_traphist[i] > best) { best = s_traphist[i]; bi = i; }
        if (bi == 4096 || best == 0) break;
        double pct = s_trap_total ? 100.0 * best / s_trap_total : 0.0;
        printf("  trap=0x%04X cnt=%-7u %.1f%%\n", (unsigned)(0xA000u | bi), (unsigned)best, pct);
        s_traphist[bi] = 0;
    }
#if M68K_TB_HLE
    printf("TBHITS enable=%d EmptyRgn=%u PtInRgn=%u HLock=%u HUnlock=%u Dispatch=%u\n",
           (int)g_tb_enable, (unsigned)g_tb_hits[TB_EmptyRgn],
           (unsigned)g_tb_hits[TB_PtInRgn], (unsigned)g_tb_hits[TB_HLock],
           (unsigned)g_tb_hits[TB_HUnlock], (unsigned)g_tb_hits[TB_Dispatch]);
#endif
    printf(":PCEND\n");
}

/* --- qemu self-test ---------------------------------------------------
 * Built when -DBOARD_QEMU_SELFTEST=1. Runs the built-in 68000 demo under
 * the interpreter and the JIT and checks they reach an identical final
 * state — the ground-truth test that the Xtensa JIT (native block entry +
 * chaining + I-cache coherency) is correct on real LX7 silicon, with no
 * SD card required. Prints "RESULT: PASS" iff both engines agree. */
#if BOARD_QEMU_SELFTEST
#define SELFTEST_RAM_BYTES (128u * 1024u)
#define SELFTEST_BUDGET    (100ull * 1000 * 1000)

static u32 fb_checksum(const mac_mem *m) {
    u32 sum = 0;
    for (u32 i = 0; i < 512; i++)
        sum = (sum * 31u) + mac_read8((mac_mem *)m, m->fb_base + i);
    return sum;
}

static int selftest_run(bool use_jit, u32 *fbsum_out) {
    static u8 image[DEMO_ROM_MAX];
    mac_mem_init(&s_mem, SELFTEST_RAM_BYTES);
    s_mem.serial_sink = serial_sink;
    u32 len = demo_rom_build(image, s_mem.fb_base);
    mac_load_ram_image(&s_mem, 0, image, len);
    m68k_reset(&s_cpu, &s_mem);

    int64_t t0 = esp_timer_get_time();
    if (use_jit) {
        if (!m68k_dispatcher_init_ex(&s_disp, &s_cpu,
                                     BOARD_JIT_ARENA_KB, CC_MODE_LRU)) {
            ESP_LOGE(TAG, "selftest: JIT init failed");
            mac_mem_free(&s_mem);
            return -1;
        }
        m68k_dispatcher_run_until(&s_disp, SELFTEST_BUDGET);
    } else {
        m68k_run_until(&s_cpu, SELFTEST_BUDGET);
    }
    int64_t us = esp_timer_get_time() - t0;
    u32 fbsum = fb_checksum(&s_mem);
    double mhz = us > 0 ? (double)s_cpu.cycles / (double)us : 0.0;
    ESP_LOGI(TAG, "[BENCH] mode=%s cycles=%llu mhz=%.3f pc=0x%06" PRIX32
             " exit=%d fbsum=0x%08" PRIX32, use_jit ? "jit" : "interp",
             (unsigned long long)s_cpu.cycles, mhz, s_cpu.pc,
             s_cpu.exit_code, fbsum);
    int rc = s_cpu.exit_code;
    if (use_jit) {
        ESP_LOGI(TAG, "[JIT] blocks=%llu/%llu chain=%llu/%llu fallbacks=%llu "
                 "resets=%llu smc=%llu halted=%d",
                 (unsigned long long)s_disp.blocks_compiled,
                 (unsigned long long)s_disp.blocks_executed,
                 (unsigned long long)s_disp.chain_hits,
                 (unsigned long long)s_disp.chain_misses,
                 (unsigned long long)s_disp.interp_fallbacks,
                 (unsigned long long)s_disp.arena_resets,
                 (unsigned long long)s_disp.smc_invalidations, s_cpu.halted);
        m68k_dispatcher_shutdown(&s_disp);
    }
    if (fbsum_out) *fbsum_out = fbsum;
    mac_mem_free(&s_mem);
    return rc;
}

/* Run a short fixed budget and dump the registers that the demo's opening
 * sum-loop touches, under each engine, to localize the first divergence. */
static void selftest_diverge(void) {
    static u8 image[DEMO_ROM_MAX];
    const u64 budgets[] = { 20, 28, 36, 44 };
    for (int jit = 0; jit < 2; jit++) {
        for (unsigned bi = 0; bi < sizeof(budgets)/sizeof(budgets[0]); bi++) {
            mac_mem_init(&s_mem, SELFTEST_RAM_BYTES);
            s_mem.serial_sink = NULL;
            u32 len = demo_rom_build(image, s_mem.fb_base);
            mac_load_ram_image(&s_mem, 0, image, len);
            m68k_reset(&s_cpu, &s_mem);
            if (jit) {
                m68k_dispatcher_init_ex(&s_disp, &s_cpu, BOARD_JIT_ARENA_KB, CC_MODE_LRU);
                m68k_dispatcher_run_until(&s_disp, budgets[bi]);
            } else {
                m68k_run_until(&s_cpu, budgets[bi]);
            }
            ESP_LOGI(TAG, "[DIV %s b=%llu] cyc=%llu pc=0x%06" PRIX32
                     " sr=0x%04X D0=%08" PRIX32 " D1=%08" PRIX32,
                     jit ? "jit" : "int", (unsigned long long)budgets[bi],
                     (unsigned long long)s_cpu.cycles, s_cpu.pc, s_cpu.sr,
                     s_cpu.d[0], s_cpu.d[1]);
            if (jit) m68k_dispatcher_shutdown(&s_disp);
            mac_mem_free(&s_mem);
        }
    }
}

static void selftest_main(void) {
    ESP_LOGI(TAG, "JIT self-test (interp vs JIT on the built-in demo)");
    /* Set to 1 to dump per-budget interp-vs-JIT register divergence (note:
     * leaks the IRAM JIT arena across its repeated dispatcher inits). */
    if (0) selftest_diverge();
    u32 fbi = 0, fbj = 0;
    int ri = selftest_run(false, &fbi);
    int rj = selftest_run(true,  &fbj);
    /* Distinct prefix from the guest demo's own "RESULT: PASS" serial. */
    if (ri == 0 && rj == 0 && fbi == fbj) {
        printf("SELFTEST: PASS\n");
    } else {
        printf("SELFTEST: FAIL (interp=%d jit=%d fbsum interp=0x%08" PRIX32
               " jit=0x%08" PRIX32 ")\n", ri, rj, fbi, fbj);
    }
    fflush(stdout);
}
#endif /* BOARD_QEMU_SELFTEST */

#if !BOARD_QEMU_SELFTEST
static bool attach_disk(sd_disk *d, int drive, const char *path, bool wprot) {
    if (!sd_disk_open(d, path, wprot)) return false;
    sony_disk_backend be;
    sd_disk_backend(d, &be);
    if (!sony_attach_backend(&s_mem, drive, &be)) {
        ESP_LOGE(TAG, "sony_attach_backend(drive %d) failed", drive);
        sd_disk_close(d);
        return false;
    }
    ESP_LOGI(TAG, "drive %d <- %s", drive + 1, path);
    return true;
}
#endif /* !BOARD_QEMU_SELFTEST */

#if BOARD_LOCKSTEP
/* Two parallel machines sharing the global .Sony driver (re-pointed per
 * engine with sony_set_vm, mirroring the host --diff-jit-trace). */
static mac_mem        ls_mi, ls_mj;
static m68k_cpu       ls_ci, ls_cj;
static m68k_dispatcher ls_dj;
static sd_disk        ls_disk;

static void lockstep_main(void) {
    ESP_LOGI(TAG, "LOCK-STEP: interp vs JIT from reset (1 MB each)");
    if (sd_mount() != 0) { ESP_LOGE(TAG, "no SD"); return; }
    mac_mem_init(&ls_mi, 1u << 20);
    mac_mem_init(&ls_mj, 1u << 20);
    if (!ls_mi.ram || !ls_mj.ram) { ESP_LOGE(TAG, "RAM alloc failed"); return; }
    u32 rlen = (u32)(macplus_rom_end - macplus_rom_start);
    mac_load_rom(&ls_mi, macplus_rom_start, rlen);
    mac_load_rom(&ls_mj, macplus_rom_start, rlen);
    /* Boot disk into the shared .Sony driver (both engines read it via
     * sony_set_vm; the SD backend streams the same file for both). */
    if (!sd_disk_open(&ls_disk, BOARD_PATH_BOOT, false)) { ESP_LOGE(TAG,"disk"); return; }
    sony_disk_backend be; sd_disk_backend(&ls_disk, &be);
    sony_attach_backend(&ls_mj, 0, &be);
    m68k_reset(&ls_ci, &ls_mi);
    m68k_reset(&ls_cj, &ls_mj);
    if (!m68k_dispatcher_init_ex(&ls_dj, &ls_cj, BOARD_JIT_ARENA_KB, CC_MODE_LRU)) {
        ESP_LOGE(TAG, "JIT init failed"); return;
    }
    ESP_LOGI(TAG, "reset PC=0x%06" PRIX32 "; stepping...", ls_cj.pc);

    const u64 cap = 400ull * 1000 * 1000;
    u64 step = 0;
    while (ls_cj.cycles < cap && !ls_cj.halted && !ls_ci.halted) {
        u32 pcb = ls_cj.pc;
        u64 cycb = ls_cj.cycles;
        m68k_cpu pre = ls_cj;
        /* Near the hang, trace the block PC BEFORE running it (no flush —
         * the USB-JTAG ring still drains while the main task spins, so the
         * last PC emitted before the board goes silent is the block whose
         * native code failed to return). */
        if (cycb >= BOARD_LS_RAMCMP_FROM)
            printf("B %06" PRIX32 " a1=%08" PRIX32 " d5=%08" PRIX32 "\n",
                   pcb, ls_cj.a[1], ls_cj.d[5]);
        sony_set_vm(&ls_mj);
        m68k_dispatcher_run_until(&ls_dj, ls_cj.cycles + 1);   /* ~one JIT block */
        sony_set_vm(&ls_mi);
        m68k_run_until(&ls_ci, ls_cj.cycles);                  /* interp to same cycle */

        int bad = 0;
        for (int r = 0; r < 8; r++) {
            if (ls_ci.d[r] != ls_cj.d[r]) bad = 1;
            if (ls_ci.a[r] != ls_cj.a[r]) bad = 1;
        }
        if (ls_ci.pc != ls_cj.pc) bad = 1;
        if (ls_ci.sr != ls_cj.sr) bad = 1;
        if (ls_ci.cycles != ls_cj.cycles) bad = 1;
        /* Also catch a diverged store before it propagates into registers.
         * The full-RAM memcmp is expensive, so only run it once we're near
         * the known register-divergence cycle (override with -DBOARD_LS_RAMCMP_FROM). */
        if (!bad && cycb >= BOARD_LS_RAMCMP_FROM &&
            memcmp(ls_mi.ram, ls_mj.ram, ls_mi.ram_size) != 0) bad = 1;

        /* A divergence whose block touched a peripheral MMIO address is a
         * timing artifact, not a codegen bug: the JIT ticks the VIA/IWM/SCC
         * once per block while the interpreter ticks per instruction, so an
         * MMIO register read returns different bits. Re-sync the JIT engine
         * to the interpreter (registers + peripheral state) and continue, so
         * we can reach a *real* (RAM/compute) divergence. */
        static u64 mmio_skips = 0;
        if (bad) {
            bool mmio = false;
            for (int r = 0; r < 8; r++)
                if (pre.a[r] >= 0x500000u && pre.a[r] < 0x1000000u) mmio = true;
            if (mmio && memcmp(ls_mi.ram, ls_mj.ram, ls_mi.ram_size) == 0) {
                /* resync cj <- ci (keep cj's mem pointer) and peripherals */
                struct mac_mem *mjp = ls_cj.mem;
                ls_cj = ls_ci;  ls_cj.mem = mjp;  ls_cj.current_block = NULL;
                ls_mj.via = ls_mi.via; ls_mj.rtc = ls_mi.rtc;
                ls_mj.scc = ls_mi.scc;   /* IWM unused (Sony driver) */
                if ((++mmio_skips & 0x3FFu) == 0)
                    ESP_LOGI(TAG, "mmio-timing resync #%llu at cyc=%llu pc=0x%06" PRIX32,
                             (unsigned long long)mmio_skips,
                             (unsigned long long)ls_cj.cycles, ls_cj.pc);
                step++;
                continue;
            }
        }
        if (bad) {
            printf("\n[LOCKSTEP] *** DIVERGENCE *** step=%llu block PC=0x%06" PRIX32
                   " cyc %llu..%llu\n", (unsigned long long)step, pcb,
                   (unsigned long long)cycb, (unsigned long long)ls_cj.cycles);
            for (int r = 0; r < 8; r++)
                if (ls_ci.d[r] != ls_cj.d[r])
                    printf("  D%d interp=%08" PRIX32 " jit=%08" PRIX32 "\n",
                           r, ls_ci.d[r], ls_cj.d[r]);
            for (int r = 0; r < 8; r++)
                if (ls_ci.a[r] != ls_cj.a[r])
                    printf("  A%d interp=%08" PRIX32 " jit=%08" PRIX32 "\n",
                           r, ls_ci.a[r], ls_cj.a[r]);
            if (ls_ci.pc != ls_cj.pc)
                printf("  PC interp=%06" PRIX32 " jit=%06" PRIX32 "\n", ls_ci.pc, ls_cj.pc);
            if (ls_ci.sr != ls_cj.sr)
                printf("  SR interp=%04X jit=%04X\n", ls_ci.sr, ls_cj.sr);
            if (ls_ci.cycles != ls_cj.cycles)
                printf("  cyc interp=%llu jit=%llu\n",
                       (unsigned long long)ls_ci.cycles, (unsigned long long)ls_cj.cycles);
            printf("  pre-block: D0=%08" PRIX32 " D1=%08" PRIX32 " A0=%08" PRIX32
                   " A1=%08" PRIX32 " A7=%08" PRIX32 " SR=%04X\n",
                   pre.d[0], pre.d[1], pre.a[0], pre.a[1], pre.a[7], pre.sr);
            {   /* first few RAM bytes that differ (a mis-stored value) */
                int diffs = 0;
                for (u32 a = 0; a < ls_mi.ram_size && diffs < 8; a++)
                    if (ls_mi.ram[a] != ls_mj.ram[a]) {
                        printf("  RAM[%06" PRIX32 "] interp=%02X jit=%02X\n",
                               a, ls_mi.ram[a], ls_mj.ram[a]);
                        diffs++;
                    }
                if (diffs == 0) printf("  RAM: identical (register-only divergence)\n");
            }
            printf("  block instructions:\n");
            u32 ppc = pcb;
            for (int i = 0; i < 24; i++) {
                m68k_decoded dec = m68k_decode_at(&ls_ci, ppc);
                printf("    %06" PRIX32 ": %04X%s\n", ppc, dec.opcode,
                       dec.ends_block ? "  (ends block)" : "");
                if (dec.ends_block) break;
                ppc += dec.length;
            }
            fflush(stdout);
            return;
        }
        if ((++step & 0x3FFFFu) == 0)
            ESP_LOGI(TAG, "lockstep ok: %llu blocks, cyc=%llu pc=0x%06" PRIX32,
                     (unsigned long long)step, (unsigned long long)ls_cj.cycles, ls_cj.pc);
    }
    ESP_LOGW(TAG, "lockstep: no divergence through cyc=%llu (%llu blocks)",
             (unsigned long long)ls_cj.cycles, (unsigned long long)step);
}
#endif /* BOARD_LOCKSTEP */

void app_main(void) {
#if BOARD_QEMU_SELFTEST
    selftest_main();
    while (1) vTaskDelay(portMAX_DELAY);
#elif BOARD_LOCKSTEP
    lockstep_main();
    while (1) vTaskDelay(portMAX_DELAY);
#else
    uart_ctl_init();   /* USB-Serial-JTAG remote control (screen dump + input) */
    ESP_LOGI(TAG, "mac68k-jit-xtensa on M5Stack PaperS3 (headless: CPU + HDD)");
    ESP_LOGI(TAG, "free internal=%u KB  PSRAM=%u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));

    if (sd_mount() != 0) {
        ESP_LOGE(TAG, "no SD card — cannot boot. Halting.");
        goto park;
    }

    /* Guest RAM (from PSRAM via calloc). */
    mac_mem_init(&s_mem, BOARD_RAM_MB * 1024u * 1024u);
    s_mem.serial_sink = serial_sink;
    if (!s_mem.ram) {
        ESP_LOGE(TAG, "guest RAM alloc (%u MB) failed", BOARD_RAM_MB);
        goto park;
    }
    ESP_LOGI(TAG, "guest RAM = %u MB", BOARD_RAM_MB);

    /* ROM from internal flash. mac_load_rom() copies it into RAM and patches
     * the .Sony driver there so disk I/O is served as logical sectors. */
    u32 rlen = (u32)(macplus_rom_end - macplus_rom_start);
    if (!mac_load_rom(&s_mem, macplus_rom_start, rlen)) {
        ESP_LOGE(TAG, "mac_load_rom failed (%u bytes)", rlen);
        goto park;
    }
    ESP_LOGI(TAG, "ROM loaded from flash: %u bytes, .Sony patched", rlen);

    /* Drive 1: the boot volume, attached at reset (SD-streamed). */
    if (!attach_disk(&s_boot, 0, BOARD_PATH_BOOT, false)) {
        ESP_LOGE(TAG, "boot disk attach failed — halting");
        goto park;
    }

    /* Reset the CPU and bring up the chosen engine. */
    m68k_reset(&s_cpu, &s_mem);
    ESP_LOGI(TAG, "reset: PC=0x%06" PRIX32 " SSP=0x%06" PRIX32 "  engine=%s",
             s_cpu.pc, s_cpu.a[7], BOARD_USE_JIT ? "JIT" : "interp");

    /* Bring up the e-ink panel on core 1 BEFORE the JIT engine init. Ordering is
     * load-bearing: msg_start() shows the gray-scale splash, which transiently
     * allocates ~1 MB of PSRAM (the RGB565 decode buffer + JPEG + field map) and
     * FREES it before returning. The JIT's L2 code cache (~2 MB) + hotness map
     * (~1 MB) are PSRAM too; if the JIT grabbed them first, the splash's 1 MB
     * alloc failed and the panel cleared to white (no guest graphics). Running
     * the splash first lets it use that PSRAM, free it, then the JIT reuses it.
     * msg_start() blocks only until the splash is drawn; the framebuffer loop
     * keeps running on the second core. (The JIT *arena* is internal EXEC SRAM,
     * a different pool — see the EXEC-heap diagnostic in the JIT block below.) */
#if defined(BOARD_USE_FASTEPD) && BOARD_USE_FASTEPD
    /* Optional FastEPD driver (-DBOARD_USE_FASTEPD=1): FastEPD owns the i80 bus
     * and renders the guest fb via its native partial/full updates. The legacy
     * eink_task is not started, so there is no double bus claim. NOTE: heavier
     * on the PSRAM bus than the default driver (full-panel diff) — see
     * eink_fastepd.cpp / the migration notes. */
    eink_fastepd_start(&s_mem, &s_cpu, BOARD_USE_JIT ? "JIT" : "INT");
#elif !defined(BOARD_NO_EINK) || !BOARD_NO_EINK
    msg_start(&s_mem, &s_cpu, BOARD_USE_JIT ? "JIT" : "INT");
#endif

    /* Touch -> Mac mouse: a GT911 polling task on core 1 maintains the cursor;
     * we push it into the guest from this (CPU) thread below. */
#if !defined(BOARD_NO_TOUCH) || !BOARD_NO_TOUCH
    touch_start();
#endif

#if BOARD_USE_JIT
    /* JIT engine init. The executable code-cache arena is MALLOC_CAP_EXEC
     * internal SRAM; the de-IRAM of m68k_step (M68K_HOT_INTERP) freed enough
     * IRAM for it. If the largest contiguous EXEC block is still < the arena,
     * lower it with -DBOARD_JIT_ARENA_KB=<n>. The diagnostic prints the exact
     * largest/total EXEC free so the gap is measurable. (e-ink ran above, so its
     * transient PSRAM is already freed before the JIT takes L2/hotness PSRAM.) */
    /* Size the L1 arena to (nearly) ALL the free EXEC-capable internal SRAM,
     * leaving a margin for later runtime internal allocations (task stacks,
     * USB/serial, logging). With the e-ink field buffers in PSRAM this is much
     * larger than the old fixed 44 KB. BOARD_JIT_ARENA_KB is an upper CAP;
     * BOARD_JIT_ARENA_MARGIN_KB is the internal-SRAM headroom kept free. */
#ifndef BOARD_JIT_ARENA_MARGIN_KB
#define BOARD_JIT_ARENA_MARGIN_KB 40u
#endif
    {
        u32 exec_largest = heap_caps_get_largest_free_block(
            MALLOC_CAP_EXEC | MALLOC_CAP_32BIT | MALLOC_CAP_INTERNAL);
        u32 margin = BOARD_JIT_ARENA_MARGIN_KB * 1024u;
        u32 want = (exec_largest > margin) ? (exec_largest - margin) : 0u;
        u32 arena_kb = want / 1024u;
        if (arena_kb > BOARD_JIT_ARENA_KB) arena_kb = BOARD_JIT_ARENA_KB;  /* cap   */
        if (arena_kb < 32u) arena_kb = 32u;                               /* floor */
        ESP_LOGI(TAG, "EXEC heap before JIT init: largest=%u total=%u -> arena=%u KB (margin %u KB)",
                 (unsigned)exec_largest,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_EXEC | MALLOC_CAP_32BIT | MALLOC_CAP_INTERNAL),
                 (unsigned)arena_kb, (unsigned)BOARD_JIT_ARENA_MARGIN_KB);
        /* Retry smaller if the first request can't be satisfied (fragmentation). */
        while (arena_kb >= 32u &&
               !m68k_dispatcher_init_ex(&s_disp, &s_cpu, arena_kb, BOARD_JIT_EVICT)) {
            ESP_LOGW(TAG, "JIT arena %u KB alloc failed; retrying smaller", (unsigned)arena_kb);
            arena_kb -= 8u;
        }
        if (arena_kb < 32u) {
            ESP_LOGE(TAG, "JIT init failed — EXEC-internal SRAM exhausted");
            goto park;
        }
    }
    m68k_dispatcher_set_compile_threshold(&s_disp, BOARD_JIT_HOT_THRESHOLD);
    /* Speculative prefetch: after a demand compile, also compile (and publish
     * to L2) statically-reachable successors, so execution arriving there finds
     * them in L1/L2 — a cheap rehydrate or chain hit instead of a first-compile,
     * and it skips the successor's hotspot-gate interpret tax. 0=none, 1=static
     * (both Bcc arms), 2=chain (only unambiguous successors, to depth). */
#ifndef BOARD_JIT_PREFETCH
#define BOARD_JIT_PREFETCH 0
#endif
#ifndef BOARD_JIT_PREFETCH_DEPTH
#define BOARD_JIT_PREFETCH_DEPTH 4
#endif
#if BOARD_JIT_PREFETCH
    m68k_dispatcher_set_prefetch(&s_disp, BOARD_JIT_PREFETCH, BOARD_JIT_PREFETCH_DEPTH);
#endif
    /* Compile/rehydrate budget per ~2M-cycle run_until chunk. Caps JIT
     * overhead during code bursts so the worst-case effective clock stays
     * above interpreter speed (also: during eviction thrash, interpreting a
     * low-reuse block is cheaper than rehydrating it). 0 = unlimited. */
    /* Token-bucket throttle: refill 1 compile token per N guest cycles
     * (0 = off). 256 keeps the worst case at/above interpreter speed (the JIT
     * falls back to batched interp during bursts it can't amortize) without
     * throttling steady-state. */
#ifndef BOARD_JIT_COMPILE_BUDGET
#define BOARD_JIT_COMPILE_BUDGET 256u
#endif
    m68k_dispatcher_set_compile_budget(&s_disp, BOARD_JIT_COMPILE_BUDGET);
    ESP_LOGI(TAG, "JIT arena=%u KB evict=%d hot-threshold=%u prefetch=%d/%d",
             (unsigned)(s_disp.arena_cap / 1024), BOARD_JIT_EVICT,
             (unsigned)BOARD_JIT_HOT_THRESHOLD,
             (int)BOARD_JIT_PREFETCH, (int)BOARD_JIT_PREFETCH_DEPTH);
#endif

    /* Accurate worst-case throughput sampler (200 ms, preempting). */
    worst_sampler_start();

    /* Run loop. We advance in cycle chunks so we can (a) hot-insert drive 2
     * after boot and (b) emit a periodic heartbeat. mac_mem_tick / VBL /
     * sony_service all run inside the engine's run_until. */
#if BOARD_DEBUG
    int64_t t0 = esp_timer_get_time();
    int64_t last_log = t0;
    u64 last_cycles = 0;
#endif

    while (!s_cpu.halted) {
        /* Cursor/input latency is one chunk: the touch position and due input
         * events are only pushed to the guest at each chunk boundary. At ~10 MHz
         * a 2,000,000-cycle chunk is ~190 ms of staleness — sluggish. Cap it at
         * ~150k (~14 ms @10 MHz, ~10 ms @JIT 14 MHz) so the mouse tracks at ~60-
         * 100 Hz wall-time. Per-chunk host work (touch_apply + uart_ctl_poll) is
         * cheap, so the throughput cost of returning more often is negligible.
         * Timed click/key sequences use an even finer chunk so press/release land
         * spaced in guest time. */
        u64 chunk = uart_ctl_busy() ? 100000ull : 150000ull;
        u64 next = s_cpu.cycles + chunk;
#if BOARD_USE_JIT
        m68k_dispatcher_run_until(&s_disp, next);
#else
        m68k_run_until(&s_cpu, next);
#endif
        uart_ctl_poll(&s_cpu, &s_mem);   /* host commands + due input events */
        touch_apply_mouse(&s_mem);       /* latest touch-pad cursor + button */
        /* Hot-insert the Infinite HD into drive 2 once the desktop is up. */
        if (!s_hd_open && s_cpu.cycles >= BOARD_HD_INSERT_CYCLE) {
            s_hd_open = true;   /* attempt once, regardless of outcome */
            if (attach_disk(&s_hd, 1, BOARD_PATH_HD, false))
                ESP_LOGI(TAG, "drive 2 inserted (Infinite HD)");
            else
                ESP_LOGW(TAG, "drive 2 (%s) not attached — continuing",
                         BOARD_PATH_HD);
        }

#if BOARD_DEBUG
        int64_t now = esp_timer_get_time();
        if (now - last_log >= 3000000) {        /* heartbeat every 3 s */
            int64_t win = now - last_log;       /* window wall-time (us) */
            double mhz = (double)(s_cpu.cycles - last_cycles) / (double)win;
            /* SD-read activity this window. */
            static uint64_t p_calls, p_txn, p_bytes; static int64_t p_us;
            uint64_t c_calls, c_txn, c_bytes; int64_t c_us;
            sd_disk_stats(&c_calls, &c_txn, &c_bytes, &c_us);
            /* m68k_step invocations (interp steps / JIT helper fallbacks). */
            static u64 p_instrs;
            u64 d_instrs = s_cpu.instrs - p_instrs;
#if BOARD_USE_JIT
            static u64 p_bc, p_bx, p_rst, p_smc, p_fb;
            static u64 p_evict, p_byp, p_gat;
            static u64 p_ptick, p_pcomp, p_pexec, p_pint, p_pevict;
            static u64 p_l2r, p_l2p, p_l2e;
            /* Compute ALL per-window deltas up front (before updating prev). */
            u64 d_blk = s_disp.blocks_compiled - p_bc;
            u64 d_bx  = s_disp.blocks_executed - p_bx;
            u64 d_rst = s_disp.arena_resets - p_rst;
            u64 d_smc = s_disp.smc_invalidations - p_smc;
            u64 d_fb  = s_disp.interp_fallbacks - p_fb;
            u64 d_evict = s_disp.lru_evictions - p_evict;
            u64 d_l2r = s_disp.l2_rehydrates - p_l2r;
            u64 d_l2p = s_disp.l2_publishes - p_l2p;
            u64 d_l2e = s_disp.l2_evicts - p_l2e;
            double whz = 240.0 * (double)win;            /* host cycles this window */
            double d_tick=s_disp.prof_tick-p_ptick, d_comp=s_disp.prof_compile-p_pcomp,
                   d_exec=s_disp.prof_exec-p_pexec, d_int=s_disp.prof_interp-p_pint,
                   d_ev=s_disp.prof_evict-p_pevict;
            double pc_comp=100.0*d_comp/whz, pc_ev=100.0*d_ev/whz, pc_exec=100.0*d_exec/whz,
                   pc_int=100.0*d_int/whz, pc_tick=100.0*d_tick/whz;
            ESP_LOGI(TAG, "t=%llds cyc=%llu pc=0x%06" PRIX32 " %.3f MHz | "
                     "blk %llu/%llu rst %llu smc %llu fb %llu steps %llu | "
                     "sd %llurd %lluKB %lldms",
                     (long long)((now - t0) / 1000000),
                     (unsigned long long)s_cpu.cycles, s_cpu.pc, mhz,
                     (unsigned long long)d_blk, (unsigned long long)d_bx,
                     (unsigned long long)d_rst, (unsigned long long)d_smc,
                     (unsigned long long)d_fb, (unsigned long long)d_instrs,
                     (unsigned long long)(c_calls - p_calls),
                     (unsigned long long)((c_bytes - p_bytes) / 1024),
                     (long long)((c_us - p_us) / 1000));
            ESP_LOGI(TAG, "   cpu%%: compile %.0f(evict %.0f) exec %.0f interp %.0f tick %.0f | "
                     "L2 rehy %llu pub %llu evic %llu live %llu",
                     pc_comp, pc_ev, pc_exec, pc_int, pc_tick,
                     (unsigned long long)d_l2r, (unsigned long long)d_l2p,
                     (unsigned long long)d_l2e,
                     (unsigned long long)(s_disp.l2_publishes - s_disp.l2_evicts));
            /* Compile cost breakdown (CCOUNT, from codegen.c): setup vs emit
             * vs finalize — to localize whether 1-op ROM-block fixed overhead
             * (setup/final) or the op-emit body dominates first-compile cost. */
            extern u64 g_prof_csetup, g_prof_cemit, g_prof_cfinal;
            static u64 p_cs, p_ce, p_cf;
            ESP_LOGI(TAG, "   compile%%: setup %.0f emit %.0f final %.0f",
                     100.0*(g_prof_csetup-p_cs)/whz, 100.0*(g_prof_cemit-p_ce)/whz,
                     100.0*(g_prof_cfinal-p_cf)/whz);
            p_cs=g_prof_csetup; p_ce=g_prof_cemit; p_cf=g_prof_cfinal;
            /* Per-path fallback breakdown — which interp path dominates:
             * cold = hotness gate (4096-cyc batch), budget = token throttle
             * (16384-cyc batch), fail = compile NULL (single-step). */
            static u64 p_fbc, p_fbb, p_fbf;
            ESP_LOGI(TAG, "   fb: cold %llu budget %llu fail %llu | gated %llu bypass %llu",
                     (unsigned long long)(s_disp.fb_cold - p_fbc),
                     (unsigned long long)(s_disp.fb_budget - p_fbb),
                     (unsigned long long)(s_disp.fb_fail - p_fbf),
                     (unsigned long long)(s_disp.hot_gated - p_gat),
                     (unsigned long long)(s_disp.hot_bypass - p_byp));
            p_fbc=s_disp.fb_cold; p_fbb=s_disp.fb_budget; p_fbf=s_disp.fb_fail;
            /* WORST-PERIOD tracker — boot time is dominated by the SLOWEST
             * windows; peak MHz is meaningless. Latch the lowest-MHz window's
             * full profile (after a short warm-up past the cold ROM phase) and
             * report it every heartbeat. THIS is the optimization target. */
            static double g_worst_mhz = 1e9; static u64 g_worst_t, g_worst_cyc;
            static double gw_comp, gw_ev, gw_exec, gw_int, gw_tick;
            static u64 gw_blk, gw_fb, gw_rehy, gw_evict;
            if (s_cpu.cycles > 30000000ull && mhz < g_worst_mhz) {
                g_worst_mhz = mhz; g_worst_t = (now - t0)/1000000; g_worst_cyc = s_cpu.cycles;
                gw_comp=pc_comp; gw_ev=pc_ev; gw_exec=pc_exec; gw_int=pc_int; gw_tick=pc_tick;
                gw_blk=d_blk; gw_fb=d_fb; gw_rehy=d_l2r; gw_evict=d_evict;
            }
            ESP_LOGI(TAG, "   WORST %.3f MHz @t=%llus cyc=%lluM | compile %.0f(evict %.0f) "
                     "exec %.0f interp %.0f tick %.0f | blk %llu fb %llu rehy %llu evic %llu",
                     g_worst_mhz, (unsigned long long)g_worst_t,
                     (unsigned long long)(g_worst_cyc/1000000),
                     gw_comp, gw_ev, gw_exec, gw_int, gw_tick,
                     (unsigned long long)gw_blk, (unsigned long long)gw_fb,
                     (unsigned long long)gw_rehy, (unsigned long long)gw_evict);
            /* Update prev-counters for next window. */
            p_bc=s_disp.blocks_compiled; p_bx=s_disp.blocks_executed;
            p_rst=s_disp.arena_resets; p_smc=s_disp.smc_invalidations; p_fb=s_disp.interp_fallbacks;
            p_evict=s_disp.lru_evictions; p_byp=s_disp.hot_bypass; p_gat=s_disp.hot_gated;
            p_ptick=s_disp.prof_tick; p_pcomp=s_disp.prof_compile; p_pexec=s_disp.prof_exec;
            p_pint=s_disp.prof_interp; p_pevict=s_disp.prof_evict;
            p_l2r=s_disp.l2_rehydrates; p_l2p=s_disp.l2_publishes; p_l2e=s_disp.l2_evicts;
            (void)p_byp; (void)p_gat;
#else
            ESP_LOGI(TAG, "t=%llds cyc=%llu pc=0x%06" PRIX32 " %.3f MHz | "
                     "steps %llu | sd %llurd %llutxn %lluKB %lldms(%.0f%%)",
                     (long long)((now - t0) / 1000000),
                     (unsigned long long)s_cpu.cycles, s_cpu.pc, mhz,
                     (unsigned long long)d_instrs,
                     (unsigned long long)(c_calls - p_calls),
                     (unsigned long long)(c_txn - p_txn),
                     (unsigned long long)((c_bytes - p_bytes) / 1024),
                     (long long)((c_us - p_us) / 1000),
                     100.0 * (double)(c_us - p_us) / (double)win);
#endif
            /* TRUE worst-case: the min instantaneous (200 ms) effective clock
             * seen by the preempting sampler — the real metric, not the 3 s
             * window average. */
            {
                double wsum = (double)(g_w_tick + g_w_exec + g_w_interp);
                if (wsum < 1.0) wsum = 1.0;
                double cbavg = g_cb_us ? (double)g_cb_cyc / (double)g_cb_us : 0.0;
                ESP_LOGI(TAG, "   CB-AVG %.3f MHz | INST-WORST %.3f MHz @cyc=%lluM pc=0x%06" PRIX32 " | during: blk %u smc %u rehy %u fb %u evict %u | host%%: tick=%.0f exec=%.0f interp=%.0f",
                         cbavg, g_inst_min_mhz, (unsigned long long)(g_inst_min_at_cyc / 1000000),
                         g_inst_min_pc, (unsigned)g_w_blk, (unsigned)g_w_smc, (unsigned)g_w_rehy,
                         (unsigned)g_w_fb, (unsigned)g_w_evict,
                         100.0*(double)g_w_tick/wsum, 100.0*(double)g_w_exec/wsum,
                         100.0*(double)g_w_interp/wsum);
            }
            p_calls = c_calls; p_txn = c_txn; p_bytes = c_bytes; p_us = c_us;
            p_instrs = s_cpu.instrs;
            last_log = now;
            last_cycles = s_cpu.cycles;
        }
#endif /* BOARD_DEBUG */
    }

    ESP_LOGW(TAG, "CPU halted at PC=0x%06" PRIX32 " (exit=%d)",
             s_cpu.pc, s_cpu.exit_code);

park:
    while (1) vTaskDelay(portMAX_DELAY);
#endif /* BOARD_QEMU_SELFTEST */
}
