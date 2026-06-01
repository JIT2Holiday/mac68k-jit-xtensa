# PaperS3 memory map (JIT build)

M5Stack PaperS3 = ESP32-S3 + **512 KB internal SRAM** + **8 MB Octal PSRAM** (80 MHz) + **16 MB flash**.
This is the `build_jit_good` firmware (`BOARD_USE_JIT=1`, **128 KB JIT L1 arena**, HOLD off, Toolbox HLE on).

All numbers below are from build/boot artifacts this session:
`idf.py size` (static), the boot log (runtime), and source constants. Cited per row.

## Summary

| Memory | Hardware | Holds | Key consumers |
|--------|----------|-------|---------------|
| **Flash** | 16 MB SPI NOR | Firmware image, read-only data, embedded Mac ROM | App `.text` 341 KB, `.rodata` 203 KB (incl. 128 KB MacPlus ROM) |
| **Internal SRAM** (DIRAM) | 512 KB on-die (≈334 KB app-usable) | Hot code (IRAM), static buffers, **JIT L1 exec arena (128 KB)** | `.bss` 51 KB, IRAM `.text` 70 KB, **128 KB JIT L1** |
| **PSRAM** | 8 MB Octal | **Guest Mac RAM**, **JIT L2 code cache**, hotness map, **e-ink field buffers**, ROM copy | 4 MB guest RAM, 2 MB L2, 1 MB hotness, ~900 KB e-ink |

## Flash — 16 MB total, 4 MB app partition (binary `0x9d4b0` = 644,272 B, **85% of the partition free**)

| Section | Bytes | Notes |
|---------|------:|-------|
| `.text` (Flash Code) | 349,128 | App code that runs from flash via the i-cache (cold paths) |
| `.rodata` (Flash Data) | 208,208 | const data **+ the embedded MacPlus_ROM (128 KB)** (`_binary_MacPlus_ROM_start`) |
| `.appdesc` / `.tdata` | ~272 | app descriptor + TLS init |
| bootloader | ~21 KB | second-stage bootloader |

*Source: `idf.py size`; build output `mac68k_papers3.bin` = `0x9d4b0`, "0x362b50 bytes (85%) free".*

## Internal SRAM (DIRAM) — 341,760 B app-usable, **137,856 B used (40.3%), 203,904 B free**

| What | Bytes | Lives in | Notes |
|------|------:|----------|-------|
| `.bss` | 51,352 | DRAM | zero-init statics: dispatcher struct (`code_pages[8192]` etc.), small e-ink LUTs/masks |
| `.text` (IRAM) | 71,587 | IRAM | **hot code pinned to SRAM**: interp `m68k_step`, JIT helpers, `enter_block`, the Toolbox-HLE dispatch |
| `.data` | 13,889 | DRAM | initialized statics |
| `.vectors` | ~1 KB | IRAM | exception/interrupt vectors |
| **JIT L1 exec arena** | **128 KB** | IRAM (`MALLOC_CAP_EXEC`) | **the compiled-block cache** — adaptively sized from the free EXEC heap |

*Source: `idf.py size` (DIRAM row = 137,856 used / 203,904 free); boot log "EXEC heap before JIT init: largest=172032 total=188952 -> arena=128 KB (margin 40 KB)".*

> **The L1 arena grew 44 KB → 128 KB this cycle.** It is carved from the
> **EXEC-capable internal heap**, and the limiter is the largest *contiguous*
> free EXEC block. Moving the e-ink field buffers out of internal SRAM and into
> PSRAM (below) freed **~254 KB internal**, which raised that contiguous-EXEC
> ceiling from 47,104 B (the old 44 KB-arena cap) to **172,032 B** — so the
> adaptive sizer (cap `BOARD_JIT_ARENA_KB`, margin 40 KB) now lands a **128 KB**
> L1. Boot log: `e-ink field buffers in PSRAM (~254 KB freed from internal);
> free internal 266659 B`.

## PSRAM — 8 MB Octal @ 80 MHz (`CONFIG_SPIRAM_MODE_OCT`, `TYPE_AUTO`)

| What | Bytes | Notes |
|------|------:|-------|
| **Guest Mac RAM** | **4 MB** (`BOARD_RAM_MB=4`) | the emulated Mac's RAM; **Mac framebuffer** sits inside it at `ram_size − 0x5900` |
| **JIT L2 code cache** | **2 MB** (`BOARD_JIT_L2_BYTES`) | LRU byte-cache of compiled blocks; evicted L1 blocks **rehydrate** (memcpy PSRAM→IRAM) instead of recompiling |
| **JIT hotness map** | **1 MB** (`0x100000` slots) | one byte per guest instruction slot — the compile-gate counters |
| **e-ink field buffers** | ~390 KB | PSRAM-resident, `heap_caps_calloc(MALLOC_CAP_SPIRAM)` in `msg_start`: `s_want`/`s_shown_g`/`s_mask` (IMG_BYTES = 120×540 = 64,800 each), `s_prog_g` (PROG_PITCH 240 × 540 = 129,600), plus the band + RLE slots. Panel-oriented (point-to-point), so per-field work touches only **dirty columns** → minimal PSRAM traffic. |
| e-ink splash buffer (`blvl`) | ~506 KB | 960×540 grayscale-level buffer for the boot splash |
| Mac ROM copy | 128 KB | `mac_load_rom` copies the flash ROM into RAM (patches the `.Sony` driver in place) |

*Source: `msg.c` allocations (all `MALLOC_CAP_SPIRAM`), `IMG_BYTES`/`PROG_PITCH`/`EPD_PANEL_W/H = 960/540`; `mac68k_target.c` `BOARD_JIT_L2_BYTES = 2 MB`; `dispatcher.c` hotness `slots = 0x100000`; `app_main.c` `BOARD_RAM_MB`; `mac_mem.c` `fb_base = ram_size − MAC_FB_OFFSET (0x5900)`.*

## Why this matters for JIT performance

The **two-tier JIT cache** straddles the SRAM/PSRAM divide:

- **L1 = 128 KB internal IRAM** — executes at full speed; now covers far more of a
  working set than the old 44 KB did. Enlarging it was *gated on memory layout*,
  not allocator policy: the e-ink-buffers-to-PSRAM move (point-to-point layout,
  dirty-column-only PSRAM access — so it does **not** re-introduce the old
  strided-PSRAM contention) is what unlocked the bigger arena.
- **L2 = 2 MB PSRAM** — holds the whole working set; an L1 miss costs a
  **rehydrate** (PSRAM read of the compiled bytes + guest-code re-hash + `isync`)
  instead of a recompile.

Steady-state desktop/apps run ~16.9 MHz on the JIT vs ~10.3 MHz interp. A large
guest with a working set still bigger than L1 (e.g. Missile Command during its
load/relocation phases) stays partly interpreter-bound; there the **Toolbox-trap
HLE** (`core/tb_traps.c`) is the dominant lever (~1.2–1.4× wall-clock), since it
removes whole ROM dispatcher + handler paths rather than translating them.
