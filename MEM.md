# PaperS3 memory map (JIT build)

M5Stack PaperS3 = ESP32-S3 + **512 KB internal SRAM** + **8 MB Octal PSRAM** (80 MHz) + **16 MB flash**.
This is the `build_jit_good` firmware (`BOARD_USE_JIT=1`, 44 KB arena, HOLD off).

All numbers below are from build/boot artifacts this session:
`idf.py size` (static), the boot log (runtime), and source constants. Cited per row.

## Summary

| Memory | Hardware | Holds | Key consumers |
|--------|----------|-------|---------------|
| **Flash** | 16 MB SPI NOR | Firmware image, read-only data, embedded Mac ROM | App `.text` 340 KB, `.rodata` 203 KB (incl. 128 KB MacPlus ROM) |
| **Internal SRAM** (DIRAM) | 512 KB on-die (≈334 KB app-usable) | Hot code (IRAM), static buffers, **JIT L1 exec arena**, e-ink working state | `.bss` 179 KB, IRAM `.text` 70 KB, **44 KB JIT L1** |
| **PSRAM** | 8 MB Octal | **Guest Mac RAM**, **JIT L2 code cache**, hotness map, e-ink panel buffers, ROM copy | 4 MB guest RAM, 2 MB L2, 1 MB hotness |

## Flash — 16 MB (binary `0x9cdc0` = 642 KB, **85% free**)

| Section | Bytes | Notes |
|---------|------:|-------|
| `.text` (Flash Code) | 347,912 | App code that runs from flash via the i-cache (cold paths) |
| `.rodata` (Flash Data) | 207,856 | const data **+ the embedded MacPlus_ROM (128 KB)** (`_binary_MacPlus_ROM_start`) |
| `.appdesc` / `.tdata` | 272 | app descriptor + TLS init |
| bootloader | 21,088 (`0x5260`) | second-stage bootloader |

*Source: `idf.py size`; `mac68k_papers3.bin` = `0x9cdc0`, "0x363240 bytes (85%) free".*

## Internal SRAM (DIRAM) — 341,760 B app-usable, **269,556 B used (78.9%), 72,204 B free**

| What | Bytes | Lives in | Notes |
|------|------:|----------|-------|
| `.bss` | 183,256 | DRAM | zero-init statics: dispatcher struct (`code_pages[8192]` etc.), e-ink state |
| `.text` (IRAM) | 71,383 | IRAM | **hot code pinned to SRAM**: interp `m68k_step`, JIT helpers, `enter_block` |
| `.data` | 13,889 | DRAM | initialized statics |
| `.vectors` | 1,028 | IRAM | exception/interrupt vectors |
| **JIT L1 exec arena** | **44 KB** | IRAM (`MALLOC_CAP_EXEC`) | **the compiled-block cache** — too small for MC's ~155 KB working set |
| e-ink working state | ~128 KB | internal SRAM | deliberately internal, **not** PSRAM, to avoid PSRAM contention with the emulator |

*Source: `idf.py size` (DIRAM row); boot log "EXEC heap before JIT init: largest=47104 total=57372 (need 45056)", "JIT arena=44 KB", "e-ink state in internal SRAM (~128 KB); free internal 135167 B".*

> The 44 KB JIT L1 is carved from the **EXEC-capable internal heap** (largest contiguous free block was only **47,104 B** — this is why the arena can't grow past ~44 KB and 60 KB won't fit). This capacity ceiling is the core bottleneck for Missile Command.

## PSRAM — 8 MB Octal @ 80 MHz (`CONFIG_SPIRAM_MODE_OCT`, `TYPE_AUTO`)

| What | Bytes | Notes |
|------|------:|-------|
| **Guest Mac RAM** | **4 MB** (`BOARD_RAM_MB=4`) | the emulated Mac's RAM; **Mac framebuffer** sits inside it at `ram_size − 0x5900` |
| **JIT L2 code cache** | **2 MB** (`BOARD_JIT_L2_BYTES`) | LRU byte-cache of compiled blocks; evicted L1 blocks **rehydrate** (memcpy PSRAM→IRAM) instead of recompiling |
| **JIT hotness map** | **1 MB** (`0x100000` slots) | one byte per guest instruction slot — the compile-gate counters |
| e-ink panel buffer (`blvl`) | ~506 KB | 960×540 grayscale-level buffer |
| e-ink image/mask buffers | ~65 KB each | `IMG_BYTES = 120×540 = 64,800` |
| Mac ROM copy | 128 KB | `mac_load_rom` copies the flash ROM into RAM (patches the `.Sony` driver in place) |

*Source: `mac68k_target.c` `BOARD_JIT_L2_BYTES = 2 MB`; `dispatcher.c` hotness `slots = 0x100000`; `app_main.c` `BOARD_RAM_MB`, `mac_load_rom`; `msg.c` `IMG_BYTES`, `EPD_PANEL_W/H = 960/540`; `mac_mem.c` `fb_base = ram_size − MAC_FB_OFFSET (0x5900)`.*

## Why this matters for JIT performance

The **two-tier JIT cache** straddles the SRAM/PSRAM divide, and that divide is the whole performance story for Missile Command:

- **L1 = 44 KB internal IRAM** — executes at full speed, but holds only ~⅓ of the game's **~155 KB / 583-block** working set.
- **L2 = 2 MB PSRAM** — holds the whole working set, but a miss costs a **rehydrate** (PSRAM read of the compiled bytes + guest-code re-hash + `isync`), and PSRAM is **contended with the e-ink panel DMA**.

So the game thrashes L1↔L2: with the compile gate on it stays 90% interpreted (~6.6 MHz); with the gate off it spends 72% rehydrating (~2.4 MHz). Closing the gap to >8 MHz means keeping the **hot 44 KB core** (which covers 64% of execution) resident in L1 instead of letting the cold tail evict it.
