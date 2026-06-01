#ifndef M68K_TYPES_H
#define M68K_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   i8;
typedef int16_t  i16;
typedef int32_t  i32;
typedef int64_t  i64;

/* Place the interpreter's hottest functions in IRAM on the ESP32-S3 so they
 * never pay a flash I-cache miss. No-op on the host build.
 *
 * M68K_HOT        always IRAM on-target. Use for code on BOTH engines' hot
 *                 paths, notably the shared memory accessors mac_read8/16/32,
 *                 mac_write8/16/32 and mem_ptr that the JIT-emitted helpers
 *                 call. These MUST stay resident regardless of engine.
 * M68K_HOT_INTERP IRAM only in an INTERP build. In a JIT build the interpreter
 *                 (m68k_step) is only the cold hotspot-gate / fallback path, so
 *                 it is left in flash to free scarce EXEC-capable IRAM for the
 *                 JIT code-cache arena (see TODO(JIT-arena) in app_main.c).
 *                 BOARD_USE_JIT reaches core via the mac68k component's
 *                 target_compile_definitions (boards/papers3/main/CMakeLists.txt). */
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define M68K_HOT IRAM_ATTR
#if defined(BOARD_USE_JIT) && BOARD_USE_JIT
#define M68K_HOT_INTERP
#else
#define M68K_HOT_INTERP IRAM_ATTR
#endif
#else
#define M68K_HOT
#define M68K_HOT_INTERP
#endif

#endif
