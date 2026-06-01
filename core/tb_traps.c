/* tb_traps — native HLE dispatch for hot Toolbox/OS traps. See tb_traps.h. */

#include "tb_traps.h"

#if M68K_TB_HLE

#include "m68k_cpu.h"
#include "mac_mem.h"

bool g_tb_enable = true;
u32  g_tb_hits[TB_NTRAPS];

/* 24-bit address mask — the Mac Plus runs the MC68000 in 24-bit mode, so guest
 * pointers (and Memory Manager master-pointer flag bytes) live in the low 24
 * bits; the high byte of a master pointer holds the handle flags. */
#define A24(x) ((x) & 0x00FFFFFFu)

/* ---- QuickDraw: EmptyRgn (Toolbox $A8E2) -------------------------------
 *   FUNCTION EmptyRgn(rgn: RgnHandle): BOOLEAN;
 * Pascal stack on entry (cpu->pc already past the trap word):
 *   (A7)+0 : rgn        4-byte RgnHandle argument
 *   (A7)+4 : result     2-byte caller-allocated result slot
 * A Region is { rgnSize:INTEGER; rgnBBox:Rect; ...optional data... }; it is
 * empty exactly when its bounding box is empty. Pop the arg, leave the Boolean
 * (1 byte, high-order of the result word — the Pascal convention).
 */
static bool tb_EmptyRgn(m68k_cpu *cpu) {
    mac_mem *m = cpu->mem;
    u32 sp  = cpu->a[7];
    u32 rh  = mac_read32(m, sp);              /* RgnHandle argument */
    if (!rh) return false;                    /* NIL — let the ROM complain */
    u32 rp  = A24(mac_read32(m, A24(rh)));    /* deref handle -> region ptr  */
    if (!rp) return false;
    i16 top    = (i16)mac_read16(m, rp + 2);
    i16 left   = (i16)mac_read16(m, rp + 4);
    i16 bottom = (i16)mac_read16(m, rp + 6);
    i16 right  = (i16)mac_read16(m, rp + 8);
    u8 empty = (bottom <= top || right <= left) ? 1u : 0u;
    cpu->a[7] = sp + 4;                        /* pop the 4-byte argument     */
    mac_write8(m, cpu->a[7], empty);           /* Boolean in the result slot  */
    g_tb_hits[TB_EmptyRgn]++;
    return true;
}

/* ---- QuickDraw: PtInRgn (Toolbox $A8E8) --------------------------------
 *   FUNCTION PtInRgn(pt: Point; rgn: RgnHandle): BOOLEAN;
 * Pascal stack on entry (args pushed left-to-right after the result slot):
 *   (A7)+0 : rgn      4-byte RgnHandle   (last pushed → top of stack)
 *   (A7)+4 : pt       4-byte Point       (v in high word, h in low word)
 *   (A7)+8 : result   2-byte caller result slot (Boolean in its high byte)
 * For a rectangular region (rgnSize == 10) membership is just pt-in-bbox. A
 * non-rectangular region carries a scan-line list we don't decode here, so we
 * return false and let the generic dispatch run the ROM handler (which scans).
 */
static bool tb_PtInRgn(m68k_cpu *cpu) {
    mac_mem *m = cpu->mem;
    u32 sp  = cpu->a[7];
    u32 rh  = mac_read32(m, sp);              /* RgnHandle (top of stack)    */
    u32 pt  = mac_read32(m, sp + 4);          /* Point: v<<16 | h            */
    if (!rh) return false;                    /* NIL — let the ROM complain  */
    u32 rp  = A24(mac_read32(m, A24(rh)));    /* deref handle -> region ptr  */
    if (!rp) return false;
    if (mac_read16(m, rp) != 10) return false; /* rgnSize != 10 → non-rect    */
    i16 v = (i16)(pt >> 16);                  /* Point.v (vertical)          */
    i16 h = (i16)(pt & 0xFFFFu);              /* Point.h (horizontal)        */
    i16 top    = (i16)mac_read16(m, rp + 2);
    i16 left   = (i16)mac_read16(m, rp + 4);
    i16 bottom = (i16)mac_read16(m, rp + 6);
    i16 right  = (i16)mac_read16(m, rp + 8);
    u8 inside = (v >= top && v < bottom && h >= left && h < right) ? 1u : 0u;
    cpu->a[7] = sp + 8;                        /* pop pt + rgn (8 bytes)      */
    mac_write8(m, cpu->a[7], inside);          /* Boolean in the result slot  */
    g_tb_hits[TB_PtInRgn]++;
    return true;
}

/* ---- Memory Manager: HLock / HUnlock (OS $A029 / $A02A) -----------------
 *   PROCEDURE HLock(h: Handle);  /  PROCEDURE HUnlock(h: Handle);
 * OS register convention: handle in A0, result (error) in D0, condition codes
 * set from D0. In 24-bit mode the lock bit is bit 7 of the master pointer's
 * flag byte — the most-significant byte of the 32-bit master pointer at [h].
 */
static void tb_os_return_d0(m68k_cpu *cpu, i16 err) {
    cpu->d[0] = (cpu->d[0] & 0xFFFF0000u) | (u16)err;
    u8 ccr = m68k_get_ccr(cpu) & 0x10u;        /* keep X; TST.W D0 sets N/Z   */
    if (err == 0) ccr |= 0x04u;                /* Z                            */
    else if (err < 0) ccr |= 0x08u;            /* N                            */
    m68k_set_ccr(cpu, ccr);
}
static bool tb_HLock(m68k_cpu *cpu) {
    u32 h = A24(cpu->a[0]);
    if (!h) return false;
    mac_write8(cpu->mem, h, (u8)(mac_read8(cpu->mem, h) | 0x80u));
    tb_os_return_d0(cpu, 0);
    g_tb_hits[TB_HLock]++;
    return true;
}
static bool tb_HUnlock(m68k_cpu *cpu) {
    u32 h = A24(cpu->a[0]);
    if (!h) return false;
    mac_write8(cpu->mem, h, (u8)(mac_read8(cpu->mem, h) & 0x7Fu));
    tb_os_return_d0(cpu, 0);
    g_tb_hits[TB_HUnlock]++;
    return true;
}

/* ---- generic Toolbox dispatch (replaces ROM vector-10 dispatcher) -------
 * Capstone disassembly of the ROM A-line dispatcher (0x401F52) showed the
 * Toolbox path is: look up handler = *(long*)(0x0C00 + (trap & 0x1FF)*4), then
 * arrange the stack so RTS enters the handler with op_pc+2 as the handler's
 * return address, preserving D1/D2/A2. We reproduce that state directly and
 * jump to the handler — skipping the ~15-instruction interpreted dispatcher
 * for EVERY Toolbox trap, while the (ROM or system-patched) handler still runs.
 * The dispatch table at 0x0C00 is the LIVE one, so installed trap patches are
 * honoured. Auto-pop traps (bit 10) and OS traps (bit 11 clear, dispatched via
 * a JSR + D0/CCR post-processing at 0x401F88) fall through to the ROM. */
static bool tb_dispatch_toolbox(m68k_cpu *cpu, u16 trap) {
    mac_mem *m = cpu->mem;
    u32 trapnum = trap & 0x01FFu;
    u32 handler = A24(mac_read32(m, 0x0C00u + trapnum * 4u));
    if (!handler) return false;                 /* unpatched/odd — let ROM cope */
    u32 ret = cpu->pc;                           /* already op_pc + 2           */
    cpu->a[7] -= 4;
    mac_write32(m, cpu->a[7], ret);              /* handler's return address    */
    cpu->pc = handler;
    g_tb_hits[TB_Dispatch]++;
    return true;
}

bool tb_dispatch(m68k_cpu *cpu, u16 trap) {
    if (!g_tb_enable) return false;

    /* Toolbox traps (bit 11 set), non-auto-pop (bit 10 clear): try a native
     * fast-path handler first; on a miss (NIL handle, non-rect region, …) fall
     * through to the generic dispatch, which STILL skips the ROM dispatcher and
     * runs the real handler — so a miss never costs the slow interpreted path. */
    if ((trap & 0x0800u) && !(trap & 0x0400u)) {
        switch (trap) {
            case 0xA8E2: if (tb_EmptyRgn(cpu)) return true; break;
            case 0xA8E8: if (tb_PtInRgn(cpu))  return true; break;
            default: break;
        }
        return tb_dispatch_toolbox(cpu, trap);
    }

    /* OS traps (bit 11 clear): a few native register-convention handlers; a miss
     * (NIL handle) falls through to the ROM OS dispatcher (JSR + D0/CCR). */
    switch (trap) {
        case 0xA029: return tb_HLock(cpu);
        case 0xA02A: return tb_HUnlock(cpu);
        default: break;
    }
    return false;                                /* OS / auto-pop → ROM path */
}

#endif /* M68K_TB_HLE */
